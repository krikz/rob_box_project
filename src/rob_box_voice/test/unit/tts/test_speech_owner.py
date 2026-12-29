"""ADR-0150 PR-3 (#3688): tts_node - владелец речи (журнал, события, огибающая, отмена по эпохе)."""

from __future__ import annotations

import json
import threading
import time
import types
from unittest.mock import MagicMock

import numpy as np
import pytest

from rob_box_core import speech_client
from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_voice.core import speech_owner as so
from rob_box_voice.core.speech_owner import (
    FRAME_MS,
    SpeechLedger,
    SpeechMeta,
    SpeechOwner,
    envelope_levels,
    plain_text,
    sentence_ends,
)
from rob_box_voice.core.speech_timing import Presynth

M = install_dialog_msgs_stub()
_KIND_NAMES = ("queued", "synthesized", "started", "progress", "finished", "cancelled", "voice_changed", "rejected")
KIND = {getattr(M.SpeechEvent, f"KIND_{name.upper()}"): name for name in _KIND_NAMES}
#: Тип ``builtin_interfaces/Time`` той сборки сообщений, что под рукой (rosidl в CI, заглушка без ROS).
TIME = type(M.SpeechEvent().stamp)


class _Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _Node:
    """Нода-владелец: ровно то, чем ``SpeechOwner`` пользуется у ``tts_node``."""

    def __init__(self):
        self.pubs, self.subs, self.timers = {}, {}, []
        self.chunks, self.finished = [], []
        self.interrupts = 0
        self.ros_now_s = 1_000.0
        self.owner = None

    def create_publisher(self, msg_type, topic, depth):
        self.pubs[topic] = _Pub()
        return self.pubs[topic]

    def create_subscription(self, msg_type, topic, callback, depth):
        self.subs[topic] = callback

    def create_timer(self, period, callback):
        self.timers.append((period, callback))

    def get_clock(self):
        ns = int(self.ros_now_s * 1e9)
        stamp = TIME(sec=ns // 10**9, nanosec=ns % 10**9)
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=ns, to_msg=lambda: stamp))

    def get_logger(self):
        return MagicMock()

    def dialogue_callback(self, msg):
        self.chunks.append(json.loads(msg.data))

    def _interrupt_playback(self):
        self.interrupts += 1

    def _publish_tts_finished(self, speech_id, *, success, error=None, queued=False, **_):
        """Как в tts_node: финал идёт в журнал владельца (String-топика /voice/tts/finished нет, #4252)."""
        self.owner.terminal(speech_id, success, error, queued)
        self.finished.append((speech_id, success, error))


@pytest.fixture
def setup():
    clock = _Clock()
    node = _Node()
    owner = SpeechOwner(node, output_latency_ms=120, ledger=SpeechLedger(clock=clock))
    node.owner = owner
    owner.attach()
    return node, owner, clock


def _events(node):
    return [(KIND[e.kind], e) for e in node.pubs["/voice/speech/event"].sent]


def _kinds(node):
    return [k for k, _ in _events(node)]


def _chunk(text="Раз два. Три четыре.", **meta):
    return {"text": text, "_speech": dict(meta)}


def _request(**fields):
    req = M.SpeechRequest()
    req.speech_id, req.text, req.agent, req.commit = "sid-1", "Привет", "personality", True
    for key, value in fields.items():
        setattr(req, key, value)
    return req


def test_4053_voice_owner_event_carries_the_one_owner_agent_constant(setup):
    """Ревью #4053: автор ``voice_changed`` владельца голоса — одна константа ``speech_client.VOICE_OWNER_AGENT``; её
    же читает ``dialog_node.robot_voice_changed`` (литерала ``"system"`` в двух местах нет)."""
    node, owner, _clock = setup
    owner.voice_changed("req-1", "ermil", "anton", "yandex")
    [(kind, event)] = _events(node)
    assert kind == "voice_changed" and event.agent == speech_client.VOICE_OWNER_AGENT and not event.speech_id
    assert speech_client.VOICE_OWNER_AGENT in speech_client.SPEECH_AGENTS


# -- чистые функции -----------------------------------------------------------


def test_plain_text_and_sentence_ends():
    assert plain_text("x < y  \n z") == "x < y z"  # голый текст: меток пауз на проводе нет (#4241), пробелы сжаты
    assert sentence_ends("Раз два. Три четыре!") == (8, 20)
    assert sentence_ends("без точки") == (9,)


def test_envelope_levels_rms_by_40ms_windows():
    sr = 16000
    tone = np.full((sr, 2), 0.5, dtype=np.float32)  # 1 с стерео, |x| = 0.5
    levels = envelope_levels(tone, sr)
    assert len(levels) * FRAME_MS == 1000
    assert levels == [0.5] * 25
    assert envelope_levels(np.zeros(sr // 2), sr) == [0.0] * 13  # 0.5 с → ceil(12.5)


# -- вход ---------------------------------------------------------------------


def test_request_goes_into_tts_pipeline_with_meta(setup):
    node, owner, _ = setup
    node.subs["/voice/speech/request"](_request(epoch=4, turn_id="t", voice="ermil", priority=10))
    (chunk,) = node.chunks
    assert chunk["text"] == "Привет" and "ssml" not in chunk and chunk["speech_id"] == "sid-1"
    assert (chunk["sink"], chunk["priority"], chunk["voice"]) == ("speaker", "operator", "ermil")
    assert chunk["_speech"]["epoch"] == 4 and chunk["_speech"]["turn_id"] == "t"


def test_request_without_speech_id_gets_one(setup):
    node, _, _ = setup
    node.subs["/voice/speech/request"](_request(speech_id=""))
    assert len(node.chunks[0]["speech_id"]) == 36


def test_request_to_unknown_sink_is_rejected_loudly(setup):
    """Чего владелец не исполняет - честный rejected, а не тихое «сыграл как смог»."""
    node, _, _ = setup
    node.subs["/voice/speech/request"](_request(sink="telegram"))
    assert node.chunks == []
    ((kind, ev),) = _events(node)
    assert (kind, ev.reason, ev.speech_id) == ("rejected", "sink_unsupported", "sid-1")


def test_4252_headset_request_goes_to_headset_branch_with_speech_id_as_key(setup):
    """#4252: ``sink=headset`` - в ветку шлема конвейера; ключ реплики у шлема (``request_id``) = ``speech_id``."""
    node, _, _ = setup
    node.subs["/voice/speech/request"](_request(sink="headset", agent="operator"))
    (chunk,) = node.chunks
    assert (chunk["sink"], chunk["request_id"], chunk["speech_id"]) == ("headset", "sid-1", "sid-1")
    assert _kinds(node) == ["queued"]


def test_4252_headset_speech_ends_with_the_same_events_as_speakers(setup):
    """Ветка шлема не заводит реплику в журнал сама - владелец заводит её на входе, финал даёт событие."""
    node, owner, _ = setup
    node.subs["/voice/speech/request"](_request(sink="headset", agent="operator", text="Готово."))
    owner.synthesized("sid-1", 0.8, {"used_provider": "minimax", "used_voice": "v"}, None)
    node._publish_tts_finished("sid-1", success=True)
    assert _kinds(node) == ["queued", "synthesized", "finished"]
    assert [e.agent for _, e in _events(node)] == ["operator"] * 3


def test_4252_headset_failure_is_rejected_with_the_reason(setup):
    node, _, _ = setup
    node.subs["/voice/speech/request"](_request(sink="headset"))
    node._publish_tts_finished("sid-1", success=False, error="empty_text")
    assert [(k, e.reason) for k, e in _events(node)] == [("queued", ""), ("rejected", "empty_text")]


@pytest.mark.parametrize("fields", [{"commit": False}, {"at": 1234.5}])
def test_4252_headset_has_no_presynth_and_no_at(setup, fields):
    """Пред-синтеза и старта по часам у шлема нет - честный rejected, а не «сыграл сразу»."""
    node, _, _ = setup
    node.subs["/voice/speech/request"](_request(sink="headset", **fields))
    assert node.chunks == []
    ((kind, ev),) = _events(node)
    assert (kind, ev.reason) == ("rejected", "headset_timing_unsupported")


def test_timing_fields_travel_with_the_chunk(setup):
    node, _, _ = setup
    node.subs["/voice/speech/request"](_request(at=1234.5, boundary=1))
    meta = node.chunks[0]["_speech"]
    assert (meta["at"], meta["boundary"], meta["commit"]) == (1234.5, 1, True)


# -- жизнь реплики ---------------------------------------------------------------


def test_lifecycle_events_and_envelope(setup):
    node, owner, clock = setup
    owner.admit(_chunk(agent="personality", epoch=2), "s1")
    owner.synthesized("s1", 1.0, {"used_provider": "yandex", "used_voice": "anton"}, "ermil")
    assert owner.started("s1", np.full((16000, 2), 0.25, dtype=np.float32), 16000)
    clock.t += 1.0
    node._publish_tts_finished("s1", success=True)

    kinds = _kinds(node)
    assert kinds == ["queued", "synthesized", "voice_changed", "started", "finished"]
    evs = dict(_events(node))
    assert evs["queued"].text_len == 20 and evs["queued"].epoch == 2
    assert (evs["synthesized"].duration_ms, evs["synthesized"].provider) == (1000, "yandex")
    assert (evs["voice_changed"].voice_requested, evs["voice_changed"].voice_applied) == ("ermil", "anton")
    assert evs["finished"].spoken_chars == evs["finished"].text_len == 20
    (env,) = node.pubs["/voice/speech/envelope"].sent
    assert env.speech_id == "s1" and len(env.levels) * env.frame_ms == evs["started"].duration_ms
    assert (env.t0.sec, env.t0.nanosec) == (1000, 120_000_000)  # now + output_latency_ms
    assert len(env.vowel_hint) == len(env.levels)  # гласная каждого окна - губам лица (#5542)
    assert owner.ledger.get("s1") is None


def test_5542_lips_know_the_text_with_numbers_in_words_and_whose_voice_it_is(setup, monkeypatch):
    """Число голос читает словами, и губам нужны эти слова; у Химеры модель губ своя. Поток продолжает реплику."""
    node, owner, _clock = setup
    asked = []
    monkeypatch.setattr(so, "lip_model", lambda provider: provider)
    monkeypatch.setattr(so, "Lips", lambda text, model: asked.append((text, model)) or types.SimpleNamespace(
        again=0, codes=lambda audio, rate, window_ms: [len(asked)] * (len(audio) * 1000 // rate // window_ms)))
    owner.admit(_chunk(text="Мне 5 лет"), "s1")
    owner.synthesized("s1", 1.0, {"used_provider": "chimera", "used_voice": "male"}, None)
    owner.started("s1", np.full((8000, 2), 0.25, dtype=np.float32), 16000, 0.0)
    owner.streamed("s1", np.full(3200, 0.25, dtype=np.float32), 16000, 0.5)
    assert asked == [("Мне пять лет", "chimera")]
    assert [list(env.vowel_hint) for env in node.pubs["/voice/speech/envelope"].sent] == [[1] * 12, [1] * 5]


def test_5542_the_next_piece_tells_the_end_of_the_last_one_again(setup, monkeypatch):
    """Конец прошлого куска огибающая несёт ещё раз: его гласные стали видны по следующим словам."""
    node, owner, _clock = setup
    said = iter([[1] * 12, [2] * 3 + [3] * 5])
    lips = types.SimpleNamespace(again=0)

    def codes(*_audio):
        lips.again = 3 if rec.sounded.size else 0
        return next(said)

    lips.codes = codes
    monkeypatch.setattr(so, "Lips", lambda *_args: lips)
    owner.admit(_chunk(), "s1")
    rec = owner.ledger.get("s1")
    owner.started("s1", np.full((7680, 2), 0.25, dtype=np.float32), 16000, 0.0)
    owner.streamed("s1", np.full(3200, 0.5, dtype=np.float32), 16000, 0.48)
    first, second = node.pubs["/voice/speech/envelope"].sent
    assert (list(first.levels), list(first.vowel_hint)) == ([0.25] * 12, [1] * 12)
    assert (list(second.levels), list(second.vowel_hint)) == ([0.25] * 3 + [0.5] * 5, [2] * 3 + [3] * 5)
    begins = [env.t0.sec + env.t0.nanosec / 1e9 for env in (first, second)]
    assert begins[1] - begins[0] == pytest.approx(0.48 - 3 * 0.04)


def test_5542_broken_lips_do_not_hold_the_voice(setup, monkeypatch):
    node, owner, _clock = setup
    monkeypatch.setattr(so, "Lips", lambda *_args: 1 / 0)
    owner.admit(_chunk(), "s1")
    assert owner.started("s1", np.full((16000, 2), 0.25, dtype=np.float32), 16000)
    (env,) = node.pubs["/voice/speech/envelope"].sent
    assert list(env.levels) == [0.25] * 25 and list(env.vowel_hint) == []


def test_cancel_by_epoch_spares_newer_epoch_and_other_agents(setup):
    node, owner, _ = setup
    owner.admit(_chunk(agent="personality", epoch=1), "old")
    owner.admit(_chunk(agent="personality", epoch=2), "new-session-ack")
    owner.admit(_chunk(agent="operator", epoch=1), "tars")
    owner.admit(_chunk(agent="personality", epoch=0, interruptible=False), "keep")

    node.subs["/voice/speech/cancel"](M.SpeechCancel(epoch=1, agent="personality", reason="barge_in"))

    assert owner.is_cancelled("old")
    assert not owner.is_cancelled("new-session-ack")
    assert not owner.is_cancelled("tars")
    assert not owner.is_cancelled("keep")  # непрерываемую отмена по эпохе не трогает
    assert node.interrupts == 0  # ничего не играет - глушить нечего


def test_cancel_playing_stops_now_and_reports_spoken_chars(setup):
    node, owner, clock = setup
    owner.admit(_chunk(agent="personality", epoch=3), "s")
    owner.started("s", np.zeros((32000, 2), dtype=np.float32), 16000)  # 2 с
    clock.t += 1.0
    node.subs["/voice/speech/cancel"](M.SpeechCancel(epoch=3, agent="personality"))
    assert node.interrupts == 1
    node._publish_tts_finished("s", success=False, error="stopped")
    kind, ev = _events(node)[-1]
    assert kind == "cancelled" and ev.spoken_chars == 10 < ev.text_len == 20


def test_cancel_by_speech_id_hits_even_non_interruptible(setup):
    node, owner, _ = setup
    owner.admit(_chunk(interruptible=False), "s")
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="s", epoch=0, agent="personality"))
    assert owner.is_cancelled("s")


def test_boundary_sentence_cancel_waits_for_sentence_end(setup):
    node, owner, clock = setup
    tick = node.timers[0][1]
    owner.admit(_chunk(agent="personality", boundary=1), "s")
    owner.started("s", np.zeros((32000, 2), dtype=np.float32), 16000)  # 2 с на 20 символов
    clock.t += 0.2  # 2 символа сказано
    node.subs["/voice/speech/cancel"](M.SpeechCancel(epoch=0, agent="personality"))
    tick()
    assert node.interrupts == 0  # до конца первого предложения (8 символов = 0.8 с) ещё звучит
    clock.t += 0.7
    tick()
    assert node.interrupts == 1
    node._publish_tts_finished("s", success=False, error="stopped")
    kind, ev = _events(node)[-1]
    assert (kind, ev.spoken_chars) == ("cancelled", 8)


def test_boundary_sentence_cancel_is_heard_to_stop_within_the_cap(setup):
    """A21 22.10 (#3700): куплет 149 символов без точки дочитывался 8.3 с после «хватит». Конец предложения дальше
    срока — глушится на ``SPEECH_STOP_AUDIBLE_MAX_S`` минус задержка вывода (буфер доиграет её сам)."""
    from rob_box_dialog import knowledge as kn
    node, owner, clock = setup
    tick = node.timers[0][1]
    owner.admit(_chunk(text="ля " * 50, agent="personality", boundary=1), "s")  # 150 символов без точки
    owner.started("s", np.zeros((16000 * 12, 2), dtype=np.float32), 16000)  # 12 с
    clock.t += 1.0
    node.subs["/voice/speech/cancel"](M.SpeechCancel(epoch=0, agent="personality"))
    cut_s = kn.SPEECH_STOP_AUDIBLE_MAX_S - kn.SPEECH_OUTPUT_LATENCY_MS / 1000.0
    clock.t += cut_s - 0.05
    tick()
    assert node.interrupts == 0
    clock.t += 0.1
    tick()
    assert node.interrupts == 1  # слышимо умолкнет к ≤ 3 с после команды, а не через 11 с в конце куплета


def test_output_latency_has_one_source():
    """Задержка вывода — одно число (knowledge): tts_node берёт из него дефолт, yaml его не переписывает (PR-7c)."""
    import pathlib

    root = pathlib.Path(__file__).resolve().parents[5]
    tts_node = (root / "src/rob_box_voice/rob_box_voice/tts_node.py").read_text(encoding="utf-8")
    assert 'declare_parameter("output_latency_ms", SPEECH_OUTPUT_LATENCY_MS)' in tts_node
    # Конфиг узла один — у робота (#6302). Не glob по дереву: в CI в install/…/share остаются висячие ссылки на
    # удалённые копии пакета (тот же случай, что в setup.py, #3711), а копию в пакете сторожит
    # test_dialogue_state_paths.py::test_package_ships_no_node_yaml.
    yaml = root / "docker/sound/config/voice_assistant/tts_node.yaml"
    assert "output_latency_ms:" not in yaml.read_text(encoding="utf-8"), yaml


def test_cancel_now_overrides_sentence_boundary(setup):
    """«Стой» (ADR-0150 PR-7c): реплика просила границу предложения, отмена с ``boundary=now`` режет сразу."""
    node, owner, clock = setup
    owner.admit(_chunk(agent="personality", boundary=1), "s")
    owner.started("s", np.zeros((32000, 2), dtype=np.float32), 16000)
    clock.t += 0.2
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="s", epoch=0, agent="personality",
                                                     boundary=M.SpeechCancel.BOUNDARY_NOW))
    assert node.interrupts == 1  # не ждём конца предложения


def test_cancel_as_requested_keeps_the_sentence_boundary(setup):
    node, owner, clock = setup
    owner.admit(_chunk(agent="personality", boundary=1), "s")
    owner.started("s", np.zeros((32000, 2), dtype=np.float32), 16000)
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="s", epoch=0, agent="personality",
                                                     boundary=M.SpeechCancel.BOUNDARY_AS_REQUESTED))
    assert node.interrupts == 0


def test_client_cancel_carries_the_boundary(setup):
    node, _, _ = setup
    speech_client.cancel(node, agent="personality", speech_id="s", boundary="now")
    speech_client.cancel(node, agent="personality", speech_id="s")
    sent = node.pubs["/voice/speech/cancel"].sent
    assert [m.boundary for m in sent] == [M.SpeechCancel.BOUNDARY_NOW, M.SpeechCancel.BOUNDARY_AS_REQUESTED]
    with pytest.raises(ValueError):
        speech_client.cancel(node, agent="personality", speech_id="s", boundary="soon")


def test_progress_once_per_sentence(setup):
    node, owner, clock = setup
    tick = node.timers[0][1]
    owner.admit(_chunk("Раз. Два. Три."), "s")
    owner.started("s", np.zeros((48000, 2), dtype=np.float32), 16000)  # 3 с на 14 символов
    for _ in range(3):
        clock.t += 1.2
        tick()
    progress = [ev.spoken_chars for kind, ev in _events(node) if kind == "progress"]
    assert progress == [4, 9]  # концы первых двух предложений; последнее - finished


def test_at_waits_until_moment_minus_output_latency(setup):
    node, owner, _ = setup  # output_latency_ms=120 в фикстуре
    owner.admit(_chunk(at=node.ros_now_s + 0.42), "s")
    t0 = time.monotonic()
    assert owner.started("s", np.zeros((160, 2)), 16000)
    assert 0.25 <= time.monotonic() - t0 < 0.45  # 0.42 - 0.12 = 0.30 с
    assert "started" in _kinds(node)


def _real_clock(node):
    """Часы ноды идут: проверяем, когда запись включилась на самом деле."""
    now = types.SimpleNamespace(to_msg=TIME)
    node.get_clock = lambda: types.SimpleNamespace(
        now=lambda: types.SimpleNamespace(nanoseconds=time.time_ns(), to_msg=now.to_msg))


def _begins(node):
    """Обещанный ``started`` момент начала записи в колонке."""
    env = node.pubs["/voice/speech/envelope"].sent[-1]
    return env.t0.sec + env.t0.nanosec / 1e9


def test_the_first_word_falls_on_at_not_the_silence_before_it(setup):
    """A19, 29.12.2026: впереди у MiniMax 0,3–0,4 с тишины. Начало записи на доле — первое слово позже неё."""
    node, owner, _ = setup
    _real_clock(node)
    tone = np.sin(2 * np.pi * 400 * np.arange(8000) / 16000).astype(np.float32) * 0.3
    audio = np.concatenate([np.zeros(4800, dtype=np.float32), tone])  # 0,3 с тишины
    at = time.time() + 0.75
    owner.admit(_chunk(at=at), "s")
    assert owner.started("s", np.column_stack([audio, audio]), 16000)
    assert _begins(node) + 0.3 == pytest.approx(at, abs=0.06)


def test_the_adapter_says_where_the_bar_of_its_verse_is(setup):
    """Куплет Химеры сам стоит на сетке: начало записи — начало такта, даже когда поёт она со второй доли."""
    node, owner, _ = setup
    _real_clock(node)
    late = np.concatenate([np.zeros(8000, dtype=np.float32), np.full(8000, 0.3, dtype=np.float32)])
    at = time.time() + 0.4
    owner.admit(_chunk(at=at), "s")
    owner.synthesized("s", 1.0, {"used_provider": "chimera", "result": {"downbeat_s": 0.0}}, None)
    assert owner.started("s", late, 16000)
    assert _begins(node) == pytest.approx(at, abs=0.05)


def test_lips_are_counted_before_the_wait_not_instead_of_the_beat(setup, monkeypatch):
    """Губы куплета на 16 с считаются на плате 65 мс; после ожидания голос опаздывал на такт на столько же."""
    node, owner, _ = setup
    _real_clock(node)
    monkeypatch.setattr(so, "mouth", lambda *_args: (time.sleep(0.2), ([0.1], [1], 0))[1])
    at = time.time() + 0.6
    owner.admit(_chunk(at=at), "s")
    assert owner.started("s", np.zeros((160, 2)), 16000)
    assert _begins(node) == pytest.approx(at, abs=0.05)


def test_cancel_during_wait_for_at_returns_false(setup):
    node, owner, _ = setup
    owner.admit(_chunk(at=node.ros_now_s + 5.0), "s")
    result = []
    worker = threading.Thread(target=lambda: result.append(owner.started("s", np.zeros((160, 2)), 16000)))
    worker.start()
    time.sleep(0.05)
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="s", agent="personality"))
    worker.join(timeout=2.0)
    assert result == [False]
    assert "started" not in _kinds(node)


def test_at_in_the_past_plays_at_once(setup):
    _, owner, _ = setup
    owner.admit(_chunk(at=1.0), "s")
    t0 = time.monotonic()
    assert owner.started("s", np.zeros((160, 2)), 16000)
    assert time.monotonic() - t0 < 0.2


def _presynth_node(node, submit=lambda fn, *a: fn(*a)):
    node.owner.presynth = Presynth(executor=types.SimpleNamespace(submit=submit))
    node.synth_calls = []

    def chain(voice, language, text, sink, ctx):
        node.synth_calls.append(text)
        ctx.update(audio_np=np.zeros(8000, dtype=np.float32), sample_rate=16000, used_provider="minimax")

    node._sap_run_provider_chain = chain


def test_presynth_commit_false_holds_audio_until_commit(setup):
    node, owner, _ = setup
    _presynth_node(node)
    node.subs["/voice/speech/request"](_request(commit=False))

    assert node.chunks == []  # не играем
    assert _kinds(node) == ["queued", "synthesized"]
    assert dict(_events(node))["synthesized"].duration_ms == 500
    held = owner.claim_presynth("sid-1")
    assert held["sample_rate"] == 16000 and held["audio_np"].size == 8000
    assert owner.claim_presynth("sid-1") is None  # взят один раз; дальше - обычный синтез


def test_cancel_drops_held_presynth(setup):
    """Сегмент выступления заменён правкой: отмена по ``speech_id`` выбрасывает его готовый PCM (не держим вечно)."""
    node, owner, _ = setup
    _presynth_node(node)
    node.subs["/voice/speech/request"](_request(commit=False))
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="sid-1", epoch=0, agent="personality"))
    assert owner.claim_presynth("sid-1") is None


def test_late_commit_after_presynth_cancel_stays_cancelled(setup):
    """#4342: ``commit=true``, пришедший после отмены старого сегмента, не заводит его заново для звучания."""
    node, owner, _ = setup
    _presynth_node(node)
    node.subs["/voice/speech/request"](_request(commit=False))
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="sid-1", epoch=0, agent="personality"))

    node.subs["/voice/speech/request"](_request(commit=True))
    (chunk,) = node.chunks
    owner.admit(chunk, "sid-1")  # следующий шаг настоящего tts_node.dialogue_callback

    assert owner.is_cancelled("sid-1")
    assert not owner.started("sid-1", np.zeros((160, 2)), 16000)
    assert "started" not in _kinds(node)


def test_cancel_while_presynth_waits_in_pool_skips_synthesis(setup):
    """#3834: отменённый в очереди пула сегмент не идёт в (платный) синтез и закрывается ``cancelled``."""
    node, owner, _ = setup
    queued = []
    _presynth_node(node, submit=lambda fn, *a: queued.append((fn, a)))
    node.subs["/voice/speech/request"](_request(commit=False))
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="sid-1", epoch=0, agent="personality"))
    fn, args = queued[0]
    fn(*args)  # поток пула освободился уже после отмены
    assert node.synth_calls == []
    assert _kinds(node) == ["queued", "cancelled"]
    assert owner.claim_presynth("sid-1") is None


def test_cancel_during_presynth_drops_the_result_and_says_cancelled(setup):
    node, owner, _ = setup
    _presynth_node(node)
    chain = node._sap_run_provider_chain

    def chain_cancelled_midway(*args):
        node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="sid-1", epoch=0, agent="personality"))
        chain(*args)  # синтез закончился уже после отмены

    node._sap_run_provider_chain = chain_cancelled_midway
    node.subs["/voice/speech/request"](_request(commit=False))
    assert _kinds(node) == ["queued", "cancelled"]
    assert owner.claim_presynth("sid-1") is None


def test_epoch_cancel_drops_held_presynth_and_says_cancelled(setup):
    """#3834: отмена по эпохе находит и готовый пред-синтез (раньше — только по ``speech_id``)."""
    node, owner, _ = setup
    _presynth_node(node)
    node.subs["/voice/speech/request"](_request(commit=False, epoch=3, interruptible=True))
    node.subs["/voice/speech/cancel"](M.SpeechCancel(epoch=3, agent="personality"))
    assert owner.claim_presynth("sid-1") is None
    assert _kinds(node) == ["queued", "synthesized", "cancelled"]
    assert owner.ledger.get("sid-1") is None


def test_presynth_then_commit_true_goes_to_pipeline(setup):
    node, owner, _ = setup
    _presynth_node(node)
    node.subs["/voice/speech/request"](_request(commit=False))
    node.subs["/voice/speech/request"](_request(commit=True, at=node.ros_now_s + 1.0))
    (chunk,) = node.chunks
    assert chunk["speech_id"] == "sid-1" and chunk["_speech"]["at"] == node.ros_now_s + 1.0
    assert owner.claim_presynth("sid-1")["audio_np"].size == 8000


def test_presynth_in_streaming_mode_synthesizes_whole_without_stream(setup):
    """#3930: поток MiniMax звучит сразу, поэтому пред-синтез его не просит - HTTP целиком, без отказа. Поток - только у
    первой реплики выступления (``test_opening_line_streams.py``)."""
    node, owner, _ = setup
    _presynth_node(node)
    node.minimax_streaming = True
    seen = []
    chain = node._sap_run_provider_chain

    def chain_spy(voice, language, text, sink, ctx):
        seen.append(ctx.get("stream_ok"))
        chain(voice, language, text, sink, ctx)

    node._sap_run_provider_chain = chain_spy
    node.subs["/voice/speech/request"](_request(commit=False))
    assert _kinds(node) == ["queued", "synthesized"]
    assert seen == [False]
    assert owner.claim_presynth("sid-1")["audio_np"].size == 8000


def test_3930_stream_break_reports_the_played_share_not_silence_or_the_whole_text(setup):
    """Обрыв потока после звука (#3930): окно получает долю сказанного из факта буфера.

    Ноль символов — реплики «не было» (окно молчит). Весь текст — ход успешный, хотя хвоста в буфере нет.
    Доля — сколько плеер уже отдал из того, что поток положил, без оценки скорости речи."""
    node, owner, clock = setup
    text = "Раз. Два. Три четыре пять."
    owner.admit(_chunk(text), "sid-1")
    owner.started("sid-1", np.zeros(0, dtype=np.float32), 16000, 0.0)
    owner.streamed("sid-1", np.full(16000, 0.2, dtype=np.float32), 16000, 0.0)  # 1 с в буфере
    clock.t += 0.4  # плеер отдал 0.4 с из этой секунды
    owner.streamed("sid-1", np.full(16000, 0.2, dtype=np.float32), 16000, 1.0)
    owner.terminal("sid-1", False, "minimax_stream_broken", False)
    event = dict(_events(node))["rejected"]
    assert event.reason == "minimax_stream_broken"
    assert 0 < event.spoken_chars < len(text)
    assert event.spoken_chars == round(len(text) * 0.4 / 2.0)


def test_3930_reject_without_sound_stays_unspoken(setup):
    """Отказ до звука — по-прежнему ноль: окно такую реплику не берёт."""
    node, owner, _clock = setup
    owner.admit(_chunk("Привет."), "sid-1")
    owner.terminal("sid-1", False, "quota", False)
    event = dict(_events(node))["rejected"]
    assert event.reason == "quota" and event.spoken_chars == 0


def test_streamed_envelope_follows_first_sound_and_duration_arrives_late(setup):
    """#3930: ``started`` с неизвестной длительностью, огибающая куска - от t0 первого звука + смещение."""
    node, owner, _ = setup
    owner.admit(_chunk(), "sid-1")
    owner.synthesized("sid-1", 0.05, {"used_provider": "minimax", "result": {"stream": object()}}, None)
    assert dict(_events(node))["synthesized"].duration_ms == 0  # поток: длительность ещё не известна
    assert owner.started("sid-1", np.full(800, 0.5, dtype=np.float32), 16000, 0.0)
    assert dict(_events(node))["started"].duration_ms == 0
    rec = owner.ledger.get("sid-1")
    assert rec.duration_s == 0.0 and rec.t0_ns is not None
    owner.streamed("sid-1", np.full(1600, 0.25, dtype=np.float32), 16000, 0.05)
    owner.streamed("sid-1", None, 16000, 0.0, 2.5)
    assert rec.duration_s == 2.5
    first, second = node.pubs["/voice/speech/envelope"].sent
    t0 = lambda env: env.t0.sec * 1_000_000_000 + env.t0.nanosec  # noqa: E731
    again = len(second.levels) - 3  # 0.1 с по 40 мс; впереди - прошлые окна заново (#5542)
    assert again == 1 and t0(second) + again * 40_000_000 - t0(first) == 50_000_000
    assert list(second.levels) == pytest.approx([0.5, 0.25, 0.25, 0.1768], abs=1e-4)  # в сообщении float32


# -- метаданные чанка ---------------------------------------------------------------


def test_chunk_without_speech_meta_gets_the_defaults():
    """Чанк не из ``SpeechRequest`` (метаданных ``_speech`` нет) — агент «personality», эпоха 0. Старых JSON-входов,
    которые выводили агента из ``priority``/``epoch``, у ноды больше нет (PR-15 часть 15-core, #3711)."""
    assert SpeechMeta.from_chunk({"text": "x", "epoch": 7, "priority": "operator"}) == SpeechMeta()


def test_chunk_meta_is_taken_from_the_speech_field():
    meta = SpeechMeta.from_chunk({"_speech": {"agent": "telegram", "epoch": 3, "interruptible": False}})
    assert (meta.agent, meta.epoch, meta.interruptible) == ("telegram", 3, False)


# -- проводка в tts_node --------------------------------------------------------------


def _bare_tts(owner):
    from rob_box_voice.tts_node import TTSNode

    n = object.__new__(TTSNode)
    n._speech = owner
    n.get_logger = lambda: MagicMock()
    return n


def test_tts_finished_is_only_a_speech_event(setup):
    """#4252 ч.2: финал реплики — только SpeechEvent владельца, String-топика /voice/tts/finished нет."""
    node, owner, _ = setup
    owner.admit(_chunk(), "s")
    n = _bare_tts(owner)
    n._publish_tts_finished("s", success=True, duration_sec=1.0)
    assert _kinds(node)[-1] == "finished"
    assert not hasattr(n, "finished_pub")


def test_tts_fifo_gate_drops_cancelled_speech_without_sound(setup):
    node, owner, _ = setup
    owner.admit(_chunk(), "s")
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="s", agent="personality"))
    n = _bare_tts(owner)
    assert n._sap_wait_fifo_and_dialogue(None, "s", None) is False
    assert _kinds(node)[-1] == "cancelled"


def test_tts_worker_skips_synthesis_of_cancelled_speech(setup):
    """Отменённая в очереди реплика не идёт в (платный) синтез."""
    node, owner, _ = setup
    owner.admit(_chunk(), "s")
    node.subs["/voice/speech/cancel"](M.SpeechCancel(speech_id="s", agent="personality"))
    n = _bare_tts(owner)
    n._synthesize_and_play = MagicMock()
    n._run_synthesis_worker("x", None, "s", None, None, None, play_seq=None)
    n._synthesize_and_play.assert_not_called()
    assert _kinds(node)[-1] == "cancelled"


def test_epoch_watch_feeds_barge_in_cancel(setup):
    """stt_node: отмена «того, что звучит» по эпохе из событий владельца."""
    node, owner, _ = setup
    watch = speech_client.EpochWatch("personality")
    owner.admit(_chunk(agent="personality", epoch=4), "s")
    for ev in node.pubs["/voice/speech/event"].sent:
        watch.on_event(ev)
    assert watch.epoch == 4


# -- #4024: голос сегмента выступления - событие, а не тихая подмена ----------------------


def _presynth_chain_applying(node, provider, applied_voice):
    def chain(voice, language, text, sink, ctx):
        ctx.update(audio_np=np.zeros(8000, dtype=np.float32), sample_rate=16000, used_provider=provider,
                   used_voice=applied_voice)

    node._sap_run_provider_chain = chain


def test_presynth_with_an_unavailable_voice_says_voice_changed(setup):
    """Сегмент сказки просит Yandex-голос у MiniMax: подмена уходит событием ``voice_changed`` ещё при пред-синтезе
    (раньше пред-синтез звал ``synthesized`` без запрошенного голоса, и подмена оставалась одной строкой лога)."""
    node, _, _ = setup
    _presynth_node(node)
    _presynth_chain_applying(node, "minimax", "male-qn-qingse")
    node.subs["/voice/speech/request"](_request(commit=False, voice="alena"))

    assert _kinds(node) == ["queued", "synthesized", "voice_changed"]
    changed = dict(_events(node))["voice_changed"]
    assert (changed.voice_requested, changed.voice_applied) == ("alena", "male-qn-qingse")
    assert (changed.provider, changed.reason) == ("minimax", "voice_unavailable")


def test_presynth_with_the_requested_voice_has_no_extra_event(setup):
    node, _, _ = setup
    _presynth_node(node)
    _presynth_chain_applying(node, "minimax", "Russian_AttractiveGuy")
    node.subs["/voice/speech/request"](_request(commit=False, voice="Russian_AttractiveGuy"))
    assert _kinds(node) == ["queued", "synthesized"]


def test_presynth_remembers_provider_and_voice_for_the_commit(setup):
    node, owner, _ = setup
    _presynth_node(node)
    _presynth_chain_applying(node, "yandex", "anton")
    node.subs["/voice/speech/request"](_request(commit=False, voice="alena"))
    held = owner.claim_presynth("sid-1")
    assert (held["provider"], held["voice"]) == ("yandex", "anton")


def test_commit_over_prefetch_keeps_the_prefetch_label_and_does_not_repeat_the_voice_event(setup):
    """``commit=true`` взял готовый пред-синтез: в ``synthesized`` - метка ``prefetch``, ``voice_changed`` уже был."""
    node, owner, _ = setup
    owner.admit(_chunk(), "sid-1")
    ctx = {"used_provider": "minimax", "used_voice": "male-qn-qingse", "prefetch": True}
    owner.synthesized("sid-1", 1.0, ctx, "alena")
    assert _kinds(node) == ["queued", "synthesized"]
    assert dict(_events(node))["synthesized"].provider == "prefetch"


# -- голос ТАРС (голоса по агенту) ---------------------------------------------


class _VoiceOwner:
    """Владелец голоса: у ТАРС выбран голос MiniMax."""

    @staticmethod
    def operator_voice(provider):
        return "Russian_ReliableMan" if provider == "minimax" else ""


def _with_operator_voice(node, provider="minimax"):
    node._voice_owner = _VoiceOwner()
    node._effective_provider = lambda: provider
    return node


@pytest.mark.parametrize("sink", ["", "headset"])
def test_operator_line_without_voice_sounds_with_the_operator_voice(setup, sink):
    node, _owner, _ = setup
    _with_operator_voice(node)
    node.subs["/voice/speech/request"](_request(agent="operator", sink=sink))
    if sink:  # ветка шлема конвейера: чанк уходит своей дорогой, голос - тот же
        return
    (chunk,) = node.chunks
    assert chunk["voice"] == "Russian_ReliableMan"


def test_personality_line_and_line_with_own_voice_are_not_touched(setup):
    node, _owner, _ = setup
    _with_operator_voice(node)
    node.subs["/voice/speech/request"](_request(agent="personality"))
    node.subs["/voice/speech/request"](_request(agent="operator", speech_id="sid-2", voice="alena"))
    first, second = node.chunks
    assert "voice" not in first, "личность говорит голосом робота"
    assert second["voice"] == "alena", "свой голос реплики (роль) важнее выбора ТАРС"


def test_operator_voice_of_another_provider_is_not_used(setup):
    node, _owner, _ = setup
    _with_operator_voice(node, provider="yandex")
    node.subs["/voice/speech/request"](_request(agent="operator"))
    (chunk,) = node.chunks
    assert "voice" not in chunk


def test_operator_voice_change_event_names_the_operator(setup):
    """Смена голоса ТАРС - событие с агентом ``operator``: сессия личности (``robot_voice_changed``) его не берёт."""
    node, owner, _ = setup
    owner.voice_changed("req-2", "Весельчак", "English_Jovialman", "minimax", "", "operator")
    [(kind, event)] = _events(node)
    assert kind == "voice_changed" and event.agent == "operator" and event.turn_id == "req-2"
    assert event.agent != speech_client.VOICE_OWNER_AGENT
