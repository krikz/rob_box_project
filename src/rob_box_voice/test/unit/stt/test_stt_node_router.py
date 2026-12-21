#!/usr/bin/env python3
"""test_stt_node_router.py — wake-роутер STTNode (issue #1990, оператор-agent 05).

Проверяет единственную точку маршрутизации речи (целевая §7.1) на уровне
``_process_audio``/``_route_wake_result``/``_publish_ptt_result``:

* respeaker (``/audio/speech_audio``) → ``/voice/stt/utterance``; «ТАРС» из
  ReSpeaker-канала НЕ создаёт маршрут в ``/avatar/stt/result`` (namespace
  привязан к источнику, а не только к тексту — DoD #1990).
* ptt (``/audio/quest_in``, левый грип) → ``/avatar/ptt/result`` plain text.
* wake (``/audio/quest_wake``) → в ``/avatar/stt/result`` ТОЛЬКО при
  operator-вейке («ТАРС»), сам вейк вырезан из текста; без вейка — drop.
* personality-слово («робокс») из микрофона шлема агента НЕ адресует.

Тест НЕ требует rclpy: STTNode собирается через ``__new__`` + MagicMock
(тот же приём, что в test_stt_node_fallback.py).
"""

from __future__ import annotations

import json
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest


def _node_no_op(self, *a, **kw):
    return None


def _ensure_rclpy_mock(monkeypatch):
    """Минимальный rclpy mock (как в test_stt_node_fallback)."""

    class _NodeBase:
        def __init__(self, *a, **kw):
            pass

        def declare_parameter(self, *a, **kw):
            pass

        def get_parameter(self, name):
            return MagicMock(value="")

        def create_publisher(self, *a, **kw):
            return MagicMock()

        def create_subscription(self, *a, **kw):
            return MagicMock()

        def get_logger(self):
            return MagicMock(
                info=_node_no_op,
                warning=_node_no_op,
                error=_node_no_op,
                debug=_node_no_op,
            )

    class _NodeMod:
        Node = _NodeBase

    class _Rclpy:
        node = _NodeMod()

        @staticmethod
        def init(*a, **kw):
            pass

        @staticmethod
        def shutdown(*a, **kw):
            pass

        @staticmethod
        def spin(*a, **kw):
            pass

    monkeypatch.setitem(sys.modules, "rclpy", _Rclpy())
    monkeypatch.setitem(sys.modules, "rclpy.node", _Rclpy.node)

    class _QoSMod:
        QoSProfile = MagicMock()
        ReliabilityPolicy = MagicMock()
        DurabilityPolicy = MagicMock()
        HistoryPolicy = MagicMock()

    monkeypatch.setitem(sys.modules, "rclpy.qos", _QoSMod())

    class _StringMsg:
        """Реальный класс: каждый вызов String() — свежий объект.

        MagicMock() отдаёт ОДИН общий return_value → повторные publish-ы
        в _process_audio (ptt-текст, потом publish_state('ready')) мутировали
        бы один и тот же объект, и тест видел бы 'ready' вместо текста.
        """

        def __init__(self, data=""):
            self.data = data

    class _Msg:
        # stt_node импортирует Bool/Float32/Int32 вместе со String.
        String = _StringMsg
        Bool = MagicMock()
        Float32 = MagicMock()
        Int32 = MagicMock()

    monkeypatch.setitem(sys.modules, "std_msgs", _Msg())
    monkeypatch.setitem(sys.modules, "std_msgs.msg", _Msg)

    class _AudioMsg:
        AudioData = MagicMock()

    monkeypatch.setitem(sys.modules, "audio_common_msgs", _AudioMsg())
    monkeypatch.setitem(sys.modules, "audio_common_msgs.msg", _AudioMsg)

    monkeypatch.setitem(
        sys.modules,
        "vosk",
        MagicMock(Model=MagicMock(), KaldiRecognizer=MagicMock()),
    )
    monkeypatch.setitem(sys.modules, "grpc", MagicMock())
    monkeypatch.setitem(
        sys.modules,
        "yandex.cloud.ai.stt.v3",
        MagicMock(
            stt_pb2=MagicMock(
                DefaultEouClassifier=MagicMock(HIGH=MagicMock(), DEFAULT=MagicMock()),
            ),
            stt_service_pb2_grpc=MagicMock(RecognizerStub=MagicMock()),
        ),
    )


@pytest.fixture(autouse=True)
def _ensure_optional_deps(monkeypatch):
    """autouse: rclpy/vosk/grpc/yandex замоканы для каждого теста."""
    import rob_box_voice  # noqa: F401

    _forget_stt_node(rob_box_voice)
    _ensure_rclpy_mock(monkeypatch)
    yield
    # И после теста: stt_node поверх заглушек rclpy не должен достаться соседям по процессу (test/unit).
    _forget_stt_node(rob_box_voice)


def _forget_stt_node(package):
    """Выгрузить ``rob_box_voice.stt_node``: из ``sys.modules`` и атрибут пакета."""
    sys.modules.pop("rob_box_voice.stt_node", None)
    if hasattr(package, "stt_node"):
        delattr(package, "stt_node")


def _make_node(**overrides):
    """STTNode-stub без rclpy: поля для _process_audio/_route_wake_result."""
    from rob_box_voice import stt_node as stt_node_module

    node = stt_node_module.STTNode.__new__(stt_node_module.STTNode)
    defaults = dict(
        sample_rate=16000,
        aec_mode="software",
        tts_grace_s=2.5,
        min_text_chars=3,
        _last_speaker_tag=None,
        _phrase_started_at=0.0,
        wake_words=["робокс", "робот"],
        operator_wake_words=["тарс", "tars"],
        # публикаторы — mocks
        utterance_pub=MagicMock(),
        avatar_ptt_result_pub=MagicMock(),
        avatar_stt_result_pub=MagicMock(),
        state_pub=MagicMock(),
        # поведенческие mocks (обходим реальную публикацию/LLM-сайд-эффекты)
        publish_result=MagicMock(),
        _maybe_speak_unclear=MagicMock(),
    )
    defaults.update(overrides)
    for key, value in defaults.items():
        setattr(node, key, value)
    # Речь робота и эхо-окно (#4072): робот молчит давно — фразы не режутся.
    from rob_box_voice.core.echo_window import EchoWindow

    node._echo = EchoWindow(node.tts_grace_s, node.aec_mode)
    node.get_logger = lambda: MagicMock(
        info=lambda *a, **kw: None,
        warning=lambda *a, **kw: None,
        error=lambda *a, **kw: None,
        debug=lambda *a, **kw: None,
    )
    return node


def _audio_msg() -> SimpleNamespace:
    # 1 секунда тишины на 16 kHz 16-bit → не короткая фраза, AEC не режет.
    return SimpleNamespace(data=list(b"\x00\x00" * 16000))


def _run_route(node, source: str, recognized_text: str):
    """Прогнать _process_audio с заданным «распознанным» текстом."""
    node._recognize_with_fallback = MagicMock(return_value=(recognized_text, []))
    msg = _audio_msg()
    if source == "respeaker":
        node.speech_audio_callback(msg)
    elif source == "ptt":
        node.quest_audio_callback(msg)
    elif source == "wake":
        node.quest_wake_audio_callback(msg)
    else:  # pragma: no cover
        raise AssertionError(source)


class TestRespeakerRoute:
    def test_respeaker_publishes_to_voice_stt_utterance(self):
        node = _make_node()
        _run_route(node, "respeaker", "робокс включи музыку")
        node.publish_result.assert_called_once()
        assert node.publish_result.call_args.args[0] == "робокс включи музыку"
        node.avatar_stt_result_pub.publish.assert_not_called()
        node.avatar_ptt_result_pub.publish.assert_not_called()

    def test_tars_from_respeaker_does_not_route_to_avatar(self):
        """DoD #1990: «ТАРС» в ReSpeaker-канале НЕ создаёт /avatar/stt/result.

        Namespace привязан к источнику: operator-вейк проверяется только на
        wake-потоке шлема, а не по тексту из микрофона робота.
        """
        node = _make_node()
        _run_route(node, "respeaker", "тарс поверни камеру")
        # личность получает фразу как есть (дальше dialog_node сам решит —
        # там вейк-список только personality, «тарс» не адресует)
        node.publish_result.assert_called_once()
        assert node.publish_result.call_args.args[0] == "тарс поверни камеру"
        node.avatar_stt_result_pub.publish.assert_not_called()
        node.avatar_ptt_result_pub.publish.assert_not_called()


class TestEchoBeforeWake:
    """#5522: человек перебил счёт робота — в диалог фраза уходит без слов робота перед вейком."""

    COUNT = "Шесть. Семь. Восемь. Девять. Десять."

    def _counting_node(self):
        """Робот говорит сегмент счёта, голос фразы звучит поверх него (hardware-AEC пропускает такую фразу)."""
        from rob_box_core import speech_client
        from rob_box_voice.core.echo_window import EchoWindow

        node = _make_node(aec_mode="hardware")
        echo = EchoWindow(node.tts_grace_s, "hardware")
        echo.journal.on_request(SimpleNamespace(speech_id="seg2", text=self.COUNT, commit=True))
        started = SimpleNamespace(kind=speech_client.KIND_STARTED, speech_id="seg2", agent="personality")
        echo.on_speech(echo.journal.on_event(started))
        echo.on_vad(True)
        echo.on_vad(False)
        node._echo = echo
        return node

    def test_robot_count_before_the_wake_does_not_reach_the_dialog(self):
        node = self._counting_node()
        _run_route(node, "respeaker", "девять десять десять робот и после каждого числа добавляй слово шаг")
        node.publish_result.assert_called_once()
        assert node.publish_result.call_args.args[0] == "робот и после каждого числа добавляй слово шаг"

    def test_human_words_before_the_wake_reach_the_dialog(self):
        node = self._counting_node()
        _run_route(node, "respeaker", "подожди робот расскажи про марс")
        assert node.publish_result.call_args.args[0] == "подожди робот расскажи про марс"

    def test_stop_over_the_count_reaches_the_dialog_whole(self):
        node = self._counting_node()
        heard = "семь восемь восемь робот стоп лучше скажи сколько будет семью восемь"
        _run_route(node, "respeaker", heard)
        assert node.publish_result.call_args.args[0] == heard

    def test_broken_cut_never_loses_the_phrase(self, monkeypatch):
        """Срез необязателен: упал — фраза человека уходит в диалог целиком."""
        from rob_box_voice.core import echo_window

        def broken(*_args, **_kwargs):
            raise RuntimeError("grammar is down")

        monkeypatch.setattr(echo_window, "echo_before_wake", broken)
        node = self._counting_node()
        heard = "девять десять робот и после каждого числа добавляй слово шаг"
        _run_route(node, "respeaker", heard)
        node.publish_result.assert_called_once()
        assert node.publish_result.call_args.args[0] == heard


class TestPttRoute:
    def test_ptt_publishes_plain_text_to_avatar_ptt_result(self):
        node = _make_node()
        _run_route(node, "ptt", "всем привет с левого грипа")
        node.avatar_ptt_result_pub.publish.assert_called_once()
        published = node.avatar_ptt_result_pub.publish.call_args[0][0]
        assert published.data == "всем привет с левого грипа"
        node.publish_result.assert_not_called()
        node.avatar_stt_result_pub.publish.assert_not_called()


class TestWakeRoute:
    def test_wake_with_tars_routes_and_strips_wake_word(self):
        node = _make_node()
        _run_route(node, "wake", "тарс включи анимацию полиция")
        node.avatar_stt_result_pub.publish.assert_called_once()
        raw = node.avatar_stt_result_pub.publish.call_args[0][0].data
        payload = json.loads(raw)
        # вейк вырезан из текста перед публикацией
        assert payload["text"] == "включи анимацию полиция"
        assert "тарс" not in payload["text"].lower()
        # JSON v1 как /avatar/command (04a §3.5): обработчик супервизора тот же
        assert payload["source"] == "quest"
        assert "client_id" in payload and "ts_ms" in payload
        node.avatar_ptt_result_pub.publish.assert_not_called()
        node.publish_result.assert_not_called()

    def test_wake_case_insensitive(self):
        node = _make_node()
        _run_route(node, "wake", "ТАРС, включи свет")
        node.avatar_stt_result_pub.publish.assert_called_once()
        payload = json.loads(node.avatar_stt_result_pub.publish.call_args[0][0].data)
        assert payload["text"] == "включи свет"

    def test_wake_without_operator_wake_is_dropped(self):
        node = _make_node()
        _run_route(node, "wake", "включи свет")
        node.avatar_stt_result_pub.publish.assert_not_called()
        node.avatar_ptt_result_pub.publish.assert_not_called()
        node.publish_result.assert_not_called()

    def test_wake_personality_word_does_not_address_agent(self):
        """«робокс» из микрофона шлема НЕ адресует агента оператора."""
        node = _make_node()
        _run_route(node, "wake", "робокс включи свет")
        node.avatar_stt_result_pub.publish.assert_not_called()

    def test_route_wake_result_direct_no_wake(self):
        """Прямой вызов _route_wake_result без operator-вейка — drop."""
        node = _make_node()
        node._route_wake_result("просто фоновая речь")
        node.avatar_stt_result_pub.publish.assert_not_called()

    @pytest.mark.parametrize(
        "misrecognition",
        [
            # ADR-0076 §2.5: STT-искажения «ТАРС» из микрофона шлема
            # на текущем словаре НЕ проходят в /avatar/stt/result.
            # Это freeze: инвариант 6a зафиксирован ДО того, как мы
            # (или кто-то после нас) добавим варианты в operator
            # namespace. Каждое слово — кандидат на эмпирическую
            # проверку (ADR §2.6), а не добавление вслепую.
            #
            # NB: «тарс расскажи анекдот» СЕЙЧАС проходит — это
            # нормальный wake. Проверка живого wake в
            # ``test_wake_with_tars_routes_and_strips_wake_word`` выше.
            "арс расскажи анекдот",
            "дарс расскажи анекдот",
            "тэрс расскажи анекдот",
            "тарас езжай к окну",
            "тар зделай что-нибудь",
            "таа расскажи анекдот",
        ],
    )
    def test_wake_stt_distortions_do_not_match_today(self, misrecognition):
        """На голом wake-листе (``тарс``, ``tars``) STT-искажения
        из микрофона шлема НЕ адресуют агента: роутер не угадывает
        похожие слова сам. Искажения, найденные в логах шлема (сводка
        #5891: «старс», «дарс», «тарас», «чарс», «торс»), живут в профиле
        робота (``wake_words.yaml``), а не в роутере — их проверяет
        ``test_issue_5891_operator_wake_slips.py``. Если этот тест упадёт,
        значит изменили has_wake_word (целевая §7.1)."""
        node = _make_node()
        node._route_wake_result(misrecognition)
        node.avatar_stt_result_pub.publish.assert_not_called()


class TestWakeOnlyThenCommand:
    """#5891: «тарс» отдельной фразой — пустую команду супервизору не шлём, а следующая фраза шлема идёт ТАРС.

    Сеанс владельца 15.12.2026 15:51Z: «тарс» (0,66 с) → супервизор ``malformed_input: missing 'text' field``,
    команда после паузы терялась — владелец повторял её со словом вызова через 7–8 с.
    """

    @staticmethod
    def _clock(monkeypatch, t):
        from rob_box_voice import stt_node as stt_node_module

        monkeypatch.setattr(stt_node_module.time, "monotonic", lambda: t[0])

    def test_wake_alone_sends_no_empty_command(self, monkeypatch):
        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("тарс")
        node.avatar_stt_result_pub.publish.assert_not_called()

    def test_phrase_after_wake_alone_goes_to_tars_without_the_wake(self, monkeypatch):
        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("тарс")
        t[0] = 105.0
        node._route_wake_result("покажи текущие задачи")
        node.avatar_stt_result_pub.publish.assert_called_once()
        payload = json.loads(node.avatar_stt_result_pub.publish.call_args[0][0].data)
        assert payload["text"] == "покажи текущие задачи" and payload["source"] == "quest"

    def test_only_one_phrase_follows_the_wake(self, monkeypatch):
        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("тарс")
        node._route_wake_result("покажи логи")
        node._route_wake_result("а это уже разговор рядом")
        assert node.avatar_stt_result_pub.publish.call_count == 1

    def test_window_after_wake_alone_expires(self, monkeypatch):
        from rob_box_voice.core import operator_wake

        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("тарс")
        t[0] = 100.0 + operator_wake.FOLLOWUP_S + 0.1
        node._route_wake_result("покажи логи")
        node.avatar_stt_result_pub.publish.assert_not_called()

    def test_full_command_after_wake_alone_is_one_command(self, monkeypatch):
        """Владелец повторил со словом вызова — одна команда, без слова вызова в тексте."""
        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("тарс")
        node._route_wake_result("тарс покажи текущие задачи")
        node.avatar_stt_result_pub.publish.assert_called_once()
        payload = json.loads(node.avatar_stt_result_pub.publish.call_args[0][0].data)
        assert payload["text"] == "покажи текущие задачи"
        node._route_wake_result("и ещё одно")
        node.avatar_stt_result_pub.publish.assert_called_once()

    def test_robot_speech_in_the_window_is_not_sent_to_tars(self, monkeypatch):
        """Шлем рядом с роботом слышит его динамик: эта фраза - не команда ТАРС, окно ждёт команду дальше."""
        from rob_box_core import speech_client

        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        said = "Понял, битбокс зачитаю прямо в аудитории, когда доедем."
        node._echo.journal.on_request(SimpleNamespace(speech_id="sp7", text=said, commit=True))
        node._echo.journal.on_event(SimpleNamespace(kind=speech_client.KIND_STARTED, speech_id="sp7", agent="personality"))
        node._route_wake_result("тарс")
        node._route_wake_result("понял битбокс сочетаю прямо в аудитории когда доедем")
        node.avatar_stt_result_pub.publish.assert_not_called()
        node._route_wake_result("покажи текущие задачи")
        node.avatar_stt_result_pub.publish.assert_called_once()
        payload = json.loads(node.avatar_stt_result_pub.publish.call_args[0][0].data)
        assert payload["text"] == "покажи текущие задачи"

    def test_no_window_without_the_wake(self, monkeypatch):
        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("робокс")
        node._route_wake_result("покажи логи")
        node.avatar_stt_result_pub.publish.assert_not_called()

    def test_long_task_started_inside_the_window_goes_to_tars(self, monkeypatch):
        """#6116, стенд 17.12 10:49Z: «чарс» — и задание на 8,78 с, начатое через 0,6 с; распознано, когда окно 8 с
        уже истекло. Окно сверяется с началом голоса (приход сегмента минус его длина), задание уходит ТАРС."""
        t = [100.116]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("тарс", 0.5)
        node._phrase_started_at = 109.504  # сегмент задания пришёл через 9,4 с
        t[0] = 112.270  # и распознан ещё через 2,77 с
        node._route_wake_result("выдай задание личности посетить аудиторию сто один", 8.78)
        node.avatar_stt_result_pub.publish.assert_called_once()
        payload = json.loads(node.avatar_stt_result_pub.publish.call_args[0][0].data)
        assert payload["text"] == "выдай задание личности посетить аудиторию сто один"

    def test_phrase_whose_voice_started_after_the_window_is_not_sent(self, monkeypatch):
        t = [100.0]
        self._clock(monkeypatch, t)
        node = _make_node()
        node._route_wake_result("тарс", 0.5)
        node._phrase_started_at = 110.0
        t[0] = 111.0
        node._route_wake_result("разговор рядом", 1.5)  # голос с 108,5 — окно кончилось в 108,0
        node.avatar_stt_result_pub.publish.assert_not_called()


class TestWakeRejectionLogging:
    """issue #2135: лог отклонённого wake-сегмента называет НАСТОЯЩУЮ причину.

    Раньше и «STT вернул пусто», и «STT вернул слишком короткое» печатались
    одной строкой «🔇 [wake] Сегмент без operator-вейка/отклонён — молчу»,
    хотя вейк в этой ветке вообще не искали. Именно это маскировало дефект
    #2135: в логах робота поток 20мс-кадров выглядел как «оператор говорит,
    но не вейк-слово», а на самом деле распознавание запускалось на 0.02 с.
    """

    @staticmethod
    def _node_with_log_capture():
        node = _make_node()
        infos: list[str] = []
        warnings: list[str] = []
        logger = SimpleNamespace(
            info=lambda m, *a, **kw: infos.append(str(m)),
            warning=lambda m, *a, **kw: warnings.append(str(m)),
            error=lambda *a, **kw: None,
            debug=lambda *a, **kw: None,
        )
        node.get_logger = lambda: logger
        return node, infos, warnings

    def test_empty_stt_is_not_reported_as_missing_wake(self):
        node, infos, _warnings = self._node_with_log_capture()
        _run_route(node, "wake", "")
        joined = " ".join(infos)
        assert "без operator-вейка" not in joined
        assert "пусто" in joined
        assert "вейк не искали" in joined
        node.avatar_stt_result_pub.publish.assert_not_called()

    def test_rejection_log_names_segment_duration(self):
        """Длительность в строке — то, из-за отсутствия чего дефект #2135
        не читался в логах (сегменты были по 0.02с; здесь _audio_msg — 1с)."""
        node, infos, _warnings = self._node_with_log_capture()
        _run_route(node, "wake", "")
        # Именно в строке отказа, а не только в «🎤 Получена фраза» выше:
        # раньше причина и длительность жили в разных сообщениях, и в
        # логе робота они разъезжались потоком других сегментов.
        assert any("[wake]" in m and "1.00с" in m for m in infos), infos

    def test_short_text_rejection_is_distinct_from_empty(self):
        node, infos, _warnings = self._node_with_log_capture()
        # Обрывок, а не «не»: «не» в knowledge.SHORT_ANSWERS и порог длины не проходит вовсе
        _run_route(node, "wake", "ро")
        joined = " ".join(infos)
        assert "короткое" in joined
        assert '"ро"' in joined
        assert "пусто" not in joined
        assert "без operator-вейка" not in joined

    def test_wake_rejection_still_silent_no_unclear_prompt(self):
        """Инвариант 6a не тронут: на wake-сегменте робот не переспрашивает."""
        node, _infos, _warnings = self._node_with_log_capture()
        _run_route(node, "wake", "ро")
        node._maybe_speak_unclear.assert_not_called()

    def test_respeaker_short_text_outside_greeting_asks_once(self):
        """#4501: непринятая реплика вне окна приветствия — одна фраза переспроса, не ход."""
        node, _infos, _warnings = self._node_with_log_capture()
        node.min_text_chars = 3
        _run_route(node, "respeaker", "пу")
        node.publish_result.assert_not_called()
        node._maybe_speak_unclear.assert_called_once()


class TestHelpers:
    def test_publish_ptt_result_plain(self):
        node = _make_node()
        node._publish_ptt_result("текст грипа")
        node.avatar_ptt_result_pub.publish.assert_called_once()
        assert node.avatar_ptt_result_pub.publish.call_args[0][0].data == "текст грипа"
