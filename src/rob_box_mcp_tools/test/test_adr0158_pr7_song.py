"""ADR-0158 PR-7 — песня голосом робота: текст от LLM → проверка кода → вокал текущим голосом → Suno → кэш → дека.

Всё на фейках (LLM, TTS-бэкенды, KIE, дека): без сети и денег. G7 (ADR §4): голос песни — тот, что дают
``/voice/tts/provider_state`` (3 голоса двух провайдеров), пресет пения идёт в TTS и в Suno.
"""

import asyncio
import json
import threading
from dataclasses import replace
from functools import partial

import pytest

from rob_box_dialog_host.tts_voice_registry import sing_preset_for
from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.engine import chooser_model
from rob_box_mcp_tools.engine.engine_tools import SOURCE_DECLINED, DjSetTool, RequestMusicTool
from rob_box_mcp_tools.engine.gen import song as sg
from rob_box_mcp_tools.engine.gen.library import GeneratedMusicLibrary
from rob_box_mcp_tools.engine.gen.provider import GenStatus, GenTicket, GenTrack, GenUnavailable
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_music import knowledge as kn
from rob_box_music.source import CacheTrack, SourceAsk, SourceContext, source_ask, source_candidates
from rob_box_voice.sing_synth import synth_vocal_to_file

from .test_engine_session import _rig

pytestmark = pytest.mark.unit

LYRICS = (
    "Я робот, у меня есть батарейка,\nМоя дорога — тихая железка.\nЯ еду, где не ходят поезда,\n"
    "И светят мне ночные провода.\n\nПрипев:\nЭй, мир, я рядом, слышишь, это я,\nМоя душа — из стали и огня.\n"
    "Эй, мир, я рядом, слышишь, это я,\nМоя душа — из стали и огня."
)
GOOD = {"title": "Я робот", "lyrics": LYRICS}
PHRASE = "Робот, спой песню про батарейку в стиле гранж своим голосом"
VOICES = [("minimax", "Russian_ReliableMan"), ("minimax", "male-qn-qingse"), ("yandex", "anton")]


# ── проверка текста ───────────────────────────────────────────────────────────


def test_good_lyrics_pass_and_each_defect_is_named():
    assert sg.check_song("Я робот", LYRICS, "ru") == ""
    assert "40" in sg.check_song("я" * 41, LYRICS, "ru")
    assert "950" in sg.check_song("Я", LYRICS + "\nстрока" * 150, "ru")
    assert "строк" in sg.check_song("Я", "Одна строка про робота и его батарейку", "ru")
    english = "I am a robot with a battery\n" * 8
    assert "«ru»" in sg.check_song("I", english, "ru") and sg.check_song("I", english, "en") == ""


def test_lyrics_are_asked_once_more_with_the_named_defect_then_refused():
    seen = []

    def ask(system, user, schema):
        seen.append((system, user))
        return {"title": "Я", "lyrics": "коротко"}

    with pytest.raises(sg.SongFailed) as err:
        sg.write_lyrics(ask, sg.SongRequest("про батарейку", "grunge"), "ru", sg.rules_text())
    assert err.value.reason == "lyrics" and len(seen) == 2  # ровно один повтор (ADR-0148)
    assert "Прошлый ответ не принят" in seen[1][1] and "Прошлый ответ не принят" not in seen[0][1]
    assert "русский" in seen[0][0] and "{language}" not in seen[0][0]  # язык — из пресета голоса
    assert "гранж" in seen[0][1]


def test_second_try_may_succeed_and_llm_errors_are_not_retried():
    answers = iter([{"title": "x", "lyrics": "мало"}, GOOD])
    assert sg.write_lyrics(lambda *a: next(answers), sg.SongRequest("тема"), "ru", "{language}") == sg.Song(
        "Я робот", LYRICS
    )
    calls = []

    def boom(*a):
        calls.append(1)
        raise TimeoutError("нет ответа")

    with pytest.raises(sg.SongFailed) as err:
        sg.write_lyrics(boom, sg.SongRequest("тема"), "ru", "{language}")
    assert err.value.reason == "lyrics" and len(calls) == 1


# ── кто и как пишет слова ─────────────────────────────────────────────────────


class Lines:
    """Журнал ноды: запоминает предупреждения."""

    def __init__(self):
        self.warnings = []

    def warning(self, text):
        self.warnings.append(text)


def _wired_ask(monkeypatch, reply, env=None):
    """Настоящий ``llm_harness`` над подменённой сетью: ``reply(тело запроса) -> слова``."""
    httpx = pytest.importorskip("httpx")
    monkeypatch.setenv("DEEPSEEK_API_KEY", "k")

    async def handler(request):
        words = await reply(json.loads(request.content))
        return httpx.Response(200, json={"choices": [{"message": {"content": json.dumps(words)}}]})

    def client(timeout_s):
        return httpx.AsyncClient(transport=httpx.MockTransport(handler), timeout=timeout_s)

    monkeypatch.setattr(chooser_model, "build_provider", partial(chooser_model.build_provider, client_factory=client))
    return sg.harness_lyrics_ask({"DEEPSEEK_API_KEY": "k", **(env or {})})


@pytest.mark.parametrize("env, model", [({}, "deepseek-v4-pro"), ({"LLM_HARNESS_MODEL": "m-1"}, "m-1")])
def test_words_are_asked_from_the_senior_model_without_thinking(monkeypatch, env, model):
    """Рассуждая, модель писала слова 27–39 с, и «минуты полторы» из фразы ожидания выходили двумя."""
    sent = []

    async def reply(body):
        sent.append(body)
        return GOOD

    ask = _wired_ask(monkeypatch, reply, env)
    assert sg.write_lyrics(ask, sg.SongRequest("тема"), "ru", sg.rules_text()) == sg.Song("Я робот", LYRICS)
    assert [(body["model"], body["thinking"]) for body in sent] == [(model, {"type": "disabled"})]


def test_words_that_do_not_come_in_time_are_a_refusal(monkeypatch):
    async def reply(body):
        await asyncio.sleep(5.0)
        return GOOD

    monkeypatch.setattr(sg, "LYRICS_DEADLINE_S", 0.05)
    ask = _wired_ask(monkeypatch, reply)
    with pytest.raises(sg.SongFailed) as err:
        sg.write_lyrics(ask, sg.SongRequest("тема"), "ru", sg.rules_text())
    assert err.value.reason == "lyrics" and "Timeout" in err.value.detail


def test_without_the_key_there_is_nobody_to_write_the_words():
    lines = Lines()
    assert sg.harness_lyrics_ask({}, lambda: lines) is None
    assert len(lines.warnings) == 1 and "петь не умею" in lines.warnings[0]


def test_suno_tags_come_from_the_table_not_from_the_llm():
    assert sg.song_tags(sg.SongRequest("т", "grunge"), "deep male vocal") == (
        "grunge",
        "90s grunge rock, loud-quiet-loud, distorted guitars, deep male vocal",
    )
    assert sg.song_tags(sg.SongRequest("т", "нет-такого"), "")[0] == sg.DEFAULT_GENRE
    assert sg.song_tags(sg.SongRequest("т"), "", "жалобный рок")[0] == sg.DEFAULT_GENRE


# ── текущий голос ─────────────────────────────────────────────────────────────


def test_current_voice_is_the_provider_state():
    assert sg.current_voice("yandex") == ("yandex", "anton")  # голос ещё не известен - дефолт провайдера
    assert sg.current_voice("yandex", "alena") == ("yandex", "alena")  # то, что реально звучит (provider_state)
    with pytest.raises(sg.SongFailed) as err:
        sg.current_voice(None, "alena")
    assert err.value.reason == "no_voice"


# ── конвейер на фейках ────────────────────────────────────────────────────────


class FakeSuno:
    """Фейк ``MusicGenProvider``: запоминает заказ, отдаёт два варианта; ``upload`` здесь не нужен (его делает submit)."""

    name = "kie_suno"

    def __init__(self, fail=None):
        self.jobs, self.fail, self.key = [], fail, True

    def configured(self):
        return self.key

    def cost(self, job):
        return 12.0

    def submit(self, job):
        if self.fail:
            raise self.fail
        self.jobs.append(job)
        return GenTicket("task-7", self.name, job, 0.0, 12.0)

    def poll(self, ticket):
        tracks = tuple(GenTrack(i, f"t{i}", f"https://x/{i}.mp3", "", 74.8 + i, "Я робот") for i in (0, 1))
        return GenStatus("complete", tracks, credits=12.0)

    def balance(self):
        return 100.0

    def download(self, url, timeout_s=None):
        return b"ID3" + url.encode()


class FakeVocal:
    """Бэкенд пения: запоминает пресет, который ему передал ``synth_vocal_to_file`` (G7)."""

    fmt = "wav"

    def __init__(self, provider):
        self.provider, self.presets = provider, []

    def synth(self, text, preset):
        self.presets.append(preset)
        return b"RIFF-fake", 48000, 5.0


@pytest.fixture
def library(tmp_path):
    return GeneratedMusicLibrary(str(tmp_path / "music_library"))


def _studio(library, voice=("minimax", "Russian_ReliableMan"), suno=None, lyrics=None, played=None, said=None):
    suno = suno or FakeSuno()
    backends, sung = {name: FakeVocal(name) for name in ("minimax", "yandex", "silero")}, []

    def sing(provider, voice_id, text, path, language=""):
        sung.append((provider, voice_id, text, language))
        backend = backends[provider]
        if language:
            backend = sg._Language(backend, language)
        return synth_vocal_to_file(provider, voice_id, text, path, backends={**backends, provider: backend})

    def play(track_id):
        (played if played is not None else []).append(track_id)
        return MCPToolResult(success=True, data={"ok": True})

    studio = sg.SongStudio(
        suno,
        lambda: library,
        lyrics or (lambda *a: GOOD),
        lambda: voice,
        play,
        (said if said is not None else []).append,
        sing=sing,
        clock=lambda: 0.0,
    )
    return studio, suno, backends, sung


@pytest.mark.parametrize("provider,voice", VOICES)
def test_g7_the_song_is_sung_by_the_current_voice_with_its_preset(library, provider, voice):
    """G7: 3 голоса двух провайдеров — вокал текущим голосом по пресету; пол/вес/теги в Suno — из того же пресета."""
    studio, suno, backends, sung = _studio(library, (provider, voice))
    result = studio.make(sg.SongRequest("про батарейку", "grunge"))
    preset = sing_preset_for(provider, voice)
    # язык вокала — из текста заказа, не из каталога голоса: китайский голос не делает русскую песню китайской (#4973)
    assert [s[:2] for s in sung] == [(provider, voice)]
    assert backends[provider].presets == [replace(preset, language=sg.order_language(provider, preset.language, ""))]
    job = suno.jobs[0]
    assert (job.kind, job.vocal_gender, job.audio_weight) == ("robot_song", preset.vocal_gender, preset.audio_weight)
    assert job.style_tags == f"90s grunge rock, loud-quiet-loud, distorted guitars, {preset.tags_hint}"
    assert job.lyrics == LYRICS and job.audio_path.endswith(".wav")
    row = library.get_track_info(result.track_id)  # кэш: оба варианта, с provider/voice
    assert (row["tts_provider"], row["voice"], row["kind"], row["task_id"]) == (provider, voice, "robot_song", "task-7")
    assert library.count == 2 and (result.title, result.provider, result.voice) == ("Я робот", provider, voice)
    assert result.duration_s == 74.8 and result.credits == 12.0  # из ответа провайдера
    assert library.ledger.spent_since("2000-01-01T00:00:00+00:00") == 12.0


def _made_with_genre(library, request, answered):
    """Песня, автор которой ответил жанром ``answered``: ``(просьба автору, схема ответа, заказ в Suno)``."""
    asked = []

    def ask(system, user, schema):
        asked.append((user, schema))
        return {**GOOD, "genre": answered}

    studio, suno, *_ = _studio(library, lyrics=ask)
    studio.make(request)
    return (*asked[0], suno.jobs[0])


@pytest.mark.parametrize("answered, genre", [("acoustic", "acoustic"), ("детская", "rock"), (None, "rock")])
def test_the_writer_picks_the_genre_when_the_person_named_none(library, answered, genre):
    """Песенка про воробушка выходила роком с дисторшном: неназванный жанр молча был роком (#3665)."""
    user, schema, job = _made_with_genre(library, sg.SongRequest("про воробушка"), answered)
    assert all(f"{key} ({style.name})" in user for key, style in kn.GEN_STYLES.items())
    assert schema["properties"]["genre"]["enum"] == list(kn.GEN_STYLES) and "genre" in schema["required"]
    assert job.style_key == genre and job.style_tags.startswith(kn.GEN_STYLES[genre].tags)


def test_the_genre_the_person_named_is_neither_asked_nor_changed(library):
    user, schema, job = _made_with_genre(library, sg.SongRequest("про воробушка", "grunge"), "acoustic")
    assert "Жанр: гранж\n" in user and schema is sg.LYRICS_SCHEMA
    assert job.style_key == "grunge"


def test_vocal_workdir_is_removed_after_the_order(library, tmp_path):
    studio, suno, _b, _s = _studio(library)
    studio.make(sg.SongRequest("т"))
    import os

    assert not os.path.exists(suno.jobs[0].audio_path)


def test_unknown_voice_and_missing_cache_are_honest_failures(library):
    studio, *_ = _studio(library, ("minimax", "Нет_Такого"))
    with pytest.raises(sg.SongFailed) as err:
        studio.make(sg.SongRequest("т"))
    assert err.value.reason == "no_preset"  # никакого тихого фолбека на другой голос
    nolib = sg.SongStudio(FakeSuno(), lambda: None, lambda *a: GOOD, lambda: VOICES[0], lambda t: None, lambda t: None)
    with pytest.raises(sg.SongFailed) as err:
        nolib.make(sg.SongRequest("т"))
    assert err.value.reason == "no_track"


def test_provider_failure_is_a_typed_reason_and_spends_nothing(library):
    studio, *_ = _studio(library, suno=FakeSuno(GenUnavailable("no_credits", "KIE code=402")))
    with pytest.raises(GenUnavailable) as err:
        studio.make(sg.SongRequest("т"))
    assert err.value.reason == "no_credits" and library.count == 0


# ── фон: итог говорит код ─────────────────────────────────────────────────────


def _run(studio, request=None, failed=lambda why: f"не вышло:{why}"):
    """Запустить фон и дождаться, пока студия скажет итог и освободится."""
    done, inner = threading.Event(), studio._speak
    studio._speak = lambda text: (inner(text), done.set())
    assert studio.launch(request or sg.SongRequest("т", "grunge"), failed)
    assert done.wait(10), "студия не сказала итог"
    for _ in range(500):
        if not studio.busy():
            break
        threading.Event().wait(0.01)


def test_success_plays_the_first_variant_then_code_says_title_duration_voice(library):
    played, said = [], []
    studio, *_ = _studio(library, played=played, said=said)
    _run(studio)
    assert len(played) == 1 and library.get_track_info(played[0])["variant"] == 0
    assert said == ["Песня «Я робот» готова, 1 минута 15 секунд. Пою голосом Надёжный мужчина."]


def test_wording_of_the_voice_in_the_phrase():
    assert sg.sung_by("yandex", "anton") == "голосом Антон"
    assert sg.sung_by("silero", "baya").startswith("запасным голосом")


def test_failure_is_spoken_by_code_and_dead_provider_is_remembered(library):
    said = []
    clock = [0.0]
    studio, *_ = _studio(library, suno=FakeSuno(GenUnavailable("provider_down", "KIE 455")), said=said)
    studio._clock = lambda: clock[0]
    _run(studio)
    assert said == ["не вышло:provider_down"] and not studio.provider_ok() and not library.count
    clock[0] = sg.DEAD_FOR_S + 1
    assert studio.provider_ok()  # через 10 минут пробуем снова (ADR §3.5)


def test_unplayed_song_is_not_announced_as_playing(library):
    said = []
    studio, *_ = _studio(library, said=said)
    studio._play = lambda track_id: MCPToolResult(success=False, error="нет деки")
    _run(studio)
    assert said == ["не вышло:play_failed"]


def test_second_order_while_busy_is_refused(library):
    gate, started = threading.Event(), threading.Event()

    def slow(*a):
        started.set()
        gate.wait(5)
        return GOOD

    studio, *_ = _studio(library, lyrics=slow)
    assert studio.launch(sg.SongRequest("т"), lambda why: why) and started.wait(5)
    assert studio.busy() and not studio.launch(sg.SongRequest("т"), lambda why: why)
    gate.set()


# ── путь: кандидаты и чойсер ──────────────────────────────────────────────────


def test_generate_candidate_exists_only_for_a_sing_ask_with_a_ready_executor():
    ask = source_ask(PHRASE)
    assert ask.vocal and ask.robot_voice and ask.genre == "grunge"
    ctx = SourceContext(gen_ready=True, day_left=120.0)
    options, reason = source_candidates(ask, ctx)
    assert [o.id for o in options] == ["generate:robot_song:V6"] and reason == ""
    for blocked, why in (
        (replace(ctx, day_left=0.0), "budget_exhausted"),
        (replace(ctx, has_key=False), "no_key"),
        (replace(ctx, provider_ok=False), "provider_down"),
        (replace(ctx, gen_ready=False), "not_wired"),
    ):
        options, reason = source_candidates(ask, blocked)
        assert reason == why and options[0].id.startswith("decline:")


def test_cache_song_in_another_voice_is_not_offered_for_my_voice():
    ask = SourceAsk(vocal=True, robot_voice=True, genre="grunge")
    mine = CacheTrack("a", "Моя", "robot_song", "grunge", False, voice="Russian_ReliableMan", group="1")
    other = CacheTrack("b", "Чужая", "robot_song", "grunge", False, voice="anton", group="2")
    options, _ = source_candidates(ask, SourceContext(cache=(mine, other), voice="Russian_ReliableMan"))
    assert [o.id for o in options] == ["cache:a"]
    options, _ = source_candidates(ask, SourceContext(cache=(mine, other)))  # голос неизвестен — не режем
    assert {o.id for o in options} == {"cache:a", "cache:b"}


# ── заказ целиком: мост, фраза ожидания, провал ───────────────────────────────


class FakeStudio:
    """Студия без потоков: что запросили у ``launch`` и что скажет при провале."""

    def __init__(self, busy=False):
        self.requests, self.failed, self._busy = [], None, busy

    def has_key(self):
        return True

    def provider_ok(self):
        return True

    def voice_id(self):
        return "Russian_ReliableMan"

    def blocked(self):
        return getattr(self, "block", "")

    def voice(self):
        return "minimax", "Russian_ReliableMan"

    def busy(self):
        return self._busy

    def ordered_in(self, turn):
        return bool(self._busy and turn and turn == "t1")

    def launch(self, request, on_failed, turn=None, play=None):
        self.requests.append(request)
        self.failed, self.play = on_failed, play
        return True


@pytest.fixture
def cache(tmp_path):
    lib = GeneratedMusicLibrary(str(tmp_path / "lib"))
    for variant in (0, 1):  # инструментал гранжа — мост на время ожидания
        lib.save_track(
            b"ID3inst%d" % variant,
            prompt="grunge",
            title="Robbox Grunge Test",
            kind="instrumental",
            style_key="grunge",
            genre="grunge",
            is_instrumental=True,
            task_id="f7cff936",
            variant=variant,
        )
    return lib


def _request(rig, studio, library=None, played=None):
    dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 4242)

    def play(track_id, hold=None):
        played.append(track_id)
        return MCPToolResult(success=True, data={"ok": True, "track_id": f"gen_{track_id[:8]}_1", "started": True})

    return RequestMusicTool(
        None,
        rig.owner,
        dj,
        melodies=lambda ids: {},
        seed=lambda: 777,
        records=lambda ids: {},
        words=lambda word: ThemeHits(),
        gen_library=lambda: library,
        play_cached=play if played is not None else None,
        songs=studio,
    )


def test_sing_ask_starts_the_song_and_a_cache_bridge_with_a_code_phrase(cache):
    studio, played = FakeStudio(), []
    req = _request(_rig(), studio, cache, played)
    result = req.execute(intent="track", text=PHRASE, heard_text=PHRASE)
    assert result.success and result.data["pending"] == "song" and len(played) == 1  # мост играет
    assert result.data["source_message"].startswith("Пишу песню, пою голосом ")
    assert result.data["source_message"].endswith("минуты полторы. Пока играет своё.")
    # тема, не слова (#5092): фраза короче 6 строк / 120 символов, «этими словами» в ней нет
    assert studio.requests == [sg.SongRequest(PHRASE, "grunge", "", "")]


@pytest.fixture
def empty(tmp_path):
    return GeneratedMusicLibrary(str(tmp_path / "empty"))


def test_without_a_bridge_the_wait_phrase_does_not_promise_music(empty):
    studio = FakeStudio()
    req = _request(_rig(), studio, empty)
    result = req.execute(intent="track", text=PHRASE, heard_text=PHRASE)
    assert result.success and result.data["pending"] == "song"
    assert "Пока играет своё" not in result.data["source_message"] and len(studio.requests) == 1


def test_failure_phrase_is_built_by_code_from_the_reason(cache, empty):
    studio = FakeStudio()
    bridged = _request(_rig(), studio, cache, [])
    bridged.execute(intent="track", text=PHRASE, heard_text=PHRASE)
    assert studio.failed("no_credits") == (
        "Песню сделать не вышло: на счёте генерации нет кредитов. " "Играет пока своё."
    )
    studio2 = FakeStudio()
    bare = _request(_rig(), studio2, empty)
    bare.execute(intent="track", text=PHRASE, heard_text=PHRASE)
    phrase = studio2.failed("lyrics")  # моста нет: выбор заново без generate → честный отказ с причиной
    assert phrase == "Сгенерировать не вышло: текст не сложился. Могу спеть сам вживую под синт."  # другая клетка


def test_busy_studio_declines_with_a_phrase_and_starts_nothing(cache):
    studio, played = FakeStudio(busy=True), []
    result = _request(_rig(), studio, cache, played).execute(intent="track", text=PHRASE, heard_text=PHRASE)
    assert not result.success and result.data["reason"] == SOURCE_DECLINED and not played and not studio.requests
    assert result.data["message"] == sg.BUSY_TEXT


def test_instrumental_ask_never_reaches_the_song_studio(cache):
    studio, played = FakeStudio(), []
    req = _request(_rig(), studio, cache, played)
    result = req.execute(intent="track", text="сгенерируй гранж", heard_text="Робот, сгенерируй гранж")
    assert studio.requests == [] and result.data.get("pending") is None  # инструментал — PR-8, здесь not_wired


def test_decline_code_is_the_same_on_both_sides():
    from rob_box_mcp_tools.engine.song_order import DECLINED

    assert DECLINED == SOURCE_DECLINED


def test_second_tool_call_of_the_same_turn_is_not_a_new_order(cache):
    """Прогон 13.10: LLM зовёт request_music и generate_music в одном ходе — второй вызов не «занято», а то же ожидание."""
    studio = FakeStudio(busy=True)
    req = _request(_rig(), studio, cache, [])
    same = req.execute(intent="track", text=PHRASE, heard_text=PHRASE, turn_id="t1")
    assert same.success and same.data["pending"] == "song" and not studio.requests
    other = req.execute(intent="track", text=PHRASE, heard_text=PHRASE, turn_id="t2")
    assert not other.success and other.data["message"] == sg.BUSY_TEXT


def test_song_language_minimax_follows_the_robot_not_the_catalog_voice():
    """Прогон 13.10: дефолтный MiniMax-голос числится китайским → песня вышла на китайском. Язык MiniMax — язык робота."""
    assert sing_preset_for("minimax", "male-qn-qingse").language == "zh"
    assert sg.song_language("minimax", "zh") == "ru"
    assert sg.song_language("yandex", "de") == "de" and sg.song_language("silero", "ru") == "ru"


def test_language_proxy_gives_tts_the_song_language():
    backend = FakeVocal("minimax")
    proxy = sg._Language(backend, "ru")
    proxy.synth("текст", sing_preset_for("minimax", "male-qn-qingse"))
    assert backend.presets[0].language == "ru" and (proxy.provider, proxy.fmt) == ("minimax", "wav")


def test_late_started_is_waited_for_not_called_a_failure(library):
    """Прогон 13.10: трек деки встаёт на границу формы (до ~47 с), ``music_library`` ждёт 6 с и отвечает
    ``not_started``, а песня потом играет. Ждём ``started`` дольше; пришло — песня «играет», нет — честный провал."""
    from types import SimpleNamespace

    said = []
    studio, *_ = _studio(library, said=said)
    late = MCPToolResult(success=False, data={"reason": "not_started", "track_id": "gen_x_1"}, error="не заиграл")
    studio._play = lambda track_id: late
    studio._started = lambda track_id: SimpleNamespace(event="started") if track_id == "gen_x_1" else None
    _run(studio)
    assert said[0].startswith("Песня «Я робот» готова")
    said.clear()
    studio._started = lambda track_id: None  # started так и не пришло
    _run(studio)
    assert said == ["не вышло:play_failed"]


def test_silero_voice_never_reaches_the_executor_and_the_chooser_declines_in_words(library):
    """Решение координатора: Silero в mcp_server не грузим (риск OOM). Кандидата generate нет, причина — словами кода."""
    studio, *_ = _studio(library, ("silero", "baya"))
    assert studio.blocked() == "silero_voice" and _studio(library)[0].blocked() == ""
    with pytest.raises(sg.SongFailed) as err:
        studio.make(sg.SongRequest("т"))
    assert err.value.reason == "silero_voice" and studio._sing.__name__ == "sing"  # вокал даже не начат
    fake = FakeStudio()
    fake.block = "silero_voice"
    result = _request(_rig(), fake, library).execute(intent="track", text=PHRASE, heard_text=PHRASE)
    assert not result.success and result.data["reason"] == SOURCE_DECLINED and not fake.requests
    message = result.data["message"]
    assert "запасной голос для записи песен пока не годится" in message
    assert "петь пока не умею" not in message, "#4090 G.1: «не умею петь» рядом с «могу спеть» - противоречие"
    assert message.endswith("Могу спеть сам вживую под синт — этим же голосом, без записи.")


# ── сбой вокала: причина кодом (живой сбой 13.10 20:55 UTC: «что-то пошло не так» при TTSTimeoutError без текста) ──


def test_every_vocal_reason_of_the_sing_backend_has_words_or_falls_back_to_vocal():
    from rob_box_music.source import REASON_WORDS

    for synth_reason in ("no_api_key", "auth", "rate_limit", "timeout", "network", "rejected"):
        reason = sg.vocal_reason(synth_reason)
        assert reason == f"vocal_{synth_reason}" and REASON_WORDS[reason]
    assert sg.vocal_reason("empty_audio") == "vocal" and sg.vocal_reason("provider_error") == "vocal"
    assert sg.failed_words("vocal_timeout") == "голос не ответил вовремя"
    assert sg.failed_words("vocal_no_api_key") == "нет ключа голоса"


@pytest.mark.parametrize(
    "error,reason",
    [("TTSConnectionError", "vocal_network"), ("TTSTimeoutError", "vocal_timeout"), ("TTSAuthError", "vocal_auth")],
)
def test_minimax_failure_while_singing_is_spoken_with_its_cause_not_internal(library, monkeypatch, error, reason):
    """Настоящий ``_sing`` + ``MiniMaxSingBackend``: ошибка провайдера доезжает до фразы причиной, а не ``internal``;
    до Suno дело не доходит — кредиты целы."""
    from rob_box_llm import errors
    from rob_box_voice import sing_synth

    class Down:
        calls = 0

        async def synthesize(self, text, *, settings):
            Down.calls += 1
            raise getattr(errors, error)("ReadError", provider="minimax")

    monkeypatch.setattr(
        sing_synth, "default_backends", lambda: {"minimax": sing_synth.MiniMaxSingBackend(provider=Down())}
    )
    said, suno = [], FakeSuno()
    studio = sg.SongStudio(
        suno,
        lambda: library,
        lambda *a: GOOD,
        lambda: ("minimax", "male-qn-qingse"),
        lambda t: MCPToolResult(success=True),
        said.append,
        clock=lambda: 0.0,
    )
    _run(studio)
    assert said == [f"не вышло:{reason}"] and not suno.jobs and library.count == 0
    assert Down.calls == (1 if error == "TTSAuthError" else 2)  # обрыв/таймаут — один повтор, ключ — нет


# ── дословные слова песни (#4973) ─────────────────────────────────────────────

#: Нейтральные образцы, не чьи-то слова: длины хватает на ``MIN_CHARS``/``MIN_LINES``, доли — на ``SCRIPT_SHARE``.
_ZH_LINE = "春风轻轻吹过安静的小山坡上白云慢慢飘向远方"
_RU_LINE = "ветер тихо дует над рекою"
ZH_LYRICS = "\n".join([_ZH_LINE] * 6) + "\n"
RU_LYRICS = "\n".join([_RU_LINE] * 6) + "\n"
MIXED_LYRICS = "\n".join([_RU_LINE] * 6 + [_ZH_LINE]) + "\n"  # доли: русский 0.86, китайский 0.14


def test_text_language_follows_the_dominant_script_and_russian_stays_russian():
    """Язык заказа — из письменности текста: CJK → zh, русский → ru (защита прогона 13.10), смесь — по доле."""
    assert sg.text_language(ZH_LYRICS) == "zh" and sg.text_language(RU_LYRICS) == "ru"
    assert sg.text_language(MIXED_LYRICS) == "ru"  # доминирует кириллица
    assert sg.text_language("春风 ветер") == ""  # доли ниже SCRIPT_SHARE — язык не задан
    assert sg.order_language("minimax", "zh", "") == "ru"  # слов нет — язык робота, как раньше
    assert sg.order_language("minimax", "zh", ZH_LYRICS) == "zh"
    assert sg.order_language("minimax", "zh", RU_LYRICS) == "ru"
    assert sg.order_language("yandex", "ru", ZH_LYRICS) == "zh"  # язык текста, не голоса


def test_verbatim_lyrics_skip_the_writer_pass_check_song_and_set_the_vocal_language(library):
    """Поданные слова поются дословно: LLM их не переписывает, ``check_song`` не обходится, язык вокала — из текста."""
    studio, suno, backends, sung = _studio(library, ("minimax", "male-qn-qingse"))

    def boom(*_args):
        raise AssertionError("LLM не должна писать текст, когда слова поданы")

    studio._lyrics = boom
    result = studio.make(sg.SongRequest("Весенний ветер", "rock", "", ZH_LYRICS))
    assert sung[0][2] == ZH_LYRICS.strip() and suno.jobs[0].lyrics == ZH_LYRICS.strip()
    assert backends["minimax"].presets[0].language == "zh"  # language_boost китайский, не русский
    assert result.title == "Весенний ветер"
    # русский текст на том же голосе остаётся русским — защита прогона 13.10
    studio.make(sg.SongRequest("Тихий ветер", "rock", "", RU_LYRICS))
    assert backends["minimax"].presets[1].language == "ru"


def test_verbatim_lyrics_that_fail_check_song_are_refused_not_rewritten(library):
    studio, *_ = _studio(library)
    with pytest.raises(sg.SongFailed) as err:
        studio.make(sg.SongRequest("Ветер", "rock", "", "春风\n"))  # короче MIN_CHARS и MIN_LINES
    assert err.value.reason == "lyrics" and "строк" in err.value.detail


def test_words_after_these_words_beat_the_ask_left_in_text():
    """Ход 17:16: LLM кладёт просьбу в ``text``, слова остаются в ``heard_text`` после фразы таблицы.

    Синтетическая фраза, не чей-то текст. Фраза в конце реплики слов не даёт — явный ``text`` важнее
    (ход 17:23). «Своими словами» в таблице нет — ``text`` остаётся."""
    from rob_box_mcp_tools.engine.song_order import song_request

    given = "ветер тихо дует над рекою\n" * 6
    heard = "сгенерируй трек на китайском голосом с этими словами " + given
    order = song_request(("track", "сгенерируй трек с этими словами", "calm", "rock", "t1", heard), "rock")
    assert order == sg.SongRequest(given, "rock", "calm", given)
    no_tail = song_request(("track", given, None, "rock", "t2", "спой этими словами"), "rock")
    assert no_tail.lyrics == given
    # «Своими словами» в таблице нет, а «про осень» короче порога песни — это тема, не готовый текст (#5092):
    # раньше короткая тема шла в lyrics и падала check_song за 14 мс, не позвав LLM.
    own = song_request(("track", "про осень", None, "rock", "t3", "сгенерируй трек своими словами про осень"), "rock")
    assert own.theme == "про осень" and own.lyrics == ""


def test_explicit_theme_beats_heard_text_and_empty_theme_falls_back(empty):
    """Длинный явный text — готовые слова, и heard_text их не вытесняет (#4973).

    Короткий heard_text при пустом text — тема, не готовый текст (#5092): раньше он шёл в lyrics
    целиком и падал check_song, не дойдя до LLM."""
    from rob_box_mcp_tools.engine.song_order import song_request

    args = ("track", ZH_LYRICS, None, "rock", "t9", "а где слова")
    assert song_request(args, "grunge") == sg.SongRequest(ZH_LYRICS, "grunge", "", ZH_LYRICS)
    fallback = song_request(("track", "", None, "rock", "t9", PHRASE), "grunge")
    assert fallback == sg.SongRequest(PHRASE, "grunge", "", "")
    # сквозь тул: реплика просит песню, явный text доезжает до студии и heard_text его не вытесняет
    studio = FakeStudio()
    result = _request(_rig(), studio, empty, []).execute(
        intent="track", text=ZH_LYRICS, heard_text="сгенерируй песню своим голосом"
    )
    assert result.success and studio.requests and studio.requests[0].lyrics == ZH_LYRICS
    assert all("слов" not in r.lyrics for r in studio.requests)


def test_voice_that_cannot_sing_the_script_is_refused_before_launch(empty):
    """Голос, привязанный к языку, китайский текст не тянет: отказ словами кода, до заказа, без подмены голоса."""
    studio, played = FakeStudio(), []
    studio.voice = lambda: ("yandex", "alena")
    result = _request(_rig(), studio, empty, played).execute(
        intent="track", text=ZH_LYRICS, heard_text="сгенерируй песню своим голосом " + ZH_LYRICS
    )
    assert not result.success and result.data["reason"] == SOURCE_DECLINED and not studio.requests and not played
    message = result.data["message"]
    assert "китайский" in message and "Поехали" not in message and "Пишу песню" not in message
    # тот же голос русские слова поёт — отказ только про письменность, не про сам заказ
    russian = FakeStudio()
    russian.voice = lambda: ("yandex", "alena")
    ok = _request(_rig(), russian, empty, []).execute(
        intent="track", text=RU_LYRICS, heard_text="сгенерируй песню своим голосом " + RU_LYRICS
    )
    assert ok.success and russian.requests and russian.requests[0].lyrics == RU_LYRICS
    # MiniMax поёт любой язык без подмены голоса: заказ уходит, голос тот же
    mini = FakeStudio()
    mini.voice = lambda: ("minimax", "male-qn-qingse")
    sung = _request(_rig(), mini, empty, []).execute(
        intent="track", text=ZH_LYRICS, heard_text="сгенерируй песню своим голосом " + ZH_LYRICS
    )
    assert sung.success and mini.requests and mini.requests[0].lyrics == ZH_LYRICS
