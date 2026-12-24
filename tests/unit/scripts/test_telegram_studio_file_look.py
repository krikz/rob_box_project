"""Студия смотрит и слушает файл Шифу: кадры — моделью студии, речь — локальным whisper (разбор 20.12).

Шифу спросил, может ли студия сама разобрать присланное видео. Проба на двух роликах: модель видит кадры и людей,
но не знает, что из видимого — робот; whisper разобрал приветствие робота и превратил рэп в кашу. Сеть, ffmpeg и
whisper — подставки.
"""

import json
import subprocess
import sys
from array import array
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_file_look as look  # noqa: E402
import studio_file_post as file_post  # noqa: E402
import studio_progress as sp  # noqa: E402
import studio_reply as reply  # noqa: E402
import studio_state as st  # noqa: E402
import studio_text  # noqa: E402

SEEN = {"seen": "Светодиодные глаза и рот на белой панели, рот переливается цветами.", "people": "нет"}
SEEN["screen_text"] = ""
GOOD_SPEECH = {"text": " Привет, я только что проснулся", "avg_logprob": -0.40, "no_speech_prob": 0.03}
RAP = {"text": " Бум-бум-бум, кайд", "avg_logprob": -0.73, "no_speech_prob": 0.41}


def done(stdout="", code=0, stderr=""):
    return subprocess.CompletedProcess([], code, stdout, stderr)


@pytest.fixture
def on(monkeypatch):
    monkeypatch.setenv("STUDIO_FILE_LOOK", "1")


def test_a_video_sheet_takes_frames_evenly_and_a_photo_goes_as_is(tmp_path, monkeypatch):
    seen = []

    def run(cmd, timeout, env=None):
        seen.append(cmd)
        Path(cmd[-1]).write_bytes(b"jpeg")
        return done()

    monkeypatch.setattr(look, "_run", run)
    monkeypatch.setattr(look.lib, "video_meta", lambda path: {"duration": 24})
    clip = tmp_path / "341-file.mp4"
    assert look.sheet(clip, tmp_path / "look") == tmp_path / "look" / "341-file.sheet.jpg"
    assert "fps=0.5000,scale=320:-2,tile=4x3" in seen[0]
    look.sheet(tmp_path / "photo.jpg", tmp_path / "look")
    assert "scale='min(1280,iw)':-2" in seen[1]
    monkeypatch.setattr(look.lib, "video_meta", lambda path: {})
    assert look.sheet(clip, tmp_path / "look") is None, "длительность не прочиталась — листа нет"


def test_the_model_says_what_it_sees_and_whether_there_are_people(tmp_path):
    picture = tmp_path / "sheet.jpg"
    picture.write_bytes(b"jpeg-bytes")
    calls = []

    def call(prompt, image=None):
        calls.append((prompt, image))
        return dict(SEEN)

    assert look.look(picture, True, call=call) == {"seen": SEEN["seen"], "people": False, "screen_text": ""}
    assert calls[0][1] == b"jpeg-bytes" and "лист из 12 кадров одного ролика" in calls[0][0]
    assert "Не угадывай, что это за устройство" in calls[0][0]
    assert look.look(picture, False, call=lambda p, image=None: dict(SEEN, people="Да."))["people"] is True
    assert look.look(picture, False, call=lambda p, image=None: dict(SEEN, people="не ясно"))["people"] is None
    failed = look.look(picture, True, call=lambda p, image=None: {"error": "HTTP 500"})
    assert failed == {"error": "модель не описала кадры: HTTP 500"}


def test_only_confident_speech_is_kept(tmp_path, monkeypatch):
    python = tmp_path / "python"
    python.write_text("", encoding="utf-8")
    monkeypatch.setattr(look, "WHISPER_PYTHON", python)
    clip = tmp_path / "clip.mp4"
    calls = []

    def run(cmd, timeout, env=None):
        calls.append((cmd, env))
        return done(json.dumps([GOOD_SPEECH, RAP], ensure_ascii=False))

    heard = look.listen(clip, run=run)
    assert heard == {"speech": "Привет, я только что проснулся", "kept": 1, "total": 2}
    assert calls[0][0][0] == str(python) and calls[0][1]["HF_HUB_OFFLINE"] == "1", "модель — из кэша"
    assert look.listen(clip, run=lambda cmd, timeout, env=None: done(json.dumps([RAP]))) == {
        "speech": "",
        "kept": 0,
        "total": 1,
    }, "рэп в кашу не идёт в текст"
    broken = look.listen(clip, run=lambda cmd, timeout, env=None: done(code=1, stderr="Traceback\nOSError: нет модели"))
    assert broken == {"error": "речь не распознал: OSError: нет модели"}
    assert look.listen(tmp_path / "photo.jpg", run=run) == {}, "у фото речи нет"
    monkeypatch.setattr(look, "WHISPER_PYTHON", tmp_path / "missing")
    assert look.listen(clip, run=run) == {}, "нет whisper — нет и речи, без ошибки"


def test_analyze_joins_both_and_keeps_going_when_a_part_fails(tmp_path, monkeypatch, on):
    monkeypatch.setattr(look, "sheet", lambda path, out_dir: None)
    monkeypatch.setattr(look, "listen", lambda path, run=None: {"speech": "Привет", "kept": 1, "total": 1})
    result = look.analyze(tmp_path / "clip.mp4", tmp_path)
    assert result["errors"] == ["кадры не разобрал: лист кадров не собрался"]
    assert result["speech"] == "Привет" and result["speech_parts"] == [1, 1] and "seen" not in result
    assert look.summary(result) == "слышу: «Привет»; кадры не разобрал: лист кадров не собрался"
    assert look.summary({"seen": "x" * 300, "people": None}).endswith("…; люди — не ясно")
    monkeypatch.setenv("STUDIO_FILE_LOOK", "0")
    assert look.analyze(tmp_path / "clip.mp4", tmp_path) == {}


def test_only_the_speech_goes_to_the_text_and_shifu_sees_the_frames():
    """Живая проба 20.12: с описанием кадров в задании текст пересказывал стол и ноутбук. В текст — только речь."""
    result = {"seen": SEEN["seen"], "people": False, "screen_text": "DELL", "speech": "Привет"}
    assert look.evidence(result) == [
        "Речь в ролике (распознано автоматически, отдельные слова могут быть неверны): «Привет»"
    ]
    assert look.evidence(dict(result, speech="")) == []
    assert look.summary(result) == f"на кадрах: {SEEN['seen']}; людей нет; слышу: «Привет»"
    assert look.privacy_note(dict(result, people=True)).startswith("модель студии видит в кадре людей")
    assert look.privacy_note(dict(result, people=None)) == "", "не ясно — обычная пометка студии"


# --------------------------------------------------------------------------- для агента студии (разбор 24.12)

ASKED = {"text": " Робот, спой Нирвану хором", "avg_logprob": -0.62, "no_speech_prob": 0.05, "start": 0.0, "end": 3.48}
MUSIC = {"text": " Продолжение следует", "avg_logprob": -0.5, "no_speech_prob": 0.55, "start": 20.0, "end": 24.0}
ONE_WORD = {"text": " Хором", "avg_logprob": -0.3, "no_speech_prob": 0.01, "start": 25.0, "end": 26.0}
LOUD_LINE = "звучит: 0–3, 10–30 с; громче всего 20–30 с"


def tone(seconds, swing):
    """Дорожка, как её отдаёт ffmpeg: ``seconds`` секунд меандра с размахом ``swing``."""
    return array("h", [swing, -swing] * (int(look.RATE * seconds) // 2)).tobytes()


def heard(*segments):
    return lambda cmd, timeout, env=None: done(json.dumps(segments, ensure_ascii=False))


def nobody_listens(*args):
    pytest.fail("слушать нечего")


@pytest.fixture
def recording(tmp_path, monkeypatch):
    """Видео с хором, 30 с: просьба 0–3 с, тишина, хор с 10-й секунды, громче всего последние десять."""
    clip, python = tmp_path / "440-file_23.mp4", tmp_path / "python"
    clip.write_bytes(b"\x00" * 64)
    python.write_text("", encoding="utf-8")
    track = tone(3, 6000) + tone(7, 0) + tone(10, 6000) + tone(10, 9000)
    monkeypatch.setattr(look, "WHISPER_PYTHON", python)
    monkeypatch.setattr(look, "sheet", lambda path, out_dir: path)
    monkeypatch.setattr(look.lib, "video_meta", lambda path: {"duration": 30.02, "width": 480, "height": 852})
    monkeypatch.setattr(look.subprocess, "run", lambda cmd, **kwargs: done(track))
    return clip


def test_the_agent_learns_where_they_speak_and_where_it_sounds(recording, tmp_path):
    asked = []

    def call(prompt, image=None):
        asked.append(prompt)
        return dict(SEEN)

    result = look.describe(recording, tmp_path / "look", call=call, run=heard(ASKED, MUSIC, ONE_WORD))
    facts = {"what": "видео", "bytes": 64, "seconds": 30.02, "size": [480, 852], "sound": True, "errors": []}
    seen = {"seen": SEEN["seen"], "people": False, "screen_text": ""}
    sounds = {"loud": [[0, 3], [10, 30]], "peak": [20, 30], "speech": [[0.0, 3.48, "Робот, спой Нирвану хором"]]}
    assert result == {**facts, **seen, **sounds}, "выдуманное под музыку и обрывок в одно слово — не речь"
    assert look.told(result) == [
        "видео 30 с, 480×852, со звуком",
        f"на кадрах (описала модель, может ошибаться): {SEEN['seen']} Людей не видно",
        "речь (распознана автоматически, слова могут быть неверны): 0–3.5 с «Робот, спой Нирвану хором»",
        LOUD_LINE,
    ]
    assert look.describe(recording, tmp_path / "look", call=None, run=nobody_listens) == result, "разбор запомнен"
    recording.write_bytes(b"\x00" * 65)
    look.describe(recording, tmp_path / "look", call=call, run=heard(ASKED))
    assert len(asked) == 2, "под тем же именем другой файл — разбираем заново"


@pytest.mark.parametrize("track", [b"", tone(5, 40)], ids=["дорожки нет", "дорожка пустая"])
def test_a_mute_video_says_so_and_nobody_listens_to_it(recording, tmp_path, monkeypatch, track):
    monkeypatch.setattr(look.subprocess, "run", lambda cmd, **kwargs: done(track))
    result = look.describe(recording, tmp_path / "look", call=lambda p, image=None: dict(SEEN), run=nobody_listens)
    assert result["sound"] is False and not result["errors"]
    assert [line for line in look.told(result) if "на кадрах" not in line] == ["видео 30 с, 480×852, без звука"]


def test_a_failed_part_is_told_and_done_again_next_time(recording, tmp_path, monkeypatch):
    python = look.WHISPER_PYTHON
    monkeypatch.setattr(look, "WHISPER_PYTHON", tmp_path / "missing")
    failed = look.describe(recording, tmp_path / "look", call=lambda p, image=None: {"error": "HTTP 500"})
    assert look.told(failed) == [
        "видео 30 с, 480×852, со звуком",
        LOUD_LINE,
        "модель не описала кадры: HTTP 500",
        "речь не распознал: whisper не установлен",
    ]
    monkeypatch.setattr(look, "WHISPER_PYTHON", python)
    broken = look.describe(recording, tmp_path / "look", call=lambda p, image=None: dict(SEEN), run=lambda *args: None)
    assert broken["errors"] == ["речь не распознал: whisper не запустился"] and broken["seen"] == SEEN["seen"]
    whole = look.describe(recording, tmp_path / "look", call=lambda p, image=None: dict(SEEN), run=heard(ASKED))
    assert whole["errors"] == [] and len(whole["speech"]) == 1


def test_a_photo_is_not_listened_to_and_a_sound_is_not_looked_at(recording, tmp_path):
    photo, sound = tmp_path / "350-photo.jpg", tmp_path / "421-audio.ogg"
    photo.write_bytes(b"jpeg")
    sound.write_bytes(b"ogg")
    people = dict(SEEN, people="да", screen_text="DELL")
    seen = look.describe(photo, tmp_path / "look", call=lambda p, image=None: people, run=nobody_listens)
    assert look.told(seen) == [
        "фото",
        f"на кадрах (описала модель, может ошибаться): {SEEN['seen']} Видны люди; на экранах читается «DELL»",
    ]
    only = look.describe(sound, tmp_path / "look", call=lambda *args, **kwargs: pytest.fail("кадров нет"), run=heard())
    assert look.told(only) == ["звук 30 с", LOUD_LINE]
    assert look.told({}) == [], "разбор выключен — в задаче о файле только имя"


@pytest.mark.parametrize(
    "name, what",
    [("a.MP4", "видео"), ("a.mov", "видео"), ("a.webm", "видео"), ("a.jpg", "фото"), ("a.ogg", "звук")]
    + [("a.mp3", "звук"), ("scan.ply", ""), ("a.pdf", ""), ("a", "")],
)
def test_the_kind_of_a_file_is_known_by_its_name(name, what):
    assert look.kind(Path(name)) == what


def test_loudness_is_counted_by_seconds(tmp_path, monkeypatch):
    def track(pcm):
        monkeypatch.setattr(look.subprocess, "run", lambda cmd, **kwargs: done(pcm))
        return look._levels(tmp_path / "a.ogg")

    assert track(tone(2.4, 6000)) == [-14.7, -14.7], "обрывок короче полусекунды — не секунда"
    assert track(tone(2.6, 6000)) == [-14.7] * 3
    assert track(tone(0.2, 6000)) == [-14.7], "единственный обрывок остаётся"
    assert track(tone(1, 0) + b"\x01") == [-90.3], "нечётный байт в конце не мешает"

    def gone(cmd, **kwargs):
        raise FileNotFoundError("ffmpeg")

    monkeypatch.setattr(look.subprocess, "run", gone)
    assert look._levels(tmp_path / "a.ogg") == []


def test_short_pauses_do_not_tear_a_song_and_the_longest_places_are_told():
    assert look._loud([-20, -60, -20, -60, -60, -20]) == [[0, 3], [5, 6]]
    assert look._loud([-80, -57, -80]) == [], "вся запись тише предела — ничего не звучит"
    assert look._peak([-20, -10, -30]) == [0, 3], "запись короче десяти секунд — вся"
    spans = [[10 * number, 10 * number + 1 + number % 5] for number in range(10)]
    (_facts, line) = look.told({"what": "звук", "errors": [], "loud": spans, "peak": [40, 50]})
    assert line == "звучит: 10–12, 20–23, 30–34, 40–45, 60–62, 70–73, 80–84, 90–95 с; громче всего 40–50 с"


# --------------------------------------------------------------------------- в посте по файлу


class Bot:
    def __init__(self):
        self.calls, self._next = [], 500

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self._next += 1
        self.calls.append(("sendMessage", text))
        return {"ok": True, "result": {"message_id": self._next}}

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        self.calls.append(("editMessageText", text))
        return {"ok": True}

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.calls.append(("sendMedia", str(path), caption))
        return {"ok": True, "result": {"message_id": 601}}

    def send_chat_action(self, chat_id, action):
        return {"ok": True}


def test_the_post_gets_what_was_seen_and_heard_and_shifu_sees_it_first(tmp_path, monkeypatch, on):
    run = tmp_path / "run"
    (run / "media" / "inbox").mkdir(parents=True)
    clip = run / "media" / "inbox" / "341-file_15.mp4"
    clip.write_bytes(b"\x00" * 64)
    monkeypatch.setenv("STUDIO_TMP", str(run))
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path / "queue"))
    monkeypatch.setattr(file_post, "SETTLE", 0.0)
    monkeypatch.setattr(file_post, "merged_titles", lambda *args, **kwargs: [])
    monkeypatch.setattr(file_post, "file_info", lambda path: {"seconds": 11, "sound": True})
    original = sp.Progress.__init__

    def fast(self, *args, **kwargs):
        kwargs.setdefault("min_interval", 0.0)
        kwargs.setdefault("sleep", lambda _s: None)
        original(self, *args, **kwargs)

    monkeypatch.setattr(sp.Progress, "__init__", fast)
    analysed = {"errors": [], "seen": SEEN["seen"], "people": True, "screen_text": "", "speech": "Привет, я проснулся"}
    monkeypatch.setattr(look, "analyze", lambda path, out_dir: dict(analysed))
    prompts = []

    def model(prompt, **kwargs):
        prompts.append(prompt)
        body = "<b>Робот просыпается с радугой на губах</b>\n\nЛицо робота переливается цветами.\n\n#роббокс #дневник"
        return {"body_html": body, "tags": ["#роббокс", "#дневник"]}

    monkeypatch.setattr(studio_text, "call_minimax", model)
    path, bot = tmp_path / "state.json", Bot()
    with st.state_transaction(path) as state:
        file_post.open_intake(state, clip, {"kind": "video"}, 341, "Демо лица робота, он здоровается")
    assert file_post.build(bot, path, 341, lambda line: None) is True

    texts = [call[1] for call in bot.calls if call[0] in ("sendMessage", "editMessageText")]
    shown = f"Смотрю кадры и слушаю звук: на кадрах: {SEEN['seen']}; есть люди — проверь до публикации"
    assert any(shown in text for text in texts), "что увидела студия, Шифу видит в индикаторе"
    assert "Модель видит в кадре людей — проверь до публикации" in texts[-1]
    assert "«Привет, я проснулся»" in prompts[0] and "не цитируй — перескажи смысл" in prompts[0]
    assert "Светодиодные глаза" not in prompts[0], "описание кадров в текст не идёт"
    state = st.load_state(path)
    record = state["posts"][state["intake"]["post_id"]]
    assert record["privacy_check"].startswith("модель студии видит в кадре людей")
    assert state["intake"]["look"] == {"seen": SEEN["seen"], "people": True, "speech": "Привет, я проснулся"}
    prompt = reply.build_prompt("что там на видео?", {}, state)
    assert "Что видно на кадрах (описание модели студии): Светодиодные глаза" in prompt
    assert "В кадре, по её мнению, есть люди." in prompt and "«Привет, я проснулся»" in prompt


def test_without_look_the_post_is_built_as_before(tmp_path, monkeypatch):
    """Разбор выключен (так в CI): шага «Смотрю кадры» нет, пост собирается по словам Шифу."""
    called = []

    class Progress:
        def step(self, text, action="typing"):
            called.append(text)

        def note(self, text):
            called.append(text)

    monkeypatch.setattr(look, "analyze", lambda path, out_dir: called.append(path) or {})
    assert file_post._look(tmp_path / "state.json", 1, tmp_path / "clip.mp4", Progress()) == {} and called == []
