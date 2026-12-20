"""Редактор канала — модель студии: просьба хозяина словами → ответ и черновик (слово Шифу 20.12).

Хозяин лыжного канала написал боту «проанализируй и предложи черновик» и прислал три новых видео; штатный выпуск взял
клипы по своему кругу, новых в нём не было. Ролик должна собирать студия сама: модель видит медиатеку с описанием кадров,
выбирает клипы и пишет текст, код проверяет, движок собирает.
"""

import json
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as cs  # noqa: E402
import studio_channel_agent as agent  # noqa: E402
import studio_channel_bot as bots  # noqa: E402
import studio_channel_issue as issue  # noqa: E402
import studio_state as st  # noqa: E402

SHIFU = cs.SHIFU_CHAT_ID
NOW = datetime(2026, 12, 20, 20, tzinfo=timezone.utc)
SECONDS = {"new-1.mp4": 24.0, "new-2.mp4": 15.0, "old-1.mp4": 30.0, "old-2.mp4": 12.0, "blink.mp4": 1.0}


class Bot:
    def __init__(self):
        self.said = []

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.said.append((chat_id, text, reply_to))
        return {"ok": True, "result": {"message_id": 900 + len(self.said)}}


@pytest.fixture
def ski(tmp_path, monkeypatch):
    """Медиатека: два старых клипа (один вышел в канал), два новых, одна вспышка 1 с и фото; у одного — подпись хозяина."""
    media = tmp_path / "ski-media"
    folder = media / "incoming"
    folder.mkdir(parents=True)
    for index, name in enumerate(["old-1.mp4", "old-2.mp4", "photo.jpg", "blink.mp4", "new-1.mp4", "new-2.mp4"]):
        path = folder / name
        path.write_bytes(b"x" * (100 + index))
        os.utime(path, (time.time() - 1000 + index * 100,) * 2)
    (folder / "new-2.txt").write_text("Первый спуск с горки\n", encoding="utf-8")
    ledger = {"entries": [{"at": "2026-12-18T10:00:00+00:00", "status": "published", "clips": ["old-1.mp4"]},
                          {"at": "2026-12-19T10:00:00+00:00", "status": "delivered", "clips": ["old-2.mp4"]}]}  # fmt: skip
    (media / "ledger.json").write_text(json.dumps(ledger), encoding="utf-8")
    path = tmp_path / "channels.json"
    path.write_text(json.dumps({"channels": [{
        "id": "ski", "title": "@SkiSchool", "aliases": ["лыж"], "media": str(media),
        "profile": "profiles/ski/profile.json", "brand": "profiles/ski/brand.json", "folder": "incoming", "count": 5,
        "publish_to": "@SkiSchool", "bot_token_env": "SKI_BOT_TOKEN",
    }]}, ensure_ascii=False), encoding="utf-8")  # fmt: skip
    engine = tmp_path / "fs"
    (engine / "profiles" / "ski").mkdir(parents=True)
    reel_settings = {"titles": ["Как проходит занятие"], "points": ["Учимся через игру"], "about": ["Детские занятия на склоне."]}
    profile = {"id": "ski", "editorial": {"reel": reel_settings}}
    (engine / "profiles" / "ski" / "profile.json").write_text(json.dumps(profile, ensure_ascii=False), encoding="utf-8")
    config = tmp_path / "feed-studio.json"
    config.write_text(json.dumps({"dir": str(engine), "ref": "a" * 40, "repo": "", "workers": 2}), encoding="utf-8")
    monkeypatch.setattr(issue, "CONFIG", config)
    monkeypatch.setenv("STUDIO_CHANNELS", str(path))
    monkeypatch.setenv("SKI_BOT_TOKEN", "123:test-only")
    monkeypatch.setenv("STUDIO_CHANNEL_AGENT", "1")
    monkeypatch.setenv("MINIMAX_API_KEY", "test-only")
    return issue.channel_of("ski")


def seconds(path):
    return SECONDS.get(Path(path).name, 0.0)


def fake_sheet(path, out_dir):
    picture = Path(out_dir) / (Path(path).stem + ".jpg")
    picture.write_bytes(b"jpeg")
    return picture


def looker(calls):
    def call(prompt, image):
        calls.append(prompt)
        return {"seen": "Ребёнок в шлеме едет плугом по пологому склону", "people": "да", "quality": "хорошо"}

    return call


def test_catalog_lists_fresh_clips_first_with_captions_looks_and_what_was_published(ski):
    items = agent.catalog(ski, seconds=seconds)
    assert [item["name"] for item in items] == ["new-2.mp4", "new-1.mp4", "photo.jpg", "old-2.mp4", "old-1.mp4"]
    assert "blink.mp4" not in [item["name"] for item in items], "вспышку в 1 с движок не возьмёт — модели её не даём"
    by_name = {item["name"]: item for item in items}
    assert by_name["new-2.mp4"]["caption"] == "Первый спуск с горки"
    assert by_name["old-1.mp4"]["shown"] == "2026-12-18" and by_name["old-2.mp4"]["shown"] == "", "черновик — не публикация"
    assert by_name["photo.jpg"]["kind"] == "photo" and by_name["new-1.mp4"]["seconds"] == 24.0
    lines = agent.catalog_lines(items)
    assert "- new-2.mp4 · видео 15 с" in lines and "подпись хозяина: «Первый спуск с горки»" in lines
    assert "в канале: 2026-12-18" in lines and "кадры не описаны" in lines


def test_frames_are_described_once_per_file_and_a_replaced_file_again(ski):
    calls = []
    items = agent.catalog(ski, seconds=seconds)
    assert agent.describe(ski, items, call=looker(calls), sheet=fake_sheet, out=lambda *_: None) == 5
    assert "лист из 12 кадров одного видео (15 с)" in calls[0] and "@SkiSchool" in calls[0]
    again = agent.catalog(ski, seconds=seconds)
    assert all(item["look"] for item in again) and agent.describe(ski, again, call=looker(calls), sheet=fake_sheet) == 0
    (agent.folder_of(ski) / "new-1.mp4").write_bytes(b"replaced with another take")
    changed = {item["name"]: item for item in agent.catalog(ski, seconds=seconds)}
    assert changed["new-1.mp4"]["look"] is None, "файл заменили — старое описание не про него"
    assert "на кадрах: Ребёнок в шлеме едет плугом" in agent.catalog_lines(again)


def test_a_failed_look_is_not_cached(ski):
    items = agent.catalog(ski, seconds=seconds)
    said = []
    done = agent.describe(ski, items, call=lambda prompt, image: {"error": "HTTP 500"}, sheet=fake_sheet, out=said.append)
    assert done == 0 and agent.load_looks(ski) == {} and "HTTP 500" in said[0]


PLAN = {
    "answer": "Собрал ролик из новых клипов: первый спуск в начале.",
    "draft": {
        "title": "Первый спуск без страха",
        "about": "Ребята пробуют склон в первый раз.",
        "clips": [
            {"name": "new-2.mp4", "start": 3.5, "caption": "Первый спуск с горки"},
            {"name": "new-1.mp4", "start": None, "caption": "Плугом по пологому склону"},
            {"name": "photo.jpg", "start": 2, "caption": "Готовы к следующему"},
        ],
    },
}


def test_a_good_plan_becomes_pick_and_copy_for_the_engine(ski):
    items = agent.catalog(ski, seconds=seconds)
    draft, answer, problems = agent.check_plan(PLAN, items)
    assert problems == [] and answer.startswith("Собрал ролик")
    assert draft["pick"] == "new-2.mp4@3.5,new-1.mp4,photo.jpg", "у фото отрезка нет"
    assert draft["copy"] == {
        "title": "Первый спуск без страха",
        "captions": {"new-2.mp4": "Первый спуск с горки", "new-1.mp4": "Плугом по пологому склону", "photo.jpg": "Готовы к следующему"},
        "about": "Ребята пробуют склон в первый раз.",
    }


def test_a_bad_plan_names_every_problem(ski):
    items = agent.catalog(ski, seconds=seconds)
    bad = {"answer": "", "draft": {"title": "", "about": "а" * 400, "clips": [
        {"name": "nope.mp4", "caption": "x"},
        {"name": "new-1.mp4", "start": 23, "caption": "Подпись"},
        {"name": "new-1.mp4", "caption": "Ещё раз"},
        {"name": "new-2.mp4", "caption": "подпись"},
        {"name": "old-2.mp4", "caption": "д" * 70},
    ]}}  # fmt: skip
    draft, _answer, problems = agent.check_plan(bad, items)
    joined = "; ".join(problems)
    assert draft is None
    for expected in ("клипа «nope.mp4» нет в медиатеке", "new-1.mp4: start 23 вне записи (от 0 до 19.6 с)",
                     "клип new-1.mp4 взят дважды", "подпись «подпись» повторяется", "подпись к old-2.mp4 длиннее 60",
                     "заголовок пустой", "абзац поста длиннее 300"):  # fmt: skip
        assert expected in joined, expected
    few = {"answer": "ok", "draft": {"title": "Т", "clips": [{"name": "new-1.mp4"}]}}
    assert "клипов в плане 1, нужно от 3" in agent.check_plan(few, items)[2]
    assert agent.check_plan({"answer": "Музыку берите на Pixabay.", "draft": None}, items) == (None, "Музыку берите на Pixabay.", [])


def test_the_model_gets_one_retry_with_the_reasons(ski):
    items = agent.catalog(ski, seconds=seconds)
    prompts = []
    broken = {"answer": "Вот", "draft": {"title": "Т", "clips": [{"name": "nope.mp4"}]}}
    replies = [broken, PLAN]

    def call(prompt):
        prompts.append(prompt)
        return replies.pop(0)

    result = agent.plan("проанализируй и предложи черновик", ski, items, {}, call=call)
    assert result["attempts"] == 2 and result["draft"]["pick"].startswith("new-2.mp4@3.5")
    assert "Прошлый ответ не прошёл проверку: клипа «nope.mp4» нет в медиатеке" in prompts[1]
    assert "«проанализируй и предложи черновик»" in prompts[0] and "- new-2.mp4 · видео 15 с" in prompts[0]
    assert "Pixabay Music" in prompts[0], "модель знает, что умеет студия, и не обещает лишнего"
    replies[:] = [broken, broken]
    failed = agent.plan("собери ролик", ski, items, {}, call=call)
    assert failed["draft"] is None and failed["wanted"] and failed["problems"]
    assert agent.plan("x", ski, items, {}, call=lambda prompt: {"error": "HTTP 529"}) == {"error": "HTTP 529"}


def run_issue_recorder(record, result="ski-2026W51-3"):
    def run(bot, cfg, channel, state_path, owners, **kwargs):
        copy = kwargs.get("copy")
        record.update(kwargs, owners=owners, copy_text=json.loads(Path(copy).read_text(encoding="utf-8")) if copy else None)
        return result

    return run


def handle(ski, tmp_path, reply, bot=None, record=None, **kwargs):
    bot = bot or Bot()
    record = {} if record is None else record
    result = agent.handle(bot, ski, SHIFU, kwargs.pop("request", "проанализируй и предложи черновик"), 24,
                          tmp_path / "state.json", out=lambda *_: None, call=reply, look_call=looker([]),
                          sheet=fake_sheet, seconds=seconds, run_issue=run_issue_recorder(record), now=NOW, **kwargs)  # fmt: skip
    return result, bot, record


def test_a_request_for_a_draft_builds_the_issue_from_the_models_plan(ski, tmp_path):
    result, bot, record = handle(ski, tmp_path, lambda prompt: PLAN)
    assert result == "draft"
    assert record["pick"] == "new-2.mp4@3.5,new-1.mp4,photo.jpg" and record["copy_text"]["title"] == "Первый спуск без страха"
    assert record["replace"] is True and record["via"] == "channel" and record["key"] == "2026-W51"
    assert record["owners"] == [SHIFU]
    assert bot.said[-1][1].startswith("Собрал ролик из новых клипов") and "Черновик ski-2026W51-3" in bot.said[-1][1]
    log = [json.loads(line) for line in (ski["media"] / "requests.jsonl").read_text(encoding="utf-8").splitlines()]
    assert log[-1]["reply_to"] == 24 and log[-1]["studio"]["issue"] == "ski-2026W51-3" and log[-1]["studio"]["described"] == 5


def test_a_question_gets_an_answer_and_no_draft(ski, tmp_path):
    reply = {"answer": "Бесплатно для рекламы — Pixabay Music и Mixkit; MP3 пришлите сюда.", "draft": None}
    result, bot, record = handle(ski, tmp_path, lambda prompt: reply, request="где взять музыку?")
    assert result == "answered" and record == {} and bot.said[-1][1].startswith("Бесплатно для рекламы")


def test_a_plan_that_fails_twice_falls_back_to_the_engines_choice_and_says_so(ski, tmp_path):
    broken = {"answer": "Собрал.", "draft": {"title": "Т", "clips": [{"name": "nope.mp4"}]}}
    result, bot, record = handle(ski, tmp_path, lambda prompt: broken)
    assert result == "draft" and record["pick"] == "" and record["copy"] is None
    assert "клипы и подписи выбрал движок сам: клипа «nope.mp4» нет в медиатеке" in bot.said[-1][1]


def test_a_published_week_gets_its_own_key_for_the_request(ski, tmp_path):
    with st.state_transaction(tmp_path / "state.json") as state:
        state["issues"] = {"ski-2026W51-1": {"channel": "ski", "key": "2026-W51", "status": "published"}}
    _result, _bot, record = handle(ski, tmp_path, lambda prompt: PLAN)
    assert record["key"] == "2026-W51-r24"


def test_an_empty_library_and_a_silent_model_are_said_honestly(ski, tmp_path):
    result, bot, _ = handle(ski, tmp_path, lambda prompt: {"error": "сеть MiniMax: ReadTimeout"})
    assert result == "model-error" and "сеть MiniMax: ReadTimeout" in bot.said[-1][1]
    for path in agent.folder_of(ski).iterdir():
        path.unlink()
    result, bot, _ = handle(ski, tmp_path, lambda prompt: PLAN)
    assert result == "empty" and "пока нет видео и фото" in bot.said[-1][1]


def test_the_channel_bot_hands_a_request_to_the_studio(ski, tmp_path, monkeypatch):
    started = []
    monkeypatch.setattr(agent, "start", lambda *args, **kwargs: started.append((args, kwargs)))
    monkeypatch.setattr(bots, "_editors", lambda bot: {"channel": bot})
    bot = Bot()
    update = {"update_id": 1, "message": {"message_id": 24, "chat": {"id": SHIFU, "type": "private"},
                                          "from": {"id": SHIFU}, "text": "Проанализируй и предложи черновик"}}  # fmt: skip
    assert bots.handle(bot, ski, update, tmp_path / "state.json", out=lambda *_: None) == "request-studio"
    assert "Студия разбирает просьбу" in bot.said[-1][1] and started[0][0][3] == "Проанализируй и предложи черновик"
    monkeypatch.setenv("STUDIO_CHANNEL_AGENT", "0")
    assert bots.handle(bot, ski, update, tmp_path / "state.json", out=lambda *_: None) == "request"
    assert "разберёт Визуал" in bot.said[-1][1] and len(started) == 1


def test_build_passes_the_copy_to_the_engine(ski, tmp_path):
    calls = []

    def run(cmd, **kwargs):
        import subprocess

        calls.append(cmd)
        if cmd[0] == "git":
            return subprocess.CompletedProcess(cmd, 0, stdout="a" * 40 + "\n", stderr="")
        if "reel" in cmd:
            out = Path(cmd[cmd.index("--out") + 1])
            out.write_text("{}", encoding="utf-8")
            Path(cmd[cmd.index("--caption-out") + 1]).write_text("<b>Т</b>", encoding="utf-8")
        if "render" in cmd:
            Path(cmd[cmd.index("render") + 2]).write_bytes(b"video")
        return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

    copy = tmp_path / "copy.json"
    copy.write_text("{}", encoding="utf-8")
    cfg = {"dir": str(tmp_path / "fs"), "ref": "a" * 40, "repo": "", "workers": 2}
    issue.build(cfg, ski, tmp_path / "out", "2026-W51", pick="new-1.mp4", run=run, out=lambda *_: None, copy=copy)
    reel = next(cmd for cmd in calls if "reel" in cmd)
    assert reel[reel.index("--copy") + 1] == str(copy) and reel[reel.index("--pick") + 1] == "new-1.mp4"


def test_the_best_moment_and_empty_places_come_from_the_frames(ski):
    """20.12, живая проба: отрезок клипа без «start» пришёлся на белый снег — момент теперь берётся из кадров."""
    calls = []

    def call(prompt, image):
        calls.append(prompt)
        return {"seen": "Девочка едет плугом", "people": "да", "quality": "хорошо", "best": 7, "empty": [2, 3, 4, "x", 40]}

    items = agent.catalog(ski, seconds=seconds)
    agent.describe(ski, items, call=call, sheet=fake_sheet, out=lambda *_: None)
    by_name = {item["name"]: item for item in items}
    assert by_name["new-1.mp4"]["look"]["best"] == 12.0, "кадр 7 из 12 у записи 24 с — 12-я секунда"
    assert by_name["new-1.mp4"]["look"]["empty"] == [2.0, 4.0, 6.0], "мусор в номерах кадров отброшен"
    assert "best" not in by_name["photo.jpg"]["look"] and "номер кадра (1–12)" in calls[0]
    line = agent.catalog_lines([by_name["new-1.mp4"]])
    assert "лучший момент: с 12 с" in line and "пустые места (снег, небо, смаз): ~2, 4, 6 с" in line
    plan = {"answer": "ok", "draft": {"title": "Занятие", "clips": [
        {"name": "new-1.mp4", "caption": "Плугом по склону"},
        {"name": "new-2.mp4", "start": 7, "caption": "Первый спуск"},
        {"name": "old-1.mp4", "start": 20, "caption": "Шлем — всегда"},
    ]}}  # fmt: skip
    draft, _answer, problems = agent.check_plan(plan, items)
    assert problems == [] and draft["pick"] == "new-1.mp4@12,new-2.mp4@7,old-1.mp4@20", "без start — лучший момент"
    snowy_clips = [{"name": "new-1.mp4", "start": 2, "caption": "Плугом"}] + plan["draft"]["clips"][1:]
    snowy = {"answer": "ok", "draft": dict(plan["draft"], clips=snowy_clips)}
    assert "new-1.mp4: отрезок с 2 с почти пустой (снег, небо, смаз) — возьми другой момент" in agent.check_plan(snowy, items)[2]


def test_words_about_the_camera_are_sent_back(ski):
    """Живая проба 20.12: «Крупный план движения: лыжи рядом с камерой» — подпись про съёмку, а не про занятие."""
    items = agent.catalog(ski, seconds=seconds)
    plan = {"answer": "ok", "draft": {"title": "Крупным планом: занятие", "about": "Всё снято на камеру.", "clips": [
        {"name": "new-1.mp4", "caption": "Лыжи рядом с камерой"},
        {"name": "new-2.mp4", "caption": "Первый спуск"},
        {"name": "old-1.mp4", "caption": "Шлем видно в кадре"},
    ]}}  # fmt: skip
    joined = "; ".join(agent.check_plan(plan, items)[2])
    assert "подпись к new-1.mp4 — про съёмку, а не про занятие: «Лыжи рядом с камерой»" in joined
    assert "подпись к old-1.mp4 — про съёмку" in joined and "new-2.mp4" not in joined
    assert "заголовок — про съёмку" in joined and "абзац поста — про съёмку" in joined


def test_an_old_cached_look_without_moments_is_described_again(ski):
    items = agent.catalog(ski, seconds=seconds)
    old = {item["name"]: {"seen": "старое", "size": item["path"].stat().st_size} for item in items}
    agent.save_looks(ski, old)
    assert all(item["look"] is None for item in agent.catalog(ski, seconds=seconds)), "описание без версии — заново"


def test_the_editor_names_the_music_and_it_reaches_the_build(ski, tmp_path):
    """Музыку подбирает студия (studio_music_finder): настроение и слова поиска даёт редактор, мусор отсекается."""
    with_music = json.loads(json.dumps(PLAN))
    with_music["draft"]["music"] = {"mood": "светлое, бодрое", "search": ["upbeat", "Счастье", "acoustic", "happy", "winter"]}
    items = agent.catalog(ski, seconds=seconds)
    draft, _answer, problems = agent.check_plan(with_music, items)
    assert problems == [] and draft["music"] == {"mood": "светлое, бодрое", "search": ["upbeat", "acoustic", "happy"],
                                                 "title": "Первый спуск без страха"}  # fmt: skip
    _result, _bot, record = handle(ski, tmp_path, lambda prompt: with_music)
    assert record["music_brief"]["search"] == ["upbeat", "acoustic", "happy"]
    prompt = agent.build_prompt("собери", ski, items, {})
    assert "\"music\": {\"mood\"" in prompt and "подбирает сама в открытой библиотеке" in prompt


def test_the_reply_says_which_music_the_code_put_in(ski, tmp_path):
    """Модель пишет ответ до подбора трека — про музыку говорит код (живая проба 20.12: «музыку подобрал», а её не было)."""
    credit = "Музыка: «Carefree» — Kevin MacLeod (incompetech.com), CC BY 4.0"

    def run(bot, cfg, channel, state_path, owners, **kwargs):
        with st.state_transaction(state_path) as state:
            state.setdefault("issues", {})["ski-2026W51-3"] = {"channel": "ski", "music": credit}
        return "ski-2026W51-3"

    bot = Bot()
    agent.handle(bot, ski, SHIFU, "собери", 24, tmp_path / "state.json", out=lambda *_: None, call=lambda prompt: PLAN,
                 look_call=looker([]), sheet=fake_sheet, seconds=seconds, run_issue=run, now=NOW)  # fmt: skip
    assert f"{credit} — подобрана студией под ролик" in bot.said[-1][1]
    _result, silent, _record = handle(ski, tmp_path / "other", lambda prompt: PLAN)
    assert "Музыку студия не подобрала — ролик без звука" in silent.said[-1][1]
    assert "Про музыку в answer не пиши" in agent.build_prompt("собери", ski, agent.catalog(ski, seconds=seconds), {})


def test_an_owners_track_is_named_as_such_not_as_silence(ski, tmp_path):
    """20.12: хозяин прислал MP3, ролик вышел с ним, а ответ сказал «ролик без звука» — строка смотрела только на подбор."""

    def run(bot, cfg, channel, state_path, owners, **kwargs):
        with st.state_transaction(state_path) as state:
            state.setdefault("issues", {})["ski-2026W51-4"] = {"channel": "ski", "music": "", "music_source": "own"}
        return "ski-2026W51-4"

    bot = Bot()
    agent.handle(bot, ski, SHIFU, "собери со звуком", 34, tmp_path / "state.json", out=lambda *_: None,
                 call=lambda prompt: PLAN, look_call=looker([]), sheet=fake_sheet, seconds=seconds, run_issue=run, now=NOW)  # fmt: skip
    reply = bot.said[-1][1]
    assert "Музыка — ваш трек из присланных боту" in reply and "без звука" not in reply
