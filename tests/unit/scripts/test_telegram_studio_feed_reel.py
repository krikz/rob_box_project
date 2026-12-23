"""Кнопка «Анимация» собирает ролик движком feed-studio — тем же, что делает сюжет и дайджест (20.12).

К черновику о карточке «кто перед роботом» кнопка дала GIF на четыре секунды старым рисовальщиком карточек, а ждали
ролик «как в сюжете»: клип медиатеки по теме, заголовок, мысли, финал, трек. Движок зовётся как в слоте сюжета,
только лента — одно событие (PR поста), а заголовок и мысли — из текста поста, уже проверенного кодом студии.
"""

import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_feed_reel as feed_reel  # noqa: E402
import studio_motion as motion  # noqa: E402
import studio_video as video  # noqa: E402

FACT = {
    "kind": "merged_pr",
    "key": "pr:6166",
    "claim": "PR #6166 влит в develop: feat(quest): карточка «кто перед роботом» на видео мостика и пульта (#5767)",
    "source": "PR #6166 (https://github.com/krikz/rob_box_project/pull/6166)",
    "merged_at": "2026-12-17T21:47:43Z",
}
POST = {
    "id": "p20261220-246",
    "title": "Карточка «кто перед роботом» на видео мостика и пульта",
    "fact_keys": ["pr:6166"],
    "fact_dicts": [FACT],
    "tags": ["#роббокс", "#какэтоработает", "#честность"],
    "message_id": 333,
    "message_kind": "media",
    "body_html": (
        "<b>Робот теперь показывает, кто перед ним</b>\n\n"
        "На экране мостика и цветной камеры пульта появилась карточка с фотографией, именем, кличкой и числом "
        "встреч.\n\n"
        "Робот выбирает самого крупного узнанного человека.\n\n"
        "<blockquote expandable>Проверили в VR-эмуляторе и на пульте. В шлеме и на настоящем роботе пока не "
        "проверяли.</blockquote>\n\n"
        "#роббокс #какэтоработает #честность"
    ),
}
HEADLINE = "Робот теперь показывает, кто перед ним"
POINTS = [
    "На экране мостика и цветной камеры пульта появилась карточка с фотографией, именем, кличкой и числом встреч.",
    "Робот выбирает самого крупного узнанного человека.",
    "В шлеме и на настоящем роботе пока не проверяли.",
]


class Progress:
    def __init__(self):
        self.lines, self.finished, self.failed = [], None, None

    def step(self, text, action=""):
        self.lines.append(text)

    def note(self, text):
        self.lines.append(text)

    def set_why(self, why):
        pass

    def finish(self, text="Готово"):
        self.finished = text

    def fail(self, reason):
        self.failed = reason


class Engine:
    """Подставка feedstudio.cli: пишет те же файлы, что движок, и помнит команды (git — отдельно, в ``git``)."""

    def __init__(self, story_code=0, render_code=0, render_out="", story_out="", review=None, head=""):
        self.story_code, self.render_code, self.render_out = story_code, render_code, render_out
        self.story_out, self.review, self.head = story_out, review, head
        self.calls, self.git = [], []

    def __call__(self, cmd, **kwargs):
        assert kwargs["stdin"] is subprocess.DEVNULL
        if cmd[0] == "git":
            self.git.append(cmd[3:])
            out = self.head + "\n" if cmd[3] == "rev-parse" else ""
            return subprocess.CompletedProcess(cmd, 0, out, "")
        assert cmd[1:3] == ["-m", "feedstudio.cli"]
        args = cmd[3:]
        self.calls.append((args, kwargs))
        if args[0] == "render":
            if not self.render_code:
                Path(args[2]).write_bytes(b"mp4")
            failed = "не собрались куски" if self.render_code else ""
            return subprocess.CompletedProcess(cmd, self.render_code, self.render_out, failed)
        if self.story_code:
            return subprocess.CompletedProcess(cmd, self.story_code, self.story_out or "сюжета нет: кухня", "")
        copy = json.loads(Path(args[args.index("--copy") + 1]).read_text(encoding="utf-8"))
        board = {
            "id": args[args.index("--id") + 1], "kind": "story", "channel": "robbox",
            "theme": args[args.index("--theme") + 1] if "--theme" in args else "led", "topics": ["bridge"],
            "clips": ["bridge-overview"] if "--media" in args else [],
            "scenes": [{"type": "clip", "title": copy["title"], "points": copy["points"]},
                       {"type": "outro", "title": "РОББОКС"}],
            "copy_review": self.review or {"state": "checked", "source": "external", "problems": []},
        }  # fmt: skip
        Path(args[args.index("--out") + 1]).write_text(json.dumps(board, ensure_ascii=False), encoding="utf-8")
        return subprocess.CompletedProcess(cmd, 0, "", "")


@pytest.fixture
def home(tmp_path, monkeypatch):
    """Движок, медиатека и worktree develop на месте — как на хосте студии."""
    engine = tmp_path / "feed-studio"
    (engine / "feedstudio").mkdir(parents=True)
    (engine / "feedstudio" / "cli.py").write_text("", encoding="utf-8")
    (engine / "profiles" / "robbox").mkdir(parents=True)
    (engine / "profiles" / "robbox" / "profile.json").write_text(json.dumps({"id": "robbox"}), encoding="utf-8")
    (tmp_path / "library").mkdir()
    (tmp_path / "develop" / "docs" / "assets" / "animations").mkdir(parents=True)
    config = {"dir": str(engine), "profile": "profiles/robbox/profile.json", "brand": "profiles/robbox/brand.json",
              "assets": "docs/assets/animations", "media": str(tmp_path / "library"), "workers": 4}  # fmt: skip
    (tmp_path / "feed-studio.json").write_text(json.dumps(config), encoding="utf-8")
    monkeypatch.setenv("STUDIO_DIGEST_CONFIG", str(tmp_path / "feed-studio.json"))
    monkeypatch.setenv("STUDIO_DEVELOP_WORKTREE", str(tmp_path / "develop"))
    monkeypatch.setenv("STUDIO_FEED_REEL", "1")
    return tmp_path


def test_the_reel_needs_the_engine_a_merged_pr_and_a_headline(home, monkeypatch):
    assert feed_reel.possible(POST, [])
    assert not feed_reel.possible(dict(POST, fact_keys=[], fact_dicts=[]), []), "пост не про влитый PR"
    assert not feed_reel.possible(dict(POST, body_html="без заголовка"), []), "на ролик нечего вынести"
    run = dict(FACT, kind="robot_run", key="run:depot")
    assert not feed_reel.possible(dict(POST, fact_keys=["run:depot"], fact_dicts=[run]), [])
    (home / "feed-studio" / "feedstudio" / "cli.py").unlink()
    assert not feed_reel.possible(POST, []), "движка на машине нет"


def test_the_engine_gets_one_event_and_the_board_gets_the_post_text(home):
    engine, progress = Engine(), Progress()
    work = home / "run" / "media" / "video"
    inbox = home / "run" / "media" / "inbox"
    inbox.mkdir(parents=True)
    (inbox / "track.mp3").write_bytes(b"mp3")
    path, reason = feed_reel.build(POST, [], work, progress, music=feed_reel.music_source(inbox), run=engine)
    assert reason == "" and path == work / "p20261220-246-reel.mp4" and path.read_bytes() == b"mp4"

    story, render = [args for args, _ in engine.calls]
    assert story[0] == "story" and story[story.index("--only") + 1] == "gh:krikz/rob_box_project:pr:6166"
    assert story[story.index("--since") + 1] == "2026-12-17T21:46:43Z"
    assert story[story.index("--until") + 1] == "2026-12-17T21:48:43Z", "минута до и после влития PR"
    assert "--write" not in story and "--events" not in story, "текст — из поста, модель движка не зовём"
    assert json.loads(Path(story[story.index("--copy") + 1]).read_text(encoding="utf-8")) == {
        "title": HEADLINE, "points": POINTS,
    }  # fmt: skip
    assert story[story.index("--id") + 1] == "robbox-post-p20261220-246", "id канала — из профиля движка"
    assert story[story.index("--media") + 1] == str(home / "library") and "--theme" not in story

    board = json.loads((work / "p20261220-246-reel.board.json").read_text(encoding="utf-8"))
    assert board["id"] == "robbox-post-p20261220-246"
    assert board["scenes"][0]["title"] == HEADLINE and board["scenes"][0]["points"] == POINTS
    assert board["scenes"][1] == {"type": "outro", "title": "РОББОКС"}, "финал движка не трогаем"

    assert render[:3] == ["render", str(work / "p20261220-246-reel.board.json"), str(path)]
    assert render[render.index("--assets") + 1] == str(home / "develop" / "docs" / "assets" / "animations")
    assert render[render.index("--music") + 1] == str(inbox) and render[render.index("--workers") + 1] == "4"
    kwargs = engine.calls[0][1]
    assert kwargs["cwd"] == str(home / "feed-studio") and str(home / "feed-studio") in kwargs["env"]["PYTHONPATH"]
    assert any("тема bridge, клип — bridge-overview" in line for line in progress.lines)
    assert not any("Движок отметил" in line for line in progress.lines)
    assert feed_reel.manifest(path) == {
        "board": "robbox-post-p20261220-246", "kind": "story", "channel": "robbox", "topics": ["bridge"],
        "clips": ["bridge-overview"], "media": str(path),
    }  # fmt: skip


def test_a_kitchen_pr_a_missing_event_and_a_failed_render_are_reasons_not_crashes(home):
    work = home / "work"
    path, reason = feed_reel.build(POST, [], work, Progress(), run=Engine(story_code=3))
    assert path is None and "кухня" in reason
    absent = Engine(story_code=3, story_out="сюжета нет: в окне нет событий gh:krikz/rob_box_project:pr:6166")
    path, reason = feed_reel.build(POST, [], work, Progress(), run=absent)
    assert path is None and reason == "движок не нашёл PR #6166 среди событий в минуту его влития"
    path, reason = feed_reel.build(POST, [], work, Progress(), run=Engine(render_code=1))
    assert path is None and "не собрал ролик" in reason and "не собрались куски" in reason
    assert feed_reel.build(dict(POST, fact_keys=[], fact_dicts=[]), [], work, Progress(), run=Engine())[0] is None


def test_a_stale_board_is_not_taken_for_a_new_one(home):
    """Движок упал, а раскадровка прошлого раза лежит рядом: её нельзя принять за новую."""
    work = home / "work"
    work.mkdir()
    (work / "p20261220-246-reel.board.json").write_text('{"id": "old"}', encoding="utf-8")
    broken = Engine(story_code=1, story_out="Traceback: boom")
    path, reason = feed_reel.build(POST, [], work, Progress(), run=broken)
    assert path is None and reason == "движок не собрал раскадровку: Traceback: boom"


def test_the_engine_review_of_the_reel_text_is_shown(home):
    problem = "сцена 1: опиши само действие вместо «тул»: «тулы»"
    review = {"state": "needs_edit", "source": "external", "problems": [problem]}
    progress = Progress()
    path, reason = feed_reel.build(POST, [], home / "work", progress, run=Engine(review=review))
    assert reason == "" and path is not None, "текст поста уже проверен студией — ролик собирается"
    assert "Движок отметил в тексте ролика: сцена 1: опиши само действие вместо «тул»: «тулы»" in progress.lines


def test_the_engine_is_put_on_the_pinned_version_before_the_call(home):
    """Код кнопки приезжает сразу после влития, а каталог движка выставлял только слот сюжета."""
    config = json.loads((home / "feed-studio.json").read_text(encoding="utf-8"))
    config["ref"] = "435c5c011675e4ea18458df3ff46591f964883d5"
    (home / "feed-studio.json").write_text(json.dumps(config), encoding="utf-8")
    behind = Engine(head="8cfa643ee6fcb80df46803a101cd7e177a10368e")
    path, reason = feed_reel.build(POST, [], home / "work", Progress(), run=behind)
    assert reason == "" and path is not None
    checkout = ["checkout", "-q", "--detach", config["ref"]]
    assert behind.git == [["rev-parse", "HEAD"], ["fetch", "-q", "origin"], checkout]
    pinned = Engine(head=config["ref"])
    feed_reel.build(POST, [], home / "work", Progress(), run=pinned)
    assert pinned.git == [["rev-parse", "HEAD"]], "уже на версии — ни fetch, ни checkout"

    def offline(cmd, **kwargs):
        if cmd[0] == "git" and cmd[3] == "fetch":
            return subprocess.CompletedProcess(cmd, 128, "", "fatal: unable to access github.com")
        return behind(cmd, **kwargs)

    path, reason = feed_reel.build(POST, [], home / "work", Progress(), run=offline)
    assert path is None and reason == "движок не встал на версию 435c5c0: fatal: unable to access github.com"


# Версии движка, в которых есть флаги кнопки «Анимация» (story --only/--copy/--id, feed-studio#19). Новый пин —
# сюда же с номером PR движка: тест помнит, на что опирается кнопка, а не прибивает один SHA.
ENGINE_WITH_BUTTON_FLAGS = {
    "435c5c011675e4ea18458df3ff46591f964883d5": "feed-studio#19",
    "3e86fe5483c064d3d25599aa60593ae6ab1bdc06": "feed-studio#20 поверх #19: повтор при сбое GitHub",
    "1d9425bc8be2d892625e0b20d8fcc6d2c7e13331": "feed-studio#21 поверх #20: сюжеты РОББОКСа — только PR в develop",
    "4fd5b7d8c02188205872dfb2850e36b75845939b": "feed-studio#23 поверх #21: подпись клипа в ролике не повторяется",
    "3b3b668aa71968767415f681198a60b8753590f7": "feed-studio#24 поверх #23: reel --copy — текст выпуска от редактора канала",
    "073349d42e400270f007dcba57026d58218f74df": "feed-studio#26 поверх #24: рендер вдвое легче по памяти",
    "21bbae2bd9b5cf0956844127bc7aef1a092c6aaa": "feed-studio#28 поверх #26: пин ядра диалога — в теме «диалог», жаргон не ведёт сюжет",
    "b4ed5bf958a5e463ecffe7cf0c2e4fb122978157": "feed-studio#29, #30: тема по области коммита, три попытки писателя",
    "f9815b43ff0824eb39b0d76f1193cd3f89ad099f": "feed-studio#31, #32: оговорка «не проверено», подрезка пункта",
    "8159cde7238e24854751e33c21d16e8f09c6a9c6": "feed-studio#33: облако точек PLY — ролик-пролёт кодом",
    "a5a26748f4a236cc30b3531c58a91cbdd2cc2af0": "feed-studio#34: пролёт по облаку рисуют 4 процесса",
    "550a78280fa166d5e7042b0a5e6e38c4e62c5a09": "feed-studio#35: клип «только без лица» (library-blur)",
    "bc4d8a4aad33d979855448e4eb3ecae2aaeb49f0": "feed-studio#36: сухие прогоны выкатки не считаются в дайджесте",
    "d092dc48b6fe8ba87e2c4429ea06a5e042dbe48a": "feed-studio#37: имя файла в пункте снимается целиком",
    "afa4e01ace7297d03100ee59f77ff801580a4cfa": "feed-studio#38, #39: полёт мухи по скану (cloud --style fly) — инструмент агента",
    "066744b5a85423f85a2d36c6e69d62a191243b85": "feed-studio#40: оговорка «На роботе не проверено», живой клубняк по словам",
    "eee40ad051905a154980a28e02c21f2dd2d581e4": "feed-studio#41: ролик по облаку точек не висит и держит память",
}


def test_the_pin_supports_the_flags_the_button_uses():
    config = json.loads((REPO / "docker" / "studio" / "feed-studio.json").read_text(encoding="utf-8"))
    assert config["ref"] in ENGINE_WITH_BUTTON_FLAGS, "пин движка без story --only/--copy/--id (feed-studio#19)"


def test_the_button_takes_the_engine_reel_first_and_it_is_always_mp4(home):
    options = video.feasible(POST, [], [])
    assert options == ["post_card", "reel"]
    plan = video.plan_by_code(POST, "анимацию", [], options, [])
    assert plan["template"] == "reel" and plan["copy"] == feed_reel.copy_mark(POST, [])
    assert video.plan_format(plan, "gif") == "mp4", "по кнопке «Анимация» ролик со звуком — MP4, не GIF"
    assert video.plan_format({"template": "post_card"}, "gif") == "gif"
    shorter = dict(POST, body_html="<b>Робот показывает, кто перед ним</b>\n\nКарточка на мостике.\n\n#роббокс")
    again = video.plan_by_code(shorter, "анимацию", [], options, [])
    assert video.fingerprint(again, "mp4", []) != video.fingerprint(plan, "mp4", []), "текст поправили — ролик новый"


def test_without_the_engine_the_button_still_gives_the_post_card(monkeypatch):
    assert video.feasible(POST, [], []) == ["post_card"], "в тестах и без движка ролик не предлагается"
    assert video.plan_by_code(POST, "анимацию", [], ["post_card"], [])["template"] == "post_card"


def test_a_failed_reel_falls_back_to_the_post_card(home, monkeypatch):
    pytest.importorskip("PIL")
    monkeypatch.setattr(feed_reel, "build", lambda *args, **kwargs: (None, "движок не собрал раскадровку: boom"))
    progress = Progress()
    (home / "work").mkdir()
    ctx = video.Context(gate=None, work=home / "work", facts=[], record=POST, progress=progress)
    path, reason = video.build_reel({"template": "reel", "runs": [], "title": "t"}, "gif", ctx, [])
    assert reason == "" and path.name == "p20261220-246-post-card.gif"
    assert any("не вышел: движок не собрал раскадровку: boom" in line for line in progress.lines)


def test_the_inbox_goes_before_the_last_track_and_no_music_is_respected(home, monkeypatch):
    inbox = home / "run" / "media" / "inbox"
    track = home / "last.mp3"
    track.write_bytes(b"mp3")
    assert feed_reel.music_source(inbox, str(track)) == str(track), "треков в папке нет — последний принятый"
    inbox.mkdir(parents=True)
    (inbox / "a.mp3").write_bytes(b"mp3")
    assert feed_reel.music_source(inbox, str(track)) == str(inbox)
    assert feed_reel.music_source(home / "none", str(home / "gone.mp3")) == ""
    seen = []

    def fake_build(record, facts, work, progress, music="", run=None, theme=""):
        seen.append(music)
        return work / "x.mp4", ""

    monkeypatch.setattr(feed_reel, "build", fake_build)
    ctx = video.Context(gate=None, work=home / "run" / "media" / "video", facts=[], record=POST, progress=Progress())
    video.build_reel({"template": "reel", "music": str(track)}, "mp4", ctx, [])
    video.build_reel({"template": "reel", "music": str(track), "no_music": True}, "mp4", ctx, [])
    assert seen == [str(inbox), ""], "треки студии — из папки; «без музыки» — без трека"


class Bot:
    def __init__(self):
        self.calls = []

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.calls.append(("sendMedia", str(path), caption))
        return {"ok": True, "result": {"message_id": 900}}

    def delete_message(self, chat_id, message_id):
        self.calls.append(("deleteMessage", message_id))
        return {"ok": True}


def test_the_animate_button_sends_the_draft_with_the_reel_and_remembers_what_was_shown(home, monkeypatch):
    work = home / "run" / "media" / "video"
    saved = {}

    def fake_build(plan, fmt, ctx, catalog):
        saved["fmt"] = fmt
        path, reason = feed_reel.build(ctx.record, ctx.facts, ctx.work, ctx.progress, run=Engine())
        return path, reason

    monkeypatch.setattr(motion.material, "runs_catalog", lambda gate: ([], ""))
    monkeypatch.setattr(motion.video, "build", fake_build)
    monkeypatch.setattr(motion.jobs, "run_dir", lambda: home / "run")
    monkeypatch.setattr(motion.jobs, "save_fields", lambda state_path, post_id, fields: saved.update(fields=fields))
    monkeypatch.setattr(motion.st, "load_state", lambda path: {})
    bot, progress = Bot(), Progress()
    assert motion.refine_motion(bot, home / "state.json", dict(POST), [], "animate", progress, 495039871, gate=object())
    assert saved["fmt"] == "mp4"
    reel = str(work / "p20261220-246-reel.mp4")
    assert [call[:2] for call in bot.calls] == [("sendMedia", reel), ("deleteMessage", 333)]
    fields = saved["fields"]
    assert fields["media_path"] == reel and fields["message_id"] == 900 and fields["last_motion"]["template"] == "reel"
    assert fields["feed_studio"]["topics"] == ["bridge"] and fields["feed_studio"]["media"] == reel
    assert progress.finished.startswith("Готово: ролик") and "следующим сообщением" in progress.finished


# --------------------------------------------------------------------------- звук ролика (20.12)

TRACKS = ("181-We_are_driving.mp3", "268-Bondage_Fairies_-_1-0.mp3", "270-Cutsman_Horse_The_Band_Cover.mp3")
ASKED = "Поменяй звуковой ряд там какая-то фигня на фоне играет"


def _inbox(root: Path, names=TRACKS) -> Path:
    inbox = root / "run" / "media" / "inbox"
    inbox.mkdir(parents=True, exist_ok=True)
    for name in names:
        (inbox / name).write_bytes(b"mp3")
    return inbox


def test_words_about_sound_are_work_on_the_reel_not_small_talk():
    """«Поменяй звуковой ряд» ушло в разговор, и бот ответил отпиской: слов про звук студия не знала."""
    import studio_intent as intent

    for phrase in (ASKED, "другой трек", "убери музыку", "смени мелодию", "без звука", "замени трек на bondage"):
        assert intent.classify(phrase) == intent.ACTION_VIDEO, phrase
    assert intent.classify("замени слово в заголовке") == intent.ACTION_EDIT
    assert intent.classify("как дела у робота?") == ""


def test_another_sound_is_the_next_track_and_a_text_edit_keeps_the_same(tmp_path):
    inbox = _inbox(tmp_path)
    assert feed_reel.pick_track(inbox, "", "") == ("", ""), "в первый раз трек выбирает движок"
    kept, said = feed_reel.pick_track(inbox, TRACKS[2], "сделай покороче")
    assert kept == str(inbox / TRACKS[2]) and said == f"Трек прежний: {TRACKS[2]}"
    following, said = feed_reel.pick_track(inbox, TRACKS[2], ASKED)
    assert following == str(inbox / TRACKS[0]) and said.startswith("Другой трек: 181-We_are_driving.mp3")
    assert feed_reel.pick_track(inbox, TRACKS[0], "не та музыка, другую")[0] == str(inbox / TRACKS[1])
    named, said = feed_reel.pick_track(inbox, TRACKS[0], "поставь трек cutsman")
    assert named == str(inbox / TRACKS[2]) and said == f"Трек по названию: {TRACKS[2]}"
    alone = _inbox(tmp_path / "one", names=TRACKS[:1])
    only, said = feed_reel.pick_track(alone, TRACKS[0], "другой трек")
    assert only == str(alone / TRACKS[0]) and "другого нет" in said
    assert feed_reel.pick_track(tmp_path / "нет папки", "", "другой трек") == ("", "")


def test_the_track_the_engine_played_is_remembered_next_to_the_reel(home):
    engine = Engine(render_out="музыка: 268-Bondage_Fairies_-_1-0.mp3 с 56.0 с, склейки в долю: 2 из 2\nготово: x.mp4\n")
    progress = Progress()
    path, reason = feed_reel.build(POST, [], home / "work", progress, music="/треки", run=engine)
    assert reason == "" and feed_reel.track_of(path) == "268-Bondage_Fairies_-_1-0.mp3"
    assert "Трек: 268-Bondage_Fairies_-_1-0.mp3" in progress.lines
    silent, _ = feed_reel.build(POST, [], home / "silent", Progress(), run=Engine())
    assert feed_reel.track_of(silent) == "" and feed_reel.track_of(home / "нет.mp4") == ""


def test_asking_for_another_sound_rebuilds_the_reel_with_the_next_track(home, monkeypatch):
    inbox = _inbox(home)
    engine = Engine(render_out=f"музыка: {TRACKS[0]} с 13.5 с\n")
    context = video.Context
    saved = {}
    monkeypatch.setattr(motion.video, "Context", lambda *args, **kwargs: context(*args, run=engine, **kwargs))
    monkeypatch.setattr(motion.video.render, "check_mp4", lambda path, run=None: ("проверил", ""))
    monkeypatch.setattr(motion.material, "runs_catalog", lambda gate: ([], ""))
    monkeypatch.setattr(motion.jobs, "run_dir", lambda: home / "run")
    monkeypatch.setattr(motion.jobs, "save_fields", lambda state_path, post_id, fields: saved.update(fields=fields))
    monkeypatch.setattr(motion.st, "load_state", lambda path: {})
    record = dict(POST, last_motion={"track": TRACKS[2], "template": "reel"})
    bot, progress = Bot(), Progress()
    assert motion.refine_motion(bot, home / "state.json", record, [], "video", progress, 495039871, request=ASKED, gate=object())
    render = [args for args, _ in engine.calls if args[0] == "render"][0]
    assert render[render.index("--music") + 1] == str(inbox / TRACKS[0]), "после третьего трека — первый, по кругу"
    assert saved["fields"]["last_motion"]["track"] == TRACKS[0]
    assert any(line.startswith("Другой трек: ") for line in progress.lines)

    quiet = Engine()
    monkeypatch.setattr(motion.video, "Context", lambda *args, **kwargs: context(*args, run=quiet, **kwargs))
    assert motion.refine_motion(Bot(), home / "state.json", record, [], "video", Progress(), 495039871, request="убери музыку", gate=object())
    render = [args for args, _ in quiet.calls if args[0] == "render"][0]
    assert "--music" not in render


# --------------------------------------------------------------------------- ролик движка не теряется (20.12)

STORY = {
    "id": "s20261222",
    "status": "proposed",
    "title": "Робот учится поворачиваться к гостям на остановках",
    "tags": ["#роббокс", "#дневник"],
    "message_id": 400,
    "message_kind": "media",
    "body_html": "<b>Робот учится поворачиваться к гостям на остановках</b>\n\nЛидар подсказывает, где стоят люди.\n\n#роббокс #дневник",
}


def _story_draft(root: Path) -> dict:
    """Черновик сюжета, как его присылает слот: ролик и раскадровка движка лежат в каталоге прогона."""
    import studio_feed_ledger as feed_ledger

    run = root / "run" / "media" / "story" / "2026-12-22" / "run-abc"
    run.mkdir(parents=True)
    board = {"id": "robbox-story-2026-12-22", "kind": "story", "channel": "robbox", "theme": "blueprint", "topics": ["dialog"],
             "clips": ["bridge-guest"], "scenes": [{"type": "clip", "title": "Робот учится", "points": []}]}  # fmt: skip
    (run / "board.json").write_text(json.dumps(board, ensure_ascii=False), encoding="utf-8")
    (run / "story.mp4").write_bytes(b"mp4")
    return dict(STORY, media_path=str(run / "story.mp4"), feed_studio=feed_ledger.from_board(board, str(run / "story.mp4")))


def test_the_media_button_walks_past_the_reel_and_comes_back_to_it(home):
    """Сюжет приходит с роликом; первое же «Медиа» заменяло его карточкой насовсем — в круге вариантов ролика не было."""
    import studio_media as smedia

    record = _story_draft(home)
    reel = record["media_path"]
    assert smedia.own_reel(record) == reel
    assert smedia.options(record, []) == [smedia.OWN_REEL, "infographic:card"]
    assert smedia.next_option(record, []) == "infographic:card", "у сюжета нет media_choice — текущий вариант и есть ролик"
    on_card = dict(record, media_path=str(home / "card.png"), media_choice="infographic:card")
    assert smedia.next_option(on_card, []) == smedia.OWN_REEL
    assert smedia.materialize(smedia.OWN_REEL, on_card, [], home) == (Path(reel), "")
    assert smedia.variant_label(smedia.OWN_REEL) == "ролик движка"
    Path(reel).unlink()
    assert smedia.own_reel(record) == "" and smedia.OWN_REEL not in smedia.options(record, [])
    assert smedia.materialize(smedia.OWN_REEL, on_card, [], home)[0] is None


def test_coming_back_to_the_reel_sends_it_and_does_not_leave_a_stale_media_ref(home, monkeypatch):
    import studio_jobs as jobs
    import studio_state as st

    record = _story_draft(home)
    on_card = dict(record, media_path=str(home / "card.png"), media_choice="infographic:card", media_ref="docs/old.png")
    state_path = home / "state.json"
    st.save_state(state_path, {"posts": {"s20261222": on_card}})
    monkeypatch.setattr(jobs, "run_dir", lambda: home / "run")
    bot, progress = Bot(), Progress()
    assert jobs._refine_media(bot, state_path, on_card, [], progress, 495039871)
    assert [call[:2] for call in bot.calls] == [("sendMedia", record["media_path"]), ("deleteMessage", 400)]
    saved = st.load_state(state_path)["posts"]["s20261222"]
    assert saved["media_choice"] == "reel:own" and saved["media_path"] == record["media_path"]
    assert saved["media_ref"] == "", "иначе публикатор взял бы прежний файл вместо ролика"
    assert "ролик движка" in progress.finished


def test_animate_on_a_story_draft_gives_the_same_reel_in_the_next_look(home):
    """У сюжета нет фактов студии: «Анимация» раньше меняла его ролик на карточку. Теперь — тот же ролик, другое оформление."""
    record = _story_draft(home)
    options = video.feasible(record, [], [])
    assert "reel" in options and feed_reel.restyle_possible(record) and not feed_reel.possible(record, [])
    plan = video.plan_by_code(record, "", [], options, [])
    assert plan["template"] == "reel" and plan["restyle"] == "led", "после blueprint — led"
    engine = Engine(render_out="музыка: track.mp3 с 3.0 с\n")
    work = home / "run" / "media" / "video"
    ctx = video.Context(gate=None, work=work, facts=[], record=record, progress=Progress(), run=engine)
    path, reason = video.build_reel(plan, "mp4", ctx, [])
    assert reason == "" and path == work / "s20261222-reel-led.mp4"
    (render,) = [args for args, _ in engine.calls]
    assert render[0] == "render" and render[render.index("--theme") + 1] == "led", "события заново не собираем"
    board = json.loads((work / "s20261222-reel-led.board.json").read_text(encoding="utf-8"))
    assert board["theme"] == "led" and board["scenes"][0]["title"] == "Робот учится", "текст сцен — как в раскадровке"
    assert feed_reel.manifest(path)["topics"] == ["dialog"] and feed_reel.track_of(path) == "track.mp3"

    spoken = video.plan_by_code(record, "другой трек", [], options, [])
    assert "restyle" not in spoken, "просили звук — оформление не трогаем"
    again = Engine()
    ctx = video.Context(gate=None, work=work, facts=[], record=record, progress=Progress(), run=again)
    path, reason = video.build_reel(dict(spoken, track="/треки/b.mp3"), "mp4", ctx, [])
    assert path == work / "s20261222-reel-blueprint.mp4"
    render = again.calls[0][0]
    assert render[render.index("--theme") + 1] == "blueprint" and render[render.index("--music") + 1] == "/треки/b.mp3"


def test_a_second_press_on_a_diary_reel_rebuilds_it_in_the_next_look(home):
    work = home / "run" / "media" / "video"
    first, _ = feed_reel.build(POST, [], work, Progress(), run=Engine())
    record = dict(POST, media_path=str(first), last_motion={"template": "reel", "path": str(first)})
    options = video.feasible(record, [], [])
    plan = video.plan_by_code(record, "", [], options, [])
    assert plan["restyle"] == "paper", "движок собрал в led — следующее paper"
    assert video.fingerprint(plan, "mp4", []) != video.fingerprint({k: v for k, v in plan.items() if k != "restyle"}, "mp4", [])
    engine = Engine()
    ctx = video.Context(gate=None, work=work, facts=[], record=record, progress=Progress(), run=engine)
    path, reason = video.build_reel(plan, "mp4", ctx, [])
    assert reason == "" and path == first, "у дневника ролик собирается заново по тексту поста — на то же место"
    render = [args for args, _ in engine.calls if args[0] == "render"][0]
    assert render[render.index("--theme") + 1] == "paper"
    assert json.loads((work / "p20261220-246-reel.board.json").read_text(encoding="utf-8"))["theme"] == "paper"
    assert "restyle" not in video.plan_by_code(dict(record, media_path=str(home / "card.png")), "", [], options, [])


def test_a_story_draft_is_never_offered_a_timeline_of_unrelated_changes(home):
    """У сюжета нет фактов студии: «таймлайн темы» собрался бы из любых свежих PR."""
    import studio_media as smedia

    record = _story_draft(home)
    strangers = [
        {"kind": "merged_pr", "key": f"pr:{number}", "claim": f"PR #{number} влит в develop: feat(nav): правка номер {number}",
         "source": f"PR #{number} (u)", "merged_at": f"2026-12-2{number % 2}T10:00:00Z"}
        for number in (6001, 6002, 6003)
    ]  # fmt: skip
    assert smedia.timeline_spec(record, strangers) is not None, "собрать можно — показывать нельзя"
    assert smedia.options(record, strangers) == [smedia.OWN_REEL, "infographic:card"]
    with_facts = dict(record, fact_keys=["pr:6001"])
    assert "infographic:timeline" in smedia.options(with_facts, strangers)
