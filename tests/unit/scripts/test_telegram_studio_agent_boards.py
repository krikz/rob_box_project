"""Ролик агента можно переделать: раскадровка, команда и медиа черновика переживают задачу (#6765).

23.12 первый пост агента ушёл в студию одним роликом: «Анимация» его не перекрашивала, журнал показанного его клипов не
знал, а просьба «поменяй заголовок» началась бы с поисков, из чего ролик собран. Telegram — подставка, сеть не нужна.
"""

import json
import shlex
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_agent as agent  # noqa: E402
import studio_agent_boards as boards  # noqa: E402
import studio_agent_check as check  # noqa: E402
import studio_feed_ledger as ledger  # noqa: E402
import studio_feed_reel as feed_reel  # noqa: E402
import studio_media as smedia  # noqa: E402

FIRST, SECOND = "a20261223-070001", "a20261223-071502"
POST_ID = "p20261223-070001"
INBOX = "hermes-share/rob_box_project/docker/studio/run/media/inbox"
BODY = "<b>Обход склада</b>\n\nРобот обошёл склад в симуляторе.\n\n#роббокс #симуляция"


class Bot:
    """Личка Шифу; ``ok=False`` — Telegram не принимает новые сообщения."""

    def __init__(self, ok=True):
        self.ok, self.calls = ok, []

    def _sent(self, kind, what):
        self.calls.append((kind, what))
        return {"ok": True, "result": {"message_id": 500 + len(self.calls)}} if self.ok else {"ok": False}

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        return self._sent("sendMedia", str(path))

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML"):
        return self._sent("sendMessage", text)

    def delete_message(self, chat_id, message_id):
        self.calls.append(("deleteMessage", message_id))
        return {"ok": True}


@pytest.fixture
def host(tmp_path, monkeypatch):
    """Хост студии в миниатюре: медиатека и присланные файлы — там, откуда их берёт песочница агента."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path / "run"))
    monkeypatch.setattr(agent, "JOBS", tmp_path / "studio-agent" / "jobs")
    monkeypatch.setattr(cs, "SHIFU_CHAT_ID", 1)
    for name in ("feed-studio-media/robbox/depot.mp4", f"{INBOX}/95-bright.mp3", f"{INBOX}/181-dance.mp3"):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(name.encode())
    (tmp_path / "state.json").write_text('{"posts": {}}', encoding="utf-8")
    return tmp_path


def made_by_post(job, **changes):
    """Раскадровка, какой её кладёт рядом с роликом команда движка `post` в песочнице."""
    out = f"/jobs/{job}/out/post"
    return {
        "id": "robbox-post-2cb2f22eb0", "kind": "post", "channel": "robbox", "title": "Обход склада", "theme": "neon",
        "topics": ["nav"], "clips": ["depot-coverage"],
        "scenes": [{"type": "footage", "asset": {"kind": "video", "path": "/media/depot.mp4"}, "caption": "Склад"}],
        "command": f"post {out}.mp4 --media /media --title 'Обход склада' --clip depot-coverage"
                   f" --board-out {out}.board.json --theme neon --music /inbox/95-bright.mp3",
    } | changes  # fmt: skip


def work(host, job, board=None, video=b"reel", target="", **post):
    """Задача агента, доведённая до post.json. ``target`` — черновик, о котором говорит Шифу."""
    state = json.loads((host / "state.json").read_text(encoding="utf-8"))
    drafts = [item for item in agent.open_drafts(state, [target]) if item["targeted"]]
    root = agent.prepare(job, ["просьба"], [], [], drafts)
    if video:
        (root / "out" / "post.mp4").write_bytes(video)
        (root / "out" / "post.cover.jpg").write_bytes(b"cover of " + video)
        post.setdefault("media", "out/post.mp4")
    if board is not None:
        (root / "out" / "post.board.json").write_text(json.dumps(board, ensure_ascii=False), encoding="utf-8")
    data = {"title": "Обход склада", "body_html": BODY} | ({"replaces": target} if target else {}) | post
    (root / "out" / "post.json").write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    return root


def send(host, root, bot=None):
    """Черновик Шифу, как его отправляет студия: id отправленного и запись в состоянии."""
    _answer, post, found = agent.collect(root)
    assert found == [], "черновик прошёл проверку"
    allowed = [post["replaces"]] if post["replaces"] else []
    post_id = agent.deliver(bot or Bot(), host / "state.json", root, post, out=lambda *_: None, allowed=allowed)
    return post_id, saved(host)


def saved(host, post_id=POST_ID):
    return json.loads((host / "state.json").read_text(encoding="utf-8"))["posts"].get(post_id)


def test_a_new_post_keeps_its_board_and_its_clips_count_as_shown(host):
    post_id, record = send(host, work(host, FIRST, made_by_post(FIRST)))
    video = Path(record["media_path"])
    assert (post_id, video.name, record["agent_job"]) == (POST_ID, f"{POST_ID}.mp4", FIRST)
    assert lib.video_cover(video).read_bytes() == b"cover of reel"
    board = feed_reel.read_board(feed_reel.board_of(video))
    assert board["scenes"][0]["asset"]["path"] == str(host / "feed-studio-media/robbox/depot.mp4"), "путь хоста"
    assert smedia.own_reel(record) == str(video), "«Анимация» перекрасит этот ролик, а не нарисует карточку"
    (shown,) = ledger.snapshot(host / "queue", host / "state.json", "robbox")
    assert (shown["kind"], shown["clips"], shown["topics"]) == ("post", ["depot-coverage"], ["nav"])
    queued = cs.queue_post(record, host / "queue", datetime(2026, 12, 23, tzinfo=timezone.utc))
    lib.set_front_matter(queued, status="posted", posted_at="2026-12-24T10:00:00+00:00", message_id=9)
    (published,) = ledger.published_entries(host / "queue", "robbox")
    assert (published["kind"], published["clips"]) == ("post", ["depot-coverage"]), "сюжет эти клипы не повторит"


def test_two_posts_of_one_day_have_different_names(host):
    """Имя было из последних четырёх цифр времени: 07:00:01 и 17:00:01 — один и тот же черновик."""
    first, _record = send(host, work(host, "a20261223-070001"))
    second, _record = send(host, work(host, "a20261223-170001"))
    assert first != second and saved(host, first) and saved(host, second)


def test_the_next_task_gets_the_command_that_made_the_reel(host):
    send(host, work(host, FIRST, made_by_post(FIRST)))
    root = work(host, SECOND, target=POST_ID)
    copy = json.loads((root / "in" / "drafts" / f"{POST_ID}.board.json").read_text(encoding="utf-8"))
    assert copy["scenes"][0]["asset"]["path"] == "/media/depot.mp4", "в песочнице — её пути"
    words = shlex.split(copy["command"])
    assert words[:2] == ["post", f"/jobs/{SECOND}/out/post.mp4"], "ролик ляжет в новую задачу, а не в прежнюю"
    assert words[words.index("--board-out") + 1] == f"/jobs/{SECOND}/out/post.board.json"
    prompt = (root / "prompt.md").read_text(encoding="utf-8")
    assert f"  cd /engine && python3 -m feedstudio.cli {copy['command']}\n" in prompt
    assert "Меняешь только текст — поле media не пиши" in prompt


def test_a_theme_and_a_track_from_the_buttons_get_into_the_command(host):
    _post_id, record = send(host, work(host, FIRST, made_by_post(FIRST)))
    path = feed_reel.board_of(Path(record["media_path"]))
    board = feed_reel.read_board(path) | {"theme": "led", feed_reel.TRACK_KEY: "181-dance.mp3"}
    path.write_text(json.dumps(board, ensure_ascii=False), encoding="utf-8")
    words = shlex.split(boards.shown(Path(record["media_path"]), agent.JOBS / SECOND)["command"])
    assert words[words.index("--theme") + 1] == "led" and words.count("--theme") == 1
    assert words[words.index("--music") + 1] == "/inbox/181-dance.mp3" and words.count("--music") == 1


def test_a_reel_without_a_command_points_to_its_board_or_to_its_task(host):
    """Своя раскадровка агента: имени и канала в ней нет, а роликом движка для студии она быть должна."""
    own = {"scenes": made_by_post(FIRST)["scenes"]}
    _post_id, record = send(host, work(host, FIRST, own))
    assert record["feed_studio"]["board"] == "post" and record["feed_studio"]["channel"] == "robbox"
    root = work(host, SECOND, target=POST_ID)
    where = f"раскадровка ролика: /jobs/{SECOND}/in/drafts/{POST_ID}.board.json"
    assert where in (root / "prompt.md").read_text("utf-8")
    feed_reel.board_of(Path(record["media_path"])).unlink()
    root = work(host, "a20261223-073003", target=POST_ID)
    assert f"сделан в задаче /jobs/{FIRST}: файлы Шифу — в её in/" in (root / "prompt.md").read_text("utf-8")


@pytest.mark.parametrize("path", [
    "/etc/passwd", "/media/../secret.mp4", "/media/missing.mp4", f"/jobs/{FIRST}/out/link.mp4", "/repo/other.mp4",
])  # fmt: skip
def test_a_board_that_leads_out_of_the_sandbox_is_dropped(host, path):
    """Собирать ролик заново будет студия на хосте: файл оттуда, куда агент не ходит, в ролик не попадёт."""
    (host / "secret.mp4").write_bytes(b"secret")
    scenes = [{"type": "footage", "asset": {"kind": "video", "path": path}}]
    root = work(host, FIRST, made_by_post(FIRST, scenes=scenes))
    (root / "out" / "link.mp4").symlink_to(host / "secret.mp4")
    _post_id, record = send(host, root)
    video = Path(record["media_path"])
    assert video.is_file() and feed_reel.board_of(video) is None and not record.get("feed_studio")


@pytest.mark.parametrize("text", ["[1, 2]", '{"title": "без сцен"}', "{не json", "[" * 20000])
def test_a_file_that_is_not_a_board_does_not_stop_the_post(host, text):
    root = work(host, FIRST)
    (root / "out" / "post.board.json").write_text(text, encoding="utf-8")
    assert boards.made(root, root / "out" / "post.mp4") == {}
    assert send(host, root)[1]["media_path"]


def test_a_board_of_another_reel_or_a_link_is_not_taken(host):
    root = work(host, FIRST)
    (root / "out" / "board.json").write_text(json.dumps(made_by_post(FIRST)), encoding="utf-8")
    assert boards.made(root, root / "out" / "post.mp4") == {}
    outside = host / "outside.json"
    outside.write_text(json.dumps(made_by_post(FIRST)), encoding="utf-8")
    (root / "out" / "post.board.json").symlink_to(outside)
    assert boards.made(root, root / "out" / "post.mp4") == {}


def test_only_the_words_change_and_the_reel_stays(host):
    bot = Bot()
    _post_id, before = send(host, work(host, FIRST, made_by_post(FIRST)), bot)
    root = work(host, SECOND, video=None, target=POST_ID, title="Склад за два часа")
    post_id, record = send(host, root, bot)
    assert (post_id, record["title"]) == (POST_ID, "Склад за два часа")
    for field in ("media_path", "feed_studio", "agent_job"):
        assert record[field] == before[field], "медиа не названо — всё о нём прежнее"
    assert bot.calls[1:] == [("sendMedia", before["media_path"]), ("deleteMessage", before["message_id"])]
    assert record["old_message_ids"] == [before["message_id"]] != [record["message_id"]]


def test_a_picture_is_removed_by_a_word(host):
    send(host, work(host, FIRST, made_by_post(FIRST)))
    bot = Bot()
    _post_id, record = send(host, work(host, SECOND, video=None, target=POST_ID, media=check.NO_MEDIA), bot)
    assert bot.calls[0][0] == "sendMessage" and record["message_kind"] == "text"
    assert not any(record.get(field) for field in agent.MEDIA_FIELDS)
    assert ledger.snapshot(host / "queue", host / "state.json", "robbox") == [], "клипы без ролика не показаны"


def test_nothing_of_the_old_media_outlives_the_new_reel(host):
    """`media_ref` старше `media_path`: с прежней ссылкой «Опубликовать» отправила бы в канал старый ролик."""
    old = {"id": POST_ID, "status": "proposed", "title": "Обход", "body_html": BODY, "message_id": 410,
           "active_at": time.time(), "media_path": str(host / "feed-studio-media/robbox/depot.mp4"),
           "media_ref": "docs/assets/animations/old.gif", "media_choice": 3,
           "last_motion": {"template": "reel", "path": str(host / "feed-studio-media/robbox/depot.mp4")}}  # fmt: skip
    (host / "state.json").write_text(json.dumps({"posts": {POST_ID: old}}), encoding="utf-8")
    _post_id, record = send(host, work(host, SECOND, made_by_post(SECOND), video=b"new reel", target=POST_ID))
    assert not any(record.get(field) for field in ("media_ref", "media_choice", "last_motion"))
    assert Path(record["media_path"]).name == f"{POST_ID}-20261223-071502.mp4" and record["agent_job"] == SECOND
    queued = cs.queue_post(record, host / "queue", datetime(2026, 12, 23, tzinfo=timezone.utc))
    assert lib.parse_post(queued).media == record["media_path"]


def test_an_undelivered_rework_leaves_the_draft_as_it_was(host):
    _post_id, before = send(host, work(host, FIRST, made_by_post(FIRST)))
    bot = Bot(ok=False)
    post_id, record = send(host, work(host, SECOND, made_by_post(SECOND), video=b"new reel", target=POST_ID), bot)
    assert post_id == "" and record == before, "запись прежняя"
    assert [kind for kind, _what in bot.calls] == ["sendMedia"], "сообщение в чате не удалено"
    assert Path(before["media_path"]).read_bytes() == b"reel" and feed_reel.board_of(Path(before["media_path"]))


def test_the_agent_checks_the_post_with_the_same_media_as_the_studio(host):
    """Подпись под медиа — до 1024 знаков, без него — больше: не названное медиа черновика тоже считается."""
    send(host, work(host, FIRST))
    long = BODY.replace("Робот", "Робот объезжает стеллажи и собирает карту. " * 30 + "Робот")
    root = work(host, SECOND, video=None, target=POST_ID, body_html=long)
    draft = root / "out" / "post.json"
    assert check.media_name(json.loads(draft.read_text("utf-8")), root) == f"in/drafts/{POST_ID}.mp4"
    assert check.problems(draft) and agent.collect(root)[2], "и агент, и студия видят, что подпись длинна"
    work(host, SECOND, video=None, target=POST_ID, body_html=long, media=check.NO_MEDIA)
    assert check.problems(draft) == [] and agent.collect(root)[2] == []
    draft.write_text("[]", encoding="utf-8")
    assert check.problems(draft) == agent.collect(root)[2] == ["post.json — не объект {…}"]
