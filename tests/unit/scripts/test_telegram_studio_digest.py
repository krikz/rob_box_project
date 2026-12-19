"""Дайджест недели студии (feed-studio → черновик студии): формат поста и проверка публикатором.

Черновик, который публикатор не выпустил бы в канал, Шифу не отправляется (#6310).
"""

import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_digest_post as digest_post  # noqa: E402

CAPTION = (
    "<b>Неделя РОББОКСа: 12–19 декабря</b>\n\n"
    "• Во время экскурсии робот разворачивается к гостям и ведёт их по этажу.\n"
    "• Робот подъезжает к далёкому человеку и догоняет его.\n\n"
    "<blockquote expandable>Оператор в шлеме видит приметы человека и каждый шаг поручения.</blockquote>\n\n"
    "#роббокс #дневник #люди #навигация"
)


def board(caption=CAPTION, board_id="robbox-week-2026-51"):
    return {"id": board_id, "theme": "led", "caption": caption, "scenes": []}


@pytest.fixture()
def video(tmp_path):
    path = tmp_path / "digest.mp4"
    path.write_bytes(b"\x00" * 2048)
    return path


def test_post_takes_caption_tags_and_video(video):
    post = digest_post.build_post(board(), video)
    assert post["id"] == "d2026w51"
    assert post["title"] == "Неделя РОББОКСа: 12–19 декабря"
    assert post["tags"] == ["#роббокс", "#дневник", "#люди", "#навигация"]
    assert post["media_path"] == str(video)
    assert digest_post.problems(post) == []


def test_kitchen_in_caption_is_refused_by_publisher_rules(video):
    bad = CAPTION.replace("ведёт их по этажу", "ведёт их по этажу (PR #6283)")
    assert any("PR" in item for item in digest_post.problems(digest_post.build_post(board(bad), video)))


def test_main_writes_nothing_when_draft_is_not_publishable(tmp_path, video):
    board_path = tmp_path / "board.json"
    board_path.write_text(
        json.dumps(board(CAPTION.replace("#навигация", "#неизвестныйтег")), ensure_ascii=False), encoding="utf-8"
    )
    out = tmp_path / "post.json"
    assert digest_post.main([str(board_path), str(video), "--out", str(out)]) == 1
    assert not out.exists()


def test_main_writes_post_for_good_draft(tmp_path, video):
    board_path = tmp_path / "board.json"
    board_path.write_text(json.dumps(board(), ensure_ascii=False), encoding="utf-8")
    out = tmp_path / "post.json"
    assert digest_post.main([str(board_path), str(video), "--out", str(out)]) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["id"] == "d2026w51"


def test_board_id_must_name_the_week(video):
    with pytest.raises(ValueError):
        digest_post.build_post(board(board_id="robbox-story-1"), video)


def test_digest_script_pins_engine_keeps_secrets_quiet_and_goes_through_studio_post():
    script = (REPO / "scripts" / "telegram" / "studio_digest.sh").read_text(encoding="utf-8")
    assert "set -euo pipefail" in script
    assert "set -x" not in script, "трассировка вывела бы секреты"
    assert 'checkout -q --detach "$FS_REF"' in script, "движок — ровно закреплённой версии"
    assert 'channel_studio.py" post' in script, "черновик — через штатную команду студии с кнопками"
    assert "studio_digest_post.py" in script, "до отправки — проверка валидатором публикатора"
    config = json.loads((REPO / "docker" / "studio" / "feed-studio.json").read_text(encoding="utf-8"))
    assert re.fullmatch(r"[0-9a-f]{40}", config["ref"]), "ref — полный SHA коммита, не ветка"


def test_digest_is_scheduled_and_installed():
    cron = json.loads((REPO / "docker" / "studio" / "cron.json").read_text(encoding="utf-8"))
    job = next(job for job in cron["jobs"] if job["script"] == "studio_digest.sh")
    assert job["schedule"] == "0 7 * * 6" and job["timezone"] == "UTC"
    install = (REPO / "scripts" / "telegram" / "studio_install.sh").read_text(encoding="utf-8")
    assert "studio_digest.sh" in install
