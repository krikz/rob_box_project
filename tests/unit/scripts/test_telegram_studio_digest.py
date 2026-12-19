"""Ролики студии от feed-studio (дайджест недели, сюжетный пост) → черновик студии: формат и проверка публикатором.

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
    reasons = (tmp_path / "problems.txt").read_text(encoding="utf-8")
    assert "#неизвестныйтег" in reasons and reasons.startswith("• "), "причина лежит рядом — её пересказывает обёртка слота"


def test_main_writes_post_for_good_draft(tmp_path, video):
    board_path = tmp_path / "board.json"
    board_path.write_text(json.dumps(board(), ensure_ascii=False), encoding="utf-8")
    out = tmp_path / "post.json"
    assert digest_post.main([str(board_path), str(video), "--out", str(out)]) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["id"] == "d2026w51"
    assert not (tmp_path / "problems.txt").exists()


def test_reader_review_holds_draft_even_when_caption_passes_publisher(tmp_path, video, capsys):
    draft = dict(board(), copy_review={"state": "needs_edit", "problems": ["сцена 1: служебный жаргон"]})
    assert digest_post.problems(digest_post.build_post(draft, video)) == []
    source = tmp_path / "board.json"
    source.write_text(json.dumps(draft, ensure_ascii=False), encoding="utf-8")
    out = tmp_path / "post.json"
    assert digest_post.main([str(source), str(video), "--out", str(out)]) == 1
    assert not out.exists()
    assert "требует редактуры" in capsys.readouterr().out
    assert (tmp_path / "problems.txt").read_text(encoding="utf-8") == "• сцена 1: служебный жаргон\n"


def test_failed_slot_is_reported_to_the_owner_not_kept_silent():
    """Сбой слота — сообщение Шифу с причиной; пустая неделя и сухой прогон — без сообщений."""
    script = (REPO / "scripts" / "telegram" / "studio_digest.sh").read_text(encoding="utf-8")
    assert "trap notify_failure EXIT" in script
    handler = script[script.index("notify_failure() {"): script.index("trap notify_failure EXIT")]
    assert 'if [ "$code" = "0" ] || [ "${STUDIO_DIGEST_DRY_RUN:-0}" = "1" ]; then' in handler
    assert 'channel_studio.py" say' in handler and "problems.txt" in handler
    assert '|| log "сообщить Шифу не удалось"' in handler, "сбой сообщения не меняет код выхода крона"
    assert script.index("trap notify_failure EXIT") < script.index("# 1. Движок"), "ловушка стоит до первой работы"
    assert 'log "в окне нет данных для выпуска — слот без черновика"\n    exit 0' in script


def test_say_sends_a_plain_message_and_reports_whether_telegram_took_it():
    import channel_studio as cs

    class Session:
        def __init__(self, ok):
            self.ok, self.calls = ok, []

        def post(self, url, json=None, data=None, files=None, timeout=None):
            self.calls.append(json)
            ok = self.ok

            class Response:
                def json(self):
                    return {"ok": ok, "result": {"message_id": 5}}

            return Response()

    session = Session(True)
    assert cs.say(cs.StudioBot(token="x", session=session), "Студия: сюжет не собран (код 1).")
    sent = session.calls[-1]
    assert sent["chat_id"] == cs.SHIFU_CHAT_ID and "parse_mode" not in sent and "reply_markup" not in sent
    assert not cs.say(cs.StudioBot(token="x", session=Session(False)), "текст")
    assert not cs.say(cs.StudioBot(token="x", session=session), "   ") and len(session.calls) == 1


def test_board_id_must_name_the_week_or_the_story_day(video):
    with pytest.raises(ValueError):
        digest_post.build_post(board(board_id="robbox-story-1"), video)
    with pytest.raises(ValueError):
        digest_post.build_post(board(board_id="robbox-2026-12-22"), video)


def test_story_post_is_one_per_day_and_says_what_it_is(video):
    story = dict(board(board_id="robbox-story-2026-12-22"), kind="story")
    post = digest_post.build_post(story, video)
    assert post["id"] == "s20261222"
    assert post["note"] == "сюжетный пост"
    assert digest_post.build_post(board(), video)["note"] == "дайджест недели"
    assert digest_post.problems(post) == []


def test_digest_script_pins_engine_keeps_secrets_quiet_and_goes_through_studio_post():
    script = (REPO / "scripts" / "telegram" / "studio_digest.sh").read_text(encoding="utf-8")
    assert "set -euo pipefail" in script
    assert "set -x" not in script, "трассировка вывела бы секреты"
    assert 'checkout -q --detach "$FS_REF"' in script, "движок — ровно закреплённой версии"
    assert 'channel_studio.py" post' in script, "черновик — через штатную команду студии с кнопками"
    assert "studio_digest_post.py" in script, "до отправки — проверка валидатором публикатора"
    config = json.loads((REPO / "docker" / "studio" / "feed-studio.json").read_text(encoding="utf-8"))
    assert re.fullmatch(r"[0-9a-f]{40}", config["ref"]), "ref — полный SHA коммита, не ветка"


def test_digest_and_story_are_scheduled_and_installed():
    cron = json.loads((REPO / "docker" / "studio" / "cron.json").read_text(encoding="utf-8"))
    digest_job = next(job for job in cron["jobs"] if job["script"] == "studio_digest.sh")
    assert digest_job["schedule"] == "0 7 * * 6" and digest_job["timezone"] == "UTC"
    story_job = next(job for job in cron["jobs"] if job["script"] == "studio_story.sh")
    assert story_job["schedule"] == "0 7 * * 2,4" and story_job["timezone"] == "UTC", "вт/чт за 3 ч до слота 10:00Z"
    install = (REPO / "scripts" / "telegram" / "studio_install.sh").read_text(encoding="utf-8")
    assert "studio_digest.sh" in install and "studio_story.sh" in install


def test_story_goes_through_the_same_pipeline_without_marking_a_draft_published():
    wrapper = (REPO / "scripts" / "telegram" / "studio_story.sh").read_text(encoding="utf-8")
    assert 'studio_digest.sh" story' in wrapper
    script = (REPO / "scripts" / "telegram" / "studio_digest.sh").read_text(encoding="utf-8")
    assert '--ledger "$LEDGER"' in script, "сюжет выбирается с учётом показанного"
    digest_call = script[script.index("feedstudio.cli digest"): script.index("else", script.index("feedstudio.cli digest"))]
    assert '--ledger "$LEDGER"' in digest_call and '"${MEDIA_ARGS[@]}"' in digest_call, "дайджест — на клипах, без повторов"
    assert "|| code=$?" in digest_call
    skip_at = script.index('if [ "$code" = "3" ]')
    assert script.index('feedstudio.cli "${STORY_ARGS[@]}"') < skip_at < script.index("RENDER_ARGS="), (
        "оба пустых выпуска пропускаются до рендера и без аварии крона"
    )
    post_at = script.index('channel_studio.py" post')
    dry_run_at = script.index("STUDIO_DIGEST_DRY_RUN:-0")
    assert dry_run_at < post_at
    assert "feedstudio.cli ledger add" not in script
    assert script.index("studio_feed_ledger.py") < script.index("feedstudio.cli digest")
    assert 'mktemp -d "$PERIOD_DIR/run-XXXXXXXX"' in script
    config = json.loads((REPO / "docker" / "studio" / "feed-studio.json").read_text(encoding="utf-8"))
    assert config["media"].startswith("/") and config["ledger"].endswith(".json")
