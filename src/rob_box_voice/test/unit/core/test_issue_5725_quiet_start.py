"""#5725: отметка тихого старта — когда она жива и когда нет (``core/quiet_start``).

Пример отметки взят из карточки #5725 дословно (сторона выкатки, 14.12.2026): его пишет выкатка, читает узел.
Что узел при живой отметке делает — в ``unit/node/test_dialog_v2_parity.py``.
"""

from __future__ import annotations

import json

import pytest

from rob_box_voice.core import quiet_start as qs

BOOT = "b2cecf69-226e-4ab5-b287-254441f76064"
UNTIL = 1797251400  # 2026-12-14T12:30:00Z
EXAMPLE = {
    "until_epoch": UNTIL,
    "boot_id": BOOT,
    "until_utc": "2026-12-14T12:30:00Z",
    "set_at_utc": "2026-12-14T12:10:00Z",
    "set_by": "vector2",
    "reason": "созвон владельца",
    "run_id": "49168745207",
}
SET_AT = UNTIL - 20 * 60  # момент записи отметки из примера


def _mark(**changes):
    return json.dumps({**EXAMPLE, **changes}, ensure_ascii=False)


def _without(key):
    return json.dumps({name: value for name, value in EXAMPLE.items() if name != key}, ensure_ascii=False)


# -- правило ----------------------------------------------------------------------------------------------------

def test_example_mark_from_the_card_is_alive_until_its_deadline():
    mark = qs.judge(_mark(), SET_AT, BOOT)
    assert mark.quiet and mark.why == ""
    assert (mark.until_epoch, mark.set_by, mark.reason) == (UNTIL, "vector2", "созвон владельца")


def test_mark_dies_exactly_at_the_deadline():
    assert qs.judge(_mark(), UNTIL - 0.001, BOOT).quiet
    over = qs.judge(_mark(), UNTIL, BOOT)
    assert not over.quiet and over.why == "срок вышел в 2026-12-14T12:30:00Z"


def test_reboot_of_the_board_kills_the_mark_whatever_the_clock_says():
    # #5349: после холодного старта часы могут стоять раньше срока — отметку гасит номер загрузки.
    other_boot = qs.judge(_mark(), SET_AT, "0f0f0f0f-0000-4000-8000-000000000000")
    assert not other_boot.quiet and "другой загрузке" in other_boot.why


def test_unknown_boot_of_the_board_is_not_a_reason_to_be_silent():
    unknown = qs.judge(_mark(), SET_AT, "")
    assert not unknown.quiet and "неизвестна" in unknown.why


def test_boot_id_is_compared_without_the_line_break_of_the_proc_file():
    assert qs.judge(_mark(boot_id=BOOT + "\n"), SET_AT, BOOT).quiet


@pytest.mark.parametrize(
    "raw,why",
    [
        ("", "не JSON"),
        ("{", "не JSON"),
        ("[" * 100_000, "не JSON"),
        ("[]", "не объект JSON"),
        ('"quiet"', "не объект JSON"),
        ("null", "не объект JSON"),
        (_without("until_epoch"), "нет поля until_epoch"),
        (_without("boot_id"), "нет поля boot_id"),
        (_mark(until_epoch=str(UNTIL)), "until_epoch не число"),
        (_mark(until_epoch=True), "until_epoch не число"),
        (_mark(until_epoch=None), "until_epoch не число"),
        (_mark(until_epoch=float("nan")), "until_epoch не число"),
        (_mark(boot_id=5), "boot_id не строка или пуст"),
        (_mark(boot_id="  "), "boot_id не строка или пуст"),
    ],
    ids=["empty", "cut", "nested", "list", "string", "null", "no_until", "no_boot", "until_text", "until_true",
         "until_null", "until_nan", "boot_number", "boot_blank"],
)
def test_broken_mark_is_no_mark_and_says_why(raw, why):
    mark = qs.judge(raw, SET_AT, BOOT)
    assert not mark.quiet and mark.why == why


def test_deadline_further_than_a_day_is_a_writer_error_not_a_mark():
    assert qs.judge(_mark(until_epoch=SET_AT + qs.MAX_AHEAD_S), SET_AT, BOOT).quiet
    far = qs.judge(_mark(until_epoch=SET_AT + qs.MAX_AHEAD_S + 1), SET_AT, BOOT)
    assert not far.quiet and far.why.startswith("срок дальше суток")


@pytest.mark.parametrize("until", ["1e400", "-1e400", "1" + "0" * 400, "-1e30"],
                         ids=["inf", "minus_inf", "huge_int", "before_calendar"])
def test_absurd_deadline_does_not_crash_the_start(until):
    raw = _mark().replace(str(UNTIL), until, 1)
    assert json.loads(raw)["until_epoch"] != UNTIL  # подмена попала в срок, а не мимо
    mark = qs.judge(raw, SET_AT, BOOT)
    assert not mark.quiet and mark.why


def test_author_and_reason_go_to_the_log_as_one_short_line():
    mark = qs.judge(_mark(set_by=["vector2"], reason="созвон\nвладельца " + "очень " * 40), SET_AT, BOOT)
    assert mark.quiet and mark.set_by == ""
    assert "\n" not in mark.reason and len(mark.reason) == 80 and mark.reason.startswith("созвон владельца очень")


# -- чтение файлов ----------------------------------------------------------------------------------------------

@pytest.fixture()
def files(tmp_path):
    mark, boot = tmp_path / "quiet_start.json", tmp_path / "boot_id"
    mark.write_text(_mark(), encoding="utf-8")
    boot.write_text(BOOT + "\n", encoding="ascii")
    return mark, boot


def _read(mark, boot, now=SET_AT):
    return qs.read(str(mark), boot_id_path=str(boot), clock=lambda: now)


def test_read_takes_the_mark_and_the_boot_of_the_board_from_files(files):
    mark, boot = files
    assert _read(mark, boot).quiet
    assert not _read(mark, boot, now=UNTIL).quiet
    boot.write_text("another-boot\n", encoding="ascii")
    assert not _read(mark, boot).quiet


def test_no_file_is_the_usual_case_without_a_reason(files, tmp_path):
    _mark_file, boot = files
    assert qs.read(str(tmp_path / "absent.json"), boot_id_path=str(boot)) is qs.NO_MARK
    assert qs.NO_MARK.quiet is False and qs.NO_MARK.why == ""


def test_mark_with_byte_order_mark_is_still_a_mark(files):
    mark, boot = files
    mark.write_bytes(b"\xef\xbb\xbf" + _mark().encode("utf-8"))
    assert _read(mark, boot).quiet


@pytest.mark.parametrize("spoil", ["directory", "not_utf8"])
def test_unreadable_mark_is_no_mark_and_says_why(files, spoil):
    mark, boot = files
    mark.unlink()
    if spoil == "directory":
        mark.mkdir()
    else:
        mark.write_bytes(b"\xff\xfe\x00{")
    got = _read(mark, boot)
    assert not got.quiet and got.why.startswith("файл не читается")


def test_missing_boot_file_is_an_unknown_boot(files, tmp_path):
    mark, _boot = files
    got = _read(mark, tmp_path / "no_boot_id")
    assert not got.quiet and "неизвестна" in got.why


def test_default_paths_are_looked_up_at_the_moment_of_reading(files, monkeypatch):
    # Узел зовёт read() без аргументов: путь отметки — договор с выкаткой, а не параметр узла.
    assert qs.MARK_FILE == "/data/quiet_start.json"
    mark, boot = files
    monkeypatch.setattr(qs, "MARK_FILE", str(mark))
    monkeypatch.setattr(qs, "BOOT_ID_FILE", str(boot))
    assert qs.read(clock=lambda: SET_AT).quiet


# -- строка журнала -----------------------------------------------------------------------------------------------

def test_log_line_carries_the_key_the_deploy_looks_for():
    alive = qs.describe(qs.judge(_mark(), SET_AT, BOOT))
    assert alive == "quiet_start=on до 2026-12-14T12:30:00Z, поставил: vector2, причина: созвон владельца"
    expired = qs.describe(qs.judge(_mark(), UNTIL + 5, BOOT))
    assert expired == "quiet_start=off (срок вышел в 2026-12-14T12:30:00Z)"
    assert qs.LOG_KEY == "quiet_start"


def test_log_line_of_a_mark_without_author_and_reason():
    bare = qs.judge(json.dumps({"until_epoch": UNTIL, "boot_id": BOOT}), SET_AT, BOOT)
    assert qs.describe(bare) == "quiet_start=on до 2026-12-14T12:30:00Z, поставил: не указано кем"
