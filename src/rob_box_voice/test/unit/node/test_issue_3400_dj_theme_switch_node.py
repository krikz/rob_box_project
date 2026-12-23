"""Issue #3400 — «давай тему X» посреди DJ-сета: грамматика отличает смену темы (``themed``) от заказа по имени."""

from __future__ import annotations

from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command


def test_grammar_keeps_theme_marker():
    for phrase in ("Робот, давай тему терминатора", "Робот, включи тему терминатора",
                   "Робот, поставь на тему терминатора"):
        cmd = parse_media_command(phrase)
        assert (cmd.intent, cmd.name, cmd.themed) == (MediaIntent.PLAY_NAMED, "терминатора", True), phrase
    plain = parse_media_command("Робот, поставь терминатора")
    assert (plain.name, plain.themed) == ("терминатора", False)
    assert parse_media_command("Робот, включи тему").themed is False
