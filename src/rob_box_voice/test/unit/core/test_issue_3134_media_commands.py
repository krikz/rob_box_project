"""Issue #3134 — закрытая грамматика медиакоманд (:mod:`rob_box_voice.core.media_command_grammar`).

Какая реплика — команда целиком, а какая — нет: стоп, диджей-сет, заказ «какой-нибудь» музыки. Без ROS.
"""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import (
    MediaIntent,
    is_music_stop_command,
    parse_media_command,
)


@pytest.mark.parametrize(
    ("text", "intent"),
    [
        ("выключи музыку", MediaIntent.STOP),
        ("стоп диджей", MediaIntent.STOP),
        ("хватит диджеить", MediaIntent.STOP),
        ("выключи режим диджея", MediaIntent.STOP),
        ("останови трек пожалуйста", MediaIntent.STOP),
        ("ты диджей Снупдог, давай сет", MediaIntent.DJ),
        ("запусти диджей-сет", MediaIntent.DJ),
    ],
)
def test_grammar_closed_commands(text: str, intent: MediaIntent) -> None:
    cmd = parse_media_command(text)
    assert cmd.intent is intent
    assert cmd.closed is True


@pytest.mark.parametrize(
    "text",
    [
        "",
        "сыграй в пещере горного короля погромче",  # заказ трека
        "расскажи анекдот погромче",  # не про музыку
        "говори громче",  # голос робота — set_volume, решает LLM
        "говори потише",
        "слишком громко",  # направление неясно
        "не так громко",
        "стоп",  # движение (command-гейт), не музыка
        "замолчи",
        "тормозни шарманку",
        "выключи музыку и включи Oakenfold",  # не закрытый стоп
        "стоп диджей блядь",
        "ты диджей?",
        "кто такой диджей",
        "у тебя сейчас играет музыка?",
    ],
)
def test_grammar_not_closed_command(text: str) -> None:
    assert parse_media_command(text).intent is MediaIntent.NONE


@pytest.mark.parametrize("text", ["сыграй трек", "включи музыку"])
def test_generic_music_request_goes_to_request_music(text: str) -> None:
    """ADR-0149 PR-6: родовой заказ — ``REQUEST_MUSIC`` → ``request_music`` движка v2."""
    assert parse_media_command(text).intent is MediaIntent.REQUEST_MUSIC


def test_volume_is_not_media_grammar_any_more() -> None:
    """ADR-0150 PR-6: громкость (и её канал по снимку) — Tier-1 ``rob_box_dialog.grammar``, медиа-грамматика её не
    разбирает: одна реализация (корпус — ``test_grammar.py`` ядра, krikz/rob_box_dialog_core)."""
    assert not any(i.value.startswith("volume") for i in MediaIntent)


@pytest.mark.parametrize(
    ("text", "persona", "closed"),
    [
        ("ты диджей Снупдог, давай сет", "диджей Снупдог", True),
        # STT без запятых: «давай сет» — не часть имени.
        ("ты диджей Снупдог давай сет", "диджей Снупдог", True),
        # «у нас сегодня …» — тема словами реплики: её выделяет dj_set из heard_text (07.10), не грамматика.
        ("[TG] Ты диджей Снупдог и у нас сегодня вечеринка ганкста в чорном квартале", "диджей Снупдог", True),
        ("стань диджеем", "", True),
        ("Ты диджей PAUL OAKENFOLD, сыграй Still Dre и Next Episode на 10 минут", "диджей PAUL OAKENFOLD", False),
    ],
)
def test_dj_grammar(text: str, persona: str, closed: bool) -> None:
    cmd = parse_media_command(text)
    assert cmd.intent is MediaIntent.DJ
    assert (cmd.persona, cmd.set_theme, cmd.closed) == (persona, "", closed)


def test_wide_stop_detector_still_catches_mixed_phrases() -> None:
    # Стоп внутри реплики с другими просьбами: ``parse_media_command`` такую реплику командой не считает.
    assert is_music_stop_command("выключи музыку и включи Oakenfold")
    assert is_music_stop_command("стоп диджей блядь")
    assert not is_music_stop_command("для робота-диджея")
