"""«Не надо музыку» — просьба о файле, а не отказ от поста (разбор 20.12).

Заявка на пост по файлу закрывается словами «не надо», «отмена». Но владелец о присланном ролике пишет и так: «звук
оставь», «без музыки», «не надо музыку». Такие слова — описание и просьба, пост по ним собирается. Сеть не нужна.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_file_post as file_post  # noqa: E402


def test_short_refusals_close_the_request():
    for note in ("не надо", "Отмена", "не надо, передумал", "забей", "Не нужно."):
        assert file_post.cancels(note), note


def test_requests_about_the_file_and_long_phrases_are_not_refusals():
    for note in (
        "не надо музыку",
        "звук не нужен",
        "не нужно накладывать трек",
        "без подписи не надо",
        "это демо, не надо его обрезать",
        "робот поёт, а потом передумал и сказал привет",
    ):
        assert not file_post.cancels(note), note
