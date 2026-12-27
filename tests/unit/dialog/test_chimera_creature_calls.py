"""Звери, чей голос просят у Химеры (``knowledge.CREATURE_FORMS``, rob_box_project#5542), есть в поставке
``sound_pack/chimera/profile.json``.

Лежит здесь, как сверка названий звуков (``test_sound_aliases.py``): в сборке пакета корня репозитория и поставки нет.
"""

import json
from pathlib import Path

from rob_box_dialog import knowledge as kn

REPO = Path(__file__).resolve().parents[3]

PROFILE = REPO / "sound_pack" / "chimera" / "profile.json"


def test_every_animal_people_ask_for_is_in_the_delivery():
    """Зверя узнаёт ядро, а крики лежат в поставке: зверь без крика — отказ на ровном месте, крик без имени в ядре —
    никто его не услышит. Битбокс — не зверь, его поёт хор."""
    delivered = {call["creature"] for call in json.loads(PROFILE.read_text(encoding="utf-8"))["calls"]}
    assert delivered, "поставка пуста - тест ничего не проверяет"
    assert set(kn.CREATURE_FORMS) == delivered - {"битбокс"}
