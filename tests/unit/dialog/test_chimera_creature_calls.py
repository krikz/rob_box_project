"""Существа Химеры и их вызовы (``knowledge.CREATURE_CALLS``, rob_box_project#5542) сверены с поставкой
``sound_pack/chimera/profile.json``.

Лежит здесь, как сверка названий звуков (``test_sound_aliases.py``): в сборке пакета корня репозитория и поставки нет.
"""

import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "rob_box_dialog"))

from rob_box_dialog import knowledge as kn  # noqa: E402

PROFILE = REPO / "sound_pack" / "chimera" / "profile.json"


def test_creature_calls_match_the_chimera_delivery():
    """Форма хода ``creature`` оставляет в перечнях тула существо и его вызовы из таблицы: существо или вызов,
    которых в поставке нет, тул отвергнет; новое существо поставки без строки в таблице — красный тест."""
    delivered = {}
    for call in json.loads(PROFILE.read_text(encoding="utf-8"))["calls"]:
        delivered.setdefault(call["creature"], set()).add(call["call"])
    assert delivered, "поставка пуста - тест ничего не проверяет"
    assert kn.BEATBOX_CREATURE in delivered  # у битбокса своя форма хода, в таблице существ его нет
    del delivered[kn.BEATBOX_CREATURE]
    assert {creature: set(calls) for creature, calls in kn.CREATURE_CALLS.items()} == delivered
    assert set(kn.CREATURE_FORMS) == set(delivered)
