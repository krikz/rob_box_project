"""Звери поставки ``sound_pack/chimera/profile.json`` известны ядру (``knowledge.CREATURE_FORMS``, #5542).

Лежит здесь, как сверка названий звуков (``test_sound_aliases.py``): в сборке пакета корня репозитория и поставки нет.
"""

import json
from pathlib import Path

from rob_box_dialog import knowledge as kn

REPO = Path(__file__).resolve().parents[3]

PROFILE = REPO / "sound_pack" / "chimera" / "profile.json"


def test_every_cry_of_the_delivery_has_a_name_in_the_core():
    """Крик без имени в ядре — никто его не услышит. Обратное — зверь в ядре без крика — смотрит
    ``rob_box_mcp_tools/test/test_chimera_cries.py``: его гоняет только робот, на ядре своего пина. Этот файл идёт и в
    CI ядра, а новый зверь приходит туда раньше, чем записи — в поставку."""
    delivered = {call["creature"] for call in json.loads(PROFILE.read_text(encoding="utf-8"))["calls"]}
    assert delivered, "поставка пуста - тест ничего не проверяет"
    assert delivered <= set(kn.CREATURE_FORMS)
