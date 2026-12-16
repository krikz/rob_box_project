"""MiniMax-M4 - «тяжёлая» модель для мест, где скорость не важна (решение владельца 16.12.2026).

Проба 16.12 (``scripts/research/minimax_model_compat_probe.py``, ключ робота): M4 не выключает думание - на
``thinking.type="disabled"`` API отвечает 400 (2013), как M3.1-Flash; картинки понимает (3 из 3). Без этих знаний
адаптер слал бы ``disabled`` и каждый вызов уходил бы в фолбек цепочки. Голос остаётся на ``DEFAULT_MODEL`` (M3).
"""

from rob_box_llm.providers import minimax
from rob_box_llm.providers.minimax import HEAVY_MODEL, LOWEST_REASONING_EFFORT, MiniMaxProvider


def test_the_heavy_model_is_m4_and_the_voice_stays_on_m3():
    assert HEAVY_MODEL == "MiniMax-M4"
    assert MiniMaxProvider.DEFAULT_MODEL == "MiniMax-M3"


def test_m4_always_thinks_whatever_the_case_of_its_name():
    assert minimax.model_always_thinks("MiniMax-M4") and minimax.model_always_thinks("minimax-m4")
    assert not minimax.model_always_thinks("MiniMax-M3")


def test_a_voice_turn_on_m4_gets_the_lowest_depth_instead_of_disabled():
    """Намерение «без думания» на M4 - минимальная глубина, а не 400 на каждом вызове."""
    extra = minimax.apply_model_thinking(HEAVY_MODEL, {"thinking": {"type": "disabled"}})
    assert "thinking" not in extra and extra.get("reasoning_effort") == LOWEST_REASONING_EFFORT


def test_m4_takes_pictures():
    """Знание модели, по которому ``capabilities_for`` оставляет ``image_input`` (без клиента SDK)."""
    assert minimax._model_supports_vision(HEAVY_MODEL)
