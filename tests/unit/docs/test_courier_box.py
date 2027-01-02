"""Ящик курьера: ножки платы в описании проводов и в прошивке одни и те же, а проверка в эмуляторе гоняет ту же логику."""

import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
WIRING = (REPO / "docs/architecture/cad/payload/box/README.md").read_text(encoding="utf-8")
FIRMWARE = REPO / "firmware/courier-box"
BOARD, EMULATOR, LOGIC = ((FIRMWARE / name).read_text(encoding="utf-8") for name in ("box.yaml", "emulator.yaml", "logic.yaml"))


@pytest.mark.parametrize("wire, code", [
    (r"`DT` — IO(\d+)", r"dout_pin: GPIO(\d+)"),
    (r"`SCK` — IO(\d+)", r"clk_pin: GPIO(\d+)"),
    (r"\| ключ замка[^|]*\| IO(\d+)", r"id: latch\n    pin: GPIO(\d+)"),
    (r"\| контакт замка[^|]*\| IO(\d+)", r"id: contact\n(?:    .*\n)*?      number: GPIO(\d+)"),
    (r"\| лента \| IO(\d+)", r"id: slit\n(?:    .*\n)*?    pin: GPIO(\d+)"),
])
def test_the_wire_goes_to_the_pin_of_the_firmware(wire, code):
    assert re.search(wire, WIRING).group(1) == re.search(code, BOARD).group(1)


@pytest.mark.parametrize("part", ["raw", "contact", "latch", "slit"])
def test_the_board_and_the_emulator_give_the_logic_what_it_uses(part):
    assert re.search(rf"\b{part}\b", LOGIC)
    assert all(re.search(rf"id: {part}\n", text) for text in (BOARD, EMULATOR))
    assert all("logic: !include logic.yaml" in text for text in (BOARD, EMULATOR))


def test_the_colours_of_the_slit_have_their_light():
    moods = re.search(r"options: \[(.*)\]", LOGIC).group(1).replace('"', "").split(", ")
    for text in (BOARD, EMULATOR):
        assert set(re.findall(r"          name: (\w+)\n", text)) == set(moods) - {"off"}
