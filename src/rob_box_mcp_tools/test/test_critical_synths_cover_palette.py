"""Every synth the engine can pick must be one the robot can re-send.

Live 30.08: the robot played a beat with no melody. The model had picked
``supersawlead`` for the lead, scsynth did not hold that SynthDef, ``/s_new``
was rejected, and the layer was silently absent — drums, bass and pad played
on, so the track sounded merely "wrong" rather than broken.

A live probe of scsynth found 15 advertised synths missing. Nine of them —
arpy, pianovel, cs80lead, supersawlead, dirt, moogbass, strangerpulsepad,
rave, donk — were in neither the startup preload nor ``CRITICAL_SYNTHS``,
the list ``_verify_and_resend_synthdefs`` uses to repair the server at play
time. Synths that WERE on that list got re-sent and worked, so the repair
mechanism was fine; its coverage was the hole.

The palette therefore has to stay a subset of what we can repair. This is
the third copy of a synth-name list in the tree, and the second time drift
between copies has silenced the robot, so it is pinned here.
"""
from __future__ import annotations

import ast
import re
from pathlib import Path

import pytest


def _repo_root(start: Path) -> Path:
    for parent in [start, *start.parents]:
        if (parent / "src").is_dir() and (parent / "docker").is_dir():
            return parent
    raise RuntimeError("repo root not found")


REPO_ROOT = _repo_root(Path(__file__).resolve())
MUSIC_PY = (
    REPO_ROOT / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "engine" / "renardo_runtime.py"
)
FOXDOT_INIT = REPO_ROOT / "docker" / "sound" / "voice_assistant" / "foxdot_init.sc"


def _critical_synths() -> tuple:
    """Read CRITICAL_SYNTHS out of engine/renardo_runtime.py without importing the package.

    ``rob_box_mcp_tools.tools`` pulls in rclpy through its ``__init__``, which
    is not available off-robot; the constant itself is a plain literal, so the
    AST is enough and this test stays runnable anywhere.
    """
    tree = ast.parse(MUSIC_PY.read_text(encoding="utf-8"))
    for node in tree.body:
        targets = (
            [node.target] if isinstance(node, ast.AnnAssign) else
            getattr(node, "targets", [])
        )
        for target in targets:
            if isinstance(target, ast.Name) and target.id == "CRITICAL_SYNTHS":
                return tuple(ast.literal_eval(node.value))
    raise AssertionError("CRITICAL_SYNTHS not found at module level in renardo_runtime.py")


CRITICAL_SYNTHS = _critical_synths()


def _advertised_palette() -> set[str]:
    """Синты, которые движок v2 может поставить в трек (ADR-0149).

    До PR-13 палитру читали из текста промпта: синт выбирала модель. Теперь
    его выбирает код из ``rob_box_music.knowledge.SYNTH_PALETTE`` — это и есть
    единственный список, который обязан покрываться досылкой.
    """
    from rob_box_music.knowledge import PLAY_SYNTH, SYNTH_PALETTE

    names = {synth for pool in SYNTH_PALETTE.values() for synth in pool}
    return names - {PLAY_SYNTH}


def _preloaded() -> set[str]:
    """Имена, которые ``foxdot_init.sc`` грузит на старте с подтверждением сервера."""
    content = FOXDOT_INIT.read_text(encoding="utf-8")
    names: set[str] = set()
    for var in ("startupSynths", "customSynths"):
        block = re.search(r"var " + var + r" = \[(.*?)\];", content, re.S)
        assert block, var + " не найден в foxdot_init.sc"
        names |= set(re.findall(r'"([^"]+)"', block.group(1)))
    return names


def test_the_palette_is_not_empty() -> None:
    """Пустая палитра прошла бы все проверки ниже."""
    palette = _advertised_palette()
    assert len(palette) >= 5, f"palette looks truncated: {sorted(palette)}"


@pytest.mark.parametrize("synth", sorted(_advertised_palette()))
def test_every_advertised_synth_can_be_resent(synth: str) -> None:
    assert synth in CRITICAL_SYNTHS, (
        f"{synth!r} стоит в палитре движка, но его нет в CRITICAL_SYNTHS — "
        "если scsynth его потеряет, досылка не сработает и слой замолчит"
    )


@pytest.mark.parametrize("synth", sorted(_advertised_palette()))
def test_every_advertised_synth_is_preloaded(synth: str) -> None:
    """Живой отказ 23.12: ``rhodes`` был в CRITICAL_SYNTHS и отвечал на пробу, но не в прелоаде. Палитра сервера
    (``RenardoRuntime.known_synth_names``) верит только подтверждению прелоада, и трек получал ``unknown_synth``."""
    assert synth in _preloaded(), (
        f"{synth!r} стоит в палитре движка, но его нет в startupSynths (foxdot_init.sc) — трек с ним получит отказ"
    )


@pytest.mark.parametrize(
    "synth",
    ["arpy", "pianovel", "cs80lead", "supersawlead", "dirt", "moogbass",
     "strangerpulsepad", "rave", "donk"],
)
def test_synths_missing_from_the_live_server_are_covered(synth: str) -> None:
    """The nine confirmed absent on the robot on 30.08."""
    assert synth in CRITICAL_SYNTHS


def test_no_duplicates() -> None:
    dupes = {n for n in CRITICAL_SYNTHS if list(CRITICAL_SYNTHS).count(n) > 1}
    assert not dupes, f"дубли в CRITICAL_SYNTHS: {sorted(dupes)}"
