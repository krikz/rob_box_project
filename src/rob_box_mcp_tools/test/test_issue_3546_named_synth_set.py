"""#3546: «лоуфай сет на синтезаторе» отклонялся ``music_source``, хотя путь каждого трека - синтез.

Живой сеанс 11.12.2026 (Sound Pi, 17:02Z): «Робот, включи диджей сет в стиле лоуфай на тему Моцарт на синтезаторе» -
у всех десяти треков ``synth:synthwave`` (названный синт играет любой жанр ближайшим стилем, вилка Шифу 27.10,
``source.synth_key``), а сет отказал: запас синтезом (``SetRoutes.synth_style``) смотрел только годность жанра лоуфай
и не находил стиля - ``generated_set`` шёл в отказ генерации.
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools.engine.engine_tools import synth_instead
from rob_box_music.source import SYNTH

from .test_adr0158_pr8_gen_set import Kie, _dj, _lib

pytestmark = pytest.mark.unit

PHRASE = "Робот, включи диджей сет в стиле лоуфай на тему патриотический на синтезаторе"


def test_named_synth_lofi_set_routes_are_synth_and_fallback_takes_their_style(tmp_path):
    """План сета: все треки - синтез ближайшим стилем; запас берёт этот стиль, а не отказ."""
    dj = _dj(_lib(tmp_path), Kie())
    plan = dj.gen_sets.plan("патриотический", "lofi", PHRASE, 4)
    styles = {r.style for r in plan.routes}
    assert {r.kind for r in plan.routes} == {SYNTH} and len(styles) == 1, [r.id for r in plan.routes]
    assert plan.synth_style() == styles.pop()
    fallback = synth_instead(plan, "club", "lofi", False)
    assert fallback is not None and fallback.style == plan.synth_style()


def test_named_synth_lofi_set_starts_instead_of_music_source(tmp_path):
    """Тот же ход целиком: ``dj_set`` играет сет синтезом, а не «Не получилось включить музыку.»."""
    dj = _dj(_lib(tmp_path), Kie())
    out = dj.execute(action="start", theme="патриотический", style="lofi", heard_text=PHRASE)
    assert out.success, out.error
    assert (out.data or {}).get("reason") != "music_source"
