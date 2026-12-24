"""Хост Химеры отказывает честно, пока движок не тот или неполон (карточка #5205, ADR-0175 §2.1).

Текста песни здесь нет: проверяется только бинарь, пин и словарь.
"""

import pytest

from rob_box_mcp_tools.chimera_host.invoke import PINNED_SHA, ChimeraHost

WHOLE = {"chimera": "binary", "SOURCE_SHA": f"{PINNED_SHA}\n", "data/cmudict.txt.gz": "dict"}


@pytest.mark.parametrize("change, refusal", [
    ({}, ""),
    ({"chimera": None}, "missing_binary"),
    ({"SOURCE_SHA": "deadbeef\n"}, "sha_mismatch"),
    ({"SOURCE_SHA": None}, "sha_mismatch"),
    ({"data/cmudict.txt.gz": None}, "missing_data"),
])
def test_only_the_whole_pinned_engine_is_accepted(tmp_path, change, refusal):
    for name, content in {**WHOLE, **change}.items():
        if content is not None:
            path = tmp_path / name
            path.parent.mkdir(exist_ok=True)
            path.write_text(content, encoding="utf-8")
    host = ChimeraHost(str(tmp_path))
    assert host.refusal() == refusal
    assert host.binary_path() == str(tmp_path / "chimera")
