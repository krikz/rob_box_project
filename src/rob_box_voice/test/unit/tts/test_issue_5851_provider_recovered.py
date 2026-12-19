"""#5851 - конец окна «провайдер мёртв» объявляется в ``/voice/tts/provider_state``.

Робот 15.12.2026 после выкатки №3: холодный первый поток MiniMax не уложился в 4 с (#5749), MiniMax помечен мёртвым
на 30 с, ``provider_state`` объявил ``yandex``. Окно кончилось в 07:55:54, но объявления не было: в 08:30:59 снимок
хода видел ``yandex / anton``, и робот ответил «Говорю голосом Антон, через Яндекс.» - голосом MiniMax.
Здесь: сторож объявляет возврат ровно один раз, а ухудшение, смену цепочки и тишину не трогает.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice.core import provider_recovery  # noqa: E402
from rob_box_voice.core.provider_recovery import (  # noqa: E402
    PERIOD_S,
    PROVIDER_RECOVERED,
    RecoveryWatch,
    attach_recovery_watch,
    recovered,
)
from rob_box_voice.tts_node import TTSNode  # noqa: E402

CHAIN = ["minimax", "yandex", "silero"]
OWNER_CHOICE = {"provider": "minimax", "requested": "Весельчак", "applied": "English_Jovialman"}


class _Node(SimpleNamespace):
    """То, что читает сторож: цепочка, кэш «мёртвых», объявление; первый живой - как ``TTSNode._effective_provider``."""

    def __init__(self, chain=None, dead=(), state=None):
        super().__init__(
            provider_chain=list(chain or CHAIN),
            dead=set(dead),
            _publish_provider_state=MagicMock(),
            _voice_owner=SimpleNamespace(state=dict(OWNER_CHOICE if state is None else state)),
            create_timer=MagicMock(),
            get_logger=MagicMock(),
        )

    def _effective_provider(self):
        alive = [name for name in self.provider_chain if name not in self.dead]
        return alive[0] if alive else self.provider_chain[-1]


def _announced(node):
    return [(c.args, c.kwargs) for c in node._publish_provider_state.call_args_list]


# -- сторож ----------------------------------------------------------------------------------------------------------


def test_nothing_changed_nothing_announced():
    node = _Node()
    watch = RecoveryWatch(node)
    assert [watch.tick() for _ in range(5)] == [None] * 5
    assert _announced(node) == []


def test_window_end_after_dead_mark_is_announced_once_with_the_owner_voice():
    node = _Node()
    watch = RecoveryWatch(node)
    node.dead.add("minimax")  # отметка: «помечен мёртвым на 30s» (её объявляет сам _mark_provider_dead)
    assert watch.tick() is None
    node.dead.discard("minimax")  # окно кончилось
    assert watch.tick() == "minimax"
    assert watch.tick() is None
    assert _announced(node) == [((PROVIDER_RECOVERED,), {"provider": "minimax", "voice": "English_Jovialman"})]


def test_degrade_is_not_announced_by_the_watch():
    node = _Node()
    watch = RecoveryWatch(node)
    node.dead.update({"minimax", "yandex"})
    assert watch.tick() is None
    assert _announced(node) == []


def test_recovery_in_two_steps_is_announced_at_each_step():
    node = _Node(dead={"minimax", "yandex"})
    watch = RecoveryWatch(node)
    node.dead.discard("yandex")
    assert watch.tick() == "yandex"
    node.dead.discard("minimax")
    assert watch.tick() == "minimax"
    assert [kwargs["provider"] for _, kwargs in _announced(node)] == ["yandex", "minimax"]


def test_voice_of_a_provider_without_owner_choice_is_its_default():
    node = _Node(dead={"minimax", "yandex"})
    watch = RecoveryWatch(node)
    node.dead.discard("yandex")
    watch.tick()
    assert _announced(node)[0][1] == {"provider": "yandex", "voice": "anton"}


def test_chain_change_by_choice_is_not_a_recovery():
    """Выбор провайдера или голоса меняет цепочку и объявляет себя сам (set_provider, voice_changed)."""
    node = _Node()
    watch = RecoveryWatch(node)
    node.provider_chain = ["yandex", "minimax", "silero"]
    assert watch.tick() is None
    node.provider_chain = list(CHAIN)
    assert watch.tick() is None
    assert _announced(node) == []


def test_offline_choice_silero_alone_never_announces():
    node = _Node(chain=["silero"])
    watch = RecoveryWatch(node)
    assert [watch.tick() for _ in range(3)] == [None] * 3
    assert _announced(node) == []


@pytest.mark.parametrize(
    "before,now,expected",
    [
        ("yandex", "minimax", True),
        ("silero", "yandex", True),
        ("minimax", "yandex", False),
        ("minimax", "minimax", False),
        (None, "minimax", False),
        ("yandex", None, False),
        ("chimera", "minimax", False),
    ],
)
def test_recovered_means_earlier_in_the_same_chain(before, now, expected):
    assert recovered(tuple(CHAIN), before, now) is expected


# -- узел: таймер и объявление ---------------------------------------------------------------------------------------


def test_attach_puts_the_watch_on_a_node_timer():
    node = _Node()
    watch = attach_recovery_watch(node)
    period, callback = node.create_timer.call_args.args
    assert period == PERIOD_S == 2.0
    node.dead.add("minimax")
    callback()
    node.dead.discard("minimax")
    callback()
    assert isinstance(watch, RecoveryWatch)
    assert [kwargs["provider"] for _, kwargs in _announced(node)] == ["minimax"]


def test_watch_error_is_logged_not_raised():
    node = _Node()
    attach_recovery_watch(node)
    callback = node.create_timer.call_args.args[1]
    node._effective_provider = MagicMock(side_effect=RuntimeError("реестр недоступен"))
    callback()
    assert "5851" in node.get_logger.return_value.warning.call_args.args[0]


def test_announcement_payload_names_the_robot_voice():
    """Через настоящий ``TTSNode._publish_provider_state``: провайдер, голос робота и причина."""
    node = SimpleNamespace(
        provider_state_pub=MagicMock(),
        get_logger=MagicMock(),
        _effective_provider=lambda: "yandex",
        _provider_dead_until={},
        _persist_provider_state=MagicMock(),
        _publish_voices_catalog=MagicMock(),
        _voice_owner=SimpleNamespace(state=dict(OWNER_CHOICE)),
    )
    TTSNode._publish_provider_state(node, PROVIDER_RECOVERED, provider="minimax", voice="English_Jovialman")
    payload = json.loads(node.provider_state_pub.publish.call_args.args[0].data)
    assert (payload["provider"], payload["reason"]) == ("minimax", "provider_recovered")
    assert payload["voice"] == payload["robot_voice"] == "English_Jovialman"


def test_tts_node_attaches_the_watch_after_the_startup_announcement():
    source = Path(sys.modules[TTSNode.__module__].__file__).read_text(encoding="utf-8")
    startup = source.index('self._publish_provider_state("startup"')
    attach = source.index("self._recovery_watch = attach_recovery_watch(self)")
    assert startup < attach
    assert re.search(r"^from \.core\.provider_recovery import attach_recovery_watch$", source, re.M)
    assert provider_recovery.__name__.endswith("core.provider_recovery")
