"""Per-phase timeouts reach the OpenAI SDK in the SDK's own type (rob_box_project#6302, `vector` 19.12.2026).

OpenAI SDK 3 is built on ``httpx2``, and ``httpx2`` 2.18 rejects a foreign ``httpx.Timeout`` (``TypeError: Invalid
timeout: expected … httpx2.Timeout, got httpx.Timeout``). The providers build per-phase timeouts with
``httpx.Timeout`` (MiniMax ``DEFAULT_TIMEOUT``, the harness wrapper) - with such an ``httpx2`` (any fresh install, on
any Python) no MiniMax client could be constructed. ``sdk_timeout`` rebuilds the phases as ``openai.Timeout``; on an
``httpx`` SDK that is the same ``httpx.Timeout`` and nothing changes.
"""

import httpx
import openai

from rob_box_llm.providers.deepseek import DeepSeekProvider, sdk_timeout
from rob_box_llm.providers.minimax import DEFAULT_TIMEOUT, MiniMaxProvider


def _phases(timeout):
    return (timeout.connect, timeout.read, timeout.write, timeout.pool)


def test_numbers_and_none_pass_through():
    assert sdk_timeout(30.0) == 30.0 and sdk_timeout(7) == 7 and sdk_timeout(None) is None


def test_a_per_phase_timeout_becomes_the_sdk_type_with_the_same_phases():
    converted = sdk_timeout(httpx.Timeout(connect=5.0, read=20.0, write=10.0, pool=4.0))
    assert isinstance(converted, openai.Timeout)
    assert _phases(converted) == (5.0, 20.0, 10.0, 4.0)


def test_the_sdk_type_is_left_as_it_is():
    own = openai.Timeout(connect=1.0, read=2.0, write=3.0, pool=4.0)
    assert sdk_timeout(own) is own


def test_the_minimax_client_is_built_with_its_per_phase_default():
    """The construction that failed on an ``httpx2`` SDK: ``MiniMaxProvider(api_key=…)`` with ``DEFAULT_TIMEOUT``."""
    provider = MiniMaxProvider(api_key="sk-test")
    assert isinstance(provider._client.timeout, openai.Timeout)
    assert _phases(provider._client.timeout) == _phases(DEFAULT_TIMEOUT)


def test_a_caller_given_httpx_timeout_is_accepted_by_deepseek_too():
    provider = DeepSeekProvider(api_key="sk-test", timeout=httpx.Timeout(connect=3.0, read=9.0, write=9.0, pool=3.0))
    assert _phases(provider._client.timeout) == (3.0, 9.0, 9.0, 3.0)
