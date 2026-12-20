"""Очередь воспроизведения tts_node: слот, освобождённый не в свою очередь, не запирает остальные реплики.

Реплики получают номера в порядке приёма и играются по номерам. До правки освобождение слота просто прибавляло
единицу к «номеру, которому можно играть». Две дороги ломали счёт:

* реплика с большим номером отвергнута ещё до своей очереди (пустой текст, отказ синтеза, модель Silero ещё
  грузится), пока реплика с меньшим номером синтезируется: счётчик уходил мимо меньшего номера, и та ждала ворота
  вечно, а за ней все следующие;
* слот освобождён дважды (``finally`` после воспроизведения и общий обработчик ошибки следом): счётчик
  перескакивал номер следующей реплики.

В обоих случаях оба потока синтеза вставали у ворот, и робот молчал до перезапуска узла. Проба хода диалога на
образе Lyrical, 19.12.2026: после отказа двух служебных фраз приветствие синтезировано, но не прозвучало,
третья реплика не дошла и до синтеза.

Тесты зовут настоящие ``_submit_synthesis``, ``_sap_wait_fifo_and_dialogue``, ``_release_play_seq`` и
``_sap_handle_synthesis_error``; ROS не поднимается. Последний тест гонит тот же случай целиком: настоящие владелец
речи, пул синтеза и ``_synthesize_and_play``, подменены только провайдер и динамик.
"""
from __future__ import annotations

import sys
import threading
import time
from pathlib import Path
from unittest.mock import MagicMock

import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from test.unit.tts.test_commit_not_behind_presynth import _Node as _PipelineNode  # noqa: E402
from test.unit.tts.test_commit_not_behind_presynth import _say, _wait  # noqa: E402

from rob_box_voice.tts_node import TTSNode  # noqa: E402

GATE_WAIT_S = 2.0
#: Текст реплики, на которой подменный провайдер отказывает сразу (как Silero, пока модель грузит другой поток).
FAILING_TEXT = "У minimax (озвучка) ошибка. Переключаюсь на silero."


class _BareNode(TTSNode):
    """``TTSNode`` без тяжёлого ``__init__``: только очередь воспроизведения и то, что трогают её пути."""

    def __init__(self) -> None:  # noqa: D401 - заглушка теста, super().__init__ не зовём
        self._play_seq_counter = 0
        self._next_play_seq = 1
        self._play_order_cond = threading.Condition()
        self._pending_seqs = {}
        self._play_active_seq = None
        self._active_batch_id = None
        self._synthesis_executor_shutdown = False
        self._synthesis_in_flight = 0
        self._synthesis_executor = MagicMock()
        self._synthesis_slots = MagicMock()
        self._synthesis_slots.acquire.return_value = True
        self._publish_tts_finished = MagicMock()
        self.get_logger = MagicMock(return_value=MagicMock())


@pytest.fixture
def node() -> _BareNode:
    return _BareNode()


def _submit(node: _BareNode, speech_id: str, priority: str | None = None) -> int:
    kwargs = {} if priority is None else {"priority": priority}
    node._submit_synthesis(lambda *a, **kw: None, speech_id, **kwargs)
    return node._pending_seqs[speech_id]


def _fail_synthesis(node: _BareNode, speech_id: str, play_seq: int) -> None:
    """Отказ синтеза реплики - общий обработчик ``_synthesize_and_play``."""
    node._sap_handle_synthesis_error(RuntimeError("отказ синтеза"), "текст", None, play_seq, speech_id, None,
                                     None, 1, 1, None)


def _passes_gate(node: _BareNode, speech_id: str, play_seq: int) -> bool:
    """Реплика дошла до ворот: ``True`` - ворота открылись за ``GATE_WAIT_S``, ``False`` - поток так и ждёт."""
    passed = threading.Event()

    def wait() -> None:
        if node._sap_wait_fifo_and_dialogue(play_seq, speech_id, None):
            passed.set()

    threading.Thread(target=wait, daemon=True).start()
    return passed.wait(GATE_WAIT_S)


def test_rejected_later_speech_does_not_lock_the_earlier_one(node):
    """Вторая реплика отвергнута, пока первая ещё синтезируется, - первая проходит ворота и звучит."""
    first = _submit(node, "first")
    second = _submit(node, "second")

    _fail_synthesis(node, "second", second)

    assert _passes_gate(node, "first", first), "первая реплика встала у ворот: счётчик ушёл мимо её номера"


def test_queue_goes_on_after_a_speech_rejected_out_of_turn(node):
    """После первой реплики очередь идёт дальше: слот отвергнутой второй пропущен, третья играет."""
    first = _submit(node, "first")
    second = _submit(node, "second")
    third = _submit(node, "third")
    _fail_synthesis(node, "second", second)
    assert _passes_gate(node, "first", first)

    node._release_play_seq(first, speech_id="first")

    assert _passes_gate(node, "third", third), "третья реплика ждёт слот отвергнутой второй"


def test_speech_rejected_out_of_turn_does_not_let_the_next_one_overlap_the_playing_one(node):
    """Пока играет первая, отказ третьей не открывает ворота второй раньше времени."""
    first = _submit(node, "first")
    second = _submit(node, "second")
    third = _submit(node, "third")
    assert _passes_gate(node, "first", first)  # первая играет, слот ещё не освобождён

    _fail_synthesis(node, "third", third)

    assert node._next_play_seq == first, "ворота открылись второй реплике поверх звучащей первой"
    node._release_play_seq(first, speech_id="first")
    assert _passes_gate(node, "second", second)


def test_releasing_a_slot_twice_does_not_skip_the_next_speech(node):
    """``finally`` после воспроизведения и обработчик ошибки следом освобождают один слот - следующая реплика играет."""
    first = _submit(node, "first")
    second = _submit(node, "second")
    assert _passes_gate(node, "first", first)

    node._release_play_seq(first, speech_id="first")
    _fail_synthesis(node, "first", first)

    assert _passes_gate(node, "second", second), "второе освобождение слота перескочило номер следующей реплики"


def test_operator_speech_takes_the_slot_of_a_speech_rejected_out_of_turn(node):
    """Слот отвергнутой реплики сразу за звучащей достаётся реплике оператора, она не пропускается."""
    first = _submit(node, "first")
    second = _submit(node, "second")
    assert _passes_gate(node, "first", first)
    node._play_active_seq = first
    _fail_synthesis(node, "second", second)

    operator = _submit(node, "operator", priority="operator")
    node._release_play_seq(first, speech_id="first")

    assert operator == first + 1
    assert _passes_gate(node, "operator", operator), "реплика оператора пропущена вместе со слотом отвергнутой"


def test_operator_insert_moves_released_slots_together_with_pending_ones(node):
    """Врезка оператора сдвигает ожидающие реплики и уже освобождённые слоты одинаково: никто не теряет очередь."""
    first = _submit(node, "first")
    second = _submit(node, "second")
    third = _submit(node, "third")
    assert _passes_gate(node, "first", first)
    node._play_active_seq = first
    _fail_synthesis(node, "third", third)

    operator = _submit(node, "operator", priority="operator")
    fourth = _submit(node, "fourth")

    assert (operator, node._pending_seqs["second"]) == (first + 1, second + 1)
    node._release_play_seq(first, speech_id="first")
    assert _passes_gate(node, "operator", operator)
    node._release_play_seq(operator, speech_id="operator")
    assert _passes_gate(node, "second", node._pending_seqs["second"])
    node._release_play_seq(second, speech_id="second")
    assert _passes_gate(node, "fourth", fourth), "новая реплика получила номер уже освобождённого слота"


class _FailingProviderNode(_PipelineNode):
    """Провайдер отказывает на ``FAILING_TEXT`` сразу; остальные реплики синтезируются, как у ``_PipelineNode``."""

    def _sap_run_provider_chain(self, voice, language, text, sink, ctx):
        if text == FAILING_TEXT:
            raise RuntimeError("Silero (запасной) недоступен - не удалось загрузить модель!")
        super()._sap_run_provider_chain(voice, language, text, sink, ctx)


def _let_stuck_speeches_through(node: _PipelineNode) -> None:
    """Если очередь снова заперта, потоки у ворот держали бы весь прогон: пропускаем их по одному и выходим."""
    deadline = time.monotonic() + GATE_WAIT_S
    while node._pending_seqs and time.monotonic() < deadline:
        with node._play_order_cond:
            node._next_play_seq = min(node._pending_seqs.values(), default=node._next_play_seq)
            node._play_order_cond.notify_all()
        time.sleep(0.01)


@pytest.fixture
def pipeline():
    node = _FailingProviderNode()
    yield node
    node.synth_gate.set()
    _let_stuck_speeches_through(node)
    node.close()


def test_robot_keeps_speaking_after_a_later_speech_fails_while_the_first_is_synthesized(pipeline):
    """Проба 19.12.2026 целиком: первая реплика долго синтезируется, служебная за ней отвергнута - обе дороги живы.

    До правки приветствие получало ``synthesized`` и не звучало, а следующая реплика хода не доходила и до синтеза:
    оба потока пула стояли у ворот.
    """
    pipeline.synth_gate.clear()  # первая реплика синтезируется, пока не откроем: «модель ещё грузится»
    _say(pipeline, "greeting", "Голос у меня работает.", commit=True)
    _say(pipeline, "notice", FAILING_TEXT, commit=True)
    assert _wait(lambda: "notice" in pipeline.events.of("rejected")), "служебная фраза не закрыта отказом"

    pipeline.synth_gate.set()

    assert _wait(lambda: "greeting" in pipeline.events.of("finished")), "первая реплика синтезирована, но не прозвучала"
    _say(pipeline, "reply", "Привет! Я на связи.", commit=True)
    assert _wait(lambda: "reply" in pipeline.events.of("finished")), "после отказа служебной фразы робот замолчал"
    assert pipeline.events.of("started") == ["greeting", "reply"]
