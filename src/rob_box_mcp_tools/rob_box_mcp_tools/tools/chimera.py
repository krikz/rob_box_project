"""Крик зверя: «изобрази слона», «порычи аллигатором» (ADR-0175 §2.1).

Зверя называет человек, крик выбирает код (``chimera_package.pick_cry``). Играет его нода звука: тул отвечает, когда
крик зазвучал, а о конце она скажет событием с тем же id - по нему журнал хода закрывает запись (``core/clip_end.py``
голоса).
"""

from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..chimera_package import Cry, pick_cry, read_cries
from .sound import TRIGGER_TOPIC, ask_sound, outcome_phrase

#: Метка запроса: по ней стоп диалога рвёт крик, а не чужой звук (``sound_requests.abort_request``).
SOURCE = "chimera"


class ChimeraPerformTool(MCPTool):
    """Один крик зверя голосом Химеры."""

    # литерал: каталог читает event_source из тела класса, не из имени константы
    event_source = "/voice/sound/event"

    def __init__(self, node, cries: Optional[Sequence[Cry]] = None):
        super().__init__(node)
        from std_msgs.msg import String

        self._cries = read_cries() if cries is None else tuple(cries)
        self._last: Dict[str, str] = {}
        self._sound_pub = node.create_publisher(String, TRIGGER_TOPIC, 10)

    @property
    def name(self) -> str:
        return "chimera_perform"

    @property
    def description(self) -> str:
        return (
            "Крик зверя вместо слов: «изобрази слона», «порычи аллигатором», «как кричит тюлень». Слов рядом с криком "
            "не нужно. Мелодию голосом зверя поёт request_music."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="creature",
                type="string",
                description="Кто кричит",
                required=True,
                enum=list(dict.fromkeys(cry.creature for cry in self._cries)) or None,
            ),
            MCPToolParameter(
                name="text",
                type="string",
                description="Слова человека дословно: «порычи», «посвисти» - по ним выбирается крик",
                required=False,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    def execute(self, creature: str, text: str = "") -> MCPToolResult:
        """Выбрать крик и попросить ноду звука его сыграть."""
        cry = pick_cry(self._cries, creature, text, self._last.get(creature, ""))
        if cry is None:
            return self._answer("rejected", "unknown_creature" if self._cries else "missing_file", {})
        self._last[creature] = cry.name
        request_id, event = ask_sound(self.node, self._sound_pub, cry.file, source=SOURCE)
        status, reason = cry_outcome(event)
        self.log_info(f"{creature}: {cry.name} (request {request_id[:8]}): {status} {reason or ''}".rstrip())
        return self._answer(status, reason, {"call": cry.name, "clip": cry.file, "request_id": request_id})

    def _answer(self, status: str, reason: Optional[str], played: Dict[str, Any]) -> MCPToolResult:
        said = outcome_phrase(self.name, status, reason)
        done = status == "done"
        return MCPToolResult(success=done, data={"status": status, "reason": reason, **played},
                             error=None if done else said, message=said)


def cry_outcome(event: Optional[Any]) -> Tuple[str, Optional[str]]:
    """``SoundEvent`` → ``(статус, причина)``. Крик зазвучал - ещё не конец: ``pending``, итог придёт событием."""
    if event is None:
        return "timeout", None
    if event.kind == event.KIND_SKIPPED:
        return "rejected", "missing_file" if event.reason == "not_found" else event.reason or "error"
    return ("done", None) if event.kind == event.KIND_FINISHED else ("pending", "started")


__all__ = ["ChimeraPerformTool", "cry_outcome"]
