"""Приём ``/avatar/state`` в консоли Quest (#5559).

Кодек состояния аватара в проекте один — ``rob_box_supervisor.core.state`` (AV-14): арбитр им пишет строку темы,
потребители им же её читают. Своего разбора консоль не держит.

У этой цепочки было два молчаливых отказа, и оба давали в шлеме одно и то же: режим «?», панель режимов «нет
данных», кнопки «руль» и «голос» заблокированы.

1. В образе ``quest`` не было пакета ``rob_box_supervisor``: импорт стоял внутри ``try/except`` с журналом уровня
   DEBUG. Теперь отсутствие кодека — ошибка в журнале на старте узла, а наличие пакета в образе держит
   ``tests/unit/docker/test_quest_image_has_its_imports.py``.
2. Сама строка темы приходила обрезанной: арбитр клал msgpack как latin-1, а ``std_msgs/String`` теряет всё после
   первого нулевого байта. Узел переводил строку в байты сам (``encode("latin-1")``), разбор падал, отказ писался на
   уровне DEBUG. Теперь строку читает кодек (вид ``b64:`` + base64), а отказ разбора — предупреждение в журнале узла
   не чаще раза в минуту, с числом отброшенных сообщений.

Модуль без ROS: тестируется на любой машине.
"""

from __future__ import annotations

import logging
import time
from typing import Any, Callable, Optional, Tuple

log = logging.getLogger(__name__)

#: Кодек супервизора: (строка темы → msgpack-кадр, msgpack-кадр → состояние).
Codec = Tuple[Callable[[str], bytes], Callable[[bytes], Any]]

_NOT_LOADED = object()
_codec: Any = _NOT_LOADED


def avatar_state_codec() -> Optional[Codec]:
    """Функции кодека супервизора или ``None``, если пакета в окружении нет."""
    global _codec
    if _codec is _NOT_LOADED:
        try:
            from rob_box_supervisor.core.state import payload_from_ros_string, unpack  # noqa: PLC0415, WPS433
        except ImportError as exc:
            log.error(
                "нет пакета rob_box_supervisor (%s): /avatar/state не разобрать — режим и владельцы "
                "руля и голоса до шлема не дойдут. Пакет должен быть в образе quest (docker/sound/quest/Dockerfile)",
                exc,
            )
            _codec = None
        else:
            _codec = (payload_from_ros_string, unpack)
    return _codec


def report_missing_avatar_state_decoder(logger: Any) -> None:
    """На старте узла: если кодека нет, сказать об этом в журнале узла (rclpy), а не только в журнале модуля."""
    if avatar_state_codec() is None:
        logger.error(
            "quest_node: /avatar/state приходит, но разобрать его нечем — панель режимов в шлеме будет без данных"
        )


def node_warning(node: Any) -> Callable[[str], None]:
    """Куда писать предупреждения: журнал узла, а без узла (тесты моста) — журнал модуля."""
    get_logger = getattr(node, "get_logger", None)
    if callable(get_logger):
        return lambda message: get_logger().warning(message)
    return log.warning


class AvatarStateIntake:
    """Сообщение ``/avatar/state`` → (msgpack-кадр для STATE_UPDATE, разобранное состояние).

    Отказ разбора не роняет узел и не молчит: предупреждение раз в ``period_s`` секунд с причиной и числом
    сообщений, отброшенных с прошлого предупреждения. Тема идёт раз в секунду — строка на каждое сообщение
    забила бы журнал.
    """

    def __init__(
        self,
        warn: Callable[[str], None],
        period_s: float = 60.0,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._warn = warn
        self._period_s = period_s
        self._clock = clock
        self._last_warn: Optional[float] = None
        self._refused_since_warn = 0

    def accept(self, text: Any) -> Optional[Tuple[bytes, Any]]:
        """Кадр и состояние из ``msg.data``; ``None`` — кодека нет или сообщение не разбирается."""
        codec = avatar_state_codec()
        if codec is None:
            return None
        payload_from_ros_string, unpack = codec
        try:
            frame = payload_from_ros_string(text)
            return frame, unpack(frame)
        except Exception as exc:  # noqa: BLE001 — чужая версия схемы, старый издатель или мусор: узел живёт
            self._refuse(exc)
            return None

    def _refuse(self, exc: Exception) -> None:
        self._refused_since_warn += 1
        now = self._clock()
        if self._last_warn is not None and now - self._last_warn < self._period_s:
            return
        self._warn(
            f"quest_node: /avatar/state не разобран ({type(exc).__name__}: {exc}); отброшено сообщений: "
            f"{self._refused_since_warn}. Режим и владельцы руля и голоса до шлема не доходят"
        )
        self._last_warn = now
        self._refused_since_warn = 0
