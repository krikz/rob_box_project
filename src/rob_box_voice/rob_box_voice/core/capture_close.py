"""Закрытие зависшего потока захвата с ограничением по времени (#6412, сторож #2701).

Сторож захвата закрывал зависший поток прямо в потоке узла. 19.12.2026 ReSpeaker завис на уровне USB, и
``stream.stop_stream()`` не вернулся: после строки «Переоткрываю поток» ``audio_node`` 16 минут не писал ничего и
повтор открытия не ставил, контейнер был ``unhealthy``, робот не слышал. Узлы голоса запущены с ``respawn=True``:
узлу, который не может закрыть поток, лучше выйти — launch поднимет его заново свежим процессом, и ожившее устройство
он найдёт сам.

Чистый модуль: ни ROS, ни PortAudio. Поток — любой объект с ``stop_stream()`` и ``close()``.
"""

from __future__ import annotations

import os
import sys
import threading
from typing import Any, Callable, List, Optional

#: Сколько ждать закрытия. Живой поток закрывается за один буфер (≈0,25 с при 4096 кадрах на 16 кГц).
CLOSE_TIMEOUT_S = 3.0
#: Код выхода узла, не сумевшего закрыть поток (``EX_TEMPFAIL``): по нему перезапуск в журнале launch виден сразу.
EXIT_CODE = 75


def close_within(stream: Any, timeout_s: float) -> "tuple[bool, Optional[BaseException]]":
    """Остановить и закрыть поток в отдельном потоке исполнения. ``(закрылся ли за срок, ошибка закрытия)``."""
    failures: List[BaseException] = []

    def close() -> None:
        try:
            stream.stop_stream()
            stream.close()
        except Exception as exc:  # noqa: BLE001 - закрытие зависшего потока не должно ронять узел
            failures.append(exc)

    worker = threading.Thread(target=close, name="capture-close", daemon=True)
    worker.start()
    worker.join(timeout_s)
    return not worker.is_alive(), (failures[0] if failures else None)


def close_or_exit(
    stream: Any,
    log: Any,
    timeout_s: float = CLOSE_TIMEOUT_S,
    exit_process: Callable[[int], Any] = os._exit,
) -> None:
    """Закрыть зависший поток захвата; не закрылся за ``timeout_s`` — выйти из процесса (launch поднимет узел).

    ``log`` — логгер узла. Ошибка закрытия — предупреждение, как раньше: переоткрытие идёт дальше.
    """
    if stream is None:
        return
    closed, failure = close_within(stream, timeout_s)
    if not closed:
        log.error(
            f"🛑 [issue 2701] Зависший поток захвата не закрылся за {timeout_s:.0f} с — выхожу с кодом {EXIT_CODE}, "
            "launch поднимет узел заново (#6412)"
        )
        sys.stderr.flush()
        exit_process(EXIT_CODE)
        return
    if failure is not None:
        log.warning(f"⚠️ [issue 2701] Не удалось корректно закрыть зависший поток: {failure!r}")
