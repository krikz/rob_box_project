"""Команды сеанса, которые ждут внешнего ответа: отдельными задачами и по очереди внутри сеанса.

Команды консоли «взять руль», «отпустить руль», «сменить режим» ждут ответ супервизора (до 0,8 с). Если ждать
его в цикле приёма кадров сеанса, ping этого сеанса копится в сокете, и при медленном или упавшем супервизоре
сторож сеанса принимает это за тишину клиента (#5594). Здесь такая команда уходит в отдельную задачу, а приём
кадров продолжается.

Вынесено из ``WSSServer`` (ADR-0145: большой класс не растёт).
"""

from __future__ import annotations

import asyncio
from typing import Any, Awaitable, Callable


class SessionCommandRunner:
    """Запускает команды сеансов задачами asyncio; команды одного сеанса идут строго по очереди."""

    def __init__(self) -> None:
        self._locks: dict[str, asyncio.Lock] = {}
        # Ссылки на задачи до их завершения: цикл asyncio держит задачи слабо.
        self._tasks: set = set()

    def spawn(
        self,
        session_id: str,
        handling: Awaitable[Any],
        on_error: Callable[[Exception], Awaitable[None]],
    ) -> "asyncio.Task[None]":
        """Выполнить ``handling`` отдельной задачей после предыдущих команд того же сеанса.

        Замок сеанса честный: задачи получают его в порядке создания, поэтому отпускание руля, посланное сразу
        за заявкой, её не обгонит. Исключение обработчика не пропадает вместе с задачей: его получает
        ``on_error`` (журнал и ответ клиенту — забота вызвавшего).
        """
        lock = self._locks.setdefault(session_id, asyncio.Lock())

        async def in_turn() -> None:
            async with lock:
                try:
                    await handling
                except Exception as exc:  # noqa: BLE001 — задачу никто не ждёт, исключение пропало бы молча
                    await on_error(exc)

        task = asyncio.get_running_loop().create_task(in_turn())
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)
        return task

    def forget(self, session_id: str) -> None:
        """Сеанс закрыт: его замок больше не нужен. Уже запущенные команды доработают сами."""
        self._locks.pop(session_id, None)
