"""Сторож типов: робот и консоль издают одну тему с разными версиями сообщения (#6302).

На Lyrical ключ темы в zenoh несёт хеш определения сообщения (``RIHS01_…``). Издатель и подписчик с одним именем темы
и типа, но с разными определениями — образы собраны с разных коммитов ``*_msgs`` или с разных версий пакета apt —
в графе ROS друг друга видят, а сообщений не получают, и ни одна сторона об этом не говорит («messages silently
dropped» — README rmw_zenoh). Опыт 19.12.2026 в образе консоли Lyrical: подписка ``Int32`` на тему, которую издают как
``String``, за 4 с не получила ничего, а издателя в графе видела вместе с его хешем. Консоль площадки собирается и
заменяется отдельно от плат робота, поэтому разойтись с ними по коммиту для неё — обычное дело.

На Humble хеша в ключе нет (``TypeHashNotSupported``) и граф его не отдаёт: там сторож сравнивает только имена типов.

Здесь — правило, без rclpy. У темы узла есть встречные концы (издатели — для подписки, подписчики — для издателя),
и ни у одного из них тип не тот же, что у узла, — расхождение. Встречных концов нет вовсе — не расхождение: темы
просто нет, о молчащем роботе говорят другие индикаторы. То же со службой, которую узел вызывает: сервер есть, а тип
у него другой — клиент службу не видит, и вызов не уходит.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Optional

#: Тема, которую консоль слушает, а робот издаёт.
FROM_ROBOT: str = "from_robot"
#: Тема, которую консоль издаёт, а робот слушает.
TO_ROBOT: str = "to_robot"
#: Служба робота, которую консоль вызывает.
SERVICE: str = "service"

_SIDES: dict[str, str] = {
    FROM_ROBOT: "консоль не слышит робота",
    TO_ROBOT: "робот не слышит консоль",
    SERVICE: "консоль не может вызвать службу",
}

#: Сколько знаков хеша показывать в журнале: целый хеш — 64 знака, для сверки двух значений хватает начала.
HASH_SHOWN: int = 12


@dataclass(frozen=True)
class Endpoint:
    """Один конец темы в графе ROS: чей он и какого типа."""

    node: str
    type_name: str
    #: Хеш определения типа шестнадцатеричной строкой; пусто — граф его не отдал (Humble).
    type_hash: str = ""


@dataclass(frozen=True)
class TypeMismatch:
    """Тема, по которой консоль и робот друг друга не слышат из-за типа."""

    topic: str
    direction: str
    own: Endpoint
    other: Endpoint


def same_type(own: Endpoint, other: Endpoint) -> bool:
    """Тот же тип: имя совпало и хеш совпал. Хеш, которого у одной из сторон нет, сравнению не мешает."""
    if own.type_name != other.type_name:
        return False
    if own.type_hash and other.type_hash:
        return own.type_hash == other.type_hash
    return True


def find_mismatch(topic: str, direction: str, own: Endpoint, others: Iterable[Endpoint]) -> Optional[TypeMismatch]:
    """Расхождение по теме или ``None``: встречных концов нет либо хотя бы один из них того же типа."""
    others = list(others)
    if not others or any(same_type(own, other) for other in others):
        return None
    return TypeMismatch(topic=topic, direction=direction, own=own, other=others[0])


def describe(mismatch: TypeMismatch) -> str:
    """Одна строка для журнала: тема, чем отличается тип и у какого узла."""
    own, other = mismatch.own, mismatch.other
    if own.type_name != other.type_name:
        difference = f"у консоли {own.type_name}, у узла {other.node} — {other.type_name}"
    else:
        difference = (
            f"{own.type_name}: хеш у консоли {own.type_hash[:HASH_SHOWN]}, "
            f"у узла {other.node} — {other.type_hash[:HASH_SHOWN]}"
        )
    return f"{mismatch.topic} ({_SIDES[mismatch.direction]}; {difference})"


@dataclass(frozen=True)
class TypeWatchEvent:
    """Перемена, о которой стоит написать в журнал: какие расхождения появились и какие темы сошлись."""

    appeared: tuple[TypeMismatch, ...]
    cleared: tuple[str, ...]


class TypeWatch:
    """Помнит темы с расхождением между сверками: журнал пишется на перемену, а не на каждую сверку."""

    def __init__(self) -> None:
        self._topics: tuple[str, ...] = ()

    @property
    def topics(self) -> tuple[str, ...]:
        """Темы с расхождением по последней сверке, по алфавиту."""
        return self._topics

    def observe(self, mismatches: Iterable[TypeMismatch]) -> Optional[TypeWatchEvent]:
        """Очередная сверка. Возвращает событие, если набор тем изменился, иначе ``None``."""
        by_topic = {mismatch.topic: mismatch for mismatch in mismatches}
        before, now = set(self._topics), set(by_topic)
        self._topics = tuple(sorted(now))
        if before == now:
            return None
        return TypeWatchEvent(
            appeared=tuple(by_topic[topic] for topic in sorted(now - before)),
            cleared=tuple(sorted(before - now)),
        )


__all__ = [
    "FROM_ROBOT",
    "SERVICE",
    "TO_ROBOT",
    "Endpoint",
    "TypeMismatch",
    "TypeWatch",
    "TypeWatchEvent",
    "describe",
    "find_mismatch",
    "same_type",
]
