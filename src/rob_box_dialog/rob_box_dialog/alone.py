"""Режим «наедине» (rob_box_project#5972, слово владельца 16.12.2026 07:54Z): разговор без слова вызова.

Человек сам включает режим фразой со словом вызова - «тарс, мы наедине» - и сам выключает - «мы не одни» (уже без
слова вызова). Режим - кадр сессии :data:`~rob_box_dialog.knowledge.ALONE_SCENE` со сроком
:data:`~rob_box_dialog.knowledge.ALONE_IDLE_S` (владелец: «давай десять минут»); каждая адресованная реплика его
продлевает (:func:`touch`), истёкший кадр снимает ``Session.expire`` хоста. Фразы входа и выхода - Tier-1 (код, без
LLM): разбор - :func:`command` (фраза ЦЕЛИКОМ из просьбы и служебных слов, ``knowledge.ALONE_ON``/``ALONE_OFF``),
исполнение - :func:`apply`, фраза кода - ``knowledge.ALONE_PHRASES``.

Слово вызова в режиме снимает: у Личности - ``address.decide_in_session`` ядра (фраза микрофона робота без вейка в
живом кадре - ход, :func:`open_at`), у ТАРС - stt_node робота: фразы шлема он маршрутизирует по защёлкнутой теме
режима, которую ставит супервизор по кадру этой сессии. Чистый модуль: часы - у сессии.
"""

from __future__ import annotations

from typing import Optional

from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import SceneFrame, Session, SessionSnapshot
from rob_box_dialog.words import name_tokens


def asked(text: str, words: kn.RepeatWords) -> bool:
    """Фраза покрыта ЦЕЛИКОМ просьбами ``words.asks`` и служебными ``words.filler``, и просьба в ней есть. Лишнее
    слово («мы одни дома?», «мы не одни» вне режима) - ``False``."""
    tokens, i, found = name_tokens(text), 0, False
    while i < len(tokens):
        ask = next((a for a in words.asks if tokens[i:i + len(a)] == a), None)
        if ask is not None:
            i, found = i + len(ask), True
        elif tokens[i] in words.filler:
            i += 1
        else:
            return False
    return found


def open_at(frame: Optional[SceneFrame], now: Optional[float] = None) -> bool:
    """Кадр «наедине» есть и (если даны часы) его срок на ``now`` не вышел."""
    return frame is not None and (now is None or frame.ttl_until is None or frame.ttl_until > now)


def active(snapshot: SessionSnapshot, now: Optional[float] = None) -> bool:
    """Режим включён: в сессии есть кадр «наедине» и (если даны часы) его срок не вышел. Хост ТАРС ``Session.expire``
    не зовёт - срок проверяется здесь, по часам сессии."""
    return open_at(snapshot.top(kn.ALONE_SCENE), now)


def until(snapshot: SessionSnapshot, now: Optional[float] = None) -> Optional[float]:
    """Когда режим кончится сам (часы сессии), или ``None`` - режима нет. Для темы режима хоста."""
    frame = snapshot.top(kn.ALONE_SCENE)
    return frame.ttl_until if frame is not None and active(snapshot, now) else None


def command(text: str, snapshot: SessionSnapshot) -> Optional[str]:
    """Вид Tier-1 во фразе: выход - только в режиме (``alone_off``), вход - всегда (в режиме - продлить срок)."""
    if active(snapshot) and asked(text, kn.ALONE_OFF):
        return kn.ALONE_OFF_KIND
    return kn.ALONE_ON_KIND if asked(text, kn.ALONE_ON) else None


def apply(session: Session, kind: str) -> None:
    """Исполнить вид Tier-1: вход кладёт (или продлевает) кадр, выход снимает. Остальные виды не трогает."""
    if kind == kn.ALONE_ON_KIND:
        session.pop_scene(kn.ALONE_SCENE)
        session.push_scene(kn.ALONE_SCENE, "user", ttl_s=kn.ALONE_IDLE_S)
    elif kind == kn.ALONE_OFF_KIND:
        session.pop_scene(kn.ALONE_SCENE)


def touch(session: Session) -> None:
    """Адресованная реплика в режиме продлевает его срок. Срок вышел, а кадр хост не снял - снять, а не оживить
    режим через час тишины; режима нет - ничего (события сессии нет)."""
    if active(session.snapshot, session.now()):
        session.arm_scene(kn.ALONE_SCENE, kn.ALONE_IDLE_S)
    else:
        session.pop_scene(kn.ALONE_SCENE)


__all__ = ["active", "apply", "asked", "command", "open_at", "touch", "until"]
