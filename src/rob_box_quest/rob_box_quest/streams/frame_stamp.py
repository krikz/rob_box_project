"""Время съёмки кадра камеры внутри JPEG (#5785): сегмент комментария ``FF FE`` сразу после ``SOI``.

Наложение глубины на экран-стену берёт только пару «цвет + глубина», снятую почти одновременно: иначе на развороте
глубина ляжет от другого положения робота. Кадр потока — голый JPEG в ``BINARY_FRAME``; чтобы довезти время съёмки
(штамп ROS ``header.stamp``) до страницы, не меняя формат фрейма и каталог моста, консоль кладёт его в JPEG
комментарием ``rbts:<секунды эпохи с шестью знаками>``. Декодеры JPEG комментарии пропускают (проверено в Chrome:
``createImageBitmap``), старая страница его просто не читает. Страница читает штамп по первым байтам кадра, до
декода.

Уменьшение кадра на консоли (``server/stream_size.py``) перекодирует JPEG и комментарий теряет — :func:`restamp`
переносит штамп в уменьшенный кадр.
"""

from __future__ import annotations

from typing import Any, Optional

#: Начало текста комментария со штампом.
STAMP_TAG = b"rbts:"
_SOI = b"\xff\xd8"
_COM = b"\xff\xfe"


def stamp_seconds(stamp: Any) -> float:
    """Штамп ROS (``builtin_interfaces/Time``) → секунды эпохи; нет полей — 0."""
    return float(getattr(stamp, "sec", 0) or 0) + float(getattr(stamp, "nanosec", 0) or 0) * 1e-9


def jpeg_stamp(jpeg: bytes) -> Optional[float]:
    """Штамп из комментария сразу после ``SOI``; нет или битый — ``None``."""
    if len(jpeg) < 6 or jpeg[:2] != _SOI or jpeg[2:4] != _COM:
        return None
    length = int.from_bytes(jpeg[4:6], "big")
    body = jpeg[6:4 + length]
    if length < 2 or len(body) != length - 2 or not body.startswith(STAMP_TAG):
        return None
    try:
        return float(body[len(STAMP_TAG):].decode("ascii"))
    except (UnicodeDecodeError, ValueError):
        return None


def stamp_jpeg(jpeg: bytes, seconds: float) -> bytes:
    """Вставить штамп ``seconds`` в JPEG; не JPEG, штамп не задан (≤ 0) или уже есть — байты как есть."""
    if len(jpeg) < 4 or jpeg[:2] != _SOI or not seconds > 0 or jpeg_stamp(jpeg) is not None:
        return jpeg
    text = STAMP_TAG + f"{seconds:.6f}".encode("ascii")
    return jpeg[:2] + _COM + (len(text) + 2).to_bytes(2, "big") + text + jpeg[2:]


def restamp(original: bytes, transcoded: bytes) -> bytes:
    """Штамп исходного кадра — в перекодированный (уменьшение теряет комментарии)."""
    seconds = jpeg_stamp(original)
    return stamp_jpeg(transcoded, seconds) if seconds is not None else transcoded


__all__ = ["STAMP_TAG", "jpeg_stamp", "restamp", "stamp_jpeg", "stamp_seconds"]
