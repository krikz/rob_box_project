"""Журнал робота к записи Шифу: что просили, что робот ответил и что при этом звучало (разбор 24.12).

Агент студии записи не слышит, а whisper названий не разбирает («нервану Кам Азьюа Хором»). Ролик о хоре вышел без
названий песен, и в него попала музыка, под которую хор ещё только собирался. У робота всё это записано точно — в
журнале голоса (Loki). По словам записи находим в журнале тот же разговор и переводим его во время записи.

В задачу идёт только то, что случилось, пока шла запись: остальные разговоры в мастерской — личные, дальше этого
модуля они не уходят. Нет журнала или уверенного совпадения — строки нет, всё остаётся, как было.
"""

from __future__ import annotations

import json
import os
import re
import time
import urllib.parse
import urllib.request
from difflib import SequenceMatcher
from functools import lru_cache
from typing import Callable, Optional

LOKI = "http://192.168.2.122:3100"  # другой адрес — LOKI_URL; пустой выключает сверку
VOICE = '{container=~"voice-assistant.*"}'
LOOK_BACK = 3 * 24 * 3600  # с до отправки записи: дальше разговор не ищем
WINDOW = 12 * 3600  # с журнала за один запрос: на широкие Loki отвечает отказом
ROWS = 5000

# Строки журнала, из которых складывается разговор
PATTERNS = {
    "heard": re.compile(r"🎤 STT: (?P<text>.+)$"),
    "length": re.compile(r"Речь распознана: (?P<seconds>[\d.]+)с"),
    "pause": re.compile(r"silence_to_phrase_s=(?P<seconds>[\d.]+)"),
    "words": re.compile(r"TTS: speech_id=(?P<id>\w+), .*?text=(?P<quote>['\"])(?P<text>.*)(?P=quote)\s*$"),
    "voice": re.compile(r"SpeechEvent (?P<what>started|finished) speech_id=(?P<id>\w+)"),
    "music": re.compile(r"\[music\] (?P<what>started|finished) track_id=(?P<id>\S+)"),
    "ready": re.compile(r"\[choir\] просьба: .*готовый=(?P<id>[0-9a-f]{8})"),
    "sung": re.compile(r"\[choir\] «(?P<title>.+?)» (?P<id>\S+): [\d.]+ с песни"),
}
SELECT = (
    r"🎤 STT: |Речь распознана: |silence_to_phrase_s=|TTS: speech_id=|SpeechEvent (started|finished)"
    r"|\[music\] (started|finished)|\[choir\]"
)
CLOCK = re.compile(r"\[(\d{10}\.\d+)\]")  # время самой строки; у Loki — когда её забрали
ANNOUNCED = re.compile(r"(?:по[юё]|спою|игра\w+)\b[^«]*«(.+)»", re.IGNORECASE)

PREROLL = 1.5  # с: столько до первого слова робот оставляет в услышанной фразе
PAUSE = 3.1  # с тишины, после которых фраза кончилась
RECOGNISING = 2.8  # с от конца фразы с паузой до строки с её словами
ALIKE = 0.6  # похожесть слов, с которой место в журнале вообще рассматривается
SURE = 0.7  # уверенное совпадение всей речи записи
APART = 0.05  # настолько лучшее место должно быть похожее второго
SAME_PLACE = 10.0  # с: ближе — это одно и то же место
SLACK = 4.0  # с: на столько у whisper гуляют границы фраз
LETTERS = 12  # букв речи: по «ну да» место не найти
SHOWN = 12


class Journal:
    """События журнала голоса по времени (секунды эпохи): сказанное и звучавшее."""

    def __init__(self, rows: list) -> None:
        self.said: list = []  # {"robot", "text", "start", "end"}
        self.music: list = []  # {"id", "start", "end"}
        self.titles: dict = {}  # пьеса → название, под которым её спел хор
        self.ready: set = set()  # записи хора, готовые к просьбе
        self._texts: dict = {}
        self._phrase: dict = {}
        for at, line in sorted(rows):
            for name, pattern in PATTERNS.items():
                found = pattern.search(line)
                if found:
                    getattr(self, f"_{name}")(at, found)
                    break

    def _length(self, at: float, found: re.Match) -> None:
        self._phrase = {"at": at, "seconds": float(found["seconds"])}

    def _pause(self, at: float, found: re.Match) -> None:
        self._phrase["pause"] = float(found["seconds"])

    def _heard(self, at: float, found: re.Match) -> None:
        """Слова человека: фраза кончилась раньше, чем робот дождался тишины и распознал её."""
        phrase, self._phrase = self._phrase, {}
        if at - phrase.get("at", 0) > 5 * RECOGNISING:
            phrase = {"at": at - RECOGNISING, "seconds": 0}
        pause = phrase.get("pause", PAUSE)
        end = phrase["at"] - pause
        start = end - max(1.0, phrase["seconds"] - pause - PREROLL)
        self.said.append({"robot": False, "text": found["text"].strip(), "start": start, "end": end})

    def _words(self, at: float, found: re.Match) -> None:
        self._texts[found["id"]] = found["text"]

    def _voice(self, at: float, found: re.Match) -> None:
        text = self._texts.get(found["id"])
        if found["what"] == "started" and text:
            self.said.append({"robot": True, "id": found["id"], "text": text, "start": at, "end": at + 1})
        for phrase in self.said:
            if found["what"] == "finished" and phrase.get("id") == found["id"]:
                phrase["end"] = at

    def _music(self, at: float, found: re.Match) -> None:
        for track in self.music:
            if track["end"] is None and (found["what"] == "started" or track["id"] == found["id"]):
                track["end"] = at
        if found["what"] == "started":
            self.music.append({"id": found["id"], "start": at, "end": None})

    def _ready(self, at: float, found: re.Match) -> None:
        self.ready.add(found["id"])

    def _sung(self, at: float, found: re.Match) -> None:
        self.titles[found["id"]] = found["title"]

    def piece(self, track: dict) -> tuple:
        """Что звучит: название (не знаем — пусто) и поёт ли хор. Пока хор собирают, та же пьеса идёт без голосов."""
        for piece, title in self.titles.items():
            if piece in track["id"]:
                return title, track["id"].startswith("hold:")
        choir = any(record in track["id"] for record in self.ready)
        for phrase in self.said:
            named = ANNOUNCED.search(phrase["text"]) if phrase["robot"] else None
            if named and abs(phrase["start"] - track["start"]) < 2 * SLACK:
                return named[1], choir
        return "", choir


def fetch(start: float, end: float, get: Optional[Callable] = None) -> list:
    """Строки журнала голоса за промежуток: [(время, строка)]. Журнал недоступен — OSError или ValueError."""
    rows = []
    while start < end:
        till = min(end, start + WINDOW)
        query = {"query": f"{VOICE} |~ `{SELECT}`", "limit": ROWS, "direction": "forward",
                 "start": int(start * 1e9), "end": int(till * 1e9)}  # fmt: skip
        for stream in (get or _get)(f"{_loki()}/loki/api/v1/query_range?{urllib.parse.urlencode(query)}"):
            for stamp, line in stream.get("values") or []:
                clock = CLOCK.search(line)
                rows.append((float(clock[1]) if clock else int(stamp) / 1e9, line))
        start = till
    return rows


def _loki() -> str:
    return os.environ.get("LOKI_URL", LOKI)


def _get(url: str) -> list:
    with urllib.request.urlopen(url, timeout=20) as response:
        return json.loads(response.read().decode("utf-8"))["data"]["result"]


# --------------------------------------------------------------------------- место записи в журнале


def _plain(text: str) -> str:
    """Одни буквы: whisper рвёт и склеивает слова («спойхором», «пантер у хором»)."""
    return re.sub(r"[^a-zа-я0-9]", "", text.lower().replace("ё", "е"))


def _alike(one: str, two: str) -> float:
    return SequenceMatcher(None, one, two, autojunk=False).ratio()


@lru_cache(maxsize=50000)
def _part(piece: str, whole: str) -> float:
    """Насколько ``piece`` похож на своё место внутри ``whole``: отрезок whisper — часто половина фразы."""
    if len(piece) >= len(whole):
        return _alike(piece, whole)
    found = SequenceMatcher(None, piece, whole, autojunk=False).find_longest_match(0, len(piece), 0, len(whole))
    start = max(0, min(found.b - found.a, len(whole) - len(piece)))
    return _alike(piece, whole[start : start + len(piece)])


def _score(began: float, speech: list, said: list) -> float:
    """Похожесть речи записи на журнал, если запись началась в ``began``: по буквам, фраза к фразе."""
    total = points = 0.0
    for start, end, text in speech:
        near = [phrase["plain"] for phrase in said
                if phrase["start"] - SLACK <= began + end and began + start <= phrase["end"] + SLACK]  # fmt: skip
        points += len(text) * max((_part(text, plain) for plain in near), default=0.0)
        total += len(text)
    return points / total


def _same_sound(began: float, journal: Journal, loud: list, seconds: float) -> float:
    """Доля записи, где звук и тишина те же, что в журнале, если запись началась в ``began``.

    Отрезкам whisper под музыкой верить нельзя: конец просьбы он растянул с 2-й секунды до 9-й. Музыка не растянется."""
    spans = [(event["start"] - began, (event["end"] or began + seconds) - began)
             for event in (*journal.said, *journal.music) if event["start"] < began + seconds]  # fmt: skip
    spans = [span for span in spans if span[1] > 0]
    moments = [half / 2 for half in range(int(2 * seconds))]
    same = sum(_inside(moment, spans) == _inside(moment, loud) for moment in moments)
    return same / max(1, len(moments))


def _inside(moment: float, spans: list) -> bool:
    return any(start <= moment < end for start, end in spans)


def began(speech: list, journal: Journal, loud: list = (), seconds: float = 0.0) -> Optional[float]:
    """Когда по часам журнала началась запись. None — уверенного места нет или похожих мест несколько.

    Место подсказывают начало и конец каждой узнанной фразы, выбирают — слова всей записи и её звук."""
    speech = [(start, end, _plain(text)) for start, end, text in speech or []]
    if sum(len(text) for _start, _end, text in speech) < LETTERS:
        return None
    said = [dict(phrase, plain=_plain(phrase["text"])) for phrase in journal.said]
    places = {
        place
        for start, end, text in speech
        for phrase in said
        if _part(text, phrase["plain"]) >= ALIKE
        for place in (phrase["start"] - start, phrase["end"] - end)
    }
    scores = {place: _score(place, speech, said) for place in places}
    sure = [place for place, score in scores.items() if score >= SURE]
    marks = {place: scores[place] + _same_sound(place, journal, loud, seconds) for place in sure}
    if not marks:
        return None
    best = max(marks, key=marks.get)
    if any(mark > marks[best] - APART and abs(place - best) > SAME_PLACE for place, mark in marks.items()):
        return None
    return best


# --------------------------------------------------------------------------- строка для задачи агента


def told(journal: Journal, start: float, seconds: float) -> list:
    """Разговор и музыка записи по её времени: [[с, по, что]], по порядку."""
    events = []
    for phrase in journal.said:
        heard = "говорят роботу" if "робот" in phrase["text"].lower() else "рядом говорят"
        who = "робот говорит" if phrase["robot"] else heard
        events.append((phrase["start"], phrase["end"], f"{who} «{phrase['text']}»"))
    for track in journal.music:
        title, choir = journal.piece(track)
        what = f"{'поёт хор' if choir else 'играет без голосов'}{f' «{title}»' if title else ''}"
        events.append((track["start"], track["end"] or start + seconds, what))
    inside = [event for event in sorted(events) if event[1] > start and event[0] < start + seconds][:SHOWN]
    return [[round(max(0.0, from_ - start)), round(min(seconds, to - start)), what] for from_, to, what in inside]


def attach(files: list, get: Optional[Callable] = None, now: Optional[float] = None) -> None:
    """Записям с распознанной речью — ``about["robot"]``: что было по журналу робота. Журнала нет — без него."""
    known = [item for item in files if (item.get("about") or {}).get("speech")]
    if not known or not _loki():
        return
    sent = [item.get("at") or now or time.time() for item in known]
    try:
        journal = Journal(fetch(min(sent) - LOOK_BACK, max(sent), get))
    except (OSError, ValueError, KeyError, TypeError):
        return
    for item in known:
        about = item["about"]
        start = began(about["speech"], journal, about.get("loud") or [], about["seconds"])
        if start is not None:
            about["robot"] = told(journal, start, about["seconds"])
