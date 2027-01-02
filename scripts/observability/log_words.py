#!/usr/bin/env python3
"""Коды кейсов смотрителя логов словами (#4033): подпись строки в карточке, которую читают люди.

Имена тулов — теми же словами, что в ленте «ГОЛОВЫ» мостика (``TOOL_WORDS`` в
``src/rob_box_quest/webxr_client/src/state/mind_feed.ts``), сверку держит ``tests/unit/scripts/test_log_card.py``.
Незнакомый код остаётся кодом: лучше показать ``goal_blocked``, чем придумать ему смысл.
"""

from __future__ import annotations

import re
from typing import Callable, Dict, Mapping

TOOL_WORDS: Mapping[str, str] = {
    "navigate_to_waypoint": "поездка",
    "navigate_to_coordinates": "поездка в точку",
    "go_to_map_item": "поездка к предмету",
    "move_direction": "движение",
    "face_group": "поворот к людям",
    "find_person": "поиск человека",
    "approach_person": "подъезд к человеку",
    "follow_person": "следом за человеком",
    "follow_object": "следом за предметом",
    "observe": "наблюдение",
    "read_text": "чтение надписей",
    "hear_around": "прислушался",
    "find_sound": "поиск звука",
    "go_where_pointed": "поездка за рукой",
    "look_where_pointed": "взгляд за рукой",
    "count_squats": "счёт приседаний",
    "stop_navigation": "стоп поездки",
    "list_waypoints": "список точек",
    "save_waypoint": "сохранить точку",
    "get_current_pose": "где я",
    "memory_search": "поиск в памяти",
    "memory_save": "запись в память",
    "memory_forget": "стирание из памяти",
    "memory_context": "память",
    "get_perception_context": "что видит",
    "speak_text": "речь",
    "say_aloud": "речь",
    "listen_for_response": "слушает ответ",
    "play_sound": "звук",
    "play_animation": "анимация",
    "request_music": "музыка",
    "generate_music": "сочинить музыку",
    "edit_music": "правка музыки",
    "stop_music": "стоп музыки",
    "dj_set": "диджей-сет",
    "set_volume": "громкость",
    "set_music_volume": "громкость музыки",
    "get_battery_level": "заряд",
    "get_current_time": "время",
    "get_robot_status": "состояние робота",
    "power_off": "выключение робота",
    "search_web": "поиск в сети",
    "chimera_perform": "выступление",
}

REFUSAL_WORDS: Mapping[str, str] = {
    "person_not_in_view": "человека нет в кадре",
    "no_person_in_view": "в кадре никого",
    "person_not_found": "человек не нашёлся",
    "person_unknown": "такого человека нет в базе",
    "unknown_target": "нет такой точки",
    "lock_held": "руль занят",
    "lock_unknown": "не видно, свободен ли руль",
    "localization_guard": "потерял себя на карте",
    "localization_lost": "потерял себя на карте",
    "goal_stalled": "застрял, к цели не пробраться",
    "music_source": "не нашлось, чем сыграть",
    "aborted": "прервалось, не закончив",
    "timeout": "не успел в срок",
    "no_response": "исполнитель не ответил",
    "server_unavailable": "служба недоступна",
    "unavailable": "служба недоступна",
    "unknown_synth": "нет такого синта",
    "other": "причина словами, см. журнал робота",
}

NO_SPEECH_WORDS: Mapping[str, str] = {
    "failed": "ход упал и промолчал",
    "speech_dropped": "ответ был, но в речь не попал",
    "actions_only": "сделал и ничего не сказал",
    "query_only": "прочитал данные и не ответил",
    "sound_after_query": "на вопрос ответил одним звуком",
    "empty": "ход кончился молча",
}

FAILED_WORDS: Mapping[str, str] = {
    "deadline": "ход не уложился в срок",
    "provider": "модель не ответила",
    "nothing_to_do": "ход кончился ничем",
}

_LIMIT = 140
#: Разметка GitHub в подписи не нужна: упоминание, ссылка на карточку, жирный, тег.
_MARKUP = re.compile(r"[<>*@#`\[\]|\\]+")


def title(kind: str, code: str, public: bool = True) -> str:
    """Подпись кейса. Непубличную тему показывает только как факт: что именно — в журнале, по сигнатуре."""
    if not public:
        return "просьба с именем или названием, слова только в журнале"
    words = _BY_KIND.get(kind)
    return _plain(words(code) if words else f"{kind}: {code}")


def _plain(words: str) -> str:
    return re.sub(r"\s+", " ", _MARKUP.sub(" ", words)).strip()[:_LIMIT]


def _refused(code: str) -> str:
    tool, _, why = code.partition(":")
    named = "незнакомый тул" if tool == "?" else TOOL_WORDS.get(tool, tool)
    return f"{named} — {REFUSAL_WORDS.get(why, why)}"


def _turn(code: str) -> str:
    what, _, why = code.partition(":")
    if what == "failed":
        return FAILED_WORDS.get(why, f"ход упал: {why}")
    return f"ответ модели не годился, поправил код: {why}"


def _series(code: str) -> str:
    _, _, why = code.partition(":")
    if why.startswith("tier1:"):
        return f"быстрый ответ без слов: {why.partition(':')[2]}"
    return NO_SPEECH_WORDS.get(why, f"ход без речи: {why}")


def _uncovered(code: str) -> str:
    tools = [TOOL_WORDS.get(name, name) for name in code.partition(":")[2].split(",")]
    return f"модель позвала то, чего не было в запросе: {', '.join(tools)}"


def _odd(code: str) -> str:
    parts = dict(part.split("=", 1) for part in code.split(";") if "=" in part)
    words = f"не расслышал слово команды: {parts.get('missing', '-').replace(',', ', ')}"
    heard = parts.get("heard", "-")
    return words if heard == "-" else f"{words} (услышал: {heard.replace(',', ', ')})"


_BY_KIND: Dict[str, Callable[[str], str]] = {
    "cannot": str,
    "refused": _refused,
    "stt_cloud": lambda code: "облачное распознавание не ответило, фраза потеряна",
    "turn": _turn,
    "series": _series,
    "uncovered": _uncovered,
    "odd_stt": _odd,
}
