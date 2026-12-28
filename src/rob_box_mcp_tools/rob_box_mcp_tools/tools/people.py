#!/usr/bin/env python3
"""
people.py - тулы пульта Telegram по лицам (issue #4469, ADR-0148 «код решает, LLM говорит»).

Инструменты (срез ``telegram``: видит только агент чата Telegram, голосу и ТАРС не даны):

* :class:`PeopleListTool` - ``people_list(filter)``: лица с id, именем, кличкой, последней встречей, числом встреч и
  связью с голосом.
* :class:`PersonPhotoTool` - ``person_photo(id)``: лучший снимок лица из галереи. Тул проверяет у владельца, что
  снимок есть (сервис отдаёт JPEG байтами), и отдаёт id (``photo_id``); картинку бот Telegram берёт у владельца сам по
  этому id (байты в ``DialogOutput`` не гоняем), диск лиц на Sound Pi не читается.
* :class:`NamePersonTool` - ``name_person(id, name)``: имя лицу. Пишет владелец (``FaceStore`` в ``vision_face``);
  фразу «Готово» строит код по ответу владельца (диалог берёт её из данных исхода).
* :class:`FindSimilarTool` - ``find_similar(id)``: код владельца считает, кто похож на лицо; в чат уходит один коллаж
  с номерами 1..k, а номера -> id запоминает :class:`CollageMemory` (модель номера не угадывает).
* :class:`MergePeopleTool` - ``merge_people(target, ids | numbers | all_except)``: id записей (ТАРС и чат: «эти трое -
  один человек») или номера последнего коллажа, которые код переводит в id (нет коллажа или номер вне диапазона -
  честный отказ); подтверждение одной строкой (окно ответа диалога, ``knowledge.TOOL_QUESTIONS``) и только после «да»
  вызов владельца; фразу «склеено N, теперь у <имя> M снимков» строит код из его ответа.

Решения принимает владелец данных (сервис ``/perception/people``, ``rob_box_perception.people_service``): проверка id
по существующим записям, допустимое имя, отказ режима ``exhibition``. Тул только зовёт сервис и переводит ответ в
``MCPToolResult``: статус и причина - из ответа владельца, фраза успеха - из его данных.
"""

from __future__ import annotations

import json
import re
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from rob_box_dialog.person_names import same_person

from .. import waypoint_names
from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, wait_future

#: Сервис владельца (``vision_face_node``) и значения ``People.srv`` ``op``.
PEOPLE_SERVICE = "/perception/people"
#: Срез тулов лиц для ТАРС и пульта Telegram (``slice_policy.yaml``): список, имя лица и склейка дублей (по id; слово
#: владельца 16.12.2026 20:17Z). Снимок и похожие - только в чате (срез ``telegram``): снимок ТАРС показывает экран
#: «ЛИЦА» шлема, а не тул, коллаж похожих - картинка чата.
OPERATOR_PEOPLE_SLICE = "operator.people"
#: Поиск по имени у владельца: фильтр ``OP_LIST`` ``name:<часть имени или клички>`` (``people_service``).
NAME_FILTER_PREFIX = "name:"
#: Страница списка у владельца: ``<фильтр>@<смещение>`` (``all@30``, ``name:вася@30``; ``people_service``, #6051).
PAGE_SEPARATOR = "@"
OP_LIST, OP_PHOTO, OP_SET_NAME, OP_SIMILAR, OP_MERGE = 0, 1, 2, 3, 4
#: Сколько тул ждёт ответа владельца: чтение/запись каталога на Vision Pi - миллисекунды, потолок на сеть.
CALL_TIMEOUT_S = 6.0
#: Отказ тула, когда сервис владельца не отвечает (Vision Pi не в сети, нода не поднята).
OWNER_UNAVAILABLE = "owner_unavailable"

#: Причины отказа самих тулов склейки (до владельца): нет коллажа / коллаж про другое лицо / номер вне диапазона /
#: не выбрано ни одного номера. Фразы - ``phrases/ru.yaml``, ключи ``local.rejected.*``.
NO_COLLAGE, COLLAGE_MISMATCH, BAD_NUMBER, BAD_SELECTION = "no_collage", "collage_mismatch", "bad_number", "bad_selection"
#: Подтверждение склейки - вопрос человеку (``knowledge.TOOL_QUESTIONS``): тул без ``confirm`` только спрашивает.
NEEDS_MERGE_CONFIRMATION = "needs_merge_confirmation"
#: Сколько живёт коллаж в памяти тула: «1, 3, 5 - да» через час уже про другой разговор.
COLLAGE_TTL_S = 1800.0

#: Причины отказа самих тулов склейки (до владельца): нет коллажа / коллаж про другое лицо / номер вне диапазона /
#: не выбрано ни одного номера. Фразы - ``phrases/ru.yaml``, ключи ``local.rejected.*``.
NO_COLLAGE, COLLAGE_MISMATCH, BAD_NUMBER, BAD_SELECTION = "no_collage", "collage_mismatch", "bad_number", "bad_selection"
#: Подтверждение склейки - вопрос человеку (``knowledge.TOOL_QUESTIONS``): тул без ``confirm`` только спрашивает.
NEEDS_MERGE_CONFIRMATION = "needs_merge_confirmation"
#: Сколько живёт коллаж в памяти тула: «1, 3, 5 - да» через час уже про другой разговор.
COLLAGE_TTL_S = 1800.0
#: Склейка по id (ТАРС, чат): отказы до владельца - id не 8 знаков 0-9a-f / цель среди склеиваемых / записей больше,
#: чем примет владелец (``people_service.MERGE_MAX``, 12). Те же причины отдаёт и сам владелец.
BAD_ID, SAME_PERSON, BAD_IDS, PERSON_NOT_FOUND = "bad_id", "same_person", "bad_ids", "person_not_found"
MERGE_IDS_MAX = 12
#: id лица в аргументах: 8 знаков 0-9a-f (как в ``people_list`` и ``faces[].id``).
FACE_ID = re.compile(r"[0-9a-f]{8}")

#: ``call(op, filter, person_id, name)`` -> ``(ok, reason, data)``; в тестах подменяется. Для ``OP_MERGE`` в
#: ``filter`` идут id склеиваемых записей через запятую, в ``person_id`` - цель (поле переиспользовано, .srv не меняем).
PeopleCall = Callable[[int, str, str, str], Tuple[bool, str, Any]]


#: Список лиц службы ``/perception/people`` идёт страницами (``people_service.LIST_MAX`` = 30, ``all@<смещение>``):
#: имя ищется по всей базе, а не в 30 последних встреченных. Не больше :data:`PEOPLE_PAGES_MAX` страниц за вызов.
PEOPLE_PAGES_MAX = 20


def all_people(call: PeopleCall) -> Tuple[bool, str, List[Dict[str, Any]]]:
    """Все строки списка лиц (``OP_LIST``, фильтр ``all``) по страницам: ``(ok, причина, строки)``. Первая страница не
    пришла - отказ; оборвалась на следующей - что успели (имя могло быть в первых)."""
    rows: List[Dict[str, Any]] = []
    for page in range(PEOPLE_PAGES_MAX):
        flt = "all" if not rows else f"all{PAGE_SEPARATOR}{len(rows)}"
        ok, reason, data = call(OP_LIST, flt, "", "")
        if not ok:
            return (False, reason, []) if page == 0 else (True, "", rows)
        chunk = list((data or {}).get("people", []))
        rows.extend(chunk)
        if not chunk or len(rows) >= int((data or {}).get("total") or 0):
            break
    return True, "", rows


def person_named(said: str, labels: Sequence[str]) -> waypoint_names.Match:
    """Кого из знакомых ``labels`` назвали. Сначала - по форме слова, как точку карты: «Маше», «Седому усачу». Не вышло - как зовут людей:
    «Степаныча» - «Степан Степанович», «Сане» - «Александр» (``person_names``: тот же разбор, что у «когда встретишь Степаныча…», ADR-0182).
    Подошли несколько - не выбран никто, а в ``candidates`` все они."""
    match = waypoint_names.resolve(said, labels)
    if match.name is not None or match.candidates:
        return match
    same = tuple(label for label in labels if same_person(said, label))
    return waypoint_names.Match(same[0]) if len(same) == 1 else waypoint_names.Match(None, same)


def person_of_face(rows: Sequence[Dict[str, Any]], face_id: str) -> Optional[Dict[str, Any]]:
    """Строка списка лиц, чей ``id`` - начало ``face_id`` (``candidate_id`` наблюдения); нет - ``None``."""
    if not face_id:
        return None
    for row in rows:
        row_id = str(row.get("id") or "")
        if row_id and face_id.startswith(row_id):
            return row
    return None


def ros_people_call(node: Any) -> PeopleCall:
    """Вызов сервиса владельца по ROS: клиент один на ноду; не готов или не ответил - ``owner_unavailable``."""

    def call(op: int, flt: str, person_id: str, name: str) -> Tuple[bool, str, Any]:
        from rob_box_perception_msgs.srv import People  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        clients = node.__dict__.setdefault("_people_clients", {})
        if "client" not in clients:
            clients["client"] = node.create_client(People, PEOPLE_SERVICE)
        client = clients["client"]
        if not client.service_is_ready():
            return False, OWNER_UNAVAILABLE, {}
        request = People.Request()
        request.op, request.filter, request.person_id, request.name = op, flt, person_id, name
        future = client.call_async(request)
        if not wait_future(future, CALL_TIMEOUT_S):
            return False, OWNER_UNAVAILABLE, {}
        try:
            response = future.result()
            return bool(response.ok), str(response.reason), json.loads(response.data_json or "{}")
        except Exception:  # noqa: BLE001 - битый ответ владельца = нет ответа, а не успех
            return False, OWNER_UNAVAILABLE, {}

    return call


def _rejected(reason: str) -> MCPToolResult:
    """Отказ: статус и причина - данные результата (``execute.owner_event`` берёт их оттуда), фраза - код по причине."""
    return MCPToolResult(success=False, error=reason, message=f"Отказ: {reason}",
                         data={"status": "rejected", "reason": reason})


def _who(row: Dict[str, Any]) -> str:
    return row.get("name") or row.get("epithet") or "без имени"


def _row_line(row: Dict[str, Any]) -> str:
    seen = row.get("last_encounter") or "нет данных"
    voice = "да" if row.get("voice_linked") else "нет"
    epithet = f" ({row['epithet']})" if row.get("name") and row.get("epithet") else ""
    # Приметы записи лица (слово владельца 18.12.2026: описать человека без имени - во что одет, усы, причёска).
    look = f"; приметы: {row['look']}" if row.get("look") else ""
    return (f"{row['id']} - {_who(row)}{epithet}; встреч {row.get('encounters', 0)}; последняя {seen}; "
            f"голос: {voice}{look}")


def _offset(value: Any) -> int:
    """Смещение страницы из аргумента тула: целое ≥ 0; иное (строка, дробь, отрицательное) - первая страница."""
    if isinstance(value, bool) or not isinstance(value, int):
        return 0
    return max(0, value)


def with_next_offset(data: Dict[str, Any]) -> Dict[str, Any]:
    """Данные страницы с ``next_offset`` - откуда следующая страница (``None`` - эта последняя): «дальше» модель
    берёт отсюда, а не считает сама."""
    offset = int(data.get("offset") or 0)
    shown = int(data.get("shown", len(data.get("people", []))) or 0)
    total = int(data.get("total", shown) or 0)
    return {**data, "next_offset": offset + shown if offset + shown < total else None}


def list_message(data: Dict[str, Any]) -> str:
    """Готовый текст списка (по данным владельца): модель пересказывает его, а не пересчитывает."""
    rows: List[Dict[str, Any]] = data.get("people", [])
    if not rows:
        if data.get("offset"):
            return f"Дальше лиц нет: всего {data.get('total', 0)}."
        return f"Лиц с «{data['query']}» в имени или кличке нет." if data.get("query") else "Лиц по этому фильтру нет."
    offset = int(data.get("offset") or 0)
    shown = f", показаны {offset + 1}–{offset + len(rows)}" if offset or data.get("total") != len(rows) else ""
    head = f"Лиц: {data.get('total', len(rows))}{shown}"
    if data.get("next_offset") is not None:
        head += f"; дальше - offset={data['next_offset']}"
    return head + ".\n" + "\n".join(_row_line(r) for r in rows)


class _PeopleCalls:
    """Общее: вызов сервиса владельца. Видимость и срез объявляет каждый тул сам (каталог читает их из класса, AST):
    ``telegram_visible`` без ``llm_visible`` - пульт по людям видит только агент чата Telegram (решение Шифу, #4469)."""

    def __init__(self, node: Any, call: Optional[PeopleCall] = None) -> None:
        super().__init__(node)
        self._call = call if call is not None else ros_people_call(node)


class PeopleListTool(_PeopleCalls, MCPTool):
    """Список лиц, которых робот видел."""

    @property
    def llm_visible(self) -> bool:
        return False  # голосу личности не даётся: отдельное решение Шифу (#4469)

    @property
    def telegram_visible(self) -> bool:
        return True

    @property
    def slice(self) -> str:
        # ТАРС и пульт Telegram (#5895, слово владельца 16.12.2026 17:05Z «да, делать» на «дать ТАРС тулы лиц»)
        return "operator.people"  # OPERATOR_PEOPLE_SLICE: генератор каталога читает литерал

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def name(self) -> str:
        return "people_list"

    @property
    def read_only(self) -> bool:
        return True

    @property
    def description(self) -> str:
        return (
            "Список лиц, которых робот видел камерой: id (8 знаков), имя, кличка, когда видел последний раз, "
            "сколько встреч, связано ли лицо с голосом. Звать на «покажи лица», «кто без имени», «кого видел "
            "сегодня», «найди Васю» (query). Страница - 30 лиц, свежие первыми; «дальше», «покажи остальные», «все» - "
            "следующая страница: offset из ответа (next_offset). id из списка передавай в person_photo, name_person и "
            "merge_people как есть. Пересказывай данные результата, ничего не добавляй. Кто в кадре сейчас - не этот "
            "список, а faces в get_perception_context. "
            "У оператора в шлеме вызов сам открывает экран «ЛИЦА» с этим списком (правое крыло, вкладка «ЛИЦА ▸» "
            "справа вверху; снимки подтянутся)."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="filter", type="string", required=False, enum=["all", "unnamed", "today"],
                description="all - все; unnamed - только без имени; today - встречались сегодня. По умолчанию all.",
            ),
            MCPToolParameter(
                name="query", type="string", required=False,
                description="Имя или кличка (можно часть): «найди Васю» -> query=\"Вася\". Ищет по всей базе; "
                "filter тогда не нужен.",
            ),
            MCPToolParameter(
                name="offset", type="integer", required=False, default=0, minimum=0,
                description="С какого лица страница (0 - первая; следующая - next_offset из прошлого ответа).",
            ),
        ]

    def execute(self, filter: str = "all", query: str = "", offset: int = 0) -> MCPToolResult:
        """Список от владельца; отказ - его причина. ``query`` - поиск по имени и кличке по всей базе (фильтр
        владельца ``name:<запрос>``, #5895); ``offset`` - страница (``<фильтр>@<смещение>``, #6051)."""
        needle = " ".join(str(query or "").split())
        flt = f"{NAME_FILTER_PREFIX}{needle}" if needle else (filter or "all")
        start = _offset(offset)
        if start:
            flt = f"{flt}{PAGE_SEPARATOR}{start}"
        ok, reason, data = self._call(OP_LIST, flt, "", "")
        if not ok and needle and reason == "bad_filter":
            ok, reason, data = self._old_owner_search(needle)
        if not ok:
            return _rejected(reason or OWNER_UNAVAILABLE)
        data = with_next_offset(data)
        return MCPToolResult(success=True, data={"status": "done", **data}, message=list_message(data))

    def _old_owner_search(self, needle: str) -> Tuple[bool, str, Any]:
        """Владелец без поиска по имени (образ Vision старее этого тула): ищем в его 30 последних, честно помечая
        ``partial`` - в старых встречах тот же человек мог остаться."""
        ok, reason, data = self._call(OP_LIST, "all", "", "")
        if not ok:
            return ok, reason, data
        low = needle.lower()
        rows = [r for r in data.get("people", [])
                if low in str(r.get("name") or "").lower() or low in str(r.get("epithet") or "").lower()]
        return True, "", {"people": rows, "total": len(rows), "shown": len(rows), "filter": "name", "query": low,
                          "partial": True}


class PersonPhotoTool(_PeopleCalls, MCPTool):
    """Лучший снимок лица - в чат."""

    @property
    def llm_visible(self) -> bool:
        return False  # голосу и ТАРС не даётся: отдельное решение Шифу

    @property
    def telegram_visible(self) -> bool:
        return True

    @property
    def slice(self) -> str:
        return "telegram"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def name(self) -> str:
        return "person_photo"

    @property
    def read_only(self) -> bool:
        return True

    @property
    def description(self) -> str:
        return (
            "Прислать в чат лучший снимок лица из галереи робота. Звать на «покажи fff371fe», «как выглядит "
            "Кирилл». id - ровно 8 знаков 0-9a-f из people_list; имени вместо id тул не принимает: найди id в "
            "people_list. Картинку в чат отправляет код после вызова, ты её не описываешь и не обещаешь без вызова. "
            "Снимка нет или режим выставки - тул откажет с причиной."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [MCPToolParameter(name="id", type="string", required=True,
                                 description="id лица: 8 знаков 0-9a-f из people_list.")]

    def execute(self, id: str) -> MCPToolResult:  # noqa: A002 - имя параметра в схеме тула
        """Владелец подтвердил снимок (байты тул не несёт); id уходит боту, он заберёт снимок у владельца сам."""
        ok, reason, data = self._call(OP_PHOTO, "", id, "")
        if not ok:
            return _rejected(reason or OWNER_UNAVAILABLE)
        who = _who(data)
        # «Отправил» говорит бот после send_photo (person_photo.sent_phrase). message тула сюда не кладём:
        # до Bot API файла ещё нет, а query_fallback иначе скажет «отправляю» как уже сделанное (ADR-0148).
        return MCPToolResult(success=True, message="",
                             data={"status": "done", "id": data["id"], "photo_id": data["id"],
                                   "caption": f"{data['id']} - {who}"})


class NamePersonTool(_PeopleCalls, MCPTool):
    """Дать или сменить имя лица."""

    #: Событие владельца - ответ его сервиса: имя читается из базы после записи (``stored_name``).
    event_source = "srv:/perception/people"

    @property
    def llm_visible(self) -> bool:
        return False  # голосу личности не даётся: отдельное решение Шифу (#4469)

    @property
    def telegram_visible(self) -> bool:
        return True

    @property
    def slice(self) -> str:
        # ТАРС и пульт Telegram (#5895, слово владельца 16.12.2026 17:05Z «да, делать» на «дать ТАРС тулы лиц»)
        return "operator.people"  # OPERATOR_PEOPLE_SLICE: генератор каталога читает литерал

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def name(self) -> str:
        return "name_person"

    @property
    def idempotent(self) -> bool:
        return True

    @property
    def description(self) -> str:
        return (
            "Дать или сменить имя лицу в базе лиц робота. Звать на «назови fff371fe Кириллом», «это Кирилл» про "
            "лицо из списка, «этого в кадре зови Вася» про лицо в кадре. id - ровно 8 знаков 0-9a-f из people_list "
            "или поле id лица в faces get_perception_context (лицо в кадре; id нет - лицо ещё не в базе, назвать "
            "нельзя); имя - до 40 знаков: буквы, цифры, пробел, "
            "точка, дефис, апостроф. Имя записывает владелец базы, а фразу «Готово» говорит код по его ответу: "
            "не пиши «записал» сам. В память (memory_save) id лица не клади."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(name="id", type="string", required=True,
                             description="id лица: 8 знаков 0-9a-f из people_list или faces[].id кадра."),
            MCPToolParameter(name="name", type="string", required=True,
                             description="Имя, как его назвал человек (в чате или оператор), до 40 знаков."),
        ]

    def execute(self, id: str, name: str) -> MCPToolResult:  # noqa: A002 - имя параметра в схеме тула
        """Запись имени владельцем; ``stored_name`` - имя, прочитанное из базы после записи (доказательство)."""
        ok, reason, data = self._call(OP_SET_NAME, "", id, name)
        if not ok:
            return _rejected(reason or OWNER_UNAVAILABLE)
        stored, previous = data.get("name"), data.get("previous_name")
        if not stored:  # владелец принял, но имя из базы не прочиталось: успеха не говорим
            return _rejected("no_evidence")
        previous = previous if previous and previous != stored else None  # то же имя - не «было X, стало X»
        before = f" (было «{previous}»)" if previous else ""
        return MCPToolResult(success=True, message=f"Готово: лицо {data['id']}{before} теперь {stored}.",
                             data={"status": "done", "id": data["id"], "stored_name": stored,
                                   "previous_name": previous})


@dataclass(frozen=True)
class Collage:
    """Последний коллаж «найди похожих»: искомое лицо, номера -> id (8 знаков) и когда он собран."""

    target: str
    target_name: Optional[str]
    ids: Tuple[str, ...]  # ids[n - 1] - id плитки с номером n
    made_at: float


class CollageMemory:
    """Номера коллажа -> id хранит код, а не модель (#4469, ADR-0148): модель говорит «1, 3, 5», перевод в id - здесь.

    Помнит только последний коллаж и недолго (:data:`COLLAGE_TTL_S`): номера без коллажа или со старого коллажа
    ничего не значат. Состояние живёт в процессе тулов (``mcp_server``), потому что перевод номеров идёт в тулах до
    вызова владельца; окно ответа на подтверждение - отдельно, в сессии диалога (``tool_ask``)."""

    def __init__(self, clock: Callable[[], float] = time.time, ttl_s: float = COLLAGE_TTL_S) -> None:
        self._clock, self._ttl = clock, ttl_s
        self._last: Optional[Collage] = None

    def remember(self, target: str, target_name: Optional[str], ids: Sequence[str]) -> None:
        self._last = Collage(target, target_name, tuple(ids), self._clock())

    def latest(self) -> Optional[Collage]:
        last = self._last
        return last if last is not None and self._clock() - last.made_at <= self._ttl else None

    def forget(self) -> None:
        self._last = None


#: Память коллажа по умолчанию - одна на процесс: ``find_similar`` пишет, ``merge_people`` читает.
COLLAGES = CollageMemory()


def _whole(values: Any) -> Optional[List[int]]:
    """Список целых из аргумента тула или ``None``, если это не список целых (``True``, дробь, строка - не номер)."""
    if values in (None, ""):
        return []
    if not isinstance(values, (list, tuple)):
        values = [values]
    if any(isinstance(v, bool) or not isinstance(v, int) for v in values):
        return None
    return list(values)


def choose_ids(collage: Collage, numbers: Any, all_except: Any) -> Tuple[List[str], str]:
    """Номера выбора -> id по коллажу. Возвращает ``(id, причина отказа)``: причина пуста, когда выбор годится.

    ``numbers`` - выбранные номера; ``all_except`` - «все, кроме». Нужно ровно одно из двух. Номер вне ``1..k`` или не
    целое - ``bad_number``; ничего не выбрано (или оба поля, или исключили всё) - ``bad_selection``."""
    chosen, excluded = _whole(numbers), _whole(all_except)
    if chosen is None or excluded is None:
        return [], BAD_NUMBER
    if bool(chosen) == bool(excluded):  # оба или ни одного
        return [], BAD_SELECTION
    if any(not 1 <= n <= len(collage.ids) for n in chosen + excluded):
        return [], BAD_NUMBER
    picked = chosen if chosen else [n for n in range(1, len(collage.ids) + 1) if n not in set(excluded)]
    ordered = sorted(set(picked))
    return [collage.ids[n - 1] for n in ordered], "" if ordered else BAD_SELECTION


def _given(values: Any) -> bool:
    """Аргумент выбора передан (непустой список или значение)."""
    return values not in (None, "", [], ())


def given_ids(target: Any, ids: Any) -> Tuple[str, List[str], str]:
    """id цели и склеиваемых записей из аргументов тула -> ``(цель, id без повторов, причина отказа)``: каждый - 8 знаков
    0-9a-f (полный id владельца режется до 8), иначе ``bad_id``; цель среди склеиваемых - ``same_person``; записей
    больше :data:`MERGE_IDS_MAX` - ``bad_ids``. Есть ли такие записи, проверяет владелец."""
    into = str(target or "").strip().lower()[:8]
    values = ids if isinstance(ids, (list, tuple)) else [ids]
    sources = list(dict.fromkeys(str(value or "").strip().lower()[:8] for value in values))
    if not FACE_ID.fullmatch(into) or not sources or not all(FACE_ID.fullmatch(value) for value in sources):
        return into, [], BAD_ID
    if into in sources:
        return into, [], SAME_PERSON
    if len(sources) > MERGE_IDS_MAX:
        return into, [], BAD_IDS
    return into, sources, ""


def _plural(n: int, one: str, few: str, many: str) -> str:
    if n % 10 == 1 and n % 100 != 11:
        return one
    return few if 2 <= n % 10 <= 4 and not 12 <= n % 100 <= 14 else many


def similar_message(data: Dict[str, Any]) -> str:
    """Текст к коллажу по данным владельца: номер, id, имя и сходство каждого кандидата."""
    rows: List[Dict[str, Any]] = data.get("candidates", [])
    who = data.get("name") or "без имени"
    if not rows:
        return f"Похожих на {data['id']} ({who}) не нашёл."
    lines = [f"{r['n']}. {r['id']} - {r.get('name') or 'без имени'}, сходство {round(float(r['similarity']) * 100)}%"
             + (" (тёзка)" if r.get("same_name") else "") for r in rows]
    return f"Похожие на {data['id']} ({who}): {len(rows)}. Коллаж в чате.\n" + "\n".join(lines)


def merge_question(count: int, name: Optional[str], target: str, known: bool = True) -> str:
    """Подтверждение одной строкой перед слиянием: «Склеиваю 3 записи в «Имя» (71cda108)? Скажи «да, склей».».
    ``known=False`` - имени цели владелец не сказал (нет снимка, режим выставки): «в запись 71cda108», а не «без
    имени» - у записи имя могло быть."""
    noun = _plural(count, "запись", "записи", "записей")
    into = f"«{name or 'без имени'}» ({target})" if known else f"запись {target}"
    return f"Склеиваю {count} {noun} в {into}? Скажи «да, склей»."


def merge_summary(data: Dict[str, Any]) -> str:
    """Фраза исхода по факту владельца: «Склеено N, теперь у <имя> M снимков.» (имя и число - из базы после записи)."""
    who = data.get("name") or f"лица {data['id']}"
    gallery = int(data.get("gallery") or 0)
    shots = _plural(gallery, "снимок", "снимка", "снимков")
    return f"Склеено {data['merged']}, теперь у {who} {gallery} {shots}."


class _CollageCalls(_PeopleCalls):
    """Тулы коллажа делят память номеров (:class:`CollageMemory`)."""

    def __init__(self, node: Any, call: Optional[PeopleCall] = None, memory: Optional[CollageMemory] = None) -> None:
        super().__init__(node, call)
        self._memory = memory if memory is not None else COLLAGES


class FindSimilarTool(_CollageCalls, MCPTool):
    """Найти записи, похожие на лицо: код считает сходство, коллаж уходит в чат."""

    #: Событие владельца - ответ его сервиса: кандидатов и коллаж собирает FaceStore на Vision Pi.
    event_source = "srv:/perception/people"

    @property
    def llm_visible(self) -> bool:
        return False  # голосу и ТАРС не даётся: пульт по лицам только в Telegram (#4469)

    @property
    def telegram_visible(self) -> bool:
        return True

    @property
    def slice(self) -> str:
        return "telegram"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def name(self) -> str:
        return "find_similar"

    @property
    def read_only(self) -> bool:
        return True

    @property
    def description(self) -> str:
        return (
            "Найти в базе лиц записи, похожие на данное (дубли одного человека): код сравнивает лица, ты не решаешь, "
            "кто похож. В чат уходит ОДИН коллаж: снимки с крупными номерами 1, 2, 3…, под каждым id и сходство; "
            "дубли с тем же именем первыми. Звать на «найди похожих», «найди дубли 71cda108». id - 8 знаков 0-9a-f "
            "из people_list. Дальше человек пишет номера («1, 3, 5 - да», «все, кроме 2»): склей их тулом "
            "merge_people, номера не переводи в id сам. Коллаж отправляет код после вызова."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [MCPToolParameter(name="id", type="string", required=True,
                                 description="id лица, для которого ищем дубли: 8 знаков 0-9a-f.")]

    def execute(self, id: str) -> MCPToolResult:  # noqa: A002 - имя параметра в схеме тула
        """Кандидаты от владельца; номера -> id запоминает код (``CollageMemory``), картинку коллажа несёт бот."""
        ok, reason, data = self._call(OP_SIMILAR, "", id, "")
        if not ok:
            return _rejected(reason or OWNER_UNAVAILABLE)
        rows = data.get("candidates", [])
        if not rows:
            self._memory.forget()  # старые номера про другое лицо: не оставляем
            return MCPToolResult(success=True, message=similar_message(data),
                                 data={"status": "done", "id": data["id"], "candidates": [],
                                       "summary": similar_message(data)})
        self._memory.remember(data["id"], data.get("name"), [r["id"] for r in rows])
        return MCPToolResult(success=True, message=similar_message(data),
                             data={"status": "done", "id": data["id"], "candidates": rows, "photo_id": data["id"],
                                   "photo_kind": "collage", "summary": f"Похожих на {data['id']}: {len(rows)}, коллаж выше. Назови номера.",
                                   "caption": f"Похожие на {data['id']} ({data.get('name') or 'без имени'})"})


class MergePeopleTool(_CollageCalls, MCPTool):
    """Склеить дубли лица: по id записей (ТАРС, чат) или по номерам последнего коллажа (чат)."""

    #: Событие владельца - ответ его сервиса: число склеенных и имя читаются из базы после записи.
    event_source = "srv:/perception/people"

    @property
    def llm_visible(self) -> bool:
        return False  # необратимое: голосу личности не даётся; ТАРС и пульт Telegram - только после «да» человека

    @property
    def telegram_visible(self) -> bool:
        return True

    @property
    def slice(self) -> str:
        # ТАРС и пульт Telegram: слово владельца в шлеме 16.12.2026 20:10-20:17Z («объединить тихий капюшон, денчик и
        # задумчивый странник - это один и тот же человек», «нет функции слияния»); до того - только чат (#4469)
        return "operator.people"  # OPERATOR_PEOPLE_SLICE: генератор каталога читает литерал

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def name(self) -> str:
        return "merge_people"

    @property
    def description(self) -> str:
        return (
            "Склеить дубли одного человека в запись target (обычно в ту, что с именем). Кого вливать - ровно одно из "
            "трёх: ids - id записей из people_list или faces[].id кадра («тёмный силуэт и Литвин - один человек» -> "
            "target=id Литвина, ids=[id силуэта]); numbers - номера последнего коллажа find_similar («1, 3, 5 - да»); "
            "all_except - все номера коллажа, кроме этих («все, кроме 2»). Номера переводит в id код, id не выдумывай. "
            "Без confirm тул только спрашивает (needs_merge_confirmation), confirm=true - после «да» человека. Слияние "
            "делает владелец базы с бэкапом, а фразу «склеено N, теперь у … M снимков» говорит код по его ответу: не "
            "пиши «склеил» сам."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(name="target", type="string", required=True,
                             description="id лица, в которое склеиваем (обычно запись с именем): 8 знаков."),
            MCPToolParameter(name="ids", type="array", required=False,
                             items=MCPToolParameter(name="id", type="string", description="id лица: 8 знаков 0-9a-f."),
                             description="id записей, которые влить в target: из people_list или faces[].id кадра."),
            MCPToolParameter(name="numbers", type="array", required=False,
                             items=MCPToolParameter(name="n", type="integer", description="Номер с коллажа."),
                             description="Номера коллажа, которые склеить (человек сказал «1, 3, 5 - да»)."),
            MCPToolParameter(name="all_except", type="array", required=False,
                             items=MCPToolParameter(name="n", type="integer", description="Номер с коллажа."),
                             description="Склеить все номера коллажа, кроме этих («все, кроме 2»)."),
            MCPToolParameter(name="confirm", type="boolean", required=False, default=False,
                             description="true - только после того, как человек ответил «да» на вопрос «Склеиваю …?» "
                                         "(его задаёт сам тул ответом needs_merge_confirmation)."),
        ]

    def execute(self, target: str, ids: Any = None, numbers: Any = None, all_except: Any = None, confirm: Any = False,
                **_: Any) -> MCPToolResult:
        """Кого склеить (id или номера коллажа) -> вопрос -> слияние у владельца; отказ - причина, а не тихое «готово»."""
        chosen = self._by_ids(target, ids, numbers, all_except) if _given(ids) else self._by_collage(target, numbers,
                                                                                                    all_except)
        if isinstance(chosen, MCPToolResult):
            return chosen
        into, name, sources, known = chosen
        if not (confirm is True or str(confirm).lower() == "true"):
            question = merge_question(len(sources), name, into, known)
            return MCPToolResult(success=False, error=question, message=question,
                                 data={"status": "rejected", "reason": NEEDS_MERGE_CONFIRMATION, "question": question,
                                       "count": len(sources)})
        ok, reason, data = self._call(OP_MERGE, ",".join(sources), into, "")
        if not ok:
            return _rejected(reason or OWNER_UNAVAILABLE)
        if not data.get("merged"):  # владелец принял, но склеенных нет: успеха не говорим
            return _rejected("merge_unconfirmed")
        self._memory.forget()  # слитых записей нет: номера коллажа больше не про них
        return MCPToolResult(success=True, message=merge_summary(data),
                             data={"status": "done", "id": data["id"], "merged": data["merged"],
                                   "stored_name": data.get("name"), "gallery": data.get("gallery"),
                                   "summary": merge_summary(data), "backup": data.get("backup")})

    def _by_collage(self, target: str, numbers: Any, all_except: Any):
        """Номера последнего коллажа -> ``(цель, её имя, id, имя известно)`` или отказ."""
        collage = self._memory.latest()
        if collage is None:
            return _rejected(NO_COLLAGE)
        if (target or "").strip().lower()[:8] != collage.target:
            return _rejected(COLLAGE_MISMATCH)
        sources, refusal = choose_ids(collage, numbers, all_except)
        if refusal:
            return _rejected(refusal)
        return collage.target, collage.target_name, sources, True

    def _by_ids(self, target: str, ids: Any, numbers: Any, all_except: Any):
        """id записей (ТАРС: «эти трое - один человек») -> ``(цель, её имя, id, имя известно)`` или отказ. Имя цели - у
        владельца (``OP_PHOTO`` отдаёт имя и кличку записи), не со слов модели: человек подтверждает то, что склеится."""
        if _given(numbers) or _given(all_except):
            return _rejected(BAD_SELECTION)
        into, sources, refusal = given_ids(target, ids)
        if refusal:
            return _rejected(refusal)
        ok, reason, data = self._call(OP_PHOTO, "", into, "")
        if not ok and reason in (PERSON_NOT_FOUND, "ambiguous_id"):
            return _rejected(reason)
        name = None
        if ok:  # нет снимка или режим выставки - имени для вопроса нет, склейку всё равно проверит владелец
            name = (data or {}).get("name") or (data or {}).get("epithet")
        return into, name, sources, ok


__all__ = ["COLLAGES", "CollageMemory", "FindSimilarTool", "MergePeopleTool", "NamePersonTool", "PeopleListTool",
           "PersonPhotoTool", "choose_ids", "list_message", "merge_question", "merge_summary", "person_named", "ros_people_call",
           "similar_message"]
