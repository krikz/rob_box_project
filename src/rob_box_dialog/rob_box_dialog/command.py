"""Команда LLM — узкий слот ответа хода (ADR-0150 §4.1; ADR-0148 «код решает, LLM говорит»).

LLM на каждом ходе отдаёт ОДНУ команду: речь, вопрос, до трёх действий, выступление, экспрессия. :func:`parse`
собирает её из ``tool_calls``, JSON или свободного текста с JSON-объектом; :func:`validate` проверяет по таблицам
:mod:`.knowledge` и JSON-схемам каталога тулов. Невалидно — :class:`Invalid` со списком нарушений (:class:`Violation`)
без вопроса человеку: ход закрывает провал (рефлекс ``failed``). :func:`explain` — нарушения словами для модели: мост режима команд возвращает их
tool-результатом, один раз на ответ (мост, решение Шифу 21.10; ADR-0148 п.2).

Речь человеку просим не длиннее ``SPEECH_MAX_CHARS``, а проверяем по ``SPEECH_ACCEPT_MAX_CHARS``: длиннее —
нарушение ``VIOLATION_SPEECH_TOO_LONG``; одно оно у команды (:func:`overlong_only`) — мост даёт модели ход компактнее, и
после него длинно — речь ужимает код (:func:`fit_speech`).

Косметику код выбрасывает, а не отвергает команду целиком: ``knowledge.DROPPABLE`` - единственная таблица того,
что можно выбросить (earcon не из перечня, лишний аргумент ``play_animation``: необязательный аргумент-подсказка
тула с значением не из перечня - ``auto`` или выброс, ``DROPPABLE.soft_args``); выброшенное - в ``Command.dropped``
(лог ``fields_dropped``). Нет обязательного аргумента или тула - команда невалидна, как раньше.

:class:`Form` — форма команды ХОДА: какие поля модели можно на эту реплику. Ход ставит её на время вызова LLM
(:func:`turn_form`), мост строит по ней схему (:func:`form_schema`), :func:`validate` по ней же судит ответ — одно
решение кода в одном месте, не правило в промпте.
"""

from __future__ import annotations

import contextvars
import json
import unicodedata
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from types import MappingProxyType
from typing import Any, Callable, Collection, Dict, FrozenSet, Iterator, List, Mapping, Optional, Sequence, Tuple, Union

from rob_box_core.tool_catalog import get_tool
from rob_box_dialog import action_chain
from rob_box_dialog import cast as perform_cast
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog import waypoint_names
from rob_box_dialog.cast import Role
from rob_box_dialog.expression import shows
from rob_box_dialog.face_scene import FIELDS as FACE_FIELDS, FaceScene, problem as face_problem
from rob_box_dialog.words import (approach_promised, done_claims, going_claims, has_form, music_promises,
                                  search_promises, voice_promises)

#: Поля команды и экспрессии — из той же схемы, что видит LLM (:func:`knowledge.command_schema`).
_COMMAND_FIELDS: Tuple[str, ...] = tuple(kn.command_schema("json")["properties"])
_EXPRESSION_FIELDS: Tuple[str, ...] = tuple(kn.command_schema("json")["properties"]["expression"]["properties"])


@dataclass(frozen=True)
class Expression:
    """Экспрессия хода: эмоция, жест, earcon, сцена лица — enum из :mod:`.knowledge`; ``duration_s`` — сколько держать
    лицо команды, секунды (к пределам показа его приводит ``expression.show_seconds``), ``None`` — не задано."""

    emotion: str = "neutral"
    gesture: Optional[str] = None
    earcon: Optional[str] = None
    #: TODO(PR-8, ADR-0150 §5.5.9): исполнитель v2 шлёт ``face.to_dict()`` в ``ExpressionRequest.face_json``; проверка
    #: общая с v1 (``play_animation(face=...)``) - :func:`rob_box_dialog.face_scene.validate`.
    face: Optional[FaceScene] = None
    duration_s: Optional[float] = None


@dataclass(frozen=True)
class ToolCall:
    """Вызов тула из ``available_tools``; аргументы проверяются по JSON-схеме каталога.

    ``say`` — реплика остановки (rob_box_project#5756): слова модели, что стояли тулом речи сразу за этим действием
    после поездки (:func:`_stop_speech`). Их говорит шаг вереницы, когда действие сделано (``turn.say_at_stop``);
    действием они не являются.

    ``then`` — поручение на остановке (``knowledge.STOP_BRIEF_FIELD``, rob_box_project#5756 шаг 2): что сделать по
    приезде, словами модели. Его исполняет ход модели после этой поездки (``turn.brief_at_stop``): слова заранее не
    написать, когда они зависят от того, кого робот там увидит."""

    tool: str
    args: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))
    say: Optional[str] = None
    then: Optional[str] = None


@dataclass(frozen=True)
class Ask:
    """Вопрос с ожиданием ответа: ``text`` — слова LLM, ``key`` — шаблон ``phrases/ru.yaml`` (вопрос кода)."""

    expects: str = "free"
    text: Optional[str] = None
    key: Optional[str] = None


@dataclass(frozen=True)
class Goal:
    """Цель маршрута (``knowledge.GOAL_FIELD``, rob_box_project#6270): что делать (``kind`` из ``GOAL_KINDS``), сколько
    (``target``) и чем (``item``, слово для пометки хода; может быть пустым)."""

    kind: str
    target: int
    item: str = ""


@dataclass(frozen=True)
class Performance:
    """Выступление (§5.6.3): сегменты — содержимое, а не отчёт. ``from_segment`` — с какого править (edit_pending);
    его выбирает код (хост выступления: первый ещё не отданный на звучание), LLM его не задаёт — разбор
    отбрасывает это поле из ответа модели.

    Роли: ``cast`` — герои с репликами (имя и пол), ``role_per_segment`` — чья реплика в сегменте (``""`` —
    рассказчик); их называет модель. ``voice_per_segment`` — голос каждого сегмента, его решает КОД
    (:func:`validate` → :mod:`.cast`): у роли один голос на всё выступление, песня и рэп — голосом робота; ``""`` —
    текущий голос робота. Голос робота он не меняет: это ``set_voice`` (только по явной просьбе)."""

    kind: str
    segments: Tuple[str, ...]
    backing: str = "none"
    expression_per_segment: Optional[Tuple[Expression, ...]] = None
    from_segment: int = 0
    voice_per_segment: Optional[Tuple[str, ...]] = None
    cast: Optional[Tuple[Role, ...]] = None
    role_per_segment: Optional[Tuple[str, ...]] = None


@dataclass(frozen=True)
class Command:
    """Одна команда хода. ``dropped`` — поля, которые разбор или валидатор отбросили, не отвергая команду (сцена
    лица, лишние поля экспрессии); ``moved`` — поля, которые разбор переложил на их место: слоты лица из
    ``expression`` в ``expression.face`` (§5.5.9: DeepSeek кладёт их на уровень выше) и ``edit_pending`` из
    ``perform`` в команду (DeepSeek кладёт флаг правки внутрь выступления).

    ``voice`` — голос реплики ``speech``/``ask`` (не голос робота: его меняет ``set_voice``).

    ``unasked`` — поездки к цели (``knowledge.TRIP_ASK_TOOLS``), которых срез хода не дал: человек не назвал движение
    глаголом, а модель решила ехать (rob_box_project#6159). Такую команду ход не исполняет, а предлагает
    (``trip_ask``): «да» исполняет её код. Ставит мост команд (``command_bridge.trip_offer``) только в ходе, где форма
    это разрешает (``Form.trip_offer``); разбор ответа модели поле не читает."""

    speech: Optional[str] = None
    voice: Optional[str] = None
    ask: Optional[Ask] = None
    actions: Tuple[ToolCall, ...] = ()
    perform: Optional[Performance] = None
    when: str = "after_current"
    edit_pending: bool = False
    expression: Expression = Expression()
    passed: Optional[str] = None
    dropped: Tuple[str, ...] = ()
    moved: Tuple[str, ...] = ()
    unasked: Tuple[str, ...] = ()
    #: Цель маршрута (:class:`Goal`, rob_box_project#6270) - только рядом с вереницей; ``None`` - цели нет.
    goal: Optional[Goal] = None
    #: Сколько по цели маршрута сделано в этом ходе (``knowledge.GOAL_DONE_FIELD``); ``None`` - модель не отметила.
    goal_done: Optional[int] = None


@dataclass(frozen=True)
class Violation:
    """Одно нарушение: машинная причина, где именно, и что допустимо (перечень из :mod:`.knowledge` или схемы)."""

    reason: str
    detail: str = ""
    allowed: Tuple[str, ...] = ()


@dataclass(frozen=True)
class Invalid:
    """Невалидный ответ LLM: машинная причина (первого нарушения), подробность для лога и все найденные нарушения
    (пусто — одно, ``reason``/``detail``). Человеку ничего не говорится: ход закрывается как ``failed``."""

    reason: str
    detail: str = ""
    violations: Tuple[Violation, ...] = ()
    #: Действия отвергнутой команды, допустимые каждое само по себе (не ``query``): после повтора моста ход
    #: исполняет их и говорит итог кодом, а не молчит (решение Шифу 23.10).
    salvage: Tuple[ToolCall, ...] = ()

    @property
    def all(self) -> Tuple[Violation, ...]:
        return self.violations or (Violation(self.reason, self.detail),)


@dataclass(frozen=True)
class Busy:
    """Что занято сейчас — классы действий и ACTIVE-сегмент выступления (заполняет планировщик, PR-7b) - и каталог
    голосов ролей звучащего провайдера TTS (пусто - каталог неизвестен: голоса сегментов тогда не решаются
    заново и не сверяются - так перепроверяется уже решённая команда).

    ``voice_genders`` — пол голосов каталога ``(голос, пол)``: по нему код даёт голос роли; ``cast`` — роли
    идущего выступления и их голоса ``(ключ роли, голос)``: правка выступления их не перекрашивает.
    ``voice_catalogue`` — все голоса звучащего провайдера (``tts_voice_registry.voices_for``), не каталог ролей:
    по нему сверяется явно названный голос реплики и строится enum схемы (пусто — не сверяется и enum как раньше,
    из ``voices``). Роли (``voices``) не расширяются: каст марафона в роли не идёт (#3998, #4084, #5103).

    ``driving`` — робот в пути: тул поездки этого агента ещё не ответил (``execute.Executor.trips``,
    rob_box_project#5524). Тогда «еду к точке …» в речи - правда, а не слова без действия."""

    classes: FrozenSet[str] = frozenset()
    active_segment: Optional[int] = None
    voices: Tuple[str, ...] = ()
    voice_genders: Tuple[Tuple[str, str], ...] = ()
    cast: Tuple[Tuple[str, str], ...] = ()
    voice_catalogue: Tuple[str, ...] = ()
    driving: bool = False

    def role_pool(self) -> Tuple[Tuple[str, str], ...]:
        """Каталог ролей для :func:`.cast.assign`: голоса ``voices`` в их порядке и их пол (неизвестен — ``""``)."""
        genders = dict(self.voice_genders)
        return tuple((voice, genders.get(voice, "")) for voice in self.voices)

    def line_voices(self) -> Tuple[str, ...]:
        """Голоса реплики для enum схемы и сверки явного голоса: каталог провайдера, а не роли.

        Пустой каталог — ``voices`` (старые вызовы и перепроверка вне хода). Роли отсюда не растут."""
        return self.voice_catalogue or self.voices


Result = Union[Command, Invalid]


@dataclass(frozen=True)
class Form:
    """Форма команды хода (ADR-0148 п.2: выбор сужает структура, а не правило в промпте).

    ``passed`` — модели можно «промолчать»: только при подхвате бэклога. Адресованность реплики решил код
    (``address.py``), и на адресованную реплику молчанием не ответить (решение Шифу 22.10; n813 23.10: «Робот, тишина?»
    → ``passed`` → «Хм, я задумался…»). ``voice`` — модели можно задать голос реплики (``Command.voice``): человек в
    этой реплике просил о голосе (``tools_view.voice_asked``; n109 23.10: на вопрос про звуки DeepSeek сам включил
    female-shaonv). ``sing`` — путь пения, решённый кодом до модели (id кандидата ``live:song``/``generate:…``
    от хоста, ``knowledge.SING_FORMS``): живое — только ``perform`` под синт-подложку, генерация и трек закрыты;
    генерация — ``generate_music``, петь выступлением нельзя. ``sing_over`` — музыка уже играет при живом пении («под
    этот бит зачитай рэп», n810): играющее и есть подложка, выступление поверх без второго бита и без вопроса о смене
    (``knowledge.SING_FORMS["live_over"]``). ``backing`` — модели можно заказать подложку сказке, анекдоту и стиху
: только когда человек сам назвал музыку в этой реплике (``tools_view.music_asked``); иначе подложка у этих
    видов по умолчанию закрыта (``knowledge.PERFORM_BACKING_BY_KIND``), у песни и рэпа - как была.
    ``speech_required`` — последняя итерация хода после выполненного запроса (живой 28.10 13:40: «скажи обо мне
    пять фактов» — девять результатов памяти, а ответ последнего вызова — одно лицо без слов): данные у модели, читать
    больше нечем; ответ без слов — нарушение валидатора ``VIOLATION_SPEECH_REQUIRED`` (:func:`_check_answered`:
    до ``SPEECH_PUSHES_MAX`` повторов хода за словами, затем страховка - код говорит по данным,
    ``turn.query_answer``). Схему поле не меняет: ``required: [speech]`` спорил бы с
    ``VIOLATION_SPEECH_WITH_ACTIONS`` - слышимое действие (звук, музыка) после запроса законно без слов, а со словами -
    нарушение. Ставит его ход (``turn.answer_form``). ``library`` — реплика просит найти в библиотеке
    (``tools_view.library_asked``, #5093): ``memory_save`` вне среза и вне команды. Запись памяти таким ходом не
    исполняет поиск, и нарушение своё (``VIOLATION_LIBRARY_REQUEST``), не ``tool_not_available``: мост по тому срез
    расширяет. ``needs_speech`` — реплика просит говорить (``tools_view.speech_asked``, #5094): ход нельзя закрыть
    только тем, чего не слышно (``SILENT_DONE_TOOLS``, ``INAUDIBLE_TOOLS``, одно лицо). Нарушение своё
    (``VIOLATION_SPEECH_ASKED``). Поле не в ``FORM_FIELDS``: схему не закрывает, речь рядом с тихой анимацией законна.
    ``abilities`` — человек спросил, что робот умеет (``tools_view.abilities_asked``, #5538): ответ — рассказ об
    умениях, «включаю музыку» и «ищу в интернете» в нём — описание, а не обещание действия; гарды обещаний музыки,
    голоса и поиска такой ход не судят. Тоже не в ``FORM_FIELDS``.
    По умолчанию всё открыто — так зовут валидатор вне хода (режим команд v1, тесты)."""

    passed: bool = True
    voice: bool = True
    sing: str = ""
    sing_over: bool = False
    backing: bool = True
    speech_required: bool = False
    #: Реплика хода: «химер» в живом пении переводит форму в семью ``chimera`` (#5074). Пусто — как раньше.
    #: В равенстве формы не участвует: тесты и сброс хода сравнивают поля решения, не текст реплики.
    text: str = field(default="", compare=False)
    library: bool = False
    needs_speech: bool = False
    abilities: bool = False
    #: Ход остановки маршрута (``knowledge.STOP_SOURCE``, rob_box_project#5756 шаг 2): робота только что привезла
    #: вереница - «приехал» и «еду дальше» в его словах правда и без тула движения в команде
    #: (``knowledge.STOP_TRUE_CLAIMS``). Не в ``FORM_FIELDS``: схему не закрывает.
    on_route: bool = False
    #: Ход может предложить поездку, которой человек не просил глаголом (``Command.unasked``, ``trip_ask``): мост
    #: команд не повторяет запрос с ``tool_not_available``, а отдаёт команду ходу - тот спросит «Поехать: …?». Ставит
    #: ход (``turn.trips_offered``): адресованная реплика Личности не на остановке маршрута и не подхват бэклога. Не в
    #: ``FORM_FIELDS``: схему не закрывает. Вне хода закрыто.
    trip_offer: bool = False
    #: Имена точек активной карты (порт хода ``waypoints``: тема ``/navigation/waypoints``, rob_box_project#6159):
    #: поездка к точке не из них - нарушение ``VIOLATION_UNKNOWN_WAYPOINT`` (:func:`_check_waypoints`). ``None`` -
    #: реестр неизвестен (вне хода, хост без темы, карты нет): точки не сверяются. Не в ``FORM_FIELDS``.
    waypoints: Optional[Tuple[str, ...]] = None
    #: Имена и клички знакомых лиц (порт хода ``people``: тема ``/perception/people/names``, rob_box_project#6159):
    #: поиск или подъезд по имени не из них - нарушение ``VIOLATION_UNKNOWN_PERSON`` (:func:`_check_people`). ``None`` -
    #: имён не знаем: не сверяются. Не в ``FORM_FIELDS``.
    people: Optional[Tuple[str, ...]] = None
    #: Можно поставить цель маршрута (``knowledge.GOAL_FIELD``, rob_box_project#6270): не в ходе на остановке - оттуда
    #: маршрут не начинают. Вне хода открыто.
    goal: bool = True
    #: Можно отметить сделанное по цели (``knowledge.GOAL_DONE_FIELD``): идёт вереница с целью. Вне хода открыто.
    goal_done: bool = True

    def closed(self) -> Tuple[str, ...]:
        """Поля команды, которых в этом ходе нет (порядок ``knowledge.FORM_FIELDS``)."""
        return tuple(name for name in kn.FORM_FIELDS if not getattr(self, name))

    @property
    def sing_form(self) -> Optional[kn.SingForm]:
        """Что форма хода закрывает и требует по пути пения; не пение — ``None``.

        Семья ``chimera`` берёт действие из реплики (:func:`knowledge.chimera_form_actions`): «спой» —
        ``sing``, «скажи» — ``speak``, «сыграй» — ``play``. Строка :data:`knowledge.SING_FORMS` остаётся
        действием пения; подмена на ходе не пишет в неё. Семья ``creature`` берёт из реплики существо:
        в перечнях тула остаются оно и его вызовы (:func:`knowledge.creature_form`, rob_box_project#5542).
        """
        family = kn.sing_family(self.sing, self.sing_over, self.text)
        if family == "creature":
            return kn.creature_form(kn.creature_asked(self.text))
        form = kn.SING_FORMS.get(family)
        if form is None or family != "chimera":
            return form
        actions = kn.chimera_form_actions(self.text, self.sing)
        return form if form.tool_actions == actions else replace(form, tool_actions=actions)

    def closed_tools(self) -> Tuple[str, ...]:
        """Тулы, которых в этом ходе нет: путь пения и библиотечная просьба (вне среза и вне команды)."""
        form = self.sing_form
        sing = form.closed_tools if form is not None else ()
        library = kn.LIBRARY_REQUEST_CLOSED_TOOLS if self.library else ()
        return sing + tuple(name for name in library if name not in sing)


#: Форма хода, в котором идёт вызов LLM: ставит ход (:func:`turn_form`), читают мост (схема) и :func:`validate`. Вызов
#: модели идёт в задаче хода (``Ports.ask`` → цепочка → мост), контекст задачи у хода Личности и чата Telegram свой.
_FORM: "contextvars.ContextVar[Form]" = contextvars.ContextVar("rob_box_dialog_command_form", default=Form())


def current_form() -> Form:
    """Форма команды хода в работе; вне хода — всё открыто (:class:`Form` по умолчанию)."""
    return _FORM.get()


@contextmanager
def turn_form(form: Form) -> Iterator[Form]:
    """Форма команды на время вызовов LLM хода (``TurnEngine._understand``)."""
    token = _FORM.set(form)
    try:
        yield form
    finally:
        _FORM.reset(token)


def form_schema(schema: Mapping[str, Any], form: Optional[Form] = None) -> Dict[str, Any]:
    """Схема команды без полей, закрытых формой хода (``None`` — текущей): модель их не видит
    (``knowledge.without_fields``); путь пения сужает перечни выступления (``knowledge.with_sing``)."""
    form = form or current_form()
    return kn.with_sing(kn.without_fields(schema, form.closed()), form.sing, form.sing_over, form.text)


def tool_schema(name: str, form: Optional[Form] = None) -> Mapping[str, Any]:
    """Схема тула, которую ход показывает модели и которой судит ответ.

    Каталог — как есть, кроме семьи ``chimera``: там действие — из реплики (``sing`` / ``speak`` / ``play``),
    не список поставки, и поля чужих действий уходят (#5025, #5074, #5152). Одна функция и для схемы
    модели, и для :func:`validate`.
    Показ модели сужает поля ещё и вне этой семьи (``knowledge.chimera_model_schema``): валидатор вне
    хода каталог не режет, иначе ``sing`` стал бы «лишним полем», а не «не из enum».
    """
    form = form or current_form()
    schema = get_tool(name).parameters
    sing = form.sing_form
    if name != kn.CHIMERA_TOOL or sing is None:
        return schema
    return kn.chimera_tool_schema(schema, sing)


def _tool_schema(name: str) -> Mapping[str, Any]:
    """Схема тула в текущей форме хода. Валидатор зовёт её, не каталог напрямую."""
    return tool_schema(name, current_form())


@dataclass
class _Repairs:
    """Что разбор поправил, не отвергая команду: переложенные слоты лица и отброшенные поля экспрессии."""

    moved: List[str] = field(default_factory=list)
    dropped: List[str] = field(default_factory=list)


class _Bad(Exception):
    """Внутренний сигнал разбора/проверки: наружу не выходит — превращается в :class:`Invalid`."""

    def __init__(self, reason: str, detail: str = "", allowed: Collection[str] = ()) -> None:
        super().__init__(reason)
        self.reason = reason
        self.detail = detail
        self.allowed = tuple(allowed)

    def violation(self) -> Violation:
        return Violation(self.reason, self.detail, self.allowed)

    def invalid(self) -> Invalid:
        return Invalid(self.reason, self.detail, violations=(self.violation(),))


# ---------------------------------------------------------------------------------------------------------------
# parse
# ---------------------------------------------------------------------------------------------------------------


def parse(raw: Any) -> Result:
    """Команда из ответа LLM: список ``tool_calls`` (тул ``command`` + узкие тулы), объект JSON (dict или строка)
    или свободный текст — из текста берётся первый JSON-объект, остальное отбрасывается и не озвучивается."""
    try:
        if isinstance(raw, Mapping):
            return _command(raw)
        if isinstance(raw, str):
            return _command(_first_object(raw))
        if isinstance(raw, Sequence):
            return _from_tool_calls(raw)
        raise _Bad("bad_type", type(raw).__name__)
    except _Bad as bad:
        return bad.invalid()


def _first_object(text: str) -> Mapping[str, Any]:
    decoder = json.JSONDecoder()
    start = text.find("{")
    while start != -1:
        try:
            value, _ = decoder.raw_decode(text, start)
        except ValueError:
            value = None
        if isinstance(value, dict):
            return value
        start = text.find("{", start + 1)
    raise _Bad("no_command", "в тексте нет JSON-объекта")


def _call_parts(call: Any) -> Tuple[str, Any]:
    if not isinstance(call, Mapping):
        raise _Bad("bad_tool_call", "вызов — не объект")
    body = call.get("function") if isinstance(call.get("function"), Mapping) else call
    name, args = body.get("name"), body.get("arguments", body.get("args", {}))
    if isinstance(args, str):
        try:
            args = json.loads(args) if args.strip() else {}
        except ValueError as exc:
            raise _Bad("bad_json", f"{name}: {exc}") from None
    if not isinstance(name, str) or not isinstance(args, Mapping):
        raise _Bad("bad_tool_call", repr(name))
    return name, args


def _from_tool_calls(calls: Sequence[Any]) -> Command:
    base: Optional[Mapping[str, Any]] = None
    extra: List[ToolCall] = []
    fix = _Repairs()
    for name, args in (_call_parts(c) for c in calls):
        if name != kn.COMMAND_TOOL:
            own, then = _lift_brief(args, None, fix)
            extra.append(ToolCall(name, MappingProxyType(own), then=then))
        elif base is not None:
            raise _Bad("several_commands", "больше одного вызова command")
        else:
            base = args
    if base is None and not extra:
        raise _Bad("no_command", "пустой список tool_calls")
    cmd = _command(base or {})
    return replace(cmd, actions=cmd.actions + tuple(extra), moved=cmd.moved + tuple(fix.moved))


def _get(data: Mapping[str, Any], key: str, kind: Union[type, Tuple[type, ...]], default: Any = None) -> Any:
    value = data.get(key, default)
    if value is None or value is default:
        return value
    if isinstance(value, bool) and kind in (int, float, (int, float)):
        raise _Bad("bad_type", key)
    if not isinstance(value, kind):
        raise _Bad("bad_type", key)
    return value


def _only(data: Mapping[str, Any], allowed: Collection[str], where: str) -> None:
    unknown = sorted(set(data) - set(allowed))
    if unknown:
        raise _Bad("unknown_field", f"{where}: {', '.join(map(str, unknown))}", allowed)


def _clean(text: str, where: str, fix: Optional[_Repairs]) -> str:
    """Текст речи без символов, которых в речи не бывает (``knowledge.SPEECH_DROPPED_CHARS``: U+FFFD — битый UTF-8 в
    ответе провайдера, n105); вырезанное — в ``dropped`` (лог ``fields_dropped``), команда не отвергается."""
    kept = "".join(c for c in text if c not in kn.SPEECH_DROPPED_CHARS)
    if fix is not None and len(kept) != len(text):
        fix.dropped.append(f"{where}.U+FFFD")
    return kept.strip()


def _text(data: Mapping[str, Any], key: str, fix: Optional[_Repairs] = None, where: str = "") -> Optional[str]:
    value = _get(data, key, str)
    return _clean(value, where or key, fix) or None if value is not None else None


def _expression(data: Any, where: str, fix: _Repairs) -> Expression:
    if data is None:
        return Expression()
    if not isinstance(data, Mapping):
        raise _Bad("bad_type", where)
    data = _lift_face(data, where, fix)
    face = data.get("face")
    return Expression(emotion=_get(data, "emotion", str, "neutral") or "neutral", gesture=_get(data, "gesture", str),
                      earcon=_get(data, "earcon", str), face=None if face is None else _face(face),
                      duration_s=_seconds(data.get("duration_s"), where, fix))


def _seconds(value: Any, where: str, fix: _Repairs) -> Optional[float]:
    """Время лица команды: число больше нуля — как есть (пределы показа ставит ``expression.show_seconds``);
    ноль, отрицательное и ``NaN`` — время не задано (``None``: обычный ответ держит лицо временем рефлекса, а не
    показом по просьбе); не число — поле в ``dropped`` (лог ``fields_dropped``), команда не отвергается (§5.5.9:
    экспрессия команду не валит)."""
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        fix.dropped.append(f"{where}.duration_s")
        return None
    return float(value) if value > 0 else None


def _lift_face(data: Mapping[str, Any], where: str, fix: _Repairs) -> Mapping[str, Any]:
    """Лишние поля экспрессии не валят команду (§5.5.9, решение Шифу 21.10): слоты лица на уровне
    ``expression`` переезжают в ``expression.face``, если ``face`` не задан и среди них есть хоть один слот; иначе они,
    как и прочие незнакомые поля, уходят в ``dropped``. ``duration_s`` на уровне ``expression`` - своё поле экспрессии
    (время лица команды), а не лишнее: не переезжает и не выбрасывается."""
    stray = [k for k in data if k not in _EXPRESSION_FIELDS]
    if not stray:
        return data
    kept = {k: v for k, v in data.items() if k in _EXPRESSION_FIELDS}
    lifted = [k for k in stray if k in FACE_FIELDS]
    if data.get("face") is None and any(k in kn.FACE_SCENE_SLOTS for k in lifted):
        kept["face"] = {k: data[k] for k in lifted}
        fix.moved.extend(f"{where}.{k}" for k in lifted)
    else:
        lifted = []
    fix.dropped.extend(f"{where}.{k}" for k in stray if k not in lifted)
    return kept


def _face(data: Any) -> Any:
    """Сцена лица как есть, без проверки enum (её делает :func:`validate`); не объект — вернётся как маркер ошибки."""
    if not isinstance(data, Mapping) or set(data) - set(FACE_FIELDS):
        return data
    slots = {k: data[k] for k in kn.FACE_SCENE_SLOTS if k in data}
    duration = data.get("duration_s")
    return FaceScene(**slots, duration_s=duration)


def _ask(data: Any, fix: _Repairs) -> Optional[Ask]:
    if data is None:
        return None
    if not isinstance(data, Mapping):
        raise _Bad("bad_type", "ask")
    _only(data, ("expects", "text"), "ask")
    return Ask(expects=_get(data, "expects", str, "free") or "free", text=_text(data, "text", fix, "ask.text"))


def _actions(data: Any, fix: Optional[_Repairs] = None) -> Tuple[ToolCall, ...]:
    if data is None:
        return ()
    if not isinstance(data, list):
        raise _Bad("bad_type", "actions")
    out = []
    for item in data:
        if not isinstance(item, Mapping):
            raise _Bad("bad_type", "actions[]")
        _only(item, ("tool", "args", kn.STOP_BRIEF_FIELD), "actions[]")
        tool = _get(item, "tool", str)
        if not tool:
            raise _Bad("bad_type", "actions[].tool")
        args, then = _lift_brief(_args(item.get("args")), _brief(item), fix or _Repairs())
        out.append(ToolCall(tool, MappingProxyType(args), then=then))
    return _stop_speech(out)


def _lift_brief(args: Mapping[str, Any], then: Optional[str], fix: _Repairs) -> Tuple[Dict[str, Any], Optional[str]]:
    """Поручение на остановке в аргументах тула (``knowledge.STOP_BRIEF_FIELD``) - на уровень действия. Сеанс владельца
    16.12.2026 14:53:23Z (задание «кот Бегемот»): модель позвала ``navigate_to_waypoint`` прямым вызовом тула с
    ``{"waypoint": …, "then": …}`` - ``bad_args`` («лишнее поле»), повтор с нарушением, ответ на 1,7 с позже. В схемах
    тулов поля с таким именем нет: оно - поручение, а не аргумент. Своё поручение действия главнее (``dropped``);
    переезд - ``moved`` (:data:`BRIEF_IN_ARGS`). Остальное (у поездки ли поручение, длина) судит
    ``_check_stop_brief``, как раньше."""
    own = dict(args)
    if kn.STOP_BRIEF_FIELD not in own:
        return own, then
    stray = own.pop(kn.STOP_BRIEF_FIELD)
    if then is not None:
        fix.dropped.append(BRIEF_IN_ARGS)
        return own, then
    fix.moved.append(BRIEF_IN_ARGS)
    return own, _brief({kn.STOP_BRIEF_FIELD: stray})


def _brief(item: Mapping[str, Any]) -> Optional[str]:
    """Поручение на остановке из поля действия (``knowledge.STOP_BRIEF_FIELD``): строка без краевых пробелов; пустая
    или отсутствует — поручения нет. Не строка — ошибка типа."""
    value = item.get(kn.STOP_BRIEF_FIELD)
    if value is None:
        return None
    if not isinstance(value, str):
        raise _Bad("bad_type", f"actions[].{kn.STOP_BRIEF_FIELD}")
    return value.strip() or None


def _stop_speech(calls: Sequence[ToolCall]) -> Tuple[ToolCall, ...]:
    """Тул речи ПОСЛЕ поездки — реплика остановки (rob_box_project#5756): его текст прикрепляется к действию перед
    ним (``ToolCall.say``), из действий он уходит. Стенд этажа 14.12.2026, 12:30:32Z: на «поезжай к лестнице, потом
    скажи привет» модель прислала ``[navigate_to_waypoint, speak_text]``, мост переложил слова в ``speech``, речь рядом
    с поездкой стала ``speech_with_actions`` — робот приехал и промолчал. Порядок действий модели и есть порядок во
    времени: что стоит за поездкой, звучит по приезде. Несколько реплик подряд склеиваются. Тул речи ДО первой поездки
    (``knowledge.CHAIN_TRIP_TOOLS``) не трогается: это речь команды, её переносит мост (план до шагов). Пустой текст
    выбрасывается."""
    out: List[ToolCall] = []
    on_route = False
    for call in calls:
        if on_route and call.tool in kn.SPEECH_CHANNEL_TOOLS:
            text = str(call.args.get("text") or "").strip()
            if text:
                out[-1] = replace(out[-1], say=f"{out[-1].say} {text}" if out[-1].say else text)
            continue
        out.append(call)
        on_route = on_route or call.tool in kn.CHAIN_TRIP_TOOLS
    return tuple(out)


def _args(value: Any) -> Mapping[str, Any]:
    """Аргументы действия. Пустое значение (``""``, ``null``) — пустой объект, JSON-строка объекта — объект: так
    MiniMax пишет ``"args": ""`` в режиме ``tool_choice`` (бейк-офф 21.10: 17 из 23 invalid, ADR §18.2 О4)."""
    if value is None or (isinstance(value, str) and not value.strip()):
        return {}
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except ValueError:
            raise _Bad("bad_type", "actions[].args") from None
    if not isinstance(value, Mapping):
        raise _Bad("bad_type", "actions[].args")
    return value


def _passed(value: Any) -> Optional[str]:
    """Исход «молчать». ``false`` и пустая строка — «не молчу», как отсутствие поля: MiniMax в ``json_in_text`` пишет
    ``"passed": false`` рядом с речью (бейк-офф 21.10: 49 из 52 invalid). ``true`` — не исход из перечисления."""
    if value is None or value is False or value == "":
        return None
    if not isinstance(value, str):
        raise _Bad("bad_type", "passed")
    return value


def _count(value: Any, low: int) -> Optional[int]:
    """Целое в пределах ``low``..``GOAL_TARGET_MAX`` (``bool`` - не число); иначе ``None``."""
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= kn.GOAL_TARGET_MAX:
        return None
    return value


def _goal(data: Any, fix: _Repairs) -> Optional[Goal]:
    """Цель маршрута (``knowledge.GOAL_FIELD``, rob_box_project#6270). Не объект, вид не из перечня, число вне
    1..``GOAL_TARGET_MAX``, предмет не строка - цель отброшена (``dropped``), а не команда: поездки маршрута едут и без
    счёта."""
    if data is None:
        return None
    fields = data if isinstance(data, Mapping) else {}
    kind, target, item = fields.get("kind"), _count(fields.get("target"), 1), fields.get("item", "")
    if kind not in kn.GOAL_KINDS or target is None or not isinstance(item, str):
        fix.dropped.append(kn.GOAL_FIELD)
        return None
    return Goal(kind, target, item.strip()[:kn.GOAL_ITEM_MAX_CHARS])


def _goal_done(value: Any, fix: _Repairs) -> Optional[int]:
    """Сделанное по цели в этом ходе (``knowledge.GOAL_DONE_FIELD``): целое 0..``GOAL_TARGET_MAX``; иначе поле
    отброшено (``dropped``) - ход исполняется, счёт не меняется."""
    if value is None:
        return None
    done = _count(value, 0)
    if done is None:
        fix.dropped.append(kn.GOAL_DONE_FIELD)
    return done


def _perform(data: Any, fix: _Repairs) -> Optional[Performance]:
    if data is None:
        return None
    if not isinstance(data, Mapping):
        raise _Bad("bad_type", "perform")
    _only(data, ("kind", "segments", "backing", "expression_per_segment", "voice_per_segment", *kn.ROLE_FIELDS),
          "perform")
    segments = _get(data, "segments", list, []) or []
    if not all(isinstance(s, str) for s in segments):
        raise _Bad("bad_type", "perform.segments")
    per = _get(data, "expression_per_segment", list)
    return Performance(
        kind=_get(data, "kind", str, "") or "",
        segments=tuple(_clean(s, f"perform.segments[{i}]", fix) for i, s in enumerate(segments)),
        backing=_get(data, "backing", str, "none") or "none",
        expression_per_segment=None if per is None else tuple(
            _expression(e, f"perform.expression_per_segment[{i}]", fix) for i, e in enumerate(per)),
        voice_per_segment=_names(data, "voice_per_segment"),
        cast=_cast(data, fix),
        role_per_segment=_names(data, "role_per_segment"),
    )


def _names(data: Mapping[str, Any], key: str) -> Optional[Tuple[str, ...]]:
    """Список имён по сегментам (голоса, роли); ``null`` в списке — голос робота, рассказчик (как ``""``).
    ``voice_per_segment`` модели в схеме нет: его решает код (:func:`_voice_roles`), разбор держит поле для уже решённой
    команды (мост → исполнитель)."""
    names = _get(data, key, list)
    if names is None:
        return None
    if not all(v is None or isinstance(v, str) for v in names):
        raise _Bad("bad_type", f"perform.{key}")
    return tuple((v or "").strip() for v in names)


def _cast(data: Mapping[str, Any], fix: _Repairs) -> Optional[Tuple[Role, ...]]:
    """Герои выступления: ``{name, gender}``; строка — герой без пола. Пол вне ``ROLE_GENDERS`` и лишние поля
    (``voice`` героя модель не выбирает) — в ``dropped``: голос подойдёт любой, команда не отвергается."""
    items = _get(data, "cast", list)
    if items is None:
        return None
    out: List[Role] = []
    for i, item in enumerate(items):
        item = {"name": item} if isinstance(item, str) else item
        if not isinstance(item, Mapping) or not isinstance(item.get("name"), str):
            raise _Bad("bad_type", f"perform.cast[{i}]")
        fix.dropped.extend(f"perform.cast[{i}].{key}" for key in sorted(set(item) - {"name", "gender"}))
        gender = item.get("gender") or ""
        if gender not in kn.ROLE_GENDERS:
            fix.dropped.extend([f"perform.cast[{i}].gender"] if gender else [])
            gender = ""
        out.append(Role(item["name"].strip(), gender))
    return tuple(out)


def _lift_edit(data: Mapping[str, Any], fix: _Repairs) -> Mapping[str, Any]:
    """Поля правки выступления на их место (§5.6.4 X3). Живой прогон A20 22.10, DeepSeek 3 из 3 мимо схемы:
    ``edit_pending`` внутри ``perform`` (→ переезжает в команду, ``moved``; флаг команды, если есть, главный) и
    ``from_segment`` в ``perform`` или в команде с номером звучащего сегмента. С какого сегмента править, выбирает код
    (первый не отданный на звучание — ``PerformHost.edit``), поэтому ``from_segment`` модели уходит в ``dropped``."""
    out = dict(data)
    if "from_segment" in out:
        del out["from_segment"]
        fix.dropped.append("command.from_segment")
    perf = out.get("perform")
    if isinstance(perf, Mapping) and ("edit_pending" in perf or "from_segment" in perf):
        inner = dict(perf)
        if "edit_pending" in inner:
            out.setdefault("edit_pending", inner.pop("edit_pending"))
            fix.moved.append("perform.edit_pending")
        if "from_segment" in inner:
            del inner["from_segment"]
            fix.dropped.append("perform.from_segment")
        out["perform"] = inner
    return out


#: Запись в ``dropped``: ``args`` на уровне команды выброшены целиком (нет единственного действия, куда их положить).
STRAY_ARGS = "command.args"
#: Запись в ``moved``: поручение на остановке (``knowledge.STOP_BRIEF_FIELD``) лежало в аргументах тула и переехало
#: на уровень действия (:func:`_lift_brief`).
BRIEF_IN_ARGS = f"actions[].args.{kn.STOP_BRIEF_FIELD}"


def _lift_args(data: Mapping[str, Any], fix: _Repairs) -> Mapping[str, Any]:
    """Аргументы действия на уровне команды (n411 марафона-4 28.10: ``{"args": {"action": "lower"}, "actions":
    [{"tool": "set_pitch", "args": {"action": "lower"}}], "speech": ...}``) не валят команду: поля схемы тут нет.
    Единственное действие команды - аргументы переезжают в него (``moved``: ``command.args.<имя>``), своё значение
    действия главнее (``dropped``: то же имя). Действий нет или несколько, или ``args`` не объект - выбросить целиком
    (``dropped``: :data:`STRAY_ARGS`); действие, которого модель хотела, но не назвала, поймает
    :func:`_check_args_without_action`."""
    if "args" not in data:
        return data
    out = {k: v for k, v in data.items() if k != "args"}
    stray, actions = data["args"], data.get("actions")
    if not stray:  # пустые аргументы ("", null, {}) терять нечего
        return out
    if not (isinstance(stray, Mapping) and isinstance(actions, list) and len(actions) == 1
            and isinstance(actions[0], Mapping)):
        fix.dropped.append(STRAY_ARGS)
        return out
    own = dict(_args(actions[0].get("args")))
    for name, value in stray.items():
        if name in own:
            fix.dropped.append(f"{STRAY_ARGS}.{name}")
        else:
            own[name] = value
            fix.moved.append(f"{STRAY_ARGS}.{name}")
    out["actions"] = [{**actions[0], "args": own}]
    return out


def _command(data: Mapping[str, Any]) -> Command:
    fix = _Repairs()
    data = _lift_args(_lift_edit(data, fix), fix)
    _only(data, _COMMAND_FIELDS, "command")
    cmd = Command(
        speech=_text(data, "speech", fix), voice=_text(data, "voice", fix), ask=_ask(data.get("ask"), fix),
        actions=_actions(data.get("actions"), fix),
        perform=_perform(data.get("perform"), fix), when=_get(data, "when", str, "after_current") or "after_current",
        edit_pending=bool(_get(data, "edit_pending", bool, False)),
        expression=_expression(data.get("expression"), "expression", fix), passed=_passed(data.get("passed")),
        goal=_goal(data.get(kn.GOAL_FIELD), fix), goal_done=_goal_done(data.get(kn.GOAL_DONE_FIELD), fix),
    )
    return replace(cmd, moved=tuple(fix.moved), dropped=tuple(fix.dropped))


# ---------------------------------------------------------------------------------------------------------------
# validate
# ---------------------------------------------------------------------------------------------------------------


def validate(cmd: Result, available_tools: Collection[str], session: Any = None, busy: Busy = Busy(),
             form: Optional[Form] = None) -> Result:
    """Проверить команду до исполнения: тулы видны и есть в таблице классов, аргументы — по схеме каталога,
    enum экспрессии, пределы речи/действий/сегментов, правила ``perform``/``when``/``edit_pending``.

    ``session`` — снимок сессии агента (берётся ``agent``: ``say_aloud`` — только оператору и телеграму);
    ``busy`` — что занято сейчас; ``form`` — форма команды хода (``None`` — текущая, :func:`current_form`):
    голый ``passed`` на адресованную реплику — нарушение ``VIOLATION_PASSED_ADDRESSED``, ``passed`` рядом с ответом там
    же и голос реплики без просьбы о голосе или не из каталога провайдера (чужое имя, #4225, #5103)
    отбрасываются (``dropped``); форма последней итерации после запроса
    (``Form.speech_required``): ответ без слов (одно лицо, анимация) - нарушение ``VIOLATION_SPEECH_REQUIRED``
    (:func:`_check_answered`). Невалидная сцена лица и earcon не из перечня
    отбрасываются (``dropped``), а не валят команду (§5.5.9); так же лишние поля ВЛОЖЕННЫХ объектов аргументов
    тула (``play_animation.face.emotion``) и лишние аргументы верхнего уровня тулов таблицы
    ``knowledge.DROPPABLE`` (``play_animation.animated``): без отказа команды, с записью в ``dropped``.
    Необязательный аргумент-подсказка не из перечня (``request_music.genre``) - ``auto`` или выброс, тоже с записью.
    Обязательные поля, типы и enum по-прежнему проверяет схема.
    """
    if isinstance(cmd, Invalid):
        return cmd
    form = form or current_form()
    token = _FORM.set(form)  # схема тула читает ту же форму, что судит ход (#5074, #5152)
    try:
        return _validate_form(cmd, available_tools, session, busy, form)
    finally:
        _FORM.reset(token)


def _validate_form(cmd: Command, available_tools: Collection[str], session: Any, busy: Busy, form: Form) -> Result:
    """Проверки :func:`validate` при уже выставленной форме хода."""
    agent = getattr(session, "agent", None) or kn.AGENTS[0]
    cmd = _drop_closed_passed(_drop_cosmetic_voice(_fit_soft_args(_drop_nested_extras(cmd)), form, busy), form)
    cmd = _drop_goal_off_route(cmd, form)  # цель - только у вереницы и где форма её открыла (rob_box_project#6270)
    cmd = _drop_replaced_stops(cmd)  # стоп + старт, что сам его заменяет, - смена, не два действия класса (#4347, #5862)
    cmd = _drop_speech_beside_clip(cmd, form)  # битбокс клипом: слова рядом с клипом не звучат (#5492)
    cmd = _drop_speech_beside_stop(cmd, agent)  # стоп поездки: исход говорит код, повтора модели нет (#5863)
    cmd = _drop_speech_beside_queries(cmd, agent, form)  # слова до данных запроса не звучат, повтора нет (#3930)
    # подложка: сначала вид без просьбы о музыке теряет её, потом путь пения подгоняет остальное;
    # число лиц по сегментам правит другое поле выступления и идёт последним, порядок с подложкой не важен
    cmd = _fit_sing_backing(_drop_default_backing(cmd, form), form)
    # пустые сегменты, длина ролей и герои вне cast, склейка лишних сегментов - до лиц: лица по числу сегментов
    cmd = _fit_expression_count(_merge_extra_segments(_fit_foreign_roles(_fit_segments(cmd))))
    cmd = _voice_roles(cmd, busy)
    # тулы, закрытые путём пения, судит _check_sing своим нарушением: не «тула нет в срезе» — мост его не расширяет
    available = set(available_tools) - set(form.closed_tools())
    open_actions = tuple(a for a in cmd.actions if a.tool not in form.closed_tools())
    checks: Tuple[Callable[[], Any], ...] = (
        lambda: _check_passed(cmd, form),
        lambda: _check_answered(cmd, form),
        lambda: _check_spoken(cmd.speech, "speech"),
        lambda: _check_speech(cmd.voice, kn.VOICE_MAX_CHARS, "voice"),
        lambda: _check_ask(cmd.ask),
        lambda: _check_actions(open_actions, available, agent),
        lambda: _check_stop_trip(cmd, form),
        lambda: _check_stop_speech(cmd),
        lambda: _check_stop_brief(cmd),
        lambda: _check_approach_away(cmd, available),
        lambda: _check_waypoints(cmd, form),
        lambda: _check_people(cmd, form),
        lambda: _check_speech_with_actions(cmd, agent),
        lambda: _check_promises(cmd, agent, form),
        lambda: _check_done_claim(cmd, agent, busy, form),
        lambda: _check_stop_approach(cmd, agent, form),
        lambda: _check_chain_mixed(cmd),
        lambda: _check_chain_length(cmd),
        lambda: _check_args_without_action(cmd),
        lambda: _check_perform(cmd, busy),
        lambda: _check_sing(cmd, form),
        lambda: _check_library(cmd, form),
        lambda: _check_speech_asked(cmd, form),
        lambda: _check_when(cmd.when, busy),
        lambda: _drop_bad_expression(cmd),
    )
    outcomes = [_outcome(check) for check in checks]
    found = tuple(v for v in outcomes if isinstance(v, Violation))
    if found:
        return Invalid(found[0].reason, found[0].detail, violations=found,
                       salvage=_salvage(replace(cmd, actions=open_actions), available, agent))
    return outcomes[-1]


def _drop_extra(schema: Mapping[str, Any], value: Any, path: str, droppable: bool) -> Tuple[Any, List[str]]:
    """Значение без лишних полей вложенных закрытых объектов (``additionalProperties: false``) и список отброшенных
    путей. ``droppable`` - выбрасываются ли лишние поля самого этого объекта: вложенные - да, верхний уровень аргументов
    тула - только по таблице ``knowledge.DROPPABLE.tool_args`` (:func:`_extra_args_droppable`), иначе лишний аргумент
    тула - по-прежнему ``bad_args``."""
    if isinstance(value, Mapping):
        props = schema.get("properties", {})
        closed = droppable and schema.get("additionalProperties") is False
        dropped = [f"{path}.{k}" for k in value if closed and k not in props]
        kept: Dict[str, Any] = {}
        for key, item in value.items():
            if key in props:
                kept[key], sub = _drop_extra(props[key], item, f"{path}.{key}", True)
                dropped += sub
            elif not closed:
                kept[key] = item
        return kept, dropped
    items = schema.get("items")
    if isinstance(value, (list, tuple)) and isinstance(items, Mapping):
        pairs = [_drop_extra(items, item, f"{path}[{i}]", True) for i, item in enumerate(value)]
        return [v for v, _ in pairs], [d for _, ds in pairs for d in ds]
    return value, []


def _extra_args_droppable(call: ToolCall) -> bool:
    """Лишние аргументы верхнего уровня этого вызова выбрасываются: тул в ``knowledge.DROPPABLE.tool_args`` и в
    вызове есть хоть один аргумент, несущий смысл (``play_animation``: ``animation`` или ``face``). Только лишнее
    поле (``{"animated": true}``) - вызов без смысла, его отвергает схема, как раньше."""
    meaning = kn.DROPPABLE.tool_args.get(call.tool, ())
    return any(name in call.args for name in meaning)


def _drop_replaced_stops(cmd: Command) -> Command:
    """Команда без стопа, который заменяет старт ПОЗЖЕ в этой команде (:func:`_replaced_later`). Живой n604 04.11
    (#4347): «уводи в сторону рока» под сетом - ``dj_set stop`` + ``dj_set start style=rock``, два действия
    ``action.media`` - отказ ``single_action_class``, а повтор вернул один стоп: музыка выключена, рока нет. Пара - это
    смена темы, решает код: стоп уходит в ``dropped``, старт остаётся. То же у поездки (#5862): ``stop_navigation`` +
    ``navigate_to_waypoint`` - поездка. Стоп без старта (и старт ДО стопа) не трогается."""
    actions, notes = [], []
    for i, call in enumerate(cmd.actions):
        if _replaced_later(call, cmd.actions[i + 1:]):
            notes.append(f"actions[{i}].{call.tool}.stop")
            continue
        actions.append(call)
    if not notes:
        return cmd
    return replace(cmd, actions=tuple(actions), dropped=(*cmd.dropped, *notes))


def _replaced_later(call: ToolCall, later: Sequence[ToolCall]) -> bool:
    """``call`` - стоп, который заменяет старт среди ``later``: стоп музыки - старт того же тула, что сам гасит
    играющее (``knowledge.START_REPLACES_STOP``, #4347); стоп навигации - поездка к цели, новая цель Nav2 сама
    вытесняет идущую (``knowledge.TRIP_REPLACES_STOP``, #5862)."""
    if call.tool == kn.STOP_TOOL:
        return any(a.tool in kn.TRIP_REPLACES_STOP for a in later)
    return kn.stops_music(call.tool, call.args) and any(
        a.tool == call.tool and kn.replaces_stop(a.tool, a.args) for a in later)


def _drop_nested_extras(cmd: Command) -> Command:
    """Аргументы действий без лишних полей, которые не меняют действие: вложенные у любого тула («n905:
    play_animation.face.emotion: лишнее поле») и верхнего уровня у тулов таблицы («n904:
    play_animation.animated: лишнее поле» при ``animation: sad``) - не повод отказывать команде. Отброшенное - в
    ``dropped`` (лог ``fields_dropped``)."""
    actions, notes = [], []
    for i, call in enumerate(cmd.actions):
        try:
            schema = get_tool(call.tool).parameters
        except KeyError:  # тула нет в каталоге - скажет _check_actions
            actions.append(call)
            continue
        args, dropped = _drop_extra(schema, call.args, f"actions[{i}].{call.tool}", _extra_args_droppable(call))
        actions.append(replace(call, args=MappingProxyType(args)) if dropped else call)
        notes += dropped
    if not notes:
        return cmd
    return replace(cmd, actions=tuple(actions), dropped=cmd.dropped + tuple(notes))


def _soften_args(call: ToolCall, index: int) -> Tuple[ToolCall, List[str]]:
    """Вызов, у которого мягкие аргументы (``knowledge.DROPPABLE.soft_args``) не из перечня схемы заменены на ``auto``
    (если оно в перечне) или выброшены, и записи об этом (``actions[0].request_music.genre['acoustic'->auto]``,
    ``...mood['x'->]``). Обязательный аргумент схемы и аргумент без перечня не трогаются."""
    names = kn.DROPPABLE.soft_args.get(call.tool, ())
    try:
        props = get_tool(call.tool).parameters
    except KeyError:  # тула нет в каталоге - скажет _check_actions
        return call, []
    args, notes = dict(call.args), []
    for name in names:
        allowed = props.get("properties", {}).get(name, {}).get("enum")
        if not allowed or name not in args or args[name] in allowed or name in props.get("required", ()):
            continue
        fallback = kn.SOFT_ARG_NEUTRAL if kn.SOFT_ARG_NEUTRAL in allowed else None
        notes.append(f"actions[{index}].{call.tool}.{name}[{args[name]!r}->{fallback or ''}]")
        if fallback is None:
            del args[name]
        else:
            args[name] = fallback
    return (replace(call, args=MappingProxyType(args)) if notes else call), notes


def _fit_soft_args(cmd: Command) -> Command:
    """Необязательные аргументы-подсказки тулов с неверным значением перечня (``request_music.genre='acoustic'``, n310
    28.10: «Не понял, как это сделать» на просьбу о спокойной музыке) не валят команду: ``auto`` или выброс, запись
    в ``dropped`` (лог ``fields_dropped``) - :func:`_soften_args`. Смысл действия (обязательные поля, ``action``,
    ``track_id``, ``edit_music.change`` и пр.) по-прежнему проверяет схема."""
    pairs = [_soften_args(call, i) for i, call in enumerate(cmd.actions)]
    notes = [note for _, ns in pairs for note in ns]
    if not notes:
        return cmd
    return replace(cmd, actions=tuple(call for call, _ in pairs), dropped=cmd.dropped + tuple(notes))


def loud_actions(cmd: Command) -> Tuple[ToolCall, ...]:
    """Действия, рядом с которыми ``speech`` не звучит: все, кроме тихих (``knowledge.QUIET_WITH_SPEECH_TOOLS``)."""
    return tuple(a for a in cmd.actions if a.tool not in kn.QUIET_WITH_SPEECH_TOOLS)


def plans_trip(cmd: Command) -> bool:
    """``speech`` рядом с одной поездкой к цели (``knowledge.LATE_SPOKEN_TOOLS``) - её короткий план: «Еду в
    деканат.» звучит сразу, до поездки, как план вереницы до шагов, а не отбивается как речь при действиях
    (rob_box_project#5789, сеанс владельца на стенде этажа 14.12.2026: так модель отвечала на каждую вторую простую
    команду поездки, код отбивал ответ ``speech_with_actions``, спрашивал заново и сам говорил «Еду к точке
    деканат.» - через 4,8 с после реплики вместо 1,7 с). Поездка - единственное громкое действие команды; со словами
    остановки (``ToolCall.say``) или поручением по приезде (``ToolCall.then``) команда и так вереница."""
    loud = loud_actions(cmd)
    return bool(cmd.speech and len(loud) == 1 and loud[0].tool in kn.LATE_SPOKEN_TOOLS
                and not loud[0].say and not loud[0].then)


def _salvage(cmd: Command, available: Collection[str], agent: str) -> Tuple[ToolCall, ...]:
    """Действия отвергнутой команды, валидные по одному: тул виден, аргументы по схеме, не ``query`` (данные некому
    вернуть)."""

    def fine(call: ToolCall) -> bool:
        if kn.TOOL_CLASSES.get(call.tool) == "query":
            return False
        try:
            _check_actions((call,), available, agent)
        except _Bad:
            return False
        return True

    return tuple(_sayable(call) for call in cmd.actions if fine(call))


def _sayable(call: ToolCall) -> ToolCall:
    """Спасённое действие со своей репликой остановки, если она звучит (:func:`_check_spoken`), иначе без неё:
    поездка валидна и без слов, а слова длиннее предела или с управляющими знаками не звучат. Поручение по приезде
    остаётся только у поездки и в своём пределе длины (:func:`_check_stop_brief`)."""
    brief_fits = call.tool in kn.CHAIN_TRIP_TOOLS and len(call.then or "") <= kn.STOP_BRIEF_MAX_CHARS
    call = call if brief_fits else replace(call, then=None)
    try:
        _check_spoken(call.say, "say")
    except _Bad:
        return replace(call, say=None)
    return call


def _outcome(check: Callable[[], Any]) -> Any:
    """Итог одной проверки: её значение или :class:`Violation` — проверки независимы, модель видит все нарушения."""
    try:
        return check()
    except _Bad as bad:
        return bad.violation()


def _check_passed(cmd: Command, form: Form) -> None:
    if cmd.passed is None:
        return
    if not form.passed:
        raise _Bad(kn.VIOLATION_PASSED_ADDRESSED, f"passed={cmd.passed}")
    if cmd.passed not in kn.PASSED:
        raise _Bad("bad_enum", f"passed={cmd.passed}", kn.PASSED)
    if cmd.speech or cmd.ask or cmd.actions or cmd.perform:
        raise _Bad("passed_with_content", "молчание вместе с речью или действиями")


def _drop_closed_passed(cmd: Command, form: Form) -> Command:
    """``passed`` вместе с ответом (речь, вопрос, действия, выступление) там, где форма хода ``passed`` закрыла
    (адресованная реплика) — лишнее поле, а не нарушение: ответ исполняется, поле — в ``dropped``. Иначе
    ответ терялся: нарушение ``passed_addressed``, повтор, и после повтора ход мычал фразой ``passed``
    (``turn.silence_insisted``). Голый ``passed`` — по-прежнему нарушение; с открытой формой (подхват бэклога) правило
    ``passed_with_content`` прежнее."""
    content = cmd.speech or cmd.ask or cmd.actions or cmd.perform
    if cmd.passed is None or form.passed or not content:
        return cmd
    return replace(cmd, passed=None, dropped=cmd.dropped + ("passed",))


def _drop_goal_off_route(cmd: Command, form: Form) -> Command:
    """Поля цели маршрута (rob_box_project#6270) там, где им не место, - лишние поля, а не нарушение: ответ
    исполняется, поле - в ``dropped``. Цель - только рядом с вереницей (``action_chain.runs_as_chain``) и где форма
    хода её открыла (не на остановке); сделанное - где идёт вереница с целью (``Form.goal_done``)."""
    dropped: Tuple[str, ...] = ()
    if cmd.goal is not None and not (form.goal and action_chain.runs_as_chain(cmd.actions)):
        cmd, dropped = replace(cmd, goal=None), dropped + (kn.GOAL_FIELD,)
    if cmd.goal_done is not None and not form.goal_done:
        cmd, dropped = replace(cmd, goal_done=None), dropped + (kn.GOAL_DONE_FIELD,)
    return replace(cmd, dropped=cmd.dropped + dropped) if dropped else cmd


def _drop_speech_beside_clip(cmd: Command, form: Form) -> Command:
    """Слова рядом с клипом формы без выступления (``SingForm.perform_closed``: битбокс Химеры, #5492) — лишнее
    поле, а не нарушение: клип занимает звук, речь команды рядом с ним не прозвучит, и ответ хода — сам клип. Тул формы в
    команде есть — речь уходит в ``dropped``, команда исполняется. Живые ходы 12.12.2026, ядро 0.7.51: на «зачитай
    битбокс» модель дважды из двух ответила «Сейчас будет битбокс, держись!» + ``chimera_perform`` — нарушение
    ``speech_with_actions``, второй вызов модели, 3,2 и 4,1 с до звука против 1,3–1,6 с у ходов без слов. Тула формы в
    команде нет (одни слова) — речь остаётся, путь пения возвращает команду модели (``_check_sing``). Правка идущего
    выступления — не новая просьба, форма её не судит."""
    sing = form.sing_form
    if sing is None or not sing.perform_closed or not cmd.speech or cmd.edit_pending:
        return cmd
    if sing.needs_tool not in {a.tool for a in cmd.actions}:
        return cmd
    return replace(cmd, speech=None, dropped=cmd.dropped + ("speech",))


def _drop_speech_beside_stop(cmd: Command, agent: str) -> Command:
    """Слова рядом со стопом поездки — лишнее поле, а не нарушение: об исходе стопа говорит код («Останавливаюсь.»,
    «Я и так стою.» — ``knowledge.STOP_TOOL_PHRASES``), речь модели рядом с ним не прозвучит. Отказ
    ``speech_with_actions`` стоил второго вызова модели, а робот всё это время ехал (rob_box_project#5863, стенд этажа
    15.12.2026 11:21:04Z: «тормози» в пути — стоп отправлен через 1,99 с, у ответа без слов — через 0,93 с). Речь уходит
    в ``dropped``, стоп исполняется сразу. Только когда действия команды — одни стопы поездки: рядом с другими
    действиями речь судит ``speech_with_actions``, как раньше. У телеграм-агента речь — текст в чат, она законна."""
    if not cmd.speech or not cmd.actions or agent == kn.TEXT_CHANNEL_AGENT:
        return cmd
    if any(a.tool != kn.STOP_TOOL for a in cmd.actions):
        return cmd
    return replace(cmd, speech=None, dropped=cmd.dropped + ("speech",))


def _drop_speech_beside_queries(cmd: Command, agent: str, form: Form) -> Command:
    """Слова рядом с одними запросами данных (класс вызова ``query``: ``list_waypoints``, ``get_perception_context``,
    ``memory_search``…) — лишнее поле, а не нарушение. Правило #4065 то же: слова, написанные до данных, не звучат —
    данные уходят модели, звучит её ответ по ним. Но отказ ``speech_with_actions`` стоил повтора моста — ещё 1,0–1,2 с до
    первого звука и ~9 тыс. токенов, а ответ после повтора тот же запрос без слов (журнал робота 14–15.12.2026: 3 из 7
    повторов по этому нарушению за сутки — запрос и речь, «Еду в аудиторию двести шесть, потом в двести восемь.» до списка
    точек; rob_box_project#3930). Речь уходит в ``dropped``, запросы исполняются сразу.

    Не трогает: команду, где есть не только запросы (её речь судит ``speech_with_actions``); запрос из
    ``knowledge.QUERY_SPEECH_KEPT_TOOLS`` (слова рядом с ``listen_for_response`` — вопрос перед ожиданием ответа);
    выступление (``perform`` рядом с запросом — #4067); последнюю итерацию после запроса (``Form.speech_required``:
    запрос уже не исполняется, слова — сам ответ); телеграм-агента (речь — текст в чат, она законна)."""
    if not cmd.speech or not cmd.actions or cmd.perform is not None or form.speech_required:
        return cmd
    if agent == kn.TEXT_CHANNEL_AGENT or not all(_plain_query(a) for a in cmd.actions):
        return cmd
    return replace(cmd, speech=None, dropped=cmd.dropped + ("speech",))


def _plain_query(call: ToolCall) -> bool:
    """Вызов — запрос данных, рядом с которым слова модели преждевременны (:func:`_drop_speech_beside_queries`): класс
    вызова ``query`` (``knowledge.call_class``: ``music_library list`` — запрос, ``play`` — нет), не из
    ``knowledge.QUERY_SPEECH_KEPT_TOOLS``. Тул вне таблицы классов — не запрос: его судит валидатор."""
    if call.tool not in kn.TOOL_CLASSES or call.tool in kn.QUERY_SPEECH_KEPT_TOOLS:
        return False
    return kn.call_class(call.tool, call.args) == "query"


def _voice_allowed(voice: str, busy: Busy) -> bool:
    """Явно названный голос принимается, если он есть в каталоге, который видит модель (``Busy.line_voices``).
    Каталог пуст — не сверяется: так перепроверяется уже решённая команда вне хода."""
    return not busy.line_voices() or voice in busy.line_voices()


def _drop_cosmetic_voice(cmd: Command, form: Form, busy: Busy) -> Command:
    """Голос реплики, который ничего не меняет, — не нарушение, а лишнее поле: реплика звучит текущим голосом робота
    (голос сессии после ``set_voice``), поле — в ``dropped`` (лог ``fields_dropped``). Это голос без просьбы о голосе
    (форма хода закрыла ``voice``, n109) и голос, которого нет в каталоге звучащего провайдера
    (``busy.voice_catalogue`` — все голоса реестра, не каталог ролей; пусто — сверяется ``busy.voices``, и он пуст —
    не сверяется). Каталог ролей (``busy.voices``) сюда не годится: в нём нет текущего голоса робота
    (``plan_host.perform_busy``: рассказчик) и нет голосов каста марафона (``English_Jovialman``, #5103), и «скажи
    этим голосом» с ``voice`` из реестра было ``dropped`` → TTS брал ``default`` (#4225, марафон-7 n404: после
    ``set_voice alena`` прозвучал ``arina`` через MiniMax мужским голосом). Чужое имя тоже не уходит в TTS:
    подменил бы молча. Решение Шифу 22.11.2026: явно названный голос из каталога провайдера — используем."""
    if cmd.voice is None or (form.voice and _voice_allowed(cmd.voice, busy)):
        return cmd
    return replace(cmd, voice=None, dropped=cmd.dropped + ("voice",))


def _drop_default_backing(cmd: Command, form: Form) -> Command:
    """Подложка сказке, анекдоту и стиху без просьбы о музыке (решение Шифу 28.10: музыку включают, когда нужна
    музыка, - рэп, песня) - не выбор модели: у этих видов бита по умолчанию нет (``knowledge.PERFORM_BACKING_BY_KIND``),
    поле ``backing`` становится ``none``, оно - в ``dropped`` (лог ``fields_dropped``). Человек назвал музыку в этой
    реплике (форма хода ``Form.backing``) - подложка модели остаётся. ``none`` подложку не заказывает, поэтому играющая
    музыка выступлению не мешает и им не трогается. Правка идущего выступления судится так же, вид - из её
    ``perform.kind``. Значение вне перечня (``bad_enum``) и вид вне таблицы сюда не относятся - их судит
    :func:`_check_perform`."""
    perf = cmd.perform
    if perf is None or form.backing or perf.backing not in kn.PERFORM_BACKING_MOODS:
        return cmd
    if kn.PERFORM_BACKING_BY_KIND.get(perf.kind, True):
        return cmd
    return replace(cmd, perform=replace(perf, backing="none"), dropped=cmd.dropped + ("perform.backing",))


def _fit_sing_backing(cmd: Command, form: Form) -> Command:
    """Живое пение — под синт-подложку: ``perform`` с подложкой вне перечня пути (``none``, не названа) получает
    первую из перечня (``knowledge.SING_FORMS``), поле — в ``dropped``; музыка уже играет (``live_over``) — ``none``:
    поверх играющего. Подложку решает код по пути, модель — только настроение."""
    sing = form.sing_form
    perf = cmd.perform
    if sing is None or not sing.backings or perf is None or cmd.edit_pending or perf.backing in sing.backings:
        return cmd
    return replace(cmd, perform=replace(perf, backing=sing.backings[0]), dropped=cmd.dropped + ("perform.backing",))


def _voice_roles(cmd: Command, busy: Busy) -> Command:
    """Голоса сегментов выступления решает код (:mod:`.cast`), не модель. Песня и рэп — голосом робота: роли и
    голоса модели — в ``dropped``. Выступление с ролями — голос роли из каталога ``busy`` (у роли один на всё
    выступление, правка идущего не перекрашивает его роли); ``voice_per_segment`` модели — в ``dropped``. Каталог
    неизвестен (``busy.voices`` пуст: перепроверка уже решённой команды, вне хода) — голоса как есть."""
    perf = cmd.perform
    if perf is None:
        return cmd
    if not perform_cast.has_roles(perf.kind):
        gone = tuple(f"perform.{name}" for name in ("voice_per_segment", *kn.ROLE_FIELDS) if getattr(perf, name))
        clean = replace(perf, voice_per_segment=None, cast=None, role_per_segment=None)
        return cmd if clean == perf else replace(cmd, perform=clean, dropped=cmd.dropped + gone)
    if not busy.voices:
        return cmd
    voices = perform_cast.segment_voices(perf.kind, perf.cast, perf.role_per_segment, busy.role_pool(), dict(busy.cast))
    if voices == perf.voice_per_segment:
        return cmd
    gone = ("perform.voice_per_segment",) if perf.voice_per_segment is not None else ()
    return replace(cmd, perform=replace(perf, voice_per_segment=voices), dropped=cmd.dropped + gone)


def _check_sing(cmd: Command, form: Form) -> None:
    """Путь пения, решённый кодом до модели (``knowledge.SING_FORMS``): закрытые тулы не зовутся, живое пение —
    ``perform`` вида пути, генерация — ``generate_music`` без выступления-песни. Правка идущего выступления
    (``edit_pending``) — не новая просьба спеть: форма её не судит. Форма без выступления
    (``SingForm.perform_closed``: битбокс клипом) — ``perform`` в ней нарушение, допустим только её тул."""
    sing = form.sing_form
    if sing is None or cmd.edit_pending:
        return
    kinds = kn.sing_kinds(form.sing, form.text)
    route = _sing_route_name(form)
    closed = [a.tool for a in cmd.actions if a.tool in sing.closed_tools]
    if closed:
        allowed = _sing_allowed(sing, ("perform",))
        raise _Bad(kn.VIOLATION_SING_ROUTE, f"путь {route}: {', '.join(closed)} закрыт", allowed)
    if sing.needs_perform and cmd.perform is None:
        raise _Bad(kn.VIOLATION_SING_ROUTE, f"путь {route}: нужен perform", kinds)
    if cmd.perform is not None and cmd.perform.kind not in kinds:
        allowed = _sing_allowed(sing, kinds)
        raise _Bad(kn.VIOLATION_SING_ROUTE, f"путь {route}: perform.kind={cmd.perform.kind}", allowed)
    if sing.needs_tool and sing.needs_tool not in {a.tool for a in cmd.actions}:
        raise _Bad(kn.VIOLATION_SING_ROUTE, f"путь {route}: нужен {sing.needs_tool}", (sing.needs_tool,))


def _sing_route_name(form: Form) -> str:
    """Имя пути для строки нарушения: id пути хода, а у пустого пути — семья формы (``chimera``, ``beatbox``)."""
    return form.sing or kn.sing_family(form.sing, form.sing_over, form.text)


def _sing_allowed(sing: kn.SingForm, otherwise: Sequence[str]) -> Tuple[str, ...]:
    """Что допустимо вместо нарушенного: у формы без выступления — только её тул, иначе ``otherwise``."""
    return (sing.needs_tool,) if sing.perform_closed else tuple(otherwise)


def _speechless(cmd: Command) -> bool:
    """Ход нечем услышать: нет речи, вопроса и выступления, а действия — только тихие
    (``knowledge.SILENT_DONE_TOOLS``: ``play_sound``, ``play_animation``) либо неслышимые
    (``INAUDIBLE_TOOLS``). Звук, который слышно, и любой тул вне этих множеств просьбу говорить исполняют."""
    if cmd.speech or cmd.ask is not None or cmd.perform is not None:
        return False
    heard = set(kn.SILENT_DONE_TOOLS) | set(kn.INAUDIBLE_TOOLS)
    return all(a.tool in heard for a in cmd.actions)


def _check_speech_asked(cmd: Command, form: Form) -> None:
    """Просьба говорить (``Form.needs_speech``): одна мигалка, один звук или одно лицо — не ответ. Правка идущего
    выступления — не новая просьба, форма её не судит. Слышимое действие вне тихих множеств и речь — законны."""
    if not form.needs_speech or cmd.edit_pending or not _speechless(cmd):
        return
    raise _Bad(kn.VIOLATION_SPEECH_ASKED, "просили рассказать — нужен текст или звук, одна мигалка не ответ")


def _check_library(cmd: Command, form: Form) -> None:
    """Библиотечная просьба (``Form.library``): закрытый тул — своё нарушение, не «тула нет в срезе». Мост по
    ``tool_not_available`` открывает группу обратно (``tools_view.widen_for``); ``memory_save`` этим ходом поиск не
    исполняет. Правка идущего выступления — не новая просьба, форма её не судит."""
    if not form.library or cmd.edit_pending:
        return
    closed = [a.tool for a in cmd.actions if a.tool in kn.LIBRARY_REQUEST_CLOSED_TOOLS]
    if closed:
        raise _Bad(kn.VIOLATION_LIBRARY_REQUEST, "библиотека: " + ", ".join(closed) + " закрыт", (kn.LIBRARY_TOOL,))


def is_empty(cmd: Command) -> bool:
    """Команде нечего исполнить и нечего сказать: ни речи, ни вопроса, ни действий, ни выступления, ни экспрессии, и
    не ``passed``. Экспрессия сверх нейтрали (эмоция, жест, earcon, сцена лица) - полноценная команда «покажи на лице»
    без слов («покажи, как тебе грустно»); пустой ответ МОДЕЛИ мост режима команд считает нарушением
    :data:`knowledge.VIOLATION_EMPTY_COMMAND`. Время без лица (``expression.duration_s`` при нейтрали)
    показать нечего — команда пустая."""
    return cmd.passed is None and replace(cmd.expression, duration_s=None) == Expression() and not (
        cmd.speech or cmd.ask or cmd.actions or cmd.perform)


def bare_answer(cmd: Command) -> bool:
    """Ответ команды не слышен: нет ни речи, ни вопроса, ни выступления, ни ``passed``; все действия -
    неслышимые (``knowledge.INAUDIBLE_TOOLS``), а ответ есть - эти действия или лицо (эмоция, жест, сцена, один earcon).
    Единственное место знания, что такое «одно лицо или анимация без слов»: им судят ход (``tools_view.needs_words``:
    человек ждёт слов) и форма последней итерации (:func:`_check_answered`)."""
    if cmd.speech or cmd.ask is not None or cmd.perform is not None or cmd.passed:
        return False
    if any(a.tool not in kn.INAUDIBLE_TOOLS for a in cmd.actions):
        return False
    face = cmd.expression
    return bool(cmd.actions) or shows(face.emotion, face.gesture, face.face) or face.earcon is not None


def _check_answered(cmd: Command, form: Form) -> None:
    """Последняя итерация после выполненного запроса (``Form.speech_required``): ответ без слов - одно лицо или
    анимация - нарушение ``VIOLATION_SPEECH_REQUIRED``. Данные у модели, читать больше нечем; ход даёт ей повторы с
    подсказкой (:func:`words_only`, ``turn._push_for_words``), и без слов после них закрывает код фразой по данным
    (``turn.query_answer``). Пустая команда - нарушение
    ``empty_command`` моста; слышимые действия (звук, музыка) и действия, исход которых говорит код, ответом остаются -
    слова рядом с ними были бы ``VIOLATION_SPEECH_WITH_ACTIONS``."""
    if form.speech_required and bare_answer(cmd):
        raise _Bad(kn.VIOLATION_SPEECH_REQUIRED, "на лице или анимации без слов")


def _check_speech(text: Optional[str], limit: int, where: str) -> None:
    if text is None:
        return
    if len(text) > limit:
        raise _Bad("too_long", f"{where}: {len(text)} > {limit}")
    _check_chars(text, where)


def _check_chars(text: Optional[str], where: str) -> None:
    """В тексте нет управляющих символов (перевод строки — можно)."""
    if text is not None and any(unicodedata.category(c) == "Cc" and c != "\n" for c in text):
        raise _Bad("control_chars", where)


def _check_spoken(text: Optional[str], where: str) -> None:
    """Речь человеку (``speech``, ``ask.text``): звучит до ``SPEECH_ACCEPT_MAX_CHARS`` включительно, хоть модель
    и просим о ``SPEECH_MAX_CHARS``; длиннее — своё нарушение ``VIOLATION_SPEECH_TOO_LONG``, не ``too_long``."""
    if text is not None and len(text) > kn.SPEECH_ACCEPT_MAX_CHARS:
        raise _Bad(kn.VIOLATION_SPEECH_TOO_LONG, f"{where} {len(text)} > {kn.SPEECH_ACCEPT_MAX_CHARS}")
    _check_chars(text, where)


def overlong_only(result: Result) -> bool:
    """Команда отвергнута только за длину речи (все нарушения — ``VIOLATION_SPEECH_TOO_LONG``): ей ход компактнее
    (``knowledge.SPEECH_COMPACT_TURNS``), затем :func:`fit_speech`, а не общий повтор и заглушка."""
    return isinstance(result, Invalid) and all(v.reason == kn.VIOLATION_SPEECH_TOO_LONG for v in result.all)


def words_only(result: Result) -> bool:
    """Команда отвергнута только за ответ без слов (все нарушения — из :data:`knowledge.WORDS_ONLY_VIOLATIONS`:
    последняя итерация после запроса, ``VIOLATION_SPEECH_REQUIRED``, и просьба говорить, ``VIOLATION_SPEECH_ASKED``,
    #5094). Повтор за словами даёт ход (``turn._push_for_words``: он знает потолок хода), мост такую команду отдаёт
    ходу сразу, без своего повтора: свой повтор съел бы вызов, который ход считает повтором за словами."""
    return isinstance(result, Invalid) and all(v.reason in kn.WORDS_ONLY_VIOLATIONS for v in result.all)


def fit_speech(cmd: Command) -> Command:
    """Последний запас (решение Шифу 28.10): речь человеку (``speech``, ``ask.text``, реплики остановки
    ``ToolCall.say``) длиннее
    ``SPEECH_ACCEPT_MAX_CHARS`` и после хода компактнее — первые целые предложения, пока влезают; первое само длиннее —
    по слову. Режет тот же код, что сегменты выступления (``plan.segments.cut``: строки и предложения, слово неделимо),
    второго знания о границах предложения нет; хвостовая запятая или тире обрыва по слову не звучат. Оборванное
    посреди предложения (перечень голосов: «…Голос38» звучал как полный) кончает пометка каталога
    ``knowledge.SPEECH_CUT_PHRASE`` («и так далее.»), она входит в предел. Целые предложения - без пометки. Не длиннее —
    как есть."""
    from rob_box_dialog.plan.segments import cut, ends_sentence  # noqa: PLC0415 — plan.segments сам импортирует command

    limit = kn.SPEECH_ACCEPT_MAX_CHARS

    def fit(text: Optional[str]) -> Optional[str]:
        if text is None or len(text) <= limit:
            return text
        head = cut(text, limit)[0]
        if ends_sentence(head):
            return head
        mark = phrases.text(kn.SPEECH_CUT_PHRASE)
        return f"{cut(text, limit - len(mark) - 1)[0].rstrip(' ,;:—–-')} {mark}"

    ask = None if cmd.ask is None else replace(cmd.ask, text=fit(cmd.ask.text))
    actions = tuple(a if a.say == fit(a.say) else replace(a, say=fit(a.say)) for a in cmd.actions)
    return replace(cmd, speech=fit(cmd.speech), ask=ask, actions=actions)


def _check_speech_with_actions(cmd: Command, agent: str) -> None:
    """``speech`` рядом с действиями не звучит (§4.1): нарушение, а не молчаливая потеря ответа. Вместе с ``perform``
    его уже ловит ``perform_with_speech``; у телеграм-агента ``speech`` - текст в чат, он законен."""
    if _speech_is_dropped(cmd, agent):
        raise _Bad(kn.VIOLATION_SPEECH_WITH_ACTIONS)


def _speech_is_dropped(cmd: Command, agent: str) -> bool:
    """``speech`` команды не прозвучит: рядом громкие действия без ``perform`` (:func:`_check_speech_with_actions`).
    Вереница (``action_chain.runs_as_chain``) - исключение: её ``speech`` звучит до шагов как план (ADR-0165 §3).
    Одна поездка - тоже: речь рядом с ней звучит до поездки как её план (:func:`plans_trip`)."""
    return bool(cmd.speech and loud_actions(cmd) and cmd.perform is None and agent != kn.TEXT_CHANNEL_AGENT
                and not action_chain.runs_as_chain(cmd.actions) and not plans_trip(cmd))


def _check_promises(cmd: Command, agent: str, form: Form) -> None:
    """Обещания в речи без тула: музыка и громкость, голос и темп, поиск. Ответ на вопрос об умениях
    (``Form.abilities``, #5538) не судится: «включаю музыку, ищу в интернете» в нём — рассказ о том, что робот умеет,
    а не обещание сделать это сейчас. Живой ход 12.12.2026: три верных ответа модели на «что ты умеешь» отбиты как
    ``music_promise`` и ``search_promise``, прозвучало «Сейчас музыка не играет»."""
    if form.abilities:
        return
    _check_music_promise(cmd, agent)
    _check_voice_promise(cmd, agent)
    _check_search_promise(cmd, agent)


def unkept_promises(cmd: Command) -> Tuple[str, ...]:
    """Виды обещаний действия с музыкой в ``speech`` (``words.music_promises``), которых команда не исполняет: нет тула
    ``knowledge.MUSIC_PROMISES[вид].tools`` среди ``actions`` и (для вида с ``perform``) выступления. Обещание с тулом
    держит команда - о результате скажет код."""
    called = {a.tool for a in cmd.actions}
    return tuple(kind for kind in music_promises(cmd.speech or "")
                 if not called & set(kn.MUSIC_PROMISES[kind].tools)
                 and not (kn.MUSIC_PROMISES[kind].perform and cmd.perform is not None))


def _check_music_promise(cmd: Command, agent: str) -> None:
    """Речь обещает действие с музыкой или громкостью («сделаю потише», «включу музыку»), а тула, что его исполняет, в
    команде нет (ADR-0148): слова без действия - ложь о состоянии (n709: музыку уже остановил код, а модель
    «сделаю потише»). Нарушение ``VIOLATION_MUSIC_PROMISE`` - повтор с подсказкой; прошедшее («музыку выключил») не
    обещание. Речь, что не прозвучит (:func:`_speech_is_dropped`, её судит ``speech_with_actions``), никого не обещает:
    n511 марафона-5 29.10 («Тише и глуше — убавляю…» + ``dj_set stop``) - второе нарушение рядом с первым только
    противоречило бы подсказке «убери speech»."""
    if _speech_is_dropped(cmd, agent):
        return
    broken = unkept_promises(cmd)
    if broken:
        # ``allowed`` - тулы, что обещание исполняют: по ним мост открывает группу, если в срезе хода их не было
        # (``command_bridge``: модель обещала то, чего не видела; rob_box_project#5485)
        keeps = tuple(dict.fromkeys(tool for kind in broken for tool in kn.MUSIC_PROMISES[kind].tools))
        raise _Bad(kn.VIOLATION_MUSIC_PROMISE, f"speech обещает {', '.join(broken)} без тула", keeps)


def unkept_voice_promises(cmd: Command) -> Tuple[str, ...]:
    """Виды обещаний сменить голос, темп или тон речи в ``speech`` (``words.voice_promises``), которых команда не
    исполняет: нет тула ``knowledge.VOICE_PROMISES[вид].tools`` среди ``actions``."""
    called = {a.tool for a in cmd.actions}
    return tuple(kind for kind in voice_promises(cmd.speech or "") if not called & set(kn.VOICE_PROMISES[kind].tools))


def _check_voice_promise(cmd: Command, agent: str) -> None:
    """Речь обещает сменить голос, темп или тон («заговорю помедленнее», «переключусь на голос Алёны»), а тула нет
    (#4020 К1, ADR-0148): слова без действия - ложь о собственной речи. Нарушение ``VIOLATION_VOICE_PROMISE`` - повтор с
    подсказкой; речь, что не прозвучит (:func:`_speech_is_dropped`), никого не обещает."""
    if _speech_is_dropped(cmd, agent):
        return
    broken = unkept_voice_promises(cmd)
    if broken:
        raise _Bad(kn.VIOLATION_VOICE_PROMISE, f"speech обещает {', '.join(broken)} без тула")


def _check_search_promise(cmd: Command, agent: str) -> None:
    """Речь обещает поискать («Поищу ещё раз, уточню запрос.»), а тула поиска (``knowledge.SEARCH_PROMISES``) в
    команде нет (#4314 К1, n907 М9, ADR-0148): слова без действия. Нарушение ``VIOLATION_SEARCH_PROMISE`` - повтор с
    подсказкой; речь, что не прозвучит (:func:`_speech_is_dropped`), никого не обещает."""
    if _speech_is_dropped(cmd, agent):
        return
    called = {a.tool for a in cmd.actions}
    broken = [kind for kind in search_promises(cmd.speech or "") if not called & set(kn.SEARCH_PROMISES[kind].tools)]
    if broken:
        raise _Bad(kn.VIOLATION_SEARCH_PROMISE, f"speech обещает {', '.join(broken)} без тула поиска")


def unkept_done_claims(cmd: Command, driving: bool = False) -> Tuple[str, ...]:
    """Виды утверждений о действии в ``speech`` (``words.done_claims``), которых команда не делает: нет тула
    ``knowledge.DONE_CLAIMS[вид].tools`` среди ``actions``. Сюда же - настоящее время езды («Еду в зал.») без тула
    движения (:func:`unkept_going_claims`), кроме случая, когда робот и правда в пути (``driving``)."""
    called = {a.tool for a in cmd.actions}
    done = tuple(kind for kind in done_claims(cmd.speech or "") if not called & set(kn.DONE_CLAIMS[kind].tools))
    return done + tuple(kind for kind in unkept_going_claims(cmd, driving) if kind not in done)


def unkept_going_claims(cmd: Command, driving: bool = False) -> Tuple[str, ...]:
    """Настоящее время езды в ``speech`` (``words.going_claims``: «Еду в зал.», «Иду к тебе.») в команде, где тула
    движения нет вовсе (rob_box_project#5691: ``actions=[]``, робот сказал и остался на месте). С тулом движения те же
    слова - план до шагов и законны (#4403). Робот в пути (``driving``, ``Busy.driving``): тул поездки прошлого хода
    ещё едет, и «Еду к точке 212» на вопрос «куда ты едешь?» - правда (rob_box_project#5524). Прошедшее время
    («приехал», «доехал») в пути остаётся неправдой - его судит :func:`unkept_done_claims`."""
    if driving:
        return ()
    called = {a.tool for a in cmd.actions}
    return tuple(kind for kind in going_claims(cmd.speech or "") if not called & set(kn.GOING_CLAIMS[kind].tools))


def _check_done_claim(cmd: Command, agent: str, busy: Busy = Busy(), form: Form = Form()) -> None:
    """Речь говорит о действии («Готово, хил-окно удалена.», «сохранил точку», «поехал», «говорю медленнее»,
    «пришлю снимки»), а тула,
    что его делает, в команде нет (#4391, #4505; ADR-0148: фразу об успехе строит код по результату тула, не модель).
    Нарушение ``VIOLATION_DONE_CLAIM`` - повтор с подсказкой, после него - фраза кода «не сделал»; ``allowed`` - тулы,
    что сделали бы слова правдой. Речь, что не прозвучит (:func:`_speech_is_dropped`), ничего не утверждает. В ходе
    остановки маршрута (``Form.on_route``) слова о езде - правда и без тула: робота привезла вереница
    (``knowledge.STOP_TRUE_CLAIMS``, rob_box_project#5756 шаг 2)."""
    if _speech_is_dropped(cmd, agent):
        return
    # план вереницы звучит до шагов: «удалил» в нём - неправда, даже если тул в команде есть (ADR-0165 §3, §9.1);
    # план одной поездки - так же: «Приехал в деканат.» до поездки - неправда (rob_box_project#5789)
    chain = action_chain.runs_as_chain(cmd.actions) or plans_trip(cmd)
    # «еду» планом вереницы с поездкой законно; в веренице без единого тула движения - те же слова без действия
    going = unkept_going_claims(cmd, busy.driving)
    broken = (action_chain.plan_claims(cmd.speech) or going) if chain else unkept_done_claims(cmd, busy.driving)
    # ход остановки: «приехал» и «еду дальше» (вид один - ``motion``) правда и без тула движения в этой команде
    broken = tuple(kind for kind in broken if not (form.on_route and kind in kn.STOP_TRUE_CLAIMS))
    if broken:
        tools = tuple(dict.fromkeys(t for kind in broken for t in kn.DONE_CLAIMS[kind].tools))
        where = "в плане до шагов" if chain else "без тула"
        raise _Bad(kn.VIOLATION_DONE_CLAIM, f"speech утверждает {', '.join(broken)} {where}", tools)


def _check_stop_approach(cmd: Command, agent: str, form: Form = Form()) -> None:
    """Ход остановки маршрута (``Form.on_route``) обещает подъехать к человеку («Подойду к человеку и спрошу лично.»,
    ``words.approach_promised``), а подъезда (``knowledge.APPROACH_TOOL``) в команде нет: стенд HIL 17.12.2026 21:20Z,
    санузел - вереница поехала дальше без подъезда. Слова о езде на остановке - правда (``STOP_TRUE_CLAIMS``), обещание
    подъезда без тула - нет: нарушение ``VIOLATION_DONE_CLAIM`` с подсказкой тула подъезда. Речь, что не прозвучит
    (:func:`_speech_is_dropped`), ничего не обещает."""
    if not form.on_route or _speech_is_dropped(cmd, agent) or any(a.tool == kn.APPROACH_TOOL for a in cmd.actions):
        return
    if approach_promised(cmd.speech or ""):
        raise _Bad(kn.VIOLATION_DONE_CLAIM, "speech обещает подъехать к человеку без approach_person",
                   (kn.APPROACH_TOOL,))


def _check_chain_mixed(cmd: Command) -> None:
    """Знакомство или выступление рядом с длинной вереницей (``action_chain.mixed``, ADR-0165 §4.1): у них свой
    собеседник и своя отмена, шагами вереницы они не бывают. Нарушение ``VIOLATION_CHAIN_MIXED`` - повтор с
    подсказкой «отдельной командой»; рядом с короткой командой - как раньше."""
    banned = action_chain.mixed(cmd)
    if banned:
        raise _Bad(kn.VIOLATION_CHAIN_MIXED, f"рядом с вереницей: {', '.join(banned)}")


def _check_chain_length(cmd: Command) -> None:
    """Вереница за лимитом своего типа (``action_chain.over_limit``), которую можно ужать: без поворотов на месте
    (``action_chain.turns_in_place`` - их дело уходит в поручение поездки) она в лимите маршрута. Без повтора робот
    говорил фразу кода «слишком долго», и просьба пропадала (стенд №94 19.12.2026 08:08Z - экскурсия на 9 шагов, из них
    4 разворота к людям). Нарушение ``VIOLATION_CHAIN_TOO_LONG`` - повтор с подсказкой, как ужать. Мест больше лимита
    (девять аудиторий) - ужать нечего: валидатор пропускает, вереница не начинается фразой кода (rob_box_project#5756)."""
    if not action_chain.runs_as_chain(cmd.actions):
        return
    chain = action_chain.chain_of(cmd.actions)
    if not action_chain.over_limit(chain):
        return
    places = [step for step in chain.steps if not action_chain.turns_in_place(step.call)]
    if len(places) <= kn.CHAIN_ROUTE_ACTIONS_MAX:
        raise _Bad(kn.VIOLATION_CHAIN_TOO_LONG, f"{chain.task}: шагов {len(chain.steps)}, без поворотов {len(places)}")


def _check_args_without_action(cmd: Command) -> None:
    """Модель положила аргументы действия на уровень команды, а самого действия нет (:func:`_lift_args` выбросил
    их целиком): она хотела действие, но не назвала тул - команда без него молча ничего не сделает. Нарушение
    ``VIOLATION_ARGS_WITHOUT_ACTION`` - повтор с подсказкой; рядом с действием или выступлением выброс безвреден."""
    if STRAY_ARGS in cmd.dropped and not cmd.actions and cmd.perform is None:
        raise _Bad(kn.VIOLATION_ARGS_WITHOUT_ACTION, "args на уровне команды, а actions нет")


def _check_ask(ask: Optional[Ask]) -> None:
    if ask is None:
        return
    if ask.expects not in kn.ASK_EXPECTS:
        raise _Bad("bad_enum", f"ask.expects={ask.expects}", kn.ASK_EXPECTS)
    if (ask.text is None) == (ask.key is None):
        raise _Bad("bad_ask", "у вопроса ровно одно из text/key")
    _check_spoken(ask.text, "ask.text")


def _check_actions(actions: Tuple[ToolCall, ...], available: Collection[str], agent: str) -> None:
    if len(actions) > kn.ACTIONS_ACCEPT_MAX:  # длину вереницы сверх этого судит тип задачи (action_chain.over_limit)
        raise _Bad("too_many_actions", f"{len(actions)} > {kn.ACTIONS_ACCEPT_MAX}")
    per_class: dict = {}
    for call in actions:
        cls = _action_class(call.tool, available, agent)
        per_class[cls] = per_class.get(cls, 0) + 1
        error = _schema_error(_tool_schema(call.tool), call.args, call.tool)
        if error:
            raise _Bad("bad_args", error)
    crowded = [c for c in kn.SINGLE_ACTION_CLASSES if per_class.get(c, 0) > 1 and not _is_route(c, actions)]
    if crowded:
        raise _Bad("single_action_class", ", ".join(crowded))


def _is_route(cls: str, actions: Sequence[ToolCall]) -> bool:
    """Несколько действий класса движения — маршрут (rob_box_project#5756): все они — поездки к цели
    (``knowledge.CHAIN_TRIP_TOOLS``), и команда идёт вереницей (``action_chain.runs_as_chain``): шаги уходят по одному,
    следующая поездка ждёт итог предыдущей. Стенд этажа 14.12.2026, 12:32:45Z: «поезжай в аудиторию 201, потом к
    лестнице» — две поездки отбиты ``single_action_class``, на повторе модель оставила одну, вторая цель пропала молча.
    Не вереница (рядом запрос данных или вопрос тула) — поездки ушли бы разом, и вторая вытеснила бы первую: отказ, как
    раньше. Стоп навигации или карта рядом с поездкой — тоже."""
    moves = [a for a in actions if kn.TOOL_CLASSES.get(a.tool) == cls]
    return (cls == kn.TOOL_CLASSES[kn.CHAIN_TRIP_TOOLS[0]] and all(a.tool in kn.CHAIN_TRIP_TOOLS for a in moves)
            and action_chain.runs_as_chain(actions))


def _check_stop_trip(cmd: Command, form: Form) -> None:
    """Ход остановки маршрута (``Form.on_route``): подъезд к человеку (``knowledge.STOP_MOTION_TOOLS``,
    rob_box_project#6035) - единственное действие команды, без речи рядом, слов и поручения после него. Вереница из
    хода остановки живёт после его закрытия: маршрут поехал бы к следующей точке, пока робот подъезжает, - вторая цель
    Nav2 вытеснила бы первую. Слова человеку - следующим ответом, когда исход подъезда вернётся модели (``stop_move``).
    Иначе - нарушение ``VIOLATION_STOP_TRIP``."""
    if not form.on_route:
        return
    moves = [i for i, call in enumerate(cmd.actions) if call.tool in kn.CHAIN_TRIP_TOOLS]
    if moves and (len(cmd.actions) > 1 or cmd.speech or any(call.say or call.then for call in cmd.actions)):
        raise _Bad(kn.VIOLATION_STOP_TRIP, f"actions[{moves[0]}]")


def _check_approach_away(cmd: Command, available: Collection[str]) -> None:
    """Подъезд к человеку по имени шагом после поездки в другое место (``knowledge.APPROACH_AWAY_AFTER``), когда у
    агента есть поиск знакомого (``knowledge.FIND_TOOL``), - нарушение ``VIOLATION_APPROACH_AWAY`` (стенд HIL 17.12.2026
    23:13Z: «доложи Петру Сергеевичу» после санузла кончилось «не в кадре»). Подъезд видит только тех, кто в кадре в эту
    секунду; поиск сначала смотрит вокруг, потом едет туда, где человека встречали. Поиска у агента нет - подъезд
    остаётся: другого пути к человеку нет. Подъезд без имени («подъедь ко мне» в конце маршрута) - к тому, кто перед
    роботом."""
    if kn.FIND_TOOL not in available:
        return
    away = False
    for i, call in enumerate(cmd.actions):
        if away and call.tool == kn.APPROACH_TOOL and str(call.args.get("name") or "").strip():
            raise _Bad(kn.VIOLATION_APPROACH_AWAY, f"actions[{i}]")
        away = away or call.tool in kn.APPROACH_AWAY_AFTER


def _check_waypoints(cmd: Command, form: Form) -> None:
    """Поездка к точке, которой нет в реестре карты (``Form.waypoints``), - нарушение ``VIOLATION_UNKNOWN_WAYPOINT`` с
    точками реестра в перечне (rob_box_project#6159, стенд HIL 18.12.2026 00:22Z: «кабинет начальника»). Падежи и
    порядок слов - как у тула (``waypoint_names.resolve``: «в столовую» - «столовая»); две подошедшие точки - тоже
    нарушение, тул бы отказал. Точка, которую та же команда сохраняет раньше (``save_waypoint``), известна. Реестр
    неизвестен - не сверяет."""
    if form.waypoints is None:
        return
    known = list(form.waypoints)
    for i, call in enumerate(cmd.actions):
        if call.tool == kn.WAYPOINT_SAVE_TOOL:
            known.append(str(call.args.get(kn.WAYPOINT_SAVE_ARG) or ""))
        elif call.tool == kn.TRIP_OFFER_TOOL and not _known(call.args.get(kn.WAYPOINT_ARG), known):
            raise _Bad(kn.VIOLATION_UNKNOWN_WAYPOINT, f"actions[{i}].args.{kn.WAYPOINT_ARG}", tuple(form.waypoints))


def _check_people(cmd: Command, form: Form) -> None:
    """Поиск или подъезд к человеку по имени, которого нет у знакомых лиц (``Form.people``), - нарушение
    ``VIOLATION_UNKNOWN_PERSON`` с именами в перечне (rob_box_project#6159, стенд HIL 18.12.2026 01:40Z: «начальник»).
    Падежи - как у тула (``waypoint_names.resolve``). Подъезд без имени - к тому, кто перед роботом. Имён не знаем - не
    сверяет."""
    if form.people is None:
        return
    for i, call in enumerate(cmd.actions):
        name = call.args.get(kn.APPROACH_NAME_FIELD) if call.tool in kn.PERSON_NAME_TOOLS else None
        if str(name or "").strip() and not _known(name, form.people):
            raise _Bad(kn.VIOLATION_UNKNOWN_PERSON, f"actions[{i}].args.{kn.APPROACH_NAME_FIELD}", tuple(form.people))


def _known(said: Any, known: Sequence[str]) -> bool:
    """Назвала ли модель одно из имён реестра (падежи и порядок слов - как у тула)."""
    return waypoint_names.resolve(str(said or ""), known).name is not None


def _check_stop_speech(cmd: Command) -> None:
    """Реплики остановки (``ToolCall.say``, rob_box_project#5756): каждая звучит как речь — предел и знаки те же
    (:func:`_check_spoken`); и сказать их есть кому — команда идёт вереницей (``action_chain.runs_as_chain``). Рядом
    запрос данных, вопрос тула или действие, что шагом не бывает, — нарушение ``VIOLATION_STOP_SPEECH``: слова по
    приезде пропали бы молча."""
    spoken = [call for call in cmd.actions if call.say]
    for call in spoken:
        _check_spoken(call.say, _said_after(call))
    if spoken and not action_chain.runs_as_chain(cmd.actions):
        raise _Bad(kn.VIOLATION_STOP_SPEECH, _said_after(spoken[0]))


def _said_after(call: ToolCall) -> str:
    """Где реплика остановки в команде модели - для подробности нарушения: тул речи после поездки к её цели. Не
    внутреннее поле ``ToolCall.say``: подробность «actions[0].say» модель приняла за поле схемы и на повторе вписала
    ``say`` в действие - ``unknown_field``, план выпал до одной поездки (стенд HIL 18.12.2026 02:57Z)."""
    targets = (call.args.get(kn.WAYPOINT_ARG), call.args.get(kn.APPROACH_NAME_FIELD))
    target = next((str(value).strip() for value in targets if str(value or "").strip()), "")
    where = f" «{target}»" if target else ""
    return f"{kn.SPEECH_CHANNEL_TOOLS[0]} после {call.tool}{where}"


def _check_stop_brief(cmd: Command) -> None:
    """Поручения на остановке (``ToolCall.then``, rob_box_project#5756 шаг 2): каждое — у поездки
    (``knowledge.CHAIN_TRIP_TOOLS``: по приезде есть куда), не длиннее ``STOP_BRIEF_MAX_CHARS``, и исполнить его есть
    кому — команда идёт вереницей (``action_chain.runs_as_chain``). Иначе — нарушение ``VIOLATION_STOP_BRIEF``:
    поручение пропало бы молча."""
    briefed = [(i, a) for i, a in enumerate(cmd.actions) if a.then]
    for i, call in briefed:
        if call.tool not in kn.CHAIN_TRIP_TOOLS or len(call.then or "") > kn.STOP_BRIEF_MAX_CHARS:
            raise _Bad(kn.VIOLATION_STOP_BRIEF, f"actions[{i}].{kn.STOP_BRIEF_FIELD}")
        if has_form(call.then or "", kn.STOP_BRIEF_DRIVE_FORMS):  # «затем поезжай к …» - шагом, не поручением
            raise _Bad(kn.VIOLATION_STOP_BRIEF_DRIVES, f"actions[{i}].{kn.STOP_BRIEF_FIELD}")
    if briefed and not action_chain.runs_as_chain(cmd.actions):
        raise _Bad(kn.VIOLATION_STOP_BRIEF, f"actions[{briefed[0][0]}].{kn.STOP_BRIEF_FIELD}")


def _same_class_first(tool: str, actionable: Sequence[str]) -> Tuple[str, ...]:
    """Тулы среза хода, из которых модель выбирает замену тулу вне среза: того же класса действия (``TOOL_CLASSES``,
    ADR-0148 — выбор сужает код); если таких нет или класс тула неизвестен — весь срез действий."""
    cls = kn.TOOL_CLASSES.get(tool)
    same = [t for t in actionable if cls is not None and kn.TOOL_CLASSES.get(t) == cls]
    return tuple(same or actionable)


def _action_class(tool: str, available: Collection[str], agent: str) -> str:
    actionable = sorted(t for t in available if t in kn.TOOL_CLASSES and t not in kn.SPEECH_CHANNEL_TOOLS)
    if tool in kn.SPEECH_CHANNEL_TOOLS:
        raise _Bad("speech_channel_tool", tool)
    if tool not in available:
        raise _Bad("tool_not_available", tool, _same_class_first(tool, actionable))
    cls = kn.TOOL_CLASSES.get(tool)
    if cls is None:
        raise _Bad("unknown_tool", tool, actionable)
    if agent not in kn.ACTION_CLASSES[cls].agents:
        raise _Bad("class_not_for_agent", f"{tool}: {cls} — не для {agent}")
    return cls


def _check_perform(cmd: Command, busy: Busy) -> None:
    perf = cmd.perform
    if perf is None:
        if cmd.edit_pending:
            raise _Bad("edit_without_perform", "edit_pending без perform")
        return
    if cmd.speech:
        raise _Bad("perform_with_speech", "perform взаимоисключает speech")
    if perf.kind not in kn.PERFORM_KINDS:
        raise _Bad("bad_enum", f"perform.kind={perf.kind}", kn.PERFORM_KINDS)
    if perf.backing not in kn.PERFORM_BACKINGS:
        raise _Bad("bad_enum", f"perform.backing={perf.backing}", kn.PERFORM_BACKINGS)
    _check_segments(perf, busy)
    for i, segment in enumerate(perf.segments):
        _check_speech(segment, kn.SEGMENT_MAX_CHARS, f"perform.segments[{i}]")
    # поля, которые называет модель, - первыми: голоса сегментов решает код из role_per_segment (_voice_roles), и при
    # неверной длине ролей его voice_per_segment тоже не той длины - но модель такого поля не видит
    for name in ("role_per_segment", "voice_per_segment"):
        per = getattr(perf, name)
        if per is not None and len(per) != len(perf.segments):
            raise _Bad("bad_segments", f"{name} не по числу сегментов")
    _check_roles(perf, busy)
    _check_edit(cmd.edit_pending, busy)


#: Поля выступления «по сегменту»: у пустого сегмента их элемент уходит вместе с ним.
_PER_SEGMENT = ("role_per_segment", "voice_per_segment", "expression_per_segment")


def _fit_segments(cmd: Command) -> Command:
    """Структура выступления подгоняется кодом, а не отвергается (М11 05.11 n804: сказка из 10 сегментов с одним
    пустым - ``bad_segments``, на повторе ролей не по числу сегментов - «Не понял, как это сделать»). Пустой сегмент
    (``""``, одни пробелы) убирается вместе со своим элементом в полях по сегменту (:data:`_PER_SEGMENT`); длина
    ``role_per_segment`` после этого - ровно по сегментам: недостающие роли - рассказчик (``""``), лишние отрезаются.
    Рэп и стих, у которых сегментов меньше ``SEGMENTS_MIN`` и строки куплета сложены в сегмент через перевод строки
    (промпт велит строку с новой строки, #5080), режутся по строкам до проверки числа (:func:`_split_verse_lines`).
    Уже валидное число сегментов не трогается. Поправки - в ``dropped``
    (``perform.segments[10->9]``, ``perform.role_per_segment[8->9]``). Ничего не осталось или сегментов вне пределов -
    по-прежнему ``bad_segments`` (:func:`_check_segments`; лишние до того склеивает :func:`_merge_extra_segments`).
    ``voice_per_segment`` решает код (:func:`_voice_roles`): его длину не подгоняем - она нарушение, как прежде."""
    perf = cmd.perform
    if perf is None:
        return cmd
    notes: List[str] = []
    perf, split = _split_verse_lines(perf)
    notes.extend(split)
    keep = [i for i, segment in enumerate(perf.segments) if str(segment).strip()]
    if len(keep) != len(perf.segments):
        fields: Dict[str, Any] = {"segments": tuple(perf.segments[i] for i in keep)}
        for name in _PER_SEGMENT:
            per = getattr(perf, name)
            if per is not None and len(per) == len(perf.segments):
                fields[name] = tuple(per[i] for i in keep) or None
        notes.append(f"perform.segments[{len(perf.segments)}->{len(keep)}]")
        perf = replace(perf, **fields)
    roles, count = perf.role_per_segment, len(perf.segments)
    if roles is not None and len(roles) != count:
        fitted = tuple(roles[:count]) + ("",) * (count - len(roles))
        notes.append(f"perform.role_per_segment[{len(roles)}->{len(fitted)}]")
        perf = replace(perf, role_per_segment=fitted)
    return replace(cmd, perform=perf, dropped=cmd.dropped + tuple(notes)) if notes else cmd


def _split_verse_lines(perf: Performance) -> Tuple[Performance, List[str]]:
    """Строки рэпа и стиха, сложенные моделью в один сегмент через перевод строки, становятся сегментами (n810 22.11,
    #5080: один сегмент с ``\\n`` внутри ниже ``SEGMENTS_MIN`` — отказ целиком, хотя промпт велит строку с новой
    строки). Режет только когда сегментов меньше ``SEGMENTS_MIN``: уже валидная команда (три сегмента по две строки,
    семь по две) не меняет нарезку TTS и не упирается в ``SEGMENTS_MAX`` счётом строк. Рэп и стих: у них одна строка
    промпта. Сказка и песня не трогаются (перевод строки там — внутри реплики, не граница сегмента). Роль и лицо
    строки — у её сегмента; пустая строка уходит с сегментом дальше по :func:`_fit_segments`. Больше ``SEGMENTS_MAX``
    строк склеивает обратно :func:`_merge_extra_segments`, что не уложилось — судит :func:`_check_segments`."""
    if perf.kind not in ("rap", "poem") or len(perf.segments) >= kn.SEGMENTS_MIN:
        return perf, []
    lines = [line.strip() for segment in perf.segments for line in str(segment).split("\n")]
    if lines == [str(segment).strip() for segment in perf.segments]:
        return perf, []
    fields: Dict[str, Any] = {"segments": tuple(lines)}
    for name in _PER_SEGMENT:
        per = getattr(perf, name)
        if per is None or len(per) != len(perf.segments):
            continue
        repeated = (per[i] for i, segment in enumerate(perf.segments) for _line in str(segment).split("\n"))
        fields[name] = tuple(repeated)
    note = f"perform.segments[{len(perf.segments)}->{len(lines)}:lines]"
    return replace(perf, **fields), [note]


def _merge_extra_segments(cmd: Command) -> Command:
    """Лишние сегменты выступления склеивает код, а не отвергает выступление (rob_box_project#6125, 17.12 14:02Z:
    «да робот расскажи» - пересказ истории сказкой в 25 сегментов, на повторе 13 при пределе ``SEGMENTS_MAX`` -
    ``bad_segments`` дважды, прозвучало «Не понял, как это сделать»). Пока сегментов больше предела, склеиваются два
    соседних, вместе не длиннее ``SEGMENT_MAX_CHARS``: сначала реплики одного говорящего (голос тот же), потом
    реплика героя с соседним рассказчиком (её читает рассказчик), потом реплики двух героев (обе - рассказчиком), в
    последнюю очередь - последняя реплика героя (он замолкает); из равных - самые короткие вместе (:func:`_merge_rank`).
    Склейка разных говорящих - роль рассказчика (``""``), лицо
    склейки - лицо первого сегмента. Голоса сегментов решает код позже (:func:`_voice_roles`); если они уже есть,
    склеиваются только сегменты одного голоса. Сказка склеивается через пробел, строки рэпа, песни и стиха - через
    перевод строки. Не уложилось (текста больше, чем ``SEGMENTS_MAX`` сегментов по ``SEGMENT_MAX_CHARS``) - по-прежнему
    ``bad_segments`` (:func:`_check_segments`). Поправка - в ``dropped`` (``perform.segments[25->12:merged]``)."""
    perf = cmd.perform
    if perf is None or len(perf.segments) <= kn.SEGMENTS_MAX:
        return cmd
    count = len(perf.segments)
    texts = [str(segment).strip() for segment in perf.segments]
    per = {name: list(getattr(perf, name)) for name in _PER_SEGMENT
           if getattr(perf, name) is not None and len(getattr(perf, name)) == count}
    sep = " " if perf.kind == "tale" else "\n"
    while len(texts) > kn.SEGMENTS_MAX:
        i = _merge_choice(texts, per.get("role_per_segment"), per.get("voice_per_segment"), sep)
        if i is None:
            break
        _merge_pair(texts, per, i, sep)
    if len(texts) == count:
        return cmd
    fields: Dict[str, Any] = {"segments": tuple(texts), **{name: tuple(values) for name, values in per.items()}}
    note = f"perform.segments[{count}->{len(texts)}:merged]"
    return replace(cmd, perform=replace(perf, **fields), dropped=cmd.dropped + (note,))


def _merge_choice(texts: Sequence[str], roles: Optional[Sequence[str]], voices: Optional[Sequence[str]],
                  sep: str) -> Optional[int]:
    """Какие два соседних сегмента склеить (:func:`_merge_extra_segments`): индекс первого; ``None`` - нечего."""
    best: Optional[Tuple[Tuple[int, int], int]] = None
    lines = _role_lines(roles)
    for i in range(len(texts) - 1):
        size = len(texts[i]) + len(sep) + len(texts[i + 1])
        rank = _merge_rank(roles, voices, i, lines)
        if size <= kn.SEGMENT_MAX_CHARS and rank is not None and (best is None or (rank, size) < best[0]):
            best = ((rank, size), i)
    return None if best is None else best[1]


def _role_lines(roles: Optional[Sequence[str]]) -> Dict[str, int]:
    """Сколько сегментов у каждого говорящего (ключ роли, рассказчик - ``""``)."""
    lines: Dict[str, int] = {}
    for key in map(perform_cast.role_key, roles or ()):
        lines[key] = lines.get(key, 0) + 1
    return lines


def _merge_rank(roles: Optional[Sequence[str]], voices: Optional[Sequence[str]], i: int,
                lines: Optional[Mapping[str, int]] = None) -> Optional[int]:
    """Цена склейки сегментов ``i`` и ``i + 1``: 0 - один говорящий; 1 - реплика героя уходит рассказчику; 2 - реплики
    двух героев уходят рассказчику; 3 - уходит последняя реплика героя (он замолкает); ``None`` - нельзя: голоса уже
    решены и разные. ``lines`` - реплик у говорящих (:func:`_role_lines`), по умолчанию - по ``roles``."""
    if voices is not None and voices[i] != voices[i + 1]:
        return None
    if roles is None:
        return 0
    keys = {perform_cast.role_key(roles[i]), perform_cast.role_key(roles[i + 1])}
    if len(keys) == 1:
        return 0
    lines = _role_lines(roles) if lines is None else lines
    heroes = keys - {""}
    if any(lines.get(hero, 0) <= 1 for hero in heroes):
        return 3
    return 1 if len(heroes) == 1 else 2


def _merge_pair(texts: List[str], per: Dict[str, List[Any]], i: int, sep: str) -> None:
    """Склеить сегменты ``i`` и ``i + 1`` на месте: текст через ``sep``, роль - общая или рассказчик, голос и лицо -
    первого сегмента."""
    texts[i:i + 2] = [f"{texts[i]}{sep}{texts[i + 1]}"]
    roles = per.get("role_per_segment")
    if roles is not None:
        same = perform_cast.role_key(roles[i]) == perform_cast.role_key(roles[i + 1])
        roles[i:i + 2] = [roles[i] if same else ""]
    for name in ("voice_per_segment", "expression_per_segment"):
        values = per.get(name)
        if values is not None:
            values[i:i + 2] = [values[i]]


def _fit_foreign_roles(cmd: Command) -> Command:
    """Реплика героя, которого нет в ``cast``, не валит выступление (колонка 07.11: анекдот с ``cast`` [Мужик, Попугай]
    и репликой «Продавец» - ``bad_cast``, на повторе то же, прозвучало «Не понял, как это сделать»). Код вписывает
    героя в ``cast`` (пол не задан - подойдёт любой голос), пока героев не больше ``PERFORM_CAST_MAX``; дальше реплика
    уходит рассказчику. Поправки - в ``dropped`` (``perform.cast+'Продавец'``). Без ``cast`` сказка по-прежнему
    ``tale_without_cast`` (:func:`.cast.problem`): героев целиком код не выдумывает."""
    perf = cmd.perform
    if perf is None or perf.cast is None or not perf.role_per_segment or not perform_cast.has_roles(perf.kind):
        return cmd
    cast = list(perf.cast)
    known = {perform_cast.role_key(role.name) for role in cast} | {""}
    roles = list(perf.role_per_segment)
    notes: List[str] = []
    for i, name in enumerate(roles):
        key = perform_cast.role_key(name)
        if key in known:
            continue
        if len({perform_cast.role_key(role.name) for role in cast}) < kn.PERFORM_CAST_MAX:
            cast.append(Role(str(name).strip()))
            known.add(key)
            notes.append(f"perform.cast+{str(name).strip()!r}")
        else:
            roles[i] = ""
            notes.append(f"perform.role_per_segment[{i}]={str(name).strip()!r}->рассказчик")
    if not notes:
        return cmd
    perf = replace(perf, cast=tuple(cast), role_per_segment=tuple(roles))
    return replace(cmd, perform=perf, dropped=cmd.dropped + tuple(notes))


def _fit_expression_count(cmd: Command) -> Command:
    """Лиц по сегментам - ровно столько, сколько сегментов (n810 28.10: рэп с 4 куплетами и другим числом лиц
    отвергнут целиком дважды). Лицо - косметика (ADR-0148, как у прочих выбрасываемых полей): лишние лица отрезаются, недостающие
    дополняются последним лицом, пустой список - лиц нет (``None``); поправка - в ``dropped`` (лог ``fields_dropped``:
    ``perform.expression_per_segment[3->4]``), выступление исполняется. Длину ролей подгоняет :func:`_fit_segments`
    (недостающие - рассказчик), длина голосов сегментов - нарушение ``bad_segments``. Число самих сегментов судит
    :func:`_check_segments`."""
    perf = cmd.perform
    faces = None if perf is None else perf.expression_per_segment
    if faces is None or len(faces) == len(perf.segments):
        return cmd
    count = len(perf.segments)
    fitted = faces[:count] + faces[-1:] * (count - len(faces)) if faces else ()
    note = f"perform.expression_per_segment[{len(faces)}->{len(fitted)}]"
    perf = replace(perf, expression_per_segment=fitted or None)
    return replace(cmd, perform=perf, dropped=cmd.dropped + (note,))


def _check_roles(perf: Performance, busy: Busy) -> None:
    """Роли выступления (:func:`.cast.problem`): у сказки ``cast`` обязателен (без ролей она звучала одним
    голосом, а валидатор молчал), реплики — только героев из ``cast`` или рассказчика, героев с репликами без голоса не
    больше, чем свободных голосов ролей (голоса героев идущего выступления, ``busy.cast``, заняты). Уже решённая
    команда, перепроверяемая без каталога (голоса есть, ``busy.voices`` пуст), — не сказка без ролей."""
    for i, name in enumerate((*(r.name for r in perf.cast or ()), *(perf.role_per_segment or ()))):
        _check_speech(name, kn.ROLE_NAME_MAX_CHARS, f"perform.role[{i}]")
    for i, voice in enumerate(perf.voice_per_segment or ()):
        _check_speech(voice, kn.VOICE_MAX_CHARS, f"perform.voice_per_segment[{i}]")
    if not perf.segments or (perf.voice_per_segment is not None and not busy.voices):
        return
    found = perform_cast.problem(perf.kind, len(perf.segments), perf.cast, perf.role_per_segment, busy.role_pool(),
                                 dict(busy.cast))
    if found is not None:
        raise _Bad(*found)


def _check_segments(perf: Performance, busy: Busy) -> None:
    """Число сегментов. Во время выступления ``perform`` — правка (MERGE): хватает одного нового куплета, а без
    куплетов, но с подложкой — «добавь бит» (#993), бит ставит хост выступления. A22 22.10: DeepSeek на
    «Робот, добавь бит» шлёт ``perform{backing: beat, segments: []}`` — раньше ``bad_segments`` и ход провален."""
    running = busy.active_segment is not None
    low = (0 if perf.backing in kn.PERFORM_BACKING_MOODS else 1) if running else kn.SEGMENTS_MIN
    if not low <= len(perf.segments) <= kn.SEGMENTS_MAX or not all(perf.segments):
        raise _Bad("bad_segments", f"{len(perf.segments)} сегментов")


def _check_edit(edit_pending: bool, busy: Busy) -> None:
    """Правке нужно идущее выступление; с какого сегмента — решает его хост, не модель."""
    if edit_pending and busy.active_segment is None:
        raise _Bad("edit_without_active_perform", "править нечего: выступление не идёт")


def _check_when(when: str, busy: Busy) -> None:
    if when not in kn.WHEN:
        raise _Bad("bad_enum", f"when={when}", kn.WHEN)
    if when == "now":
        hard = sorted(c for c in busy.classes if c in kn.ACTION_CLASSES and not kn.ACTION_CLASSES[c].interruptible)
        if hard:
            raise _Bad("now_vs_uninterruptible", ", ".join(hard))


#: Перечни полей экспрессии с enum (имя поля -> допустимое): значение не из перечня - нарушение ``bad_enum``, кроме
#: полей ``knowledge.DROPPABLE.expression``: те выбрасываются.
_EXPRESSION_ENUMS: Mapping[str, Collection[str]] = MappingProxyType(
    {"emotion": kn.EMOTIONS, "gesture": kn.GESTURES, "earcon": kn.EARCONS})


def _expression_ok(expr: Expression) -> Tuple[Expression, Tuple[str, ...]]:
    """Проверенная экспрессия и имена отброшенных полей. Чужая эмоция/жест - команда невалидна; чужой earcon (``none``,
    n904: «покажи, как тебе грустно» отвергнута целиком) и невалидная сцена лица (§5.5.9) - поле выбрасывается."""
    dropped: List[str] = []
    for name, allowed in _EXPRESSION_ENUMS.items():
        value = getattr(expr, name)
        if value is None or value in allowed:
            continue
        if name not in kn.DROPPABLE.expression:
            raise _Bad("bad_enum", f"{name}={value}", tuple(allowed))
        expr, dropped = replace(expr, **{name: None}), [*dropped, name]
    if expr.face is not None and not _face_ok(expr.face):
        expr, dropped = replace(expr, face=None), [*dropped, "face"]
    return expr, tuple(dropped)


def _face_ok(face: Any) -> bool:
    """Сцена лица годится, если ``face_scene.problem`` ничего не нашёл."""
    return face_problem(face) == ""


def _drop_bad_expression(cmd: Command) -> Command:
    """Экспрессия команды и экспрессии сегментов выступления без отброшенных полей (:func:`_expression_ok`); отброшенное
    - в ``dropped`` (лог ``fields_dropped``): ``expression.face``, ``expression.earcon``,
    ``perform.expression_per_segment[i].face``."""
    expression, gone = _expression_ok(cmd.expression)
    notes = [f"expression.{name}" for name in gone]
    perf = cmd.perform
    if perf is not None and perf.expression_per_segment is not None:
        checked = [_expression_ok(e) for e in perf.expression_per_segment]
        notes += [f"perform.expression_per_segment[{i}].{name}"
                  for i, (_, names) in enumerate(checked) for name in names]
        perf = replace(perf, expression_per_segment=tuple(e for e, _ in checked))
    return replace(cmd, expression=expression, perform=perf, dropped=cmd.dropped + tuple(notes))


# ---------------------------------------------------------------------------------------------------------------
# explain — нарушения словами для модели (повтор команды; по образцу deepseek-harness: invalid arguments)
# ---------------------------------------------------------------------------------------------------------------

#: Первая строка tool-результата невалидной команде.
INVALID_HEAD = "invalid arguments: команда не исполнена, ничего не сделано. Исправь нарушения и пришли команду заново."
#: То же, когда запрос хода (``query``) уже выполнен и его данные у модели: честно, без «ничего не сделано» —
#: иначе модель кладёт запрос в ``actions`` заново и ход упирается в ``speech_with_actions``.
INVALID_AFTER_QUERY_HEAD = (f"invalid arguments: данные запроса уже получены, запрос выполнен — повторять его не нужно. "
                            f"Пришли команду заново: ответ по этим данным в speech, не длиннее {kn.SPEECH_MAX_CHARS} "
                            f"символов, без actions.")
#: Tool-результат прочим вызовам того же ответа: команда отклонена целиком.
NOT_RUN = "не исполнено: команда этого ответа невалидна, пришли всё заново одной командой."
#: Правило словами по причине нарушения; подробность и перечень допустимого — из :class:`Violation`.
HINTS: Mapping[str, str] = MappingProxyType({
    "unknown_field": "такого поля нет в схеме",
    "bad_enum": "значение не из перечня",
    "bad_type": "не тот тип значения",
    "bad_json": "аргументы command не разобраны как JSON-объект",
    "truncated": "JSON аргументов оборван — ответь короче",
    "no_command": "нет команды: ответ — один JSON-объект команды",
    "several_commands": "команда в ответе одна",
    "perform_with_speech": "при perform поле speech не пиши — весь текст клади в perform.segments",
    kn.VIOLATION_SPEECH_WITH_ACTIONS: "speech при громких actions не звучит: если это ответ по сути (шутка, стих, ответ на "
                                      "вопрос) — положи его в perform.segments; если это слова про само действие "
                                      "(«вот звук») — убери speech, о результате скажет код; слова по приезде — "
                                      "действием speak_text сразу после поездки",
    kn.VIOLATION_EMPTY_COMMAND: "команда пустая: ответь речью (speech), вопросом (ask), действием (actions) или "
                                "выступлением (perform); молчать — passed",
    "single_action_class": "в этом классе действий — одно действие за ход; несколько поездок к точкам подряд "
                           "(маршрут) можно, но без запросов данных, стопа навигации и карты в той же команде",
    kn.VIOLATION_STOP_SPEECH: kn.STOP_SPEECH_HINT,
    kn.VIOLATION_STOP_BRIEF: kn.STOP_BRIEF_HINT,
    kn.VIOLATION_STOP_BRIEF_DRIVES: kn.STOP_BRIEF_DRIVES_HINT,
    kn.VIOLATION_STOP_TRIP: kn.STOP_TRIP_HINT,
    kn.VIOLATION_APPROACH_AWAY: kn.APPROACH_AWAY_HINT,
    kn.VIOLATION_UNKNOWN_WAYPOINT: kn.UNKNOWN_WAYPOINT_HINT,
    kn.VIOLATION_UNKNOWN_PERSON: kn.UNKNOWN_PERSON_HINT,
    kn.VIOLATION_SOUND_ANSWER: "на вопрос звук не отвечает",
    "too_many_actions": f"действий не больше {kn.ACTIONS_ACCEPT_MAX}",
    "bad_args": "аргументы действия не по схеме тула",
    "tool_not_available": "этого тула в этом ходе нет: возьми из перечня (тулы хода того же класса действия, "
                          "а если класс неизвестен — все тулы хода)",
    "unknown_tool": "такого тула нет",
    "speech_channel_tool": "речь — поле speech, а не тул в actions",
    "bad_segments": f"в perform от {kn.SEGMENTS_MIN} до {kn.SEGMENTS_MAX} непустых сегментов, "
                    "список role_per_segment — по числу сегментов; длинный рассказ — перескажи короче: в сегменте "
                    f"до {kn.SEGMENT_MAX_CHARS} символов, соседние реплики одного говорящего — один сегмент",
    perform_cast.TALE_WITHOUT_CAST: "сказка: perform.cast обязателен — герои с репликами (name и gender; героев нет — "
                                    "[]) и role_per_segment — чья реплика в каждом сегменте (\"\" — рассказчик); "
                                    "сегмент = реплика одного говорящего, повествование и каждая реплика героя — "
                                    "отдельные сегменты; голоса героям даст код",
    perform_cast.BAD_CAST: "роли выступления: в role_per_segment — только name героя из cast или \"\" (рассказчик), по "
                           "одной роли на сегмент, по числу сегментов; героев с репликами не больше, чем свободных "
                           "голосов (голоса героев идущего выступления заняты)",
    "too_long": "слишком длинно",
    kn.VIOLATION_SPEECH_TOO_LONG: f"слишком длинно для речи: пришли ту же команду, а ответ сделай компактнее — не "
                                  f"длиннее {kn.SPEECH_MAX_CHARS} символов, тот же смысл по тем же данным",
    "control_chars": "управляющие символы в тексте",
    "passed_with_content": "passed — только без речи и действий",
    kn.VIOLATION_PASSED_ADDRESSED: "реплика адресована тебе — молчать нельзя, поля passed в этом ходе нет: ответь "
                                   "словами в speech (не понял — переспроси в ask)",
    kn.VIOLATION_SPEECH_REQUIRED: f"молчать нельзя: это последний ответ хода, данные запроса уже выше в окне, читать "
                                  f"больше нечем; лицо и анимация слов не заменяют — ответь словами по этим данным в "
                                  f"speech, коротко, не длиннее {kn.SPEECH_MAX_CHARS} символов",
    kn.VIOLATION_MUSIC_PROMISE: kn.MUSIC_PROMISE_HINT,
    kn.VIOLATION_VOICE_PROMISE: kn.VOICE_PROMISE_HINT,
    kn.VIOLATION_SEARCH_PROMISE: kn.SEARCH_PROMISE_HINT,
    kn.VIOLATION_DONE_CLAIM: kn.DONE_CLAIM_HINT,
    kn.VIOLATION_CHAIN_MIXED: kn.CHAIN_MIXED_HINT,
    kn.VIOLATION_CHAIN_TOO_LONG: kn.CHAIN_TOO_LONG_HINT,
    kn.VIOLATION_ARGS_WITHOUT_ACTION: "аргументы пишутся только внутри действия: {\"actions\": [{\"tool\": <тул>, "
                                      "\"args\": {...}}]}; на уровне команды их нет, и без тула ничего не сделано",
    "bad_ask": "у ask нужен text",
    "bad_tool_call": "вызов — объект с name и arguments",
    "class_not_for_agent": "этот класс действий тебе недоступен",
    "edit_without_perform": "edit_pending — только вместе с perform",
    "edit_without_active_perform": "править нечего: выступление не идёт, убери edit_pending",
    "now_vs_uninterruptible": "when=now нельзя: занятое действие не прерывается, нужен after_current",
    kn.VIOLATION_LIBRARY_REQUEST: kn.LIBRARY_REQUEST_HINT,
    kn.VIOLATION_SPEECH_ASKED: kn.SPEECH_ASKED_HINT,
    kn.VIOLATION_SING_ROUTE: "путь пения уже решён кодом: live — спой сам в perform (вид из перечня, бит ставит код), "
                             "генерацию и трек не зови; generate — позови generate_music, песню выступлением не пой; "
                             "edit — музыка играет и её правят: позови edit_music, новый трек, сет и генерацию не "
                             "заказывай; битбокс — готовый рисунок: позови chimera_perform (action=call, существо и "
                             "вызов из перечня), выступлением perform его не читай и музыку не заказывай; голос "
                             "существа (аллигатор, птица, слон, тюлень) — его клип: тот же chimera_perform "
                             "(action=call), стихов и рэпа за существо не сочиняй",
})


#: Правила про ``actions`` при повторе ПОСЛЕ запроса (#4398, М11 n109): шапка :data:`INVALID_AFTER_QUERY_HEAD` требует
#: «без actions», и строка нарушения не должна велеть переделать действия («одно действие за ход») - модель
#: послушалась её, а не шапки, и прислала одну ``play_sound`` без слов. Здесь те же причины, но словами шапки.
AFTER_QUERY_HINTS: Mapping[str, str] = MappingProxyType({
    "single_action_class": "действий не нужно: данные уже получены — ответь словами в speech",
    "too_many_actions": "действий не нужно: данные уже получены — ответь словами в speech",
    "tool_not_available": "тула не нужно: данные уже получены — ответь словами в speech",
    "bad_args": "тула не нужно: данные уже получены — ответь словами в speech",
    "unknown_tool": "тула не нужно: данные уже получены — ответь словами в speech",
})


def is_query_data(content: str) -> bool:
    """Сообщение хода с данными ``query`` (``turn._query_data``): запрос в этом ходе уже выполнен."""
    return content.lstrip().startswith('{"' + kn.QUERY_RESULTS_FIELD + '"')


def explain(invalid: Invalid, after_query: bool = False) -> str:
    """Нарушения невалидной команды словами для модели: причина, правило, где, что допустимо. ``after_query`` — запрос
    хода уже выполнен: подсказка говорит, что данные получены, а не что «ничего не сделано»."""
    lines = [INVALID_AFTER_QUERY_HEAD if after_query else INVALID_HEAD]
    for v in invalid.all:
        redo = after_query and v.reason in AFTER_QUERY_HINTS  # переделывать действия шапка не велит (#4398)
        line = f"- {v.reason}: {AFTER_QUERY_HINTS[v.reason] if redo else HINTS.get(v.reason, 'нарушено правило команды')}"
        line += f" ({v.detail})" if v.detail else ""
        lines.append(line + (f". Допустимо: {', '.join(v.allowed)}" if v.allowed and not redo else ""))
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------------------------
# to_args —команда обратно в поля схемы (мост v1 передаёт её циклу тулов одним вызовом ``command``)
# ---------------------------------------------------------------------------------------------------------------


def to_args(cmd: Command) -> Dict[str, Any]:
    """Поля схемы команды; ``parse(to_args(c)) == c`` для разобранной команды (``dropped``/``moved`` не переносятся:
    переложенные слоты уже в ``expression.face``, отброшенных полей в аргументах нет)."""
    out: Dict[str, Any] = {k: v for k, v in (("speech", cmd.speech), ("voice", cmd.voice), ("passed", cmd.passed))
                           if v is not None}
    if cmd.ask is not None:
        out["ask"] = {"expects": cmd.ask.expects, "text": cmd.ask.text}
    if cmd.actions:
        out["actions"] = [item for a in cmd.actions for item in _action_args(a)]
    if cmd.perform is not None:
        out["perform"] = _perform_args(cmd.perform)
    if cmd.when != "after_current":
        out["when"] = cmd.when
    if cmd.edit_pending:
        out["edit_pending"] = True
    out["expression"] = _expression_args(cmd.expression)
    if cmd.goal is not None:
        out[kn.GOAL_FIELD] = {"kind": cmd.goal.kind, "target": cmd.goal.target,
                              **({"item": cmd.goal.item} if cmd.goal.item else {})}
    if cmd.goal_done is not None:
        out[kn.GOAL_DONE_FIELD] = cmd.goal_done
    return out


def _action_args(call: ToolCall) -> List[Dict[str, Any]]:
    """Действие в полях схемы; его реплика остановки (``ToolCall.say``) — тулом речи следом, как её пишет модель и
    собирает обратно разбор (:func:`_stop_speech`); поручение на остановке (``ToolCall.then``) — своим полем."""
    items: List[Dict[str, Any]] = [{"tool": call.tool, "args": dict(call.args)}]
    if call.then:
        items[0][kn.STOP_BRIEF_FIELD] = call.then
    if call.say:
        items.append({"tool": kn.SPEECH_CHANNEL_TOOLS[0], "args": {"text": call.say}})
    return items


def _expression_args(expr: Expression) -> Dict[str, Any]:
    out: Dict[str, Any] = {"emotion": expr.emotion}
    out.update({k: v for k, v in (("gesture", expr.gesture), ("earcon", expr.earcon)) if v is not None})
    if expr.face is not None:
        out["face"] = expr.face.to_dict() if isinstance(expr.face, FaceScene) else expr.face
    if expr.duration_s is not None:
        out["duration_s"] = expr.duration_s
    return out


def _perform_args(perf: Performance) -> Dict[str, Any]:
    out: Dict[str, Any] = {"kind": perf.kind, "segments": list(perf.segments), "backing": perf.backing}
    if perf.expression_per_segment is not None:
        out["expression_per_segment"] = [_expression_args(e) for e in perf.expression_per_segment]
    if perf.voice_per_segment is not None:
        out["voice_per_segment"] = list(perf.voice_per_segment)
    if perf.cast is not None:
        out["cast"] = [{"name": r.name, **({"gender": r.gender} if r.gender else {})} for r in perf.cast]
    if perf.role_per_segment is not None:
        out["role_per_segment"] = list(perf.role_per_segment)
    return out


# ---------------------------------------------------------------------------------------------------------------
# JSON-схема каталога (подмножество ключевых слов, которое в нём встречается)
# ---------------------------------------------------------------------------------------------------------------

_TYPES = {"object": Mapping, "array": (list, tuple), "string": str, "boolean": bool,
          "integer": int, "number": (int, float)}


def _schema_error(schema: Mapping[str, Any], value: Any, path: str) -> Optional[str]:
    """Первое нарушение схемы или ``None``: type, enum, границы, required/properties/additionalProperties, items."""
    for error in _schema_errors(schema, value, path):
        return error
    return None


def _schema_errors(schema: Mapping[str, Any], value: Any, path: str) -> Iterator[str]:
    kind = schema.get("type")
    expected = _TYPES.get(kind) if isinstance(kind, str) else None
    if expected is not None and (not isinstance(value, expected)
                                 or (isinstance(value, bool) and kind in ("integer", "number"))):
        yield f"{path}: ожидался {kind}"
        return
    if "enum" in schema and value not in schema["enum"]:
        yield f"{path}: {value!r} не из {list(schema['enum'])}"
    yield from _bounds(schema, value, path)
    if isinstance(value, Mapping):
        yield from _object_errors(schema, value, path)
    if isinstance(value, (list, tuple)) and isinstance(schema.get("items"), Mapping):
        for i, item in enumerate(value):
            yield from _schema_errors(schema["items"], item, f"{path}[{i}]")


def _bounds(schema: Mapping[str, Any], value: Any, path: str) -> Iterator[str]:
    number = isinstance(value, (int, float)) and not isinstance(value, bool)
    if number and "minimum" in schema and value < schema["minimum"]:
        yield f"{path}: меньше {schema['minimum']}"
    if number and "maximum" in schema and value > schema["maximum"]:
        yield f"{path}: больше {schema['maximum']}"
    sized = isinstance(value, (str, list, tuple))
    low, high = ("minLength", "maxLength") if isinstance(value, str) else ("minItems", "maxItems")
    if sized and low in schema and len(value) < schema[low]:
        yield f"{path}: короче {schema[low]}"
    if sized and high in schema and len(value) > schema[high]:
        yield f"{path}: длиннее {schema[high]}"


def _object_errors(schema: Mapping[str, Any], value: Mapping[str, Any], path: str) -> Iterator[str]:
    props = schema.get("properties", {})
    for key in schema.get("required", ()):
        if key not in value:
            yield f"{path}.{key}: обязателен"
    if schema.get("additionalProperties") is False:
        for key in value:
            if key not in props:
                yield f"{path}.{key}: лишнее поле"
    for key, sub in props.items():
        if key in value:
            yield from _schema_errors(sub, value[key], f"{path}.{key}")
