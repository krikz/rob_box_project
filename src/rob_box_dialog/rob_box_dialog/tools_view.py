"""Срез тулов хода: LLM видит ≤ 12 схем по снимку, словам человека и агенту (ADR-0150 §4.2, §2.1 п.5).

Функция, а не правило в промпте и не догадка LLM (подгрузка скиллов моделью удалена): всегда —
``knowledge.TOOLS_ALWAYS`` (речь, память, время, поиск, анимация), озвучка своего агента (``knowledge.ALOUD_TOOLS``) и
задание личности у ТАРС (``knowledge.HANDOFF_TOOLS``); группы ``knowledge.TOOL_GROUPS`` — по словам
реплики («спой», «голос», «поезжай»…), затем сцены снимка (кадр ``DJ`` и играющая музыка — музыкальные тулы); ни одна
группа не совпала — группы прошлого хода (продолжение разговора), иначе ``TOOL_GROUPS_DEFAULT``. В SILENCED
ничего звучащего: срез пуст (LLM в тишине не зовётся). Провайдер без тулов — пусто. Слова с двумя владельцами («ускорь
темп», «жёстче») под играющей музыкой открывают music, а не voice; «я Саша» и «запомни мой голос» открывают people
(голос человека — не голос робота, ``knowledge.PERSON_VOICE_FORMS``); названия звуков («сирена») —
sound (таблицы — ``knowledge``). Открытый вопрос тула («Удалить «X»?», ``tool_ask``) держит группу
этого тула в срезе следующих ходов как названную. Голос (``set_voice`` /
``set_tts_provider``) виден только при явной голосовой просьбе в этой же реплике. Голый неслышимый ответ
(анимация или одна ``expression`` без слов), когда ни лицо словами не просили (:func:`face_asked`), ни ответа без слов
(:func:`silent_asked`), - :func:`needs_words`. Тулы владельцев, которых у продукта нет (``SessionSnapshot.owners`` из
профиля, ADR-0167 Ш1в), не попадают ни в срез, ни в расширение среза (:func:`widen_for`).
"""

from __future__ import annotations

from typing import Any, FrozenSet, List, Optional, Sequence, Tuple

from rob_box_core.tool_catalog import ToolCatalogEntry, get_tool
from rob_box_dialog import knowledge as kn
from rob_box_dialog.agents import agent_spec, tools_for
from rob_box_dialog.command import Command, bare_answer
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog import phrases
from rob_box_dialog.words import (asks_robot_to_act, has_form, has_speech_manner, has_word, introduces_self,
                                  name_tokens, names_where_to, silence_noun_asked, without_forms)


def groups_for(snapshot: SessionSnapshot, text: str, carry: Sequence[str] = (),
               asked: Sequence[str] = (), agent: str = "personality") -> Tuple[str, ...]:
    """Группы среза: прямо названные словами человека (порядок ``TOOL_GROUPS``) и группы тулов открытого вопроса
    (``asked``, :func:`asked_groups`), затем сцены снимка, затем названные только общим глаголом; ни одной —
    ``carry`` (группы прошлого хода: «я же просил про стрижей» — продолжение; кроме тех, что только по явной просьбе,
    ``TOOL_GROUPS_EXPLICIT``), иначе по умолчанию.

    Сцена идёт ПОСЛЕ названных групп: срез режется по ``TOOLS_VISIBLE_MAX``, и играющий диджей-сет (6 музыкальных
    схем + 6 всегда-видимых = 12) иначе вытеснял тулы, о которых человек спросил прямо — «сколько заряда» под музыку
    не видел ``get_battery_level``, и LLM отвечала «заряд мне не виден» (run 39849541397).
    """
    named = _under_music(snapshot, text, _named(text, "stems")) | set(asked_groups(asked))
    named = _faces_for(agent, text, named, carry, snapshot.owners)
    scene = ({"music"} if snapshot.music_playing else set()) - named
    weak = _named(text, "weak") - named - scene
    if not named | scene | weak:
        named = {g for g in carry if g in kn.TOOL_GROUPS and g not in kn.TOOL_GROUPS_EXPLICIT}
        named = named or set(kn.TOOL_GROUPS_DEFAULT)
    return _ordered(named) + _ordered(scene) + _ordered(weak)


def _faces_for(agent: str, text: str, named: set, carry: Sequence[str] = (),
               owners: Optional[Sequence[str]] = None) -> set:
    """Группа ``faces`` (#4469): id лица (8 hex) открывает её без слов; реплика без слов других групп после хода с
    тулами faces («ну пришли их», «а ещё?») оставляет её в срезе (``carry``, #4505); агенту без её тулов (голос) - не
    открывается,
    чтобы пустая группа не вытесняла статус по умолчанию."""
    if kn.FACE_ID_RE.search(text):
        named = named | {kn.FACES_GROUP}
    if not named and kn.FACES_GROUP in carry:
        named = {kn.FACES_GROUP}
    # Группа, из которой агенту не виден ни один тул, ему не открывается: названная, но пустая, она не добавляла бы
    # в срез ничего и при этом снимала бы группу по умолчанию. Так было у голоса с лицами, графом ROS и VESC (#4469,
    # #4516, ``AGENT_SCOPED_GROUPS``) и с узлами, журналами, метриками (rob_box_project#5567, живой ход 12.12.2026:
    # на «какие ноды сейчас живы?» срез остался без тулов статуса, и модель пошла в веб-поиск про криптовалюту).
    own = set(tools_for(agent_spec(agent), owners))
    return {g for g in named if set(kn.TOOL_GROUPS[g].tools) & own}


def asked_groups(tools: Sequence[str]) -> Tuple[str, ...]:
    """Группы, где лежат тулы открытого вопроса (``tool_ask.asked_tools``): на «Робот, да, удаляй» слов
    группы нет, а тул спросил в прошлом ходе - его группа открыта, как названная (живой робот 27.10 14:47:
    ``music_library`` вне среза, модель «удалила» речью без вызова). Голос (``TOOL_GROUPS_EXPLICIT``) - только по
    словам человека."""
    return _ordered({g for g, group in kn.TOOL_GROUPS.items()
                     if g not in kn.TOOL_GROUPS_EXPLICIT and set(group.tools) & set(tools)})


def _under_music(snapshot: SessionSnapshot, text: str, named: set) -> set:
    """Неоднозначное слово («ускорь темп», «жёстче», «добавь бас») под играющей музыкой - про музыку, а не про голос.

    Сработать должны все три условия: музыка звучит (снимок, а не слова), в реплике слово из ``MUSIC_AMBIGUOUS_*``, и
    речь робота человек не назвал («говори быстрее», «читай помедленнее» остаются за голосом - ``SPEECH_OWNER_STEMS``).
    Тогда music попадает в названные группы, а voice уходит, если его открыла только скорость (``VOICE_PACE_STEMS``):
    «ускорь темп и смени голос» оставляет обе. В тишине таблица не действует - как раньше (n506, 23.10)."""
    if not snapshot.music_playing or has_word(text, kn.SPEECH_OWNER_STEMS):
        return named
    if not (has_word(text, kn.MUSIC_AMBIGUOUS_STEMS) or has_form(text, kn.MUSIC_AMBIGUOUS_WORDS)):
        return named
    if "voice" in named and not has_word(text, _voice_only_stems()):
        named = named - {"voice"}
    return named | {"music"}


def _voice_only_stems() -> Tuple[str, ...]:
    """Основы voice, которые называют голос однозначно (всё, кроме слов про скорость)."""
    return tuple(s for s in kn.TOOL_GROUPS["voice"].stems if s not in kn.VOICE_PACE_STEMS)


def requested_groups(text: str) -> Tuple[str, ...]:
    """Группы, названные словами человека в ЭТОЙ реплике: без сцен снимка, переноса и умолчания."""
    return _ordered(_named(text, "stems") | _named(text, "weak"))


def command_groups(text: str, called: Sequence[str]) -> Tuple[str, ...]:
    """Исполненная просьба человека: группы, названные его словами, в которых LLM вызвала тул-действие (класс
    ``TOOL_CLASSES`` не ``query``). Пусто — ход не команда.

    Решает запрос человека, тулы LLM — только подтверждение исполнения: чтение (статус, время, память, поиск,
    восприятие) и действие, о котором человек не просил (анимация к болтовне), командой ход не делают; слово группы
    в болтовне («узнал по голосу») без исполнения — тоже (В17, ADR-0148; живой робот 21.10).
    """
    actions = {t for t in called if kn.TOOL_CLASSES.get(t, "query") != "query"}
    return tuple(g for g in requested_groups(text) if actions & set(kn.TOOL_GROUPS[g].tools))


def needs_words(text: str, cmd: "Command", wake_words: Optional[Sequence[str]] = None) -> bool:
    """Ответ модели не слышен, а человек ждёт слов: нет ни речи, ни вопроса, ни выступления, ни
    ``passed``, все действия команды - неслышимые (``knowledge.INAUDIBLE_TOOLS``), а ответ есть - действия или одна
    ``expression`` (``expression.shows``: «покажи, как тебе грустно» → ``{emotion: sad}``; или один earcon - короткий
    сигнал, не слова; это ``command.bare_answer``), и ни лицо человек словами не просил (группы
    ``FACE_ASK_GROUP`` нет в :func:`requested_groups`: «покажи анимацию радости», «улыбнись», «посмотри налево»), ни
    ответа без слов (:func:`silent_asked`: «покажи молча, что ты задумался» - лицом или анимацией одинаково,
    без речи; :func:`silence_asked`: «тишина» - просьба молчать, не упоминание; ``wake_words`` - таблица вейков
    хода, ей снимают вейк перед разбором).

    Чистая функция: решает по реплике и команде, а не по тексту ответа модели. Кто ждёт слов (агент с речью в
    динамики, адресованная реплика, не тишина), решает ход (``turn.words_owed``)."""
    return bare_answer(cmd) and not show_asked(text, wake_words)


def silent_asked(text: str) -> bool:
    """Просил ли человек ответить без слов: форма из ``knowledge.SILENT_ASK_FORMS`` («молча», «без слов», «не
    говори») или «тихо» рядом с «покажи» (``SILENT_SHOW_FORMS`` + ``FACE_SHOW_STEMS``: «тихо покажи радость»). Целыми
    словами: «не молчи» и «помолчи» без слов не просят («помолчи» решает Tier-1, «тишина» — :func:`silence_asked`).
    Таблица одна - ``knowledge``."""
    if has_form(text or "", kn.SILENT_ASK_FORMS):
        return True
    return has_form(text or "", kn.SILENT_SHOW_FORMS) and has_word(text or "", kn.FACE_SHOW_STEMS)


def silence_asked(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Попросил ли человек тишины существительным (#5105): тот же разбор, что у Tier-1 (#5115,
    ``words.silence_noun_asked``). Таблица одна — ``knowledge.SILENCE_NOUN_FORMS`` / ``SILENCE_NOUN_FILLER``."""
    return silence_noun_asked(text, wake_words)


def robot_asked(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Просил ли человек в чате сделать это РОБОТОМ: форма из
    ``knowledge.CHAT_ROBOT_ASK_FORMS`` («покекай роботом», «через робота», «вслух», «развлекай народ»), не названная темой,
    и реплика не справка («Как управлять роботом?», «Почему детям полезно читать вслух?»,
    «найди, что пишет народ» - ответ в чат, робот ничего не делает). Целыми словами: «робота-курьера» - не «через
    робота». Решение - ``words.asks_robot_to_act``, таблицы - ``knowledge``."""
    return asks_robot_to_act(text or "", wake_words)


def show_asked(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Просил ли человек показать лицо: словами о лице (группа ``FACE_ASK_GROUP``, :func:`face_asked`) или ответа без
    слов (:func:`silent_asked`) или тишины существительным (:func:`silence_asked`: «тишина», не упоминание;
    ``wake_words`` - таблица вейков хода, ей снимают вейк перед разбором). Тогда ответ лицом без речи - норма
    (:func:`needs_words`), а лицо команды держится как показ по просьбе (``turn.command_face``,
    ``expression.show_seconds``: не меньше ``FACE_SHOW_MIN_S``)."""
    return kn.FACE_ASK_GROUP in requested_groups(text) or silent_asked(text) or silence_asked(text, wake_words)


def catalogs_asked(text: str) -> Tuple[str, ...]:
    """О каких каталогах робота (ключи ``knowledge.CATALOGS``) спросил человек. Звуки (М11 n109): слово о звуках
    (``SOUND_CATALOG_STEMS``) и «какие/сколько/перечисли» целым словом (``SOUND_CATALOG_ASK_FORMS``): «какие звуки ты
    умеешь издавать?»; «включи какой-нибудь звук» - просьба, не каталог. Голоса (М12 n401): «голоса/голосов/голосами»,
    глагол речи робота и форма вопроса (``VOICE_CATALOG_*``): «какими голосами ты умеешь говорить?»; «каким голосом
    говоришь» (текущий голос) и «посчитай по голосам» (люди) - не каталог. Таблицы - ``knowledge``."""
    text = text or ""
    asked = {
        "sounds": has_word(text, kn.SOUND_CATALOG_STEMS) and has_form(text, kn.SOUND_CATALOG_ASK_FORMS),
        "voices": (has_form(text, kn.VOICE_CATALOG_NOUN_FORMS) and has_form(text, kn.VOICE_CATALOG_SPEAK_FORMS)
                   and has_form(text, kn.VOICE_CATALOG_ASK_FORMS)),
    }
    return tuple(key for key in kn.CATALOGS if asked[key])


def voice_asked(snapshot: SessionSnapshot, text: str, voices: Sequence[str] = ()) -> bool:
    """Просил ли человек в ЭТОЙ реплике о голосе (n109): его словами открыта группа «только по явной просьбе»
    (``knowledge.TOOL_GROUPS_EXPLICIT``: «голос», «яндекс», «басом»; под играющей музыкой «ускорь» - музыка, не голос,
    :func:`groups_for`) или названо имя голоса реестра (``voices``). Нет - голос реплики модели (``Command.voice``)
    закрыт формой хода: голос сам собой не меняется."""
    if set(groups_for(snapshot, text)) & set(kn.TOOL_GROUPS_EXPLICIT):
        return True
    return voice_named(text, voices)


def music_asked(text: str) -> bool:
    """Просил ли человек музыку в ЭТОЙ реплике: слово группы ``music`` из ``knowledge.TOOL_GROUPS`` («музыку»,
    «бит», «подложку», «ритм», «спой», «рэп»…) - та же таблица слов, что открывает музыкальные тулы; второй нет.
    Только основы группы: общие глаголы ``weak`` («включи», «поставь») музыку не называют («включи сказку»). Решает по
    тексту ЧЕЛОВЕКА, не по ответу модели и не по сцене снимка: играющая музыка слов не заменяет (её выступление и так не
    трогает). Читает ``command_form``: у сказки, анекдота и стиха подложка - только по этой просьбе
    (``knowledge.PERFORM_BACKING_BY_KIND``)."""
    music = kn.TOOL_GROUPS["music"]
    return has_word(text or "", music.stems) or has_form(text or "", music.forms)


def speech_asked(text: str) -> bool:
    """Просил ли человек в ЭТОЙ реплике говорить (#5094, n906): глагол говорения словом целиком
    (``knowledge.SPEECH_ASK_VERBS``: «расскажи», «скажи», «объясни», «ответь», «прочти», «перескажи»). «не
    рассказывай» и «без слов» просьбой не являются. «покажи анимацию» глагола говорения не содержит. Решает по тексту
    ЧЕЛОВЕКА, не по ответу модели. Читает ``command_form``: такой ход нельзя закрыть одной мигалкой
    (``Form.needs_speech``)."""
    tokens = name_tokens(text)
    negation = set(kn.SPEECH_ASK_NEGATION)
    return any(token in kn.SPEECH_ASK_VERBS and (i == 0 or tokens[i - 1] not in negation)
               for i, token in enumerate(tokens))


def abilities_asked(text: str) -> bool:
    """Спросил ли человек в ЭТОЙ реплике, что робот умеет (#5538): вопросительное слово
    (``knowledge.ABILITY_ASK_LEADS``) не дальше ``ABILITY_ASK_WINDOW`` слов до глагола умения («что ты умеешь», «чем ты
    можешь помочь», «на что ты способен»), либо слово об умениях (``ABILITY_ASK_NOUN_STEMS``) рядом со словом о роботе
    и просьбой рассказать или вопросом («расскажи о своих возможностях», «какие у тебя функции»). «Ты можешь включить
    музыку?» и «покажи свои возможности» — просьбы сделать. Решает по тексту ЧЕЛОВЕКА, не по ответу модели. Читает
    ``command_form``: в таком ходе рассказ «включаю музыку» — описание умения, гарды обещаний его не судят
    (``Form.abilities``)."""
    tokens = name_tokens(text)
    leads, window = set(kn.ABILITY_ASK_LEADS), kn.ABILITY_ASK_WINDOW
    verbs = (i for i, token in enumerate(tokens) if token in kn.ABILITY_ASK_VERBS)
    if any(leads & set(tokens[max(0, i - window):i]) for i in verbs):
        return True
    if not (has_word(" ".join(tokens), kn.ABILITY_ASK_NOUN_STEMS) and set(tokens) & set(kn.ABILITY_ASK_OWNERS)):
        return False
    return speech_asked(text) or bool(set(tokens) & set(kn.ABILITY_ASK_NOUN_LEADS))


def library_asked(text: str) -> bool:
    """Просил ли человек в ЭТОЙ реплике найти что-то в библиотеке (#5093, n705): основа «библиотек» и глагол поиска
    словом целиком (``knowledge.LIBRARY_REQUEST_VERBS``: «найди», «поищи», «отыщи»). «запомни, что…» глагола поиска не
    содержит — запись памяти остаётся открытой. Решает по тексту ЧЕЛОВЕКА, не по ответу модели. Читает
    ``command_form``: такой ход закрывает ``memory_save`` (``Form.library``)."""
    return has_word(text or "", ("библиотек",)) and has_form(text or "", kn.LIBRARY_REQUEST_VERBS)


def voice_named(text: str, voices: Sequence[str] = ()) -> bool:
    """Назван ли в ЭТОЙ реплике голос реестра по имени (``voices`` — id, название, алиасы, каждое целым словом): «спой
    голосом Алисы». Такой голос звучит только речью робота (TTS): путь пения с ним — живое выступление, а не генерация
    Suno, где голос молча потерялся бы (``turn.sing_route``). «Своим голосом» — не имя реестра."""
    return has_form(text or "", tuple(v for v in voices if v))


def face_asked(text: str) -> bool:
    """Просил ли человек словами показать лицо: глагол из ``FACE_ASK_STEMS`` («улыбнись», «изобрази») или «покажи»
    рядом с тем, что показать (``FACE_SHOW_WHAT_STEMS``: «покажи победу», «покажи, как тебе грустно»). Голое «покажи»
    («покажи кухню») лицо не просит. Таблица одна - ``knowledge``; группа ``FACE_ASK_GROUP`` открывается по ней же."""
    if has_word(text or "", kn.FACE_ASK_STEMS):
        return True
    return has_word(text or "", kn.FACE_SHOW_STEMS) and has_word(text or "", kn.FACE_SHOW_WHAT_STEMS)


#: Формы таблицы движения, что просьба сами по себе: всё, кроме неопределённых (rob_box_project#6742).
_MOTION_FINITE_FORMS: Tuple[str, ...] = tuple(form for form in kn.MOTION_VERB_FORMS
                                              if form not in kn.MOTION_VERB_INFINITIVES)


def motion_named(text: str) -> bool:
    """Назвал ли человек движение базы глаголом («поезжай», «двигайся», «повернись»): основой
    ``knowledge.MOTION_VERB_STEMS`` или точной формой ``MOTION_VERB_FORMS`` («съезди», «сходи», «объехать» - у них
    основа цепляет чужое слово, rob_box_project#5755). Восприятие («посмотри налево»)
    и голые направления движение не открывают; «повернись глазами» — взгляд, а не поворот базы. «Едет в точку зал»
    первым словом реплики - тоже команда: так распознаватель отдаёт «едь» (:func:`motion_led`). Неопределённая форма и
    поворот - только просьбой (:func:`infinitive_asked`, :func:`turn_asked`, rob_box_project#6742): «готов проехать
    метр» и «развернулся» - рассказ о роботе, а не команда."""
    said = text or ""
    if has_word(said, kn.MOTION_VERB_STEMS) or has_form(said, _MOTION_FINITE_FORMS) or motion_led(said):
        return True
    if infinitive_asked(said):
        return True
    return turn_asked(said) and not has_word(said, kn.MOTION_EYES_STEMS)


def infinitive_asked(text: str) -> bool:
    """Просит ли реплика езды неопределённой формой (``knowledge.MOTION_VERB_INFINITIVES``, rob_box_project#6742):
    формой правит слово просьбы («можешь съездить», «надо бы доехать»), за ней «бы» или она голова реплики
    («проехать метр вперёд»). «Робот стоит на страте готов проехать метр» - рассказ, не просьба."""
    words = name_tokens(text or "")
    return any(word in kn.MOTION_VERB_INFINITIVES and _infinitive_governed(words, index)
               for index, word in enumerate(words))


def turn_asked(text: str) -> bool:
    """Просит ли реплика повернуть базу (rob_box_project#6742): слово на основу ``knowledge.MOTION_TURN_STEMS`` формой
    просьбы - повелительное, второе лицо, «мы»; неопределённая форма - по правилу :func:`infinitive_asked`. Прошедшее,
    третье лицо, причастие и деепричастие (``MOTION_TURN_TOLD_ENDINGS``: «развернулся», «повернётся») - рассказ."""
    words = name_tokens(text or "")
    for index, word in enumerate(words):
        stem = next((stem for stem in kn.MOTION_TURN_STEMS if word.startswith(stem)), None)
        if stem is None:
            continue
        ending = word[len(stem):].split("-")[0]
        if ending in kn.MOTION_TURN_TOLD_ENDINGS:
            continue
        if ending not in kn.MOTION_TURN_INFINITIVE_ENDINGS or _infinitive_governed(words, index):
            return True
    return False


def _infinitive_governed(words: Sequence[str], index: int) -> bool:
    """Неопределённая форма на месте ``index`` - просьба: слово просьбы ``knowledge.MOTION_REQUEST_LEADS`` не дальше
    ``MOTION_REQUEST_REACH`` слов перед ней, «бы» сразу за ней или перед ней только служебные ``MOTION_LEAD_FILLER``."""
    before = words[max(0, index - kn.MOTION_REQUEST_REACH):index]
    if set(before) & set(kn.MOTION_REQUEST_LEADS):
        return True
    if words[index + 1:index + 2] and words[index + 1] in kn.MOTION_REQUEST_AFTER:
        return True
    return all(word in kn.MOTION_LEAD_FILLER for word in words[:index])


def follow_named(text: str) -> bool:
    """Просил ли человек ехать следом (rob_box_project#6036): движение названо (:func:`motion_named`), и в реплике есть
    «за» («иди за мной», «езжай за Машей», «за мной!») или слово следования (``knowledge.FOLLOW_STEMS``,
    ``FOLLOW_FORMS``). «Поезжай за угол» сюда тоже попадёт - лишний тул в срезе не страшен; важно, что на «поезжай к
    лестнице, потом включи музыку» слежение не занимает место заказа музыки."""
    said = text or ""
    if not motion_named(said):
        return False
    return (kn.FOLLOW_PREPOSITION in name_tokens(said) or has_word(said, kn.FOLLOW_STEMS)
            or has_form(said, kn.FOLLOW_FORMS))


def find_named(text: str) -> bool:
    """Просил ли человек найти кого-то (rob_box_project#6151): глагол поиска точной формой ``knowledge.FIND_FORMS``
    («найди Максима», «поищи Петра Сергеевича»). По нему срез ставит поиск знакомого перед группами, как глагол
    движения - тулы движения (:func:`available_tools`). «Найди трек» и «найди похожих» сюда тоже попадут - тогда поиск
    встаёт после групп, которые назвали слова (:func:`_motion_opened`); «где Маша?» - нет: «где туалет?» открыл бы
    поиск человека на вопрос о месте."""
    return has_form(text or "", kn.FIND_FORMS)


def trip_amended(text: str) -> bool:
    """Поправляет ли реплика идущую поездку без глагола движения (rob_box_project#6052): слово замены или дополнения
    (``knowledge.TRIP_AMEND_WORDS``: «лучше в 208», «и там ещё спроси …») или оборот «не …, а …»
    (``TRIP_AMEND_PAIR``: «не с патрулём, а троллить»). Судит только слова; едет ли робот, решает вызывающий
    (:func:`available_tools`, ``moving``)."""
    tokens = name_tokens(text or "")
    if set(tokens) & set(kn.TRIP_AMEND_WORDS):
        return True
    negation, contrast = kn.TRIP_AMEND_PAIR
    return negation in tokens and contrast in tokens[tokens.index(negation) + 1:]


def motion_led(text: str) -> bool:
    """Начинается ли обращённая реплика формой глагола езды, которой распознаватель подменяет повелительное
    (``knowledge.MOTION_LEAD_FORMS``: «едь в точку зал» → «едет в точку зал», rob_box_project#5691). Только головой
    реплики - первым словом после служебных ``MOTION_LEAD_FILLER`` («теперь поедет в аудиторию 207», «а теперь едет на
    кафедру») - и не перед частицей вопроса: «автобус едет в парк» и «едет ли автобус» - не команда. Та же подмена
    словом «есть» (``MOTION_SLIP_FORM``: «теперь есть на кафедру и спроси…») - команда, только когда сразу за ним
    назван путь (``words.names_where_to``): «есть в столовой кто-нибудь» и «есть хочу» - не езда. «За мной!» той же
    головой (``FOLLOW_LEAD_WORDS``, rob_box_project#6036) - просьба ехать следом; «повторяй за мной» - нет."""
    words = name_tokens(text or "")
    head = next((index for index, word in enumerate(words) if word not in kn.MOTION_LEAD_FILLER), len(words))
    tokens = words[head:]
    if tuple(tokens[:2]) in kn.FOLLOW_LEAD_WORDS:
        return True
    if tokens[:1] == (kn.MOTION_SLIP_FORM,):
        return names_where_to(tokens[1:])
    if not tokens or tokens[0] not in kn.MOTION_LEAD_FORMS:
        return False
    return len(tokens) < 2 or tokens[1] not in kn.MOTION_LEAD_QUESTION


def motion_refusal(tool: str, text: str) -> Optional[str]:
    """Честная фраза отказа, если тул движения вызван в ходе, где человек движение не называл; иначе ``None``.

    Страховка исполнителя поверх среза: что бы ни написала LLM, база без глагола движения не поедет. Пустая реплика
    (вызов не по голосу человека) отказа не даёт — судить не по чему."""
    if tool not in kn.MOTION_TOOLS or not (text or "").strip() or motion_named(text):
        return None
    return phrases.text("motion.rejected.not_asked")


def widen_for(missing: Sequence[str], agent: str, have: Sequence[str],
              owners: Optional[Sequence[str]] = None) -> Tuple[str, ...]:
    """Тулы, которые код добавляет в запрос, когда модель позвала тул вне среза (``tool_not_available``): тул
    есть в реестре агента, а слова человека его группу не открыли («поставь ровный ритм» - живой прогон 23.10, акт 8).
    Открывается вся группа названного тула - по членству или по имени группы в имени тула (опечатка ``music_stop`` →
    группа ``music``); тула нет ни в группе, ни в реестре - ничего (выбор сужает код, угадывания по тексту нет).
    Не открываются: движение (только по глаголу человека, ``motion_named``) и голос (только по явной просьбе).
    Уже видимые (``have``) не повторяются; порядок - как в группе, названный тул первым. ``owners`` - владельцы
    продукта (тул чужого владельца не открывается)."""
    allowed = set(tools_for(agent_spec(agent), owners))
    opened: List[str] = []
    for tool in missing:
        opened.extend(n for n in _group_of(tool, allowed) if n not in have and n not in opened)
    return tuple(opened)


def _group_of(tool: str, allowed: set) -> List[str]:
    """Тул и его группа (по членству или по имени группы в имени тула), без того, что модель открыть не может."""
    if tool in kn.MOTION_TOOLS:  # база едет по глаголу человека (``motion_named``), а не по просьбе модели
        return []
    groups = [g for g, group in kn.TOOL_GROUPS.items()
              if g not in kn.TOOL_GROUPS_EXPLICIT and (tool in group.tools or g in tool.lower())]
    names = [tool] + [t for g in groups for t in kn.TOOL_GROUPS[g].tools]
    closed = set(kn.MOTION_TOOLS) | set(kn.TOOLS_ALWAYS) | set(kn.TOOL_GROUPS["voice"].tools)
    return [n for n in names if n in allowed and n not in closed]


def _named(text: str, field: str) -> set:
    said, own_voice = without_forms(text, kn.PERSON_VOICE_FORMS)  # «запомни мой голос» - не голос робота
    names = {name for name, group in kn.TOOL_GROUPS.items() if has_word(said, getattr(group, field))
             or (field == "stems" and (has_form(said, group.forms) or _verb_and_object(said, group)))}
    if field == "stems" and (own_voice or introduces_self(text)):  # «здравствуй, я Саша»: основой это не поймать
        names.add(kn.SELF_INTRO_GROUP)
    if field == "stems" and face_asked(text):  # «покажи победу»: «покажи» без «победы» лицо не просит
        names.add(kn.FACE_ASK_GROUP)
    if field == "stems" and has_speech_manner(text):  # «хватит тянуть резину» - про темп речи
        names.add(kn.VOICE_STEP_GROUP)
    if field == "stems" and motion_led(text):  # «едет в зал»: основой глагола это не поймать (#5691)
        names.add(kn.MOTION_GROUP)
    return names


def _verb_and_object(text: str, group: kn.ToolGroup) -> bool:
    """Группу назвали глаголом и предметом в любом месте реплики (``ToolGroup.verbs``/``objects``): «удали ещё точку»
    (#4391), а не только подстрокой основы."""
    return bool(group.verbs) and has_word(text, group.verbs) and has_word(text, group.objects)


def _ordered(names: set) -> Tuple[str, ...]:
    return tuple(name for name in kn.TOOL_GROUPS if name in names)


def _driven(drive: bool, follow: bool = False, tour: bool = False) -> Tuple[str, ...]:
    """Тулы движения группы навигации в её порядке, когда человек назвал движение глаголом (:func:`motion_named`);
    иначе ``()``. Слежение (``knowledge.FOLLOW_TOOLS``) - только когда человек просил ехать следом (``follow``,
    :func:`follow_named`); иначе слежение за человеком остаётся в хвосте своей группы. Слежения за предметом в группе
    нет (группа - не больше шести тулов, rob_box_project#6074): оно встаёт за тулами группы только по просьбе ехать
    следом («езжай за мячом»); так же разворот к людям рядом (``knowledge.FACE_GROUP_TOOL``, rob_box_project#6270) -
    по словам экскурсии (``tour``, :func:`group_named`). Место этих тулов в срезе - перед группами
    (:func:`available_tools`)."""
    if not drive:
        return ()
    group = tuple(t for t in kn.TOOL_GROUPS[kn.MOTION_GROUP].tools
                  if t in kn.MOTION_TOOLS and (follow or t not in kn.FOLLOW_TOOLS))
    return group + ((kn.FOLLOW_OBJECT_TOOL,) if follow else ()) + ((kn.FACE_GROUP_TOOL,) if tour else ())


def group_named(text: str) -> bool:
    """Ведёт ли робот людей или встречает гостей (rob_box_project#6270): слова экскурсии ``knowledge.TOUR_STEMS``
    («гости», «экскурсия», «группа», «гид»). С глаголом движения срез ставит разворот к людям рядом (:func:`_driven`)."""
    return has_word(text or "", kn.TOUR_STEMS)


def report_named(text: str) -> bool:
    """Просил ли человек доложить или передать кому-то (``knowledge.REPORT_FORMS``: «доложи Петру Сергеевичу»,
    «передай Маше»): адресат может быть не здесь, и дойти до него - дело поиска знакомого (стенд HIL 17.12.2026
    23:08Z). По этим словам срез ставит поиск перед группами (:func:`_motion_opened`); ехать они не просят
    (:func:`asked_trip_tools`)."""
    return has_form(text or "", kn.REPORT_FORMS)


def _drive(text: str, moving: bool) -> bool:
    """Открыли ли слова движение: глагол движения (:func:`motion_named`) или поправка идущей поездки."""
    return motion_named(text) or (moving and trip_amended(text))


def _motion_opened(text: str, moving: bool) -> Tuple[bool, Tuple[str, ...], Tuple[str, ...]]:
    """Открыла ли реплика движение и какие тулы движения встают перед группами и после них (:func:`available_tools`):
    глагол движения или поправка идущей поездки (``drive``) - тулы движения своей группы (:func:`_driven`) перед
    группами; просьба найти человека (:func:`find_named`) - поиск знакомого ``knowledge.FIND_TOOL``, и без глагола
    движения: перед группами, если слова реплики групп не назвали («найди Максима»), иначе после них. «Найди похожих
    на …» (группа лиц чата) и «найди трек» (музыка) - не поиск человека: поиск впереди вытеснял из среза последний тул
    группы (``TOOLS_VISIBLE_MAX``; склейку лиц ``merge_people`` у чата, тесты каталога робота 17.12.2026). Просьба
    доложить или передать (:func:`report_named`) ставит поиск перед группами всегда: с глаголом движения и словами
    наблюдения («съезди в санузел — там курят, доложи Петру Сергеевичу») срез полон, и после групп поиск не влез бы."""
    drive = _drive(text, moving)
    head = _driven(drive, follow_named(text), group_named(text)) + ((kn.FIND_TOOL,) if report_named(text) else ())
    find = (kn.FIND_TOOL,) if find_named(text) and kn.FIND_TOOL not in head else ()
    if find and _named(text, "stems"):
        return drive, head, find
    return drive, head + find, ()


def asked_trip_tools(text: str, moving: bool = False) -> FrozenSet[str]:
    """Тулы поездки, которые открыли сами слова человека: глагол движения или поправка идущей поездки - все тулы
    движения; просьба найти человека (:func:`find_named`) - поиск знакомого; иначе - ничего. Слова доклада
    (:func:`report_named`) ставят поиск в срез, но ехать не просят. Поездка другим тулом в таком ходе - предложение
    «Поехать: …?» (``turn.unasked_by_words``, rob_box_project#6159)."""
    if _drive(text, moving):
        return frozenset(kn.MOTION_TOOLS)
    return frozenset((kn.FIND_TOOL,) if find_named(text) else ())


def _handoff(agent: str) -> Tuple[str, ...]:
    """Задание личности всегда в срезе - только у ТАРС (``knowledge.HANDOFF_ALWAYS_AGENTS``); у чата его открывают
    слова группы ``task``."""
    return kn.HANDOFF_TOOLS if agent in kn.HANDOFF_ALWAYS_AGENTS else ()


def available_tools(snapshot: SessionSnapshot, caps: Optional[Any] = None, agent: str = "personality",
                    text: str = "", carry: Sequence[str] = (),
                    asked: Sequence[str] = (), moving: bool = False) -> Tuple[ToolCatalogEntry, ...]:
    """Тулы хода (≤ ``TOOLS_VISIBLE_MAX``) из среза агента: всегда-видимые, затем группы по приоритету.

    ``caps`` — возможности провайдера (``tools=False`` — тулов нет вовсе); ``None`` — не известны, тулы есть.
    ``carry`` — группы прошлого хода, ``asked`` — тулы открытого вопроса (см. :func:`groups_for`).
    ``moving`` — робот в пути (тул поездки ещё не ответил, ``Executor.trips``): стоп поездки ``knowledge.STOP_TOOL``
    виден при любых словах реплики и стоит сразу за всегда-видимыми - группы его не вытеснят. По словам срез его давал
    только на «остановись» и «отмени поездку»; «подожди», «тормози», «отбой» до него не доходили (rob_box_project#5524).
    Глагол движения в реплике (:func:`motion_named`) ставит тулы движения своей группы туда же, перед группами: на
    «поезжай к лестнице, потом включи музыку» группа музыки (6 схем) занимала срез целиком, поездки в нём не было, и
    музыка заиграла на месте (стенд этажа 14.12.2026, 12:34:56Z, rob_box_project#5756). Слежение за человеком - туда
    же, только по просьбе ехать следом (:func:`follow_named`, rob_box_project#6036). В пути поправка поездки без
    глагола («не с патрулём, а троллить», «лучше в 208» - :func:`trip_amended`) открывает тулы движения так же, как
    глагол (rob_box_project#6052). Просьба найти человека («найди Максима», :func:`find_named`) ставит туда же поиск
    знакомого ``knowledge.FIND_TOOL`` - без глагола движения, только его (rob_box_project#6151); если слова назвали
    группу («найди похожих», «найди трек») - после групп.
    """
    if snapshot.top("Silence") is not None or (caps is not None and not getattr(caps, "tools", True)):
        return ()
    allowed = set(tools_for(agent_spec(agent), snapshot.owners)) | set(kn.SPEECH_CHANNEL_TOOLS)
    names: List[str] = []
    drive, driven, after = _motion_opened(text, moving)
    grouped = tuple(t for g in groups_for(snapshot, text, carry, asked, agent) for t in kn.TOOL_GROUPS[g].tools)
    on_the_way = (kn.STOP_TOOL,) if moving else ()
    for name in kn.TOOLS_ALWAYS + on_the_way + driven + kn.ALOUD_TOOLS + _handoff(agent) + grouped + after:
        if name in kn.MOTION_TOOLS and not drive and name not in driven + after:
            continue
        if name in allowed and name not in names and len(names) < kn.TOOLS_VISIBLE_MAX:
            names.append(name)
    return tuple(get_tool(name) for name in names)


def stop_slice(offered: Sequence[ToolCatalogEntry], snapshot: SessionSnapshot,
               agent: str = "personality") -> Tuple[ToolCatalogEntry, ...]:
    """Срез хода остановки маршрута (``knowledge.STOP_SOURCE``, rob_box_project#5756 шаг 2) из среза хода
    ``offered``: тулы зрения ``knowledge.STOP_TURN_TOOLS`` стоят сразу за всегда-видимыми (поручение «глянь, там ли
    …» по словам их не открывает), за ними - наблюдение ``knowledge.STOP_WATCH_TOOLS`` (rob_box_project#6158) и подъезд
    к человеку ``knowledge.STOP_MOTION_TOOLS`` (rob_box_project#6035), если они есть у агента; других тулов движения нет
    при любых словах поручения: дальше везёт маршрут, а не этот ход. Не больше ``TOOLS_VISIBLE_MAX``: лишнее уходит с
    хвоста. Пустой срез (тишина, провайдер без тулов) остаётся
    пустым. Отдельная функция, а не параметр :func:`available_tools`: его подпись - шов, который подменяют стенды
    вариантов понимания (``scripts/dialog/understanding_variants.py`` робота)."""
    if not offered:
        return ()
    allowed = set(tools_for(agent_spec(agent), snapshot.owners))
    still = [tool.name for tool in offered if tool.name not in kn.MOTION_TOOLS]
    seeing = [name for name in kn.STOP_TURN_TOOLS + kn.STOP_WATCH_TOOLS + kn.STOP_MOTION_TOOLS if name in allowed]
    head = [name for name in still if name in kn.TOOLS_ALWAYS]
    rest = [name for name in still if name not in kn.TOOLS_ALWAYS and name not in seeing]
    names = (head + seeing + rest)[:kn.TOOLS_VISIBLE_MAX]
    return tuple(get_tool(name) for name in names)


__all__ = ["asked_groups", "asked_trip_tools",
           "available_tools", "catalogs_asked", "command_groups", "face_asked", "find_named", "follow_named",
           "group_named", "groups_for",
           "library_asked", "motion_led", "motion_named", "motion_refusal", "music_asked", "needs_words",
           "report_named", "requested_groups",
           "robot_asked", "show_asked", "silence_asked", "silent_asked", "speech_asked", "stop_slice", "trip_amended", "voice_asked",
           "voice_named", "widen_for"]
