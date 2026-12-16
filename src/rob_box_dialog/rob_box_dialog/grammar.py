"""Tier-1: закрытая грамматика команд без LLM (ADR-0150 §4.2, §6.3, §18.3 В19).

:func:`match` — шаг темпа и тона речи («говори басом», «тараторь», «хватит тянуть, теперь наоборот — тараторь»),
стоп, тишина и её снятие, громкость по каналу, голос, «говори нормально» (сброс скорости и тона), новая сессия, да/нет на вопрос робота, «покажи по очереди радость, грусть и удивление» (очередь сцен лица),
«повтори, я не расслышал» (повтор последней озвученной реплики), «выключи музыку» под играющей музыкой (#4349).
Команда должна быть покрыта грамматикой ЦЕЛИКОМ: лишнее слово — не Tier-1, решает следующий шаг (медиа-грамматика
v1 или LLM). Работает в любом состоянии, включая SILENCED, — тогда отдаёт только незвучащие виды
(``knowledge.TIER1_KINDS``). Слова — из :mod:`.knowledge`, сверка по границам слов — :mod:`.words`.

Стоп внутри другой команды (В19): «спой песню про стоп» — :attr:`Tier1Command.disputed`; что с ним делать, решает
хост хода (``turn``, ``interrupt``), а не этот модуль.
Музыка и диджей — медиа-грамматика v1 (``media_command_grammar``), здесь их нет.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field, replace
from itertools import groupby
from types import MappingProxyType
from typing import Any, List, Mapping, Optional, Sequence, Tuple

from rob_box_dialog import alone
from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.words import (STOP_CLEAR, STOP_DISPUTED, clauses, has_form, has_word, music_off_rest,
                                  name_tokens, silence_noun_asked, speech_manner, stop_command, strip_wake_word,
                                  without_forms)

_TOKEN = re.compile(r"\w+")
#: ``(voice_id, display_name, *алиасы)`` голосов активного провайдера (реестр ``tts_voice_registry.named_voices_for`` -
#: у вызывающего): русское название и каждый кириллический алиас голоса (``VOICE_ALIASES``) - отдельными элементами.
#: Следом - голоса остальных провайдеров, id ссылкой ``провайдер:id`` (``knowledge.VOICE_ELSEWHERE_SEP``,
#: ``named_voices_elsewhere``): их читает второй круг ``_voice``, когда у звучащего провайдера такого голоса нет.
Voices = Sequence[Tuple[str, ...]]
#: Шаг голоса: ``(тул, действие)`` — ключ ``knowledge.VOICE_STEP.requests``.
Step = Tuple[str, str]
#: Служебные слова шага голоса: общие грамматики, ведущие перед стопом («ладно», «всё») и свои (ё → е, как слова).
_STEP_FILLER = frozenset(w.replace("ё", "е") for w in (*kn.GRAMMAR_FILLER, *kn.STOP_LEAD_WORDS, *kn.VOICE_STEP.filler))
#: Основы громкости Tier-1 (все намерения): такое слово после «наоборот» или «как» — не пересказ шага голоса.
_VOLUME_WORDS: Tuple[str, ...] = tuple(stem for stems in kn.VOLUME_STEMS.values() for stem in stems)
#: Основы образов шага («диктор»): до «как» они не слово таблицы. Голое «диктор» просьбой не бывает.
_LIKENESS_STEMS = frozenset(stem for stems in kn.VOICE_STEP.likeness.values() for stem in stems)
#: Метка рестарта: образ после чужого слова сам просьба о речи. ``manner`` несёт её до слова образа и гаснет.
_RESTARTED = ("", "")


@dataclass(frozen=True)
class Tier1Command:
    """Команда Tier-1: вид (``knowledge.TIER1_KINDS``), аргументы, спорность (В19) и остаток фразы.

    ``rest`` — новая команда после ясного стопа («хватит, спой другую» → ``stop_all`` + «спой другую»): её решают
    следующие шаги приёма. ``disputed`` — стоп-слово внутри другой команды: исполнять только по ответу Chooser.
    """

    kind: str
    args: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))
    disputed: bool = False
    rest: str = ""


def match(text: str, snapshot: SessionSnapshot, voices: Voices = ()) -> Optional[Tier1Command]:
    """Tier-1 команда во фразе (вейк уже снят или ещё стоит — без разницы) или ``None``."""
    silenced = snapshot.top("Silence") is not None
    body = strip_wake_word(text or "", snapshot.wake_words)
    for rule in (_voice_step, _stop, _music_off, _new_session, _unsilence, _alone, _volume, _voice, _prosody, _answer,
                 _show_queue, _repeat):
        command = rule((text or "") if rule is _stop else body, snapshot, voices)
        if command is not None and not (silenced and kn.TIER1_KINDS[command.kind]):
            return command
    return None


def volume_channel(snapshot: SessionSnapshot, named: Optional[str] = None) -> str:
    """Канал громкости (§4.2): названный в фразе; играет музыка → музыка; звучит речь → голос; иначе последний."""
    if named:
        return named
    if snapshot.music.state == "playing":
        return "music"
    if snapshot.speaking:
        return "tts"
    return snapshot.volume_channel if snapshot.volume_channel in kn.VOLUME_CHANNELS else "tts"


def _words(text: str) -> List[str]:
    return [t.lower().replace("ё", "е") for t in _TOKEN.findall(text)]


def _starts(word: str, stems: Sequence[str]) -> bool:
    return any(word.startswith(stem.replace("ё", "е")) for stem in stems)


@dataclass(frozen=True)
class _StepParse:
    """Разбор шага голоса по частям фразы: шаги принятых частей и то, что переходит через границу части (манера
    речи для «наоборот», ждёт ли слово-пересказ после «наоборот»). ``owned`` — просьба о речи: речевой глагол,
    манера («хватит тянуть») или просьба-глагол («тараторь»)."""

    steps: Tuple[Step, ...] = ()
    owned: bool = False
    manner: Optional[Step] = None
    inverse: bool = False
    simile: bool = False


def _voice_step(text: str, _snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """Шаг темпа или тона речи (ADR-0148: решает код) → ``voice_step{steps}``, тот же голос робота.

    «говори басом, как диктор в старом кино» → ``set_pitch lower``; «тараторь», «говори помедленнее» → ``set_speed``;
    «хватит тянуть, теперь наоборот — тараторь» — не стоп, а ``set_speed faster``: манера речи после «хватит/не»
    (``VOICE_STEP.manners``) и одно слово-пересказ после «наоборот» (STT: «ораторь»). Части фразы делят союзы и
    знаки (:func:`~rob_box_dialog.words.clauses`); первая часть покрыта таблицей ЦЕЛИКОМ, непокрытая часть после
    границы — новая просьба (``rest``: «говори басом и расскажи сказку»). Без речевого глагола или манеры («быстрее»
    под музыку — темп трека), с отрицанием («не говори быстрее»), без шага («говори как пират») и при двух действиях
    одного тула («быстрее и медленнее») — не Tier-1. Чужое слово до «как» с образом из ``VOICE_STEP.likeness``
    («галибаса как диктор», #4984) шаг не отменяет: :func:`_likeness_restart`."""
    parse, parts = _StepParse(), clauses(text, kn.VOICE_STEP.joins)
    for n, part in enumerate(parts):
        parsed = _step_part(tuple(word for word, _, _ in part), replace(parse, simile=False))
        if parsed is None:
            restarted = _likeness_restart(part, parse) if not n else None
            if restarted is None:
                return _step_command(parse, text[part[0][1]:]) if n else None
            parse = restarted
            continue
        parse = parsed
    return _step_command(parse, "")


def _likeness_restart(part: Sequence[Tuple[str, int, int]], parse: _StepParse) -> Optional[_StepParse]:
    """Чужое слово до «как» с образом ``VOICE_STEP.likeness`` шаг не отменяет.

    «галибаса как диктор в старом кино» (#4984: канал склеил «говори басом») разбирается с образа, и образ сам
    становится просьбой о речи. Слово таблицы («скажи как диктор», «не как диктор») образ не перебивает: голый
    «как диктор» шагом не становится. Часть после союза остаётся новой просьбой.
    """
    words = tuple(word for word, _, _ in part)
    at = _likeness_at(words)
    if at is None or _known_before(words, at):
        return None
    owned = replace(parse, simile=False, owned=True, manner=_RESTARTED)
    return _step_part(words[at:], owned)


def _likeness_at(words: Sequence[str]) -> Optional[int]:
    """Индекс «как», за которым сразу образ ``VOICE_STEP.likeness``; нет такого — ``None``."""
    return next((i for i, word in enumerate(words)
                 if word in kn.VOICE_STEP.simile and _request(_after(words, i), kn.VOICE_STEP.likeness)), None)


def _after(words: Sequence[str], at: int) -> str:
    """Слово сразу за индексом; за концом части — пусто."""
    return words[at + 1] if at + 1 < len(words) else ""


def _known_before(words: Sequence[str], at: int) -> bool:
    """До «как» стоит слово таблиц диалога или просьба шага — тогда образ чужое слово не перебивает.

    Сам «как» и основа образа не в счёт: «диктор» до «как» просьбой не бывает. «скажи» — слово таблицы,
    «галибаса» — нет.
    """
    known = kn.dialog_words() - _LIKENESS_STEMS
    return any(word in known or _request(word) for word in words[:at] if word not in kn.VOICE_STEP.simile)


def _step_command(parse: _StepParse, rest: str) -> Optional[Tier1Command]:
    """Команда шага по принятым частям: есть шаг, просьба о речи и на каждый тул одно действие."""
    tools = {tool for tool, _ in parse.steps}
    if not parse.steps or not parse.owned or len(tools) != len(parse.steps):
        return None
    steps = tuple(step for step in kn.VOICE_STEP.requests if step in parse.steps)
    return Tier1Command(kn.VOICE_STEP_KIND, MappingProxyType({"steps": steps}), rest=rest.strip(" ,.!?;:-–—"))


def _step_part(words: Sequence[str], parse: _StepParse) -> Optional[_StepParse]:
    """Одна часть фразы по таблице ``VOICE_STEP``; чужое слово — ``None`` (часть не покрыта)."""
    i = 0
    while i < len(words):
        manner = speech_manner(words, i)
        if parse.inverse or parse.simile:  # пересказ после «наоборот» и образ «как …»
            parse = _retold(words[i], parse)
        elif manner is not None:  # «хватит тянуть», «не тараторь», «хватит так тараторить»: одна просьба
            step, i = manner
            parse = _with(replace(parse, manner=step, owned=True), step)
        else:
            parse = _step_word(words[i], parse)
        if parse is None:
            return None
        i += 1
    return parse


def _retold(word: str, parse: _StepParse) -> Optional[_StepParse]:
    """Слово после «наоборот» (пересказ противоположной манеры, одно) или после «как» (образ, до конца части).
    Слово другой команды Tier-1 — не пересказ и не образ (``None``: «…теперь наоборот — замолчи» — тишина остатком,
    а не проглоченное слово); служебные слова перед пересказом его ждут («наоборот, давай ораторь»)."""
    if _claimed_elsewhere(word):
        return None
    if parse.simile:
        step = _request(word) or _request(word, kn.VOICE_STEP.likeness)
        owned = parse.owned or (step is not None and parse.manner == _RESTARTED)
        return _with(replace(parse, inverse=False, owned=owned, manner=None), step)
    if word in _STEP_FILLER:
        return parse
    return _with(replace(parse, inverse=False), _request(word))


def _claimed_elsewhere(word: str) -> bool:
    """Слово другой команды Tier-1 этого модуля: стоп, тишина, громкость."""
    return word in kn.STOP_WORDS or _starts(word, kn.SILENCE_WORDS) or _starts(word, _VOLUME_WORDS)


def _step_word(word: str, parse: _StepParse) -> Optional[_StepParse]:
    request = _request(word)
    if request is not None:
        return _with(replace(parse, owned=parse.owned or _starts(word, kn.VOICE_STEP.self_owned)), request)
    if word in kn.VOICE_STEP.owners:
        return replace(parse, owned=True)
    if word in kn.VOICE_STEP.inverse and parse.manner is not None:
        return replace(parse, inverse=True)
    if word in kn.VOICE_STEP.simile:
        return replace(parse, simile=True)
    return parse if word in _STEP_FILLER else None


def _request(word: str, table: Optional[Mapping[Step, Sequence[str]]] = None) -> Optional[Step]:
    """Шаг, который просит слово: по основам просьб (``VOICE_STEP.requests``) или другой таблицы шагов (образы)."""
    words = kn.VOICE_STEP.requests if table is None else table
    return next((step for step, stems in words.items() if _starts(word, stems)), None)


def _with(parse: _StepParse, step: Optional[Step]) -> _StepParse:
    return parse if step is None or step in parse.steps else replace(parse, steps=parse.steps + (step,))


def _silence_noun(text: str, snapshot: SessionSnapshot) -> Optional[Tier1Command]:
    """«Робот, тишина» (#5115): существительное из ``SILENCE_NOUN_FORMS`` — та же дверь, что «молчи».

    Предикат один (``words.silence_noun_asked``): вейк и пунктуация сняты, упоминание («расскажи стих про тишину»,
    «что такое тишина») — не тишина. При играющей музыке — ``stop_all``, не сцена Silence: сцена тишины плеер не
    гасит (``interrupt.stops_music`` для ``silence`` ложен), а «тишина» при музыке должна её остановить. Сцена
    Silence уже стоит — повтор «тишина» её не трогает (искажённый вейк «работа тишина» тишину не снимает, #3974).
    """
    if snapshot.top("Silence") is not None or not silence_noun_asked(text, snapshot.wake_words):
        return None
    if snapshot.music_playing:
        return Tier1Command("stop_all")
    return Tier1Command("silence")


def _stop(text: str, snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """Ясный стоп: тишина (в серии стоп-слов есть основа ``SILENCE_WORDS`` — «замолчи», «помолчи» —
    или точная форма ``SILENCE_EXACT_FORMS`` — «молчи», «молчите», #5108; существительное «тишина»/«тишину» —
    ``words.silence_noun_asked``, #5115) или ``stop_all`` (остановить текущие звуки, режим тишины НЕ включается:
    «хватит», «стоп»; решение Шифу 22.10); после стопа ещё команда — ``stop_all`` + ``rest`` (тишина такую команду
    бы заглушила). Спорный — тот же вид с ``disputed``.

    Охват (``words.stop_scope``): названа речь («хватит читать/говорить/петь», «…а музыку оставь») —
    ``stop_speech`` (``args.keep_music``): речь и выступление гаснут, плеер музыки и движение — нет. Названа музыка
    («хватит музыки») или ничего («хватит», «стоп») — ``stop_all``, как было (В20). Во фразе есть «стой» (политика
    ``halt`` — стоп и движения) — тоже ``stop_all``, даже при названной речи. Оговорка «музыку оставь» без названной
    речи («стой, а музыку оставь», «хватит, бит не трогай») — ``stop_all``/``silence`` с ``keep_music``: гаснет всё,
    кроме музыки (движение — тоже). Покрытая охватом часть в ``rest`` не попадает. Существительного «тишина» в
    ``STOP_WORDS`` нет: ``stop_command`` даёт ``STOP_NONE``, и без отдельной ветки ``_stop`` возвращал ``None`` до
    проверки тишины (#5115). Ветку глаголов («молчи», «замолчи», «хватит») эта проверка не трогает.
    """
    call = stop_command(text, snapshot.wake_words)
    if call.verdict not in (STOP_CLEAR, STOP_DISPUTED):
        return _silence_noun(text, snapshot)
    scope = call.scope
    silence = not call.rest and not scope.music and any(
        _starts(word, kn.SILENCE_WORDS) or word in kn.SILENCE_EXACT_FORMS for word in call.words)
    disputed = call.verdict == STOP_DISPUTED
    halt = has_form(text, kn.TIER1_POLICY["halt"].words)
    if not silence and scope.speech and not scope.music and not halt:
        args = MappingProxyType({"keep_music": scope.keep_music})
        return Tier1Command("stop_speech", args, disputed=disputed, rest=call.rest)
    keep = MappingProxyType({"keep_music": True} if scope.keep_music else {})
    return Tier1Command("silence" if silence else "stop_all", keep, disputed=disputed, rest=call.rest)


def _music_off(text: str, snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """«Теперь и музыку выключай», «выключи её» → ``music_off``, только пока музыка играет (снимок плеера,
    ``SessionSnapshot.music_playing``; #4349): стоп музыки решает код, а не LLM. Без музыки, без объекта музыки
    («выключи свет») и с «не» перед формой («музыку не выключай») — не Tier-1, как раньше. Слова —
    ``knowledge.MUSIC_OFF_*``, разбор — ``words.music_off_rest``."""
    rest = music_off_rest(text) if snapshot.music_playing else None
    return None if rest is None else Tier1Command(kn.MUSIC_OFF_KIND, rest=rest)


def _new_session(text: str, _snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    low = text.lower()
    return Tier1Command("new_session") if any(p in low for p in kn.NEW_SESSION_PHRASES) else None


def _alone(text: str, snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """«мы наедине» - вход в режим без слова вызова, «мы не одни» - выход (только в режиме): фраза целиком
    (:func:`rob_box_dialog.alone.command`, rob_box_project#5972). Чей агент режим знает - решает его грамматика."""
    kind = alone.command(text, snapshot)
    return Tier1Command(kind) if kind else None


def _unsilence(text: str, snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """«говори», «отвечай», «включайся» — только в тишине (вне её «включи музыку» — медиакоманда)."""
    if snapshot.top("Silence") is None or not has_word(text, kn.UNSILENCE_WORDS):
        return None
    return Tier1Command("unsilence")


def _drop_voice_negation(words: Sequence[str]) -> List[str]:
    """«играй громче, а не говори громче»: «не говори …» — отказ от канала голоса, а не просьба о нём."""
    out: List[str] = []
    skip = 0
    for i, word in enumerate(words):
        if skip:
            skip -= 1
            continue
        if word == "не" and i + 1 < len(words) and _starts(words[i + 1], kn.VOLUME_CHANNEL_STEMS["tts"]):
            skip = 2 if i + 2 < len(words) and _volume_intent(words[i + 2]) else 1
            continue
        out.append(word)
    return out


def _volume_intent(word: str) -> Optional[str]:
    return next((intent for intent, stems in kn.VOLUME_STEMS.items() if _starts(word, stems)), None)


def _names_track(extras: Sequence[str], title: Optional[str]) -> bool:
    """Лишние слова — название играющего трека («горный король погромче» ↔ «В пещере горного короля»)."""
    if not title or len(extras) > 5:
        return False
    named = _words(title)
    return all(any(t.startswith(w[:4]) for t in named) for w in extras)


def _volume(text: str, snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """Направление громкости + канал: названный словом («музыку», «говори») или по снимку (:func:`volume_channel`)."""
    words = _drop_voice_negation(_words(text))
    intent = _one_intent(words)
    named = {ch for w in words for ch, stems in kn.VOLUME_CHANNEL_STEMS.items() if _starts(w, stems)}
    if intent is None or len(named) > 1:
        return None
    music_title = snapshot.music.title if snapshot.music.state == "playing" else None
    extras = [w for w in words if not _volume_word(w)]
    if extras and (set(words) & set(kn.PLAY_VERBS) or not _names_track(extras, music_title)):
        return None  # «сыграй X погромче» — заказ; «расскажи анекдот погромче» — не громкость
    channel = volume_channel(snapshot, next(iter(named), None))
    return Tier1Command("volume", MappingProxyType({"action": intent, "channel": channel}))


def _one_intent(words: Sequence[str]) -> Optional[str]:
    """Одно намерение громкости во фразе: «на полную» — max; «громче или тише», отрицание — нет."""
    intents = {i for i in map(_volume_intent, words) if i}
    if "max" in intents and "quieter" not in intents:
        intents = {"max"}  # «выкрути музыку на полную»
    if len(intents) != 1 or "не" in words:
        return None
    if intents == {"normal"} and not any(w.startswith("громк") for w in words):
        return None  # «говори нормально» — не про громкость; «нормальная громкость» — про неё
    return intents.pop()


def _volume_word(word: str) -> bool:
    """Слово команды громкости: направление, канал, «громкость/звук», служебное."""
    return bool(_volume_intent(word) or word in kn.GRAMMAR_FILLER or word in kn.VOLUME_FILLER
                or _starts(word, kn.VOLUME_TOPIC_STEMS)
                or any(_starts(word, stems) for stems in kn.VOLUME_CHANNEL_STEMS.values()))


def voice_ref(voice_id: str) -> Tuple[str, str]:
    """``(провайдер, id)`` записи реестра: голос другого провайдера записан ссылкой ``провайдер:id``
    (``knowledge.VOICE_ELSEWHERE_SEP``); у голоса звучащего провайдера провайдер пуст."""
    provider, sep, bare = voice_id.partition(kn.VOICE_ELSEWHERE_SEP)
    return (provider, bare) if sep else ("", voice_id)


def own_voices(voices: Voices) -> List[Tuple[str, ...]]:
    """Записи реестра о голосах звучащего провайдера (без ссылок на голоса остальных)."""
    return [entry for entry in voices if not voice_ref(entry[0])[0]]


def _voice_tokens(voice_id: str, names: Sequence[str]) -> List[str]:
    """Слова-имена голоса: слова ``names`` (русское название, при втором круге - и алиасы) и хвост id по границам
    регистра («English_WiseScholar» → «wise», «scholar»); провайдер ссылки ``провайдер:id`` именем не считается."""
    split = re.sub(r"([a-z])([A-Z])", r"\1 \2", voice_ref(voice_id)[1].split("_", 1)[-1])
    return _words(f"{' '.join(names)} {split}")


def _voice_hits(names: Sequence[str], voices: Voices, aliased: bool) -> List[str]:
    """id голосов реестра, у которых для КАЖДОГО слова фразы есть слово-имя с теми же первыми ``VOICE_STEM_LEN``
    буквами. ``aliased=False`` - имена голоса, как их знал Tier-1 до алиасов (русское название и хвост id); ``True`` -
    плюс кириллические алиасы (``VOICE_ALIASES``)."""
    n = kn.VOICE_STEM_LEN
    hits = []
    for vid, display, *aliases in voices:
        tokens = _voice_tokens(vid, (display, *aliases) if aliased else (display,))
        if all(any(len(w) >= n and t[:n] == w[:n] for t in tokens) for w in names):
            hits.append(vid)
    return hits


def _is_default_voice(names: Sequence[str]) -> bool:
    """«верни свой обычный голос»: есть слово-признак «обычного» и больше ничего, кроме служебных."""
    marked = any(_starts(w, kn.VOICE_DEFAULT_STEMS) for w in names)
    return marked and all(_starts(w, kn.VOICE_DEFAULT_STEMS) or w in kn.VOICE_DEFAULT_FILLER for w in names)


def _named_whole(names: Sequence[str], voices: Voices, hits: Sequence[str]) -> List[str]:
    """Из найденных голосов - те, чьё название сказано ЦЕЛИКОМ: у каждого слова названия есть слово фразы с теми же
    первыми ``VOICE_STEM_LEN`` буквами. «Химера» - это «Химера», а не «Химера детская» или «Химера женская» (#5492:
    «говори химерой» - мужской); «включи голос весёлый» при «Весёлом парне» и «Весёлой девушке» не называет никого."""
    n = kn.VOICE_STEM_LEN

    def whole(display: str) -> bool:
        tokens = _words(display)
        return bool(tokens) and all(any(len(w) >= n and t[:n] == w[:n] for w in names) for t in tokens)

    return [vid for vid, display, *_ in voices if vid in hits and whole(display)]


def _voice(text: str, _snapshot: SessionSnapshot, voices: Voices) -> Optional[Tier1Command]:
    """«включи голос надёжного мужика» → ``set_voice{voice}``: каждое слово вне служебных совпадает (первые
    ``VOICE_STEM_LEN`` букв) со словом ОДНОГО голоса реестра; не нашлось или двое — не Tier-1 (решает LLM).
    Слово «голос*» обязательно; движок с собственным именем зовут и без него (``knowledge.VOICE_ENGINE_STEMS``:
    «говори химерой детским», «включи химеру», #5492) - остальное в реплике те же служебные слова и имя голоса.

    Круги имён: сначала имена голоса как до алиасов (русское название и хвост id) - нашёлся хоть один голос,
    решает этот круг, даже если голосов несколько (двое - не Tier-1); алиасы (``VOICE_ALIASES``: «джовиалмен»)
    читаются, только когда без них не нашёлся никто. Так слово алиаса не уводит от голоса, к которому слово вело
    раньше: «гёрл» (``Whispering_girl``) и «героиня» (``Russian_BrightHeroine``) делят три первые буквы.
    Из нескольких найденных решает тот единственный, чьё название сказано целиком (:func:`_named_whole`).

    Круги провайдеров: сначала голоса звучащего провайдера - нашёлся хоть один, решает он (как было); нет ни одного -
    голоса остальных (:func:`voice_ref`), исход ``set_voice{voice, provider}``: «говори голосом Алёны» при звучащем
    MiniMax - Яндекс, а не выбор модели (марафон n403: «LLM путает алену-яндекс и minimax-голоса»).

    Что STT делает с фразой (на слух 12.12.2026, запуск 48919978784): «говори химерой» пришло как «с говори химера»,
    «говори химерой детским» - как «говорит химеры детским». Слово из одной буквы («с», «я», «в») именем голоса не
    бывает и фразу не ломает; рядом с именем движка глагол просьбы читается по основе
    (``knowledge.VOICE_ENGINE_FILLER_STEMS``: «говорит», «включить»). «Не» - две буквы: «не говори химерой» не Tier-1.
    «Выключи химеру», пока она звучит, - обычный голос (:func:`_engine_off`). «Говори нормальным мужиком» - тоже
    обычный голос, слова «голос» в ней нет (:func:`_plain_voice`)."""
    words = _words(text)
    engine = any(_starts(w, kn.VOICE_ENGINE_STEMS) for w in words)
    plain = _plain_voice(words)
    if not (engine or plain or any(w.startswith(kn.VOICE_NOUN_STEM) for w in words)):
        return None
    names = _voice_names(words, engine, plain)
    if not names:
        return None
    if _is_default_voice(names) or _engine_off(names, voices):
        return Tier1Command("set_voice", MappingProxyType({"voice": kn.VOICE_DEFAULT_ARG}))
    named = _named_voice(names, voices)
    return _set_voice(named) if named else None


def _voice_names(words: Sequence[str], engine: bool, plain: bool) -> List[str]:
    """Слова фразы, которые могут называть голос: без «голос*», служебных (``VOICE_FILLER``) и однобуквенных; рядом с
    именем движка - без глаголов просьбы по основе (``VOICE_ENGINE_FILLER_STEMS``); в просьбе «говори нормальным
    мужиком» (:func:`_plain_voice`) - без речевого глагола и слова «кем»."""
    def service(word: str) -> bool:
        if word.startswith(kn.VOICE_NOUN_STEM) or word in kn.VOICE_FILLER or len(word) == 1:
            return True
        if engine and _starts(word, kn.VOICE_ENGINE_FILLER_STEMS):
            return True
        return plain and (word in kn.VOICE_PLAIN_FORMS or _starts(word, kn.VOICE_PLAIN_VERB_STEMS))

    return [word for word in words if not service(word)]


def _plain_voice(words: Sequence[str]) -> bool:
    """«говори нормальным мужиком» — просьба об обычном голосе без слова «голос» (#5492, слово Шифу 12.12):
    речевой глагол по основе (``VOICE_PLAIN_VERB_STEMS``), признак «обычного» (``VOICE_DEFAULT_STEMS``) и «кем»
    говорить в творительном падеже (``VOICE_PLAIN_FORMS``). «Говори с нормальным мужиком» — разговор с человеком
    (``VOICE_PLAIN_NOT_WITH``), «говори нормально» — темп и тон (``prosody_normal``): слова «кем» в них нет.
    Остальное решает :func:`_voice` как обычно: кроме служебных слов во фразе только признак «обычного»."""
    return (any(_starts(w, kn.VOICE_PLAIN_VERB_STEMS) for w in words)
            and any(_starts(w, kn.VOICE_DEFAULT_STEMS) for w in words)
            and any(w in kn.VOICE_PLAIN_FORMS for w in words)
            and not set(words) & set(kn.VOICE_PLAIN_NOT_WITH))


def _engine_off(names: Sequence[str], voices: Voices) -> bool:
    """«выключи химеру», «убери химеру»: во фразе только глагол выключения (``VOICE_ENGINE_OFF_STEMS``) и имя движка
    (``VOICE_ENGINE_STEMS``), и этот движок сейчас звучит - его голоса в реестре свои (:func:`own_voices`). Не
    звучит - выключать нечего: не Tier-1, отвечает модель."""
    off = any(_starts(w, kn.VOICE_ENGINE_OFF_STEMS) for w in names)
    engine = any(_starts(w, kn.VOICE_ENGINE_STEMS) for w in names)
    if not (off and engine and all(_starts(w, kn.VOICE_ENGINE_OFF_STEMS + kn.VOICE_ENGINE_STEMS) for w in names)):
        return False
    sounding = (token for _vid, display, *_ in own_voices(voices) for token in _words(display))
    return any(_starts(token, kn.VOICE_ENGINE_STEMS) for token in sounding)


def _named_voice(names: Sequence[str], voices: Voices) -> str:
    """id записи реестра, которую называют слова фразы, или ``""`` (никого или не одного): круги провайдеров и имён
    из :func:`_voice`. Нашёлся голос у звучащего провайдера - второй круг (остальные провайдеры) не читается."""
    own = own_voices(voices)
    for pool in (own, [entry for entry in voices if entry not in own]):
        hits = _voice_hits(names, pool, aliased=False) or _voice_hits(names, pool, aliased=True)
        if hits:
            chosen = hits if len(hits) == 1 else _named_whole(names, pool, hits)
            return chosen[0] if len(chosen) == 1 else ""
    return ""


def _set_voice(voice_id: str) -> Tier1Command:
    """Команда смены голоса по записи реестра: голос другого провайдера несёт и провайдера."""
    provider, voice = voice_ref(voice_id)
    return Tier1Command("set_voice", MappingProxyType({"voice": voice, **({"provider": provider} if provider else {})}))


def _prosody_word(word: str) -> bool:
    """Слово команды «говори нормально»: речевой глагол или «речь», признак нормы, «про что» (скорость, темп, тон),
    служебное."""
    return bool(word in kn.PROSODY_VERBS or word in kn.PROSODY_SPEECH_NOUNS or _starts(word, kn.PROSODY_NORMAL_STEMS)
                or _starts(word, kn.PROSODY_TOPIC_STEMS) or word in kn.PROSODY_TONE_FORMS
                or word in kn.PROSODY_FILLER or word in kn.GRAMMAR_FILLER)


def _prosody(text: str, _snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """«говори нормально / с обычной скоростью / как обычно / нормальным темпом» → ``prosody_normal``: сброс
    скорости и тона речи. Фраза покрыта ЦЕЛИКОМ: есть речевой глагол или «речь» (без них «верни нормальную скорость» -
    не про речь), есть признак нормы, остальное - только слова команды. «Обычным ГОЛОСОМ» - голос робота (``_voice``,
    раньше по порядку), «громче» и отрицание - не сброс: решает LLM."""
    words = _words(text)
    if any(w in kn.PROSODY_NEGATION or _starts(w, kn.PROSODY_FOREIGN_STEMS) for w in words):
        return None
    owner = any(w in kn.PROSODY_VERBS or w in kn.PROSODY_SPEECH_NOUNS for w in words)
    normal = any(_starts(w, kn.PROSODY_NORMAL_STEMS) for w in words)
    if not (owner and normal and all(_prosody_word(w) for w in words)):
        return None
    return Tier1Command(kn.PROSODY_NORMAL_KIND)


def _answer(text: str, snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """Да/нет на вопрос робота ``Ask(expects="yes_no")`` (U9): вся фраза — одно слово ответа."""
    ask = snapshot.pending_ask
    words = _words(text)
    if ask is None or ask.expects != "yes_no" or len(words) != 1:
        return None
    value = "yes" if words[0] in kn.YES_WORDS else "no" if words[0] in kn.NO_WORDS else None
    return Tier1Command("answer", MappingProxyType({"value": value})) if value else None


def _show_queue(text: str, _snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """«Покажи по очереди радость, грусть и удивление» → ``show_queue{scenes: (happy, sad, surprised)}``:
    сцены по порядку реплики, их показывает код очередью без LLM (живая проверка 27.10: модель на такую просьбу делала
    один вызов). Не покрыта целиком (:func:`show_queue_scenes`) - не Tier-1, решает модель, как раньше."""
    scenes = show_queue_scenes(text)
    return Tier1Command(kn.SHOW_QUEUE_KIND, MappingProxyType({"scenes": scenes})) if scenes else None


def show_queue_scenes(text: str) -> Tuple[str, ...]:
    """Имена анимаций очереди показа по порядку реплики или ``()``. Фраза покрыта ЦЕЛИКОМ: «молча»/«без слов»/«тихо»
    (``SILENT_ASK_FORMS``, ``SILENT_SHOW_FORMS``) сняты, есть глагол показа (``SHOW_QUEUE_VERB_STEMS``), остальное -
    слова порядка и служебные (``SHOW_QUEUE_FILLER``) или имена сцен словаря анимаций (``knowledge.animation_name``: имя
    или алиас - «радость» → ``happy``, «нейтральное» → ``idle``); имён от ``SHOW_QUEUE_MIN`` до ``SHOW_QUEUE_MAX``.
    Соседние одинаковые сцены - одна («злость и гнев» → ``angry``, ``angry``: синонимы подряд); через другую
    сцену повтор остаётся («радость, грусть, радость»). Одно имя, лишнее слово, отрицание - ``()``."""
    body, _ = without_forms(text or "", (*kn.SILENT_ASK_FORMS, *kn.SILENT_SHOW_FORMS))
    words = name_tokens(body)
    if not any(_starts(w, kn.SHOW_QUEUE_VERB_STEMS) for w in words):
        return ()
    scenes: List[str] = []
    for word in words:
        if _starts(word, kn.SHOW_QUEUE_VERB_STEMS) or word in kn.SHOW_QUEUE_FILLER:
            continue
        name = kn.animation_name(word)
        if name is None:
            return ()
        scenes.append(name)
    if not kn.SHOW_QUEUE_MIN <= len(scenes) <= kn.SHOW_QUEUE_MAX:
        return ()
    return tuple(name for name, _ in groupby(scenes))


def _repeat(text: str, _snapshot: SessionSnapshot, _voices: Voices) -> Optional[Tier1Command]:
    """«Повтори», «повтори последнее ещё раз, я не расслышал», «скажи ещё раз» → ``repeat``: последнюю
    озвученную реплику робота говорит код, без LLM (во время выступления модель правкой не заменяет его сегменты)."""
    return Tier1Command(kn.REPEAT_KIND) if repeat_asked(text) else None


def repeat_asked(text: str) -> bool:
    """Фраза покрыта ЦЕЛИКОМ просьбами повтора и служебными словами :data:`~rob_box_dialog.knowledge.REPEAT`, и
    просьба в ней есть. Лишнее слово («повтори песню», «повтори за мной») или «ещё раз» без просьбы - ``False``."""
    words, i, asked = name_tokens(text), 0, False
    while i < len(words):
        ask = next((a for a in kn.REPEAT.asks if words[i:i + len(a)] == a), None)
        if ask is not None:
            i, asked = i + len(ask), True
        elif words[i] in kn.REPEAT.filler:
            i += 1
        else:
            return False
    return asked


__all__ = ["Tier1Command", "Voices", "match", "repeat_asked", "show_queue_scenes", "volume_channel"]
