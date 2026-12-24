"""Образ сета у диджея (#3609): кого изображает робот, о чём сет, в каком он темпе, тональности и звуке.

Человек называет диджея и фильм или альбом — это образ, а не слова для поиска мелодий. Факты о нём добывает
:mod:`set_research`, здесь — что из них идёт в сет:

* :func:`asked_set` — слоты сета по реплике вместе с образом: имена после распознавания речи восстановила модель;
* :class:`SetLook` — темп, тональность, теги заказа и название сета;
* :func:`set_profile`, :func:`look_plan` — синтез-сет в этом образе.

Темп и тональность, которые человек назвал сам (#3845: «сет 130 BPM», промт диджею), важнее решённых моделью
(:attr:`SetLook.ask`). Диджея не назвали, имени никто не знает, нет сети — в сете один названный звук
(:func:`sound_look`), а без него образа нет (``None``) и сет идёт как без него.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Optional, Sequence, Tuple

from rob_box_dialog.knowledge import WAKE_SLIP_TARGETS
from rob_box_dialog.words import has_word, name_tokens
from rob_box_music import knowledge as kn
from rob_box_music.dj_line import persona_title
from rob_box_music.set_image import DEFAULT_BPM, Asked, SetImage, SetNames, SetSound
from rob_box_music.set_plan import SetPlan
from rob_box_music.sound_ask import SoundAsk
from rob_box_music.source import order_tags, synth_key
from rob_box_music.theme import ThemeProfile, seeded_profile

from .brief import Brief, split_brief
from .set_research import QUICK_NAMES, SetStory
from .theme_choice import SetSlots
from .theme_grounding import continued, set_theme

#: Имя от модели и слово реплики — одно, если совпали первые буквы: «Карл Кокс» — «в стиле карла кокса».
NAME_STEM = 4
#: К этой секунде первого трека речь начала сказана и входит бит: образ готов к 9–12-й, речь — 20–30 с.
BEAT_AT_S = 35
#: Сколько ждут образ речь начала и заказ генератору: дольше — без него.
IMAGE_WAIT_S = 25.0


@dataclass(frozen=True)
class SetLook:
    """Образ одного сета. ``draft`` — имена и звук, с которыми сет начат: темп и стили за время сета не меняются;
    ``story`` — остальное, по мере готовности (``None`` — узнавать некого, см. :func:`sound_look`). ``topic`` — слова,
    по которым ищутся мелодии («» — ни по каким), ``intro`` — сет начинается речью диджея, ``ask`` — темп и
    тональность словами человека."""

    draft: SetNames
    story: Optional[SetStory]
    topic: str = ""
    intro: bool = False
    ask: SoundAsk = SoundAsk()

    @property
    def named(self) -> bool:
        """Узнан диджей или произведение; иначе у сета только звук словами человека."""
        return self.draft.known

    @property
    def sound(self) -> SetSound:
        return self.draft.sound

    @property
    def names(self) -> SetNames:
        """Имена: точные, если образ готов, иначе черновик."""
        image = self.image(0.0)
        return self.draft if image is None else image.names

    @property
    def title(self) -> str:
        """Название сета: «артист — произведение»; названо что-то одно — слова человека."""
        names = self.names
        return names.title if _whole(names) else self.topic or names.title

    @property
    def track_title(self) -> str:
        """Название дорожек в заказе генератору — без имени артиста."""
        return self.topic or self.names.work

    def image(self, wait_s: float) -> Optional[SetImage]:
        return None if self.story is None else self.story.image(wait_s)

    def sets(self, style: str) -> bool:
        """Стиль сета ``style`` (ключ ``STYLES``) — тот, в котором играет этот диджей, или его замена на синте."""
        return any(style in (own, synth_key(own)) for own in self.sound.styles[:1])

    def order(self, genre: str, wait_s: float = IMAGE_WAIT_S) -> Tuple[str, str]:
        """``(теги заказа, тема дорожки в кэше)`` для жанра ``genre``: образ ждём до ``wait_s``, не готов — звук
        черновика. Жанр не из образа (человек назвал другой стиль) — без его звука, только названное человеком. Имена
        диджея и фильма генератору не уходят, они — тема дорожки: следующий такой же сет найдёт её в кэше. Черновые
        имена бывают неверны — с ними дорожка без темы."""
        image = self.image(wait_s)
        sound = (image or SetImage(self.draft, self.sound)).order_tags if genre in self.sound.styles else self.ask.tags
        if not _whole(self.names):
            return ", ".join(tags for tags in (sound, order_tags(self.topic)) if tags), self.topic
        return sound, "" if image is None else self.names.title

    def again(self, ask: SoundAsk = SoundAsk(), tempo: bool = True) -> "SetLook":
        """Тот же образ у следующего сета («продолжай сет», смена стиля): уточнённый и без речи начала. ``ask`` —
        названное в новой просьбе, оно важнее прежнего; ``tempo=False`` — прежний темп больше не держим."""
        image = self.image(0.0)
        draft = self.draft if image is None else replace(image.names, sound=image.sound)
        asked = SoundAsk(ask.bpm or (self.ask.bpm if tempo else None), ask.keys or self.ask.keys)
        return replace(self, draft=replace(draft, sound=asked.over(draft.sound)), intro=False, ask=asked)


def _whole(names: SetNames) -> bool:
    """Назван и диджей, и произведение."""
    return bool(names.artist and names.work)


def _name_words(name: str) -> Tuple[str, ...]:
    """Слова имени без самого «диджей»."""
    return tuple(word for word in name_tokens(name) if not word.startswith("дидж"))


def _own_name(name: str) -> bool:
    """Имя самого робота в любом написании: «РобБокс», «Робобокс», «роб бокс», «RobBox»."""
    plain = "".join(_name_words(name))
    return has_word(name, WAKE_SLIP_TARGETS) or (
        plain.startswith(("роб", "rob")) and ("окс" in plain or "box" in plain))


def named_dj(heard_text: Optional[str], persona: Optional[str]) -> str:
    """Диджей, названный в реплике: «ты диджей X» выделяет грамматика; иначе («сет в стиле Карла Кокса») — имя от
    модели разговора, если его слово есть в реплике. Имя из прошлых реплик и имя самого робота — «»."""
    from rob_box_voice.core.media_command_grammar import extract_dj_persona

    told = extract_dj_persona(heard_text)
    stems = tuple(word[:NAME_STEM] for word in _name_words(persona or "") if len(word) > 2)
    name = (persona or told) if told or has_word(heard_text or "", stems) else ""
    return "" if _own_name(name) else name


def set_topic(dj: Any, names: SetNames, slots: SetSlots) -> str:
    """По каким словам искать мелодии сета. Диджей и фильм (альбом, фестиваль) — образ: мелодии только у точного
    названия («The Matrix»), отдельные слова («меч», «рыба») дают случайные песни. Вселенная («диджей Анакин, сет
    звёздные войны»), трек («Турецкий марш») и тема словами («сет про космос») — слова человека."""
    if not _whole(names) or names.work_kind == "track" or set_theme(slots.theme, slots.persona).universe:
        return slots.theme
    return names.work if dj.quick_find(names.work).exact else ""


def same_look(dj: Any, ask: SoundAsk = SoundAsk(), tempo: bool = True) -> Optional[SetLook]:
    """Образ последнего сета для его продолжения (:meth:`SetLook.again`); держать нечего — ``None``."""
    look = dj._last_look  # noqa: SLF001 — состояние тула сета
    again = None if look is None else look.again(ask, tempo)
    return again if again is not None and (again.named or again.ask) else None


def sound_look(ask: SoundAsk, topic: str) -> Optional[SetLook]:
    """Сет без образа диджея, но с названным звуком: темп и тональность держит, стиль и мелодии — как без образа."""
    names = SetNames("", "", "none", (), ask.over(SetSound((), DEFAULT_BPM)))
    return SetLook(names, None, topic, ask=ask) if ask else None


def asked_sound(look: Optional[SetLook]) -> SoundAsk:
    """Темп и тональность, названные человеком для сета."""
    return SoundAsk() if look is None else look.ask


def asked_set(dj: Any, theme: Optional[str], persona: Optional[str], heard_text: Optional[str],
              brief: Optional[Brief] = None) -> Tuple[SetSlots, Optional[SetLook]]:
    """Слоты нового сета и его образ. Имена спрашиваются, пока идёт выбор темы: сет без названного диджея их не ждёт.
    ``brief`` — вся реплика, если в ``heard_text`` только просьба: темп, тональность и описание звука — из неё."""
    brief = brief or split_brief(heard_text)
    resumed = continued(heard_text, dj._last_dj) is not None  # noqa: SLF001 — состояние тула сета
    name = "" if resumed or dj.research is None else named_dj(heard_text, persona)
    asked = Asked(heard_text or "", name, theme or "", brief.about, brief.sound)
    story = dj.research.begin(asked) if name else None
    slots = SetSlots(*dj._set_slots(theme, persona, heard_text))  # noqa: SLF001
    names = None if story is None else story.draft(QUICK_NAMES.deadline_s)
    if names is None:
        look = same_look(dj, brief.sound) if resumed else None
        return slots, look or sound_look(brief.sound, slots.theme)
    look = SetLook(names, story, set_topic(dj, names, slots), intro=_opens_with_talk(dj), ask=brief.sound)
    return image_slots(look, slots), look


def _opens_with_talk(dj: Any) -> bool:
    """Диджею есть чем и на чём сказать речь начала."""
    return bool(dj._lines and dj.say is not None and dj.adapter is not None)  # noqa: SLF001


def image_slots(look: SetLook, slots: SetSlots) -> SetSlots:
    """Слоты сета в образе ``look``. Назван и диджей, и произведение — тема сета их названия; один диджей — темы нет,
    если её не назвал человек."""
    names = look.draft
    title = names.title if _whole(names) else look.topic
    return SetSlots(title, persona_title(names.artist) or slots.persona, slots.free and title == slots.theme,
                    slots.named or bool(names.work))


def set_profile(dj: Any, theme: str, style: str, seed: int, look: Optional[SetLook], find: Any = None) -> ThemeProfile:
    """Профиль синтез-сета. У образа диджея мелодии — только найденные по его словам (:func:`set_topic`): не нашлись —
    мелодию каждого трека сочиняет компоновка, а не случайный пул, и вслух об этом ни слова."""
    if look is None or not look.named:
        return dj.theme_profile(theme, style, find, pool_seed=seed)
    dj._missing = ()  # noqa: SLF001 — чего не нашли у прошлого сета
    found = dj.theme_profile(look.topic, style, find, pool_seed=seed) if look.topic else None
    dj._not_found = ()  # noqa: SLF001
    if found is not None and found.source == "theme":
        return found
    return replace(seeded_profile(look.title, style, pool_seed=seed), hook_ids=(), theme_hooks=(), found=())


def beat_form(table: kn.Style, bpm: int) -> str:
    """Форма первого трека, в которой на :data:`BEAT_AT_S`-й секунде есть бочка: бит входит с концом речи."""
    at_bar = BEAT_AT_S * bpm / 60 / 4
    for name in dict.fromkeys((table.opening_form, *table.forms)):
        start = 0
        for _section, bars, _energy, roles in table.forms[name]:
            if start <= at_bar < start + bars and "kick" in roles:
                return name
            start += bars
    return table.opening_form


def look_plan(plan: SetPlan, look: Optional[SetLook]) -> SetPlan:
    """План синтез-сета в образе: темп диджея в пределах стиля, тональность — если мелодии сочиняются, форма первого
    трека — под речь начала. Стиль назвал человек, и он не из образа, — темп и тональность плана. Названные человеком
    темп и тональность план уже держит (``seeded_plan(ask=…)``)."""
    if look is None:
        return plan
    if look.sets(plan.style):
        low, high = kn.STYLES[plan.style].bpm
        plan = replace(plan, bpm=plan.bpm if look.ask.bpm else min(max(look.sound.bpm, low), high),
                       profile=(plan.profile if look.topic or look.ask.keys else _in_key(plan.profile, look.sound)))
    if look.intro:
        first, *rest = plan.tracks
        plan = replace(plan, tracks=(replace(first, template=beat_form(plan.table, plan.bpm)), *rest))
    return plan


def order_styles(look: Optional[SetLook], genre: str, styles: Sequence[str]) -> Tuple[str, Sequence[str]]:
    """``(стиль сета, стили по трекам)`` для плана генерации: стиль сета взят из образа — играют все стили образа;
    человек назвал другой — как есть."""
    return ("auto", look.sound.styles) if look is not None and look.sets(genre) else (genre, styles)


def refinable(look: Optional[SetLook]) -> bool:
    """Нужен ли плану сета второй взгляд модели (``reasoner.request``): он выбирает мелодии темы, а у образа диджея
    без них выбирать не из чего."""
    return look is None or not look.named or bool(look.topic)


def _in_key(profile: ThemeProfile, sound: SetSound) -> ThemeProfile:
    """Профиль в тональности образа; лада стиль не играет — тоника образа в ладу профиля."""
    if sound.root is None:
        return profile
    mode = sound.mode if sound.mode in kn.STYLES[profile.style].modes else profile.mode
    return replace(profile, root=sound.root, mode=mode)


__all__ = ["BEAT_AT_S", "IMAGE_WAIT_S", "NAME_STEM", "SetLook", "asked_set", "asked_sound", "beat_form",
           "image_slots", "look_plan", "named_dj", "order_styles", "refinable", "same_look", "set_profile",
           "set_topic", "sound_look"]
