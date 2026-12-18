"""Окно ответа на вопрос робота (rob_box_project#6125, шаг 6): фраза без вейка после вопроса - ответ, а не бэклог.

Правило владельца (ТГ 13.12.2026 10:01Z): «юзаем всегда вейк за исключением когда робот сам что-то сказал и ждёт
ответа». До этого окна без вейка были только у вопроса об имени, приветствия, «да»/«нет» на вопрос выступления и на
«Поехать: …?» и у разговора на остановке маршрута; на вопрос модели («А как зовут начальника?») и на «Скажи ещё раз?»
кода ответ без «робот» уходил в бэклог.

Ход кончился вопросом робота (:func:`asked` - вопрос модели без действий; фраза кода с «?» - :func:`question_said`) -
кадр ``knowledge.ASK_REPLY_SCENE`` с id реплики вопроса и тем, кого спросили (голос и направление собеседника сессии,
:func:`offer`). Вопрос отзвучал - окно :data:`~rob_box_dialog.knowledge.REPLY_WINDOW_S` от его конца (:func:`spoken`).
Фраза без вейка в окне - ответ, если она не с другой стороны и не другим узнанным голосом (:func:`answers`). Других
окон вопроса кода (тула, поездки) нет - их «да»/«нет» решают свои кадры. Кадр снимает следующий адресованный ход
(:func:`close`) и срок. Чистый модуль: часы - у сессии, ``address`` его читает и сюда не импортируется.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional

from rob_box_dialog import knowledge as kn
from rob_box_dialog import stop_talk
from rob_box_dialog.doa import angle_diff_deg
from rob_box_dialog.session import SceneFrame, Session
from rob_box_dialog.speaker_adapter import in_reply_window, trusted_voice

#: Поля кадра (``SceneFrame.payload``): реплика вопроса, начало окна, кого спросили, длина окна (её объявляет
#: ``stop_talk.watch`` владельцу микрофона).
_SPEECH_ID, _ASKED_AT, _PERSON, _AZIMUTH, _WINDOW = "speech_id", "asked_at", "person_ref", "azimuth_deg", "window_s"
#: Ходы со своим окном ответа: на остановке маршрута (``StopTalk``) и задание оператора (оператор не у робота).
_OWN_WINDOW_SOURCES = (*kn.STOP_SOURCES, *kn.TASK_SOURCES)


def asked(cmd: Any) -> bool:
    """Команда - вопрос робота без действий: ``Command.ask`` или «?» в речи (``stop_talk.asks``). Вопрос ``ask`` без
    лица и вопрос словами речи мост отдаёт ходу голой речью (``command_bridge.for_turn``): ``Command.ask`` в ходе
    тогда нет, вопрос виден по «?»."""
    return not cmd.actions and (cmd.ask is not None or stop_talk.asks(cmd.speech))


def offer(session: Session, speech_id: Optional[str], source: str = "") -> None:
    """Кадр окна ответа на вопрос, который звучит репликой ``speech_id``: кого спросили - собеседник сессии (голос и
    направление). Окна ещё нет - вопрос звучит. Реплики нет, открыто окно вопроса кода или у хода ``source`` своё
    окно (остановка маршрута, задание оператора) - кадра нет."""
    session.pop_scene(kn.ASK_REPLY_SCENE)
    snapshot = session.snapshot
    if not speech_id or source in _OWN_WINDOW_SOURCES or any(snapshot.top(kind) is not None
                                                             for kind in kn.CODE_ASK_SCENES):
        return
    speaker = snapshot.speaker
    session.push_scene(kn.ASK_REPLY_SCENE, "code", ttl_s=kn.ASK_REPLY_QUESTION_WAIT_S + kn.REPLY_WINDOW_S,
                       payload={_SPEECH_ID: speech_id, _ASKED_AT: None,
                                _PERSON: getattr(speaker, "person_ref", None),
                                _AZIMUTH: getattr(speaker, "azimuth_deg", None)})


def question_said(session: Session, phrase: str, speech_id: Optional[str], source: str = "") -> None:
    """Фраза кода отдана репликой ``speech_id``: с «?» («Скажи ещё раз?») - окно ответа (:func:`offer`)."""
    if stop_talk.asks(phrase):
        offer(session, speech_id, source)


def spoken(session: Session, speech_id: str, spoken_chars: int) -> None:
    """Реплика отзвучала (``TurnEngine.speech_ended``). Это вопрос окна: прозвучал хоть частью - окно от его конца
    (``asked_at`` - конец + грейс микрофона, срок - грейс и ``REPLY_WINDOW_S``); не прозвучал - кадр снят."""
    frame = session.snapshot.top(kn.ASK_REPLY_SCENE)
    if frame is None or frame.payload.get(_SPEECH_ID) != speech_id or frame.payload.get(_ASKED_AT) is not None:
        return
    if spoken_chars <= 0:
        session.pop_scene(kn.ASK_REPLY_SCENE)
        return
    session.arm_scene(kn.ASK_REPLY_SCENE, kn.IDENTITY_MIC_GRACE_S + kn.REPLY_WINDOW_S,
                      {_ASKED_AT: session.now() + kn.IDENTITY_MIC_GRACE_S, _WINDOW: float(kn.REPLY_WINDOW_S)})


def answers(frame: Optional[SceneFrame], heard: Any) -> bool:
    """Фраза ``heard`` - ответ на вопрос робота: кадр окна есть, вопрос отзвучал, фраза кончилась в окне (с конца
    вопроса, как «да» на «Поехать?») и сказана не другим человеком (:func:`_someone_else`)."""
    if frame is None or frame.kind != kn.ASK_REPLY_SCENE:
        return False
    if not in_reply_window(frame.payload.get(_ASKED_AT), getattr(heard, "t", 0.0), in_grace=True):
        return False
    return not _someone_else(frame.payload, heard)


def _someone_else(asked_whom: Mapping[str, Any], heard: Any) -> bool:
    """Фраза точно не от того, кого спросили: узнанные голоса разные (``trusted_voice`` - фраза длинная, голосу
    верим) или оба направления известны и расходятся больше сектора подхвата (``PICKUP_DOA_SECTOR_DEG``). Чего не
    знаем - не противоречие: короткое «Пётр Сергеевич» голосом не узнать."""
    voice, person = trusted_voice(heard), asked_whom.get(_PERSON)
    if voice and person and voice != person:
        return True
    doa, azimuth = getattr(heard, "doa_deg", None), asked_whom.get(_AZIMUTH)
    return doa is not None and azimuth is not None and angle_diff_deg(doa, azimuth) > kn.PICKUP_DOA_SECTOR_DEG


def armed(frame: Optional[SceneFrame]) -> bool:
    """Окно идёт: кадр окна, и вопрос отзвучал (до конца вопроса владельцу микрофона объявлять нечего)."""
    return frame is not None and frame.kind == kn.ASK_REPLY_SCENE and frame.payload.get(_ASKED_AT) is not None


def close(session: Session) -> None:
    """Снять кадр окна: следующий адресованный ход - ответ или новый разговор."""
    session.pop_scene(kn.ASK_REPLY_SCENE)


__all__ = ["answers", "armed", "asked", "close", "offer", "question_said", "spoken"]
