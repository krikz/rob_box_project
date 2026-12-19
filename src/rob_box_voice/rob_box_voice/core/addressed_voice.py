"""Профиль без имени — только голосу, который говорил с роботом (#6122, вариант Б; эпик #5471).

Замер 10–17.12 (Loki ``voice-assistant``, строки ``Эпитет … first_seen``): из 36 безымянных профилей за неделю 21 завёл
голос из видео или разговор рядом — робот молчал, слова вызова не звучало. Мест под безымянные профили 20
(``UNNAMED_PROFILES_MAX``), старейший вытесняется: фон вытеснял профиль настоящего гостя мастерской примерно за неделю,
а голоса из видео стояли в полосе сомнения рядом с именованными.

Теперь решение «завести профиль» (``unnamed_voice.enroll``) ждёт текста фразы — реплики ``stt_node`` с тем же
``utterance_id`` в ``echo_window.UTTERANCE_TOPIC``. В ней слово вызова личности или ТАРС (:func:`called`) — профиль
заводится, как раньше, и его результат ``enroll`` уходит диалогу (как у фразы рядом с речью робота, #4145: опознание —
сразу, профиль — по вердикту). Слова вызова нет — профиль не заводится (:data:`SKIP_NOT_ADDRESSED`); эхо
(``echo_window.ECHO_TOPIC``) или реплики нет за :data:`VERDICT_TIMEOUT_S` (пустой текст, кусок длинной речи, который
ушёл в диалог в составе всей речи) — тоже нет. Опознание фразы уходит сразу, как у любой фразы; узнавание и рост уже
заведённых профилей не меняются. В длинной фразе (от :data:`LONG_PHRASE_WORDS` слов) «робот» в середине рассказа
почти всегда не обращение (#6124: 17 из 19 за неделю) — слово вызова засчитывается только в первых или последних
:data:`EDGE_WORDS` словах.

Включает правило параметр ``unnamed_profiles_addressed_only`` ``speaker_id_node`` (выключен — как раньше, вариант А).
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

from rob_box_dialog.words import has_wake_word
from rob_box_voice.core import echo_window

#: Причина «профиль без имени не заводим»: голос не говорил с роботом.
SKIP_NOT_ADDRESSED = "not_addressed"
#: Реплика фразы не пришла за столько секунд — профиль не заводится (тот же срок, что у вердикта об эхе).
VERDICT_TIMEOUT_S = echo_window.VERDICT_TIMEOUT_S
#: Сколько отложенных фраз и ранних вердиктов помнится (старейшие забываются).
KEPT = 64
#: Как часто снимаются просроченные ожидания.
TICK_S = 1.0
#: Фраза от стольких слов — длинная: слово вызова в ней — только на краях (#6124).
LONG_PHRASE_WORDS = 12
#: Края длинной фразы, где слово вызова — обращение.
EDGE_WORDS = 3
#: Итоги реплики фразы.
CALLED, ECHO = "called", "echo"


def called(text: str, wake_words: Sequence[str]) -> bool:
    """Голос звал робота: слово вызова во фразе, а в длинной — в её первых или последних :data:`EDGE_WORDS` словах."""
    words = (text or "").split()
    if not words:
        return False
    if len(words) < LONG_PHRASE_WORDS:
        return has_wake_word(text, wake_words)
    return any(has_wake_word(" ".join(edge), wake_words) for edge in (words[:EDGE_WORDS], words[-EDGE_WORDS:]))


def _call(run: Callable[[], Any]) -> None:
    run()


def _remember(table: Dict[str, Any], key: str, value: Any) -> None:
    table.pop(key, None)
    table[key] = value
    while len(table) > KEPT:
        table.pop(next(iter(table)))


class AddressedVoices:
    """Отложенные профили без имени: :meth:`hold` — с потока биометрии, :meth:`on_utterance` — из ROS-колбэка."""

    def __init__(self, wake_words: Sequence[str], *, submit: Callable[[Callable[[], Any]], Any], log: Any,
                 clock: Callable[[], float] = time.monotonic, timeout_s: float = VERDICT_TIMEOUT_S) -> None:
        self.wake_words = tuple(wake_words)
        self.timeout_s = float(timeout_s)
        self._submit, self._log, self._clock = submit, log, clock
        self._lock = threading.Lock()
        self._held: Dict[str, Tuple[float, Callable[[], Any]]] = {}
        self._early: Dict[str, str] = {}

    def hold(self, utterance_id: str, enroll: Callable[[], Any]) -> bool:
        """Профиль по фразе ``utterance_id`` — после её реплики; реплика уже была — решить сейчас (поток биометрии).
        ``False`` — у фразы нет id: решать нечем, заводить как раньше."""
        if not utterance_id:
            return False
        with self._lock:
            verdict = self._early.pop(utterance_id, None)
            if verdict is None:
                _remember(self._held, utterance_id, (self._clock() + self.timeout_s, enroll))
                return True
        self._finish(utterance_id, verdict, enroll, _call)
        return True

    def on_utterance(self, utterance_id: str, text: str, echo: bool) -> None:
        """Реплика фразы (или эхо): звал робота — завести отложенный профиль на потоке биометрии."""
        if not utterance_id:
            return
        verdict = ECHO if echo else CALLED if called(text, self.wake_words) else SKIP_NOT_ADDRESSED
        with self._lock:
            held = self._held.pop(utterance_id, None)
            if held is None:
                _remember(self._early, utterance_id, verdict)
                return
        self._finish(utterance_id, verdict, held[1], self._submit)

    def expire(self) -> None:
        """Реплики нет за срок: фраза не стала репликой человека — профиль не заводится."""
        now = self._clock()
        with self._lock:
            due = [uid for uid, (deadline, _enroll) in self._held.items() if deadline <= now]
            for uid in due:
                del self._held[uid]
        for uid in due:
            self._log.info(f"🔕 [#6122] профиль без имени не завожу: реплики фразы utterance_id={uid} нет за "
                           f"{self.timeout_s:.0f}с")

    def pending(self) -> int:
        """Сколько фраз ждут реплики."""
        with self._lock:
            return len(self._held)

    def _finish(self, utterance_id: str, verdict: str, enroll: Callable[[], Any],
                call: Callable[[Callable[[], Any]], Any]) -> None:
        if verdict == CALLED:
            call(enroll)
            return
        why = "эхо речи робота" if verdict == ECHO else "голос не звал робота (нет слова вызова)"
        self._log.info(f"🔕 [#6122] профиль без имени не завожу: {why}, utterance_id={utterance_id}")


def watch(node: Any, wake_words: Sequence[str], *, submit: Callable[[Callable[[], Any]], Any]) -> AddressedVoices:
    """Подписать биометрию на реплики фраз и эхо (``rob_box_dialog_msgs/Utterance``) и таймер сроков."""
    from rob_box_dialog_msgs.msg import Utterance

    voices = AddressedVoices(wake_words, submit=submit, log=node.get_logger())
    node._addressed_voices = voices
    node.create_subscription(Utterance, echo_window.UTTERANCE_TOPIC,
                             lambda msg: voices.on_utterance(msg.utterance_id or "", msg.text or "", False), 10)
    node.create_subscription(Utterance, echo_window.ECHO_TOPIC,
                             lambda msg: voices.on_utterance(msg.utterance_id or "", msg.text or "", True), 10)
    node.create_timer(TICK_S, voices.expire)
    return voices


def install(node: Any, *, enabled: bool, submit: Callable[[Callable[[], Any]], Any]) -> Optional[AddressedVoices]:
    """Правило для ``speaker_id_node`` (параметр ``unnamed_profiles_addressed_only``): выключено — профиль любому
    незнакомому голосу, как раньше. Слова вызова — личности и ТАРС из профиля робота; профиль не читается — правило
    не включается (громко в лог), биометрия работает как раньше."""
    from rob_box_dialog.profile import ProfileError
    from rob_box_voice import robot_profile

    log = node.get_logger()
    if not enabled:
        log.info("[#6122] профиль без имени — любому незнакомому голосу (unnamed_profiles_addressed_only=false)")
        return None
    try:
        profile = robot_profile.load()
    except ProfileError as exc:
        log.error(f"[#6122] профиль робота не прочитан ({exc}) — профиль без имени любому незнакомому голосу")
        return None
    wake_words = (*profile.wake_personality, *profile.wake_operator)
    log.info(f"[#6122] профиль без имени — только голосу, который звал робота: {', '.join(wake_words)}")
    return watch(node, wake_words, submit=submit)


def defer(node: Any, utterance_id: str, enroll: Callable[[], Any]) -> bool:
    """Отложить профиль без имени до реплики фразы (:meth:`AddressedVoices.hold`); без правила — ``False``."""
    voices: Optional[AddressedVoices] = getattr(node, "_addressed_voices", None)
    return voices is not None and voices.hold(utterance_id, enroll)
