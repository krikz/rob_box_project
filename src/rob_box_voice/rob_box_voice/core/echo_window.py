"""Эхо-окно микрофона после речи робота (#989 Fix B, #4072): решает, КОГДА звучал голос фразы, а не когда она доехала.

Было два окна по 2,5 с после КАЖДОЙ реплики робота: ``audio_node`` глушил VAD (микрофон глух), ``stt_node``
выбрасывал фразу, доставленную в окне. Выступление звучит сегментами с паузой 1–2 с, поэтому:

* «Робот, хватит» в паузе между сегментами микрофон не слышал, а старт следующего сегмента сбрасывал начатую
  фразу — до STT доезжал хвост без вейка («замолчи», марафон 27.10, n805_hard_stop);
* фраза, сказанная во время реплики, доезжает до STT через ``speech_continuation`` (3 с) после последнего VAD —
  уже в окне после конца реплики — и выбрасывалась как эхо (va_marathon.log 23.10, 22:48:33 и 22:53:21: голос
  человека, speaker_id 0.89 и 0.888).

Стало: окно одно — здесь, у ``stt_node``. ``audio_node`` слышит всегда, как во время речи (barge-in #993), а
:class:`EchoWindow` по фронтам ``/audio/vad`` помнит, где звучал голос ещё не доставленной фразы: во время речи
робота (:data:`SPEECH`), в эхо-окне после её конца, пока робот молчит (:data:`GRACE`), или в тишине (:data:`FREE`).
Решение по фразе (:meth:`EchoWindow.admit`):

* голос звучал только в эхо-окне — это эхо собственного голоса или хвост реплики: фраза распознаётся, но проходит
  только ясная стоп-команда с вейком (:func:`stop_passes`, «стоп важнее»); остальное — молча, без «не расслышал»
  (петля #989);
* иначе — как раньше: software-AEC глушит фразы, пока робот говорит; hardware-AEC короткий обрывок при звучащей речи
  (< :data:`SHORT_DURING_SPEECH_S`) распознаёт, но пропускает только ясный стоп с вейком: «Робот, стоп» бывает короче
  порога, и режь мы его до STT — стоп в паузе между сегментами пропал бы (ревью #4122); щелчок и эхо до диалога не
  доходят, как и раньше. Остальное идёт дальше — перебивание через вейк решает диалог.

Эхо словами (#4145, агитация из Telegram 28.10, speech_id=46fd3b27): hardware-AEC пропускает длинную фразу во время
речи, чтобы человек мог перебить, а голос робота, который ReSpeaker не вычел, STT распознал его же словами
(«дорогие друзья слушайте и не говорите что не слышали»). Фраза легла в бэклог как реплика человека, биометрия завела
из неё профиль «Наблюдатель». Теперь журнал речи (:class:`SpeechJournal`: текст реплики — из ``SpeechRequest`` по
``speech_id``, когда звучала — из ``SpeechEvent``) даёт фразе, чей голос звучал только рядом с речью (во время неё
или в эхо-окне), реплики робота; после распознавания :meth:`Admission.echo` сверяет с ними её слова (:func:`echo_of`)
— эхо не идёт ни в бэклог, ни к модели. Голос, дошедший до тишины после эхо-окна, и вейк, которого робот не говорил,
— человек: такие фразы эхом по словам не считаются. Решение одно, его слушает и биометрия: эхо уходит в
:data:`ECHO_TOPIC`; ``speaker_id_node`` по фразе рядом с речью сразу публикует опознание (профилей оно не меняет), а
изменения профилей исполняет только по вердикту «человек» (:class:`EchoVerdicts`) — эхо профиль не заводит и не
растит.

Окно ответа (#4509, живой робот 06.11): робот поздоровался, человек ответил сразу — голос звучал только в эхо-окне, и
ответ выбрасывался как эхо. Владелец окна ответа (``dialog_node``, ``greeting_window``) шлёт событие
:data:`REPLY_WINDOW_TOPIC` — сколько секунд окно открыто. Пока оно открыто, фраза из эхо-окна не молчит, а идёт на
сверку словами (:data:`REPLY`): эхо — только если её слова повторяют речь робота; короткой фразе для этого хватает всех
её слов по порядку (:func:`echo_of`, ``strict``). Речь робота сверяется с последними репликами по одной и со склейкой
соседних (:data:`ECHO_JOIN_LINES`): эхо «Скажи, что именно сделать, и я тебя не забуду» — хвост одной реплики и
начало следующей.

Эхо или человек в окне ответа (#4509, Шифу: «на „Добрый вечер“ человек отвечает „Добрый вечер“»): слова — плохой
признак, когда человек зеркалит приветствие. Решают три признака по порядку — время, голос, слова:

1. **Время** (:func:`decide`, до распознавания). Эхо звучит, пока играет речь робота, и не позже конца её звучания плюс
   задержка тракта (:data:`ECHO_TAIL_S`). Фраза, чей голос начался позже, — человек, даже если её слова совпадают с
   речью робота (:data:`REPLY_AFTER`). Фраза, начало которой перекрывает звучание или хвост, — кандидат в эхо
   (:data:`REPLY`).
2. **Голос** (:meth:`Admission.echo`, после распознавания: раньше опознание не приходит). Кандидат, которого биометрия
   узнала по имени (``SpeakerResult`` с именем, :meth:`EchoWindow.on_speaker`), — человек. Эмбеддинга голоса TTS у
   биометрии нет: её «эхо речи робота» — вердикт ``stt_node`` (:class:`EchoVerdicts`), а не сравнение голосов. Поэтому
   голос здесь — только «узнан человек по имени»; неузнанный голос ничего не решает. Замер (Loki, 30.10–06.11): из 21
   фразы, которую биометрия получила как эхо, по имени не узнана ни одна (13 не узнаны, 5 — безымянные профили вроде
   «Попутчик», 3 — имя скрыто как спорное); всего по имени узнано 615 из 1907 фраз.
3. **Слова** — последним: кандидат, чьи слова повторяют речь робота (:func:`echo_of`, ``strict``), — эхо.

Длина окна — одна константа знания ``knowledge.IDENTITY_MIC_GRACE_S`` (дефолт параметра ``stt_node.tts_grace_s``).

Слова робота перед вейком (#5522): человек перебивает робота, микрофон слышит обоих, и STT отдаёт одну фразу — «восемь
девять робот и после каждого числа добавляй слово шаг» (акт 8 марафона, 11–12.12: шесть перебиваний счёта из шести).
Фраза с вейком, которого робот не говорил, — человек, целиком эхом она не считается; но слова до вейка — счёт самого
робота, и модель принимала их за сказанное человеком («Восемь, шаг. Девять, шаг.»). Теперь у фразы, чей голос звучал
во время речи робота, слова перед вейком сверяются с репликами журнала (:func:`echo_before_wake`): идут в реплике
подряд — это речь робота, в диалог фраза уходит с вейка. Слова человека перед вейком («Подожди, робот, …») и команда
Tier-1 («Тише, робот, пожалуйста») остаются: первые не совпадут с речью робота, вторую узнаёт грамматика диалога.

Эхо начала реплики (#6418, живой робот 19.12): робот сказал «Сочиняю песню — будет через пару минут…», и через
0,6 с ReSpeaker отдал фразу, которую STT распознал как «сочиняю песню», — она легла в бэклог репликой человека, а
биометрия отнесла её к профилю без имени. Двух слов для сверки :func:`echo_of` мало (:data:`ECHO_MIN_WORDS`), но это
первые слова реплики, поверх которой звучал голос: такую фразу снимает :func:`opening_of`.

Голос после хвоста эха (#6111, живой робот 17.12): «ну поменяй себе вайб гипножабы робот» и ответ «без тебя плохо
спалось» на «…Как спалось?» начались через 1,5 и 2,1 с после конца речи робота, ReSpeaker отметил их короткими
всплесками VAD внутри эхо-окна — и фраза молча ушла как эхо. Признак времени (:data:`ECHO_TAIL_S`) верен и без окна
ответа: эхо не начинается позже конца звучания речи робота и задержки тракта. Поэтому фраза, чей голос звучал только в
эхо-окне, но начался не раньше хвоста эха (:func:`_after_tail`), — человек: идёт как фраза рядом с речью (:data:`PASS`),
её слова сверяются с журналом речи (:func:`echo_of`). Замер по Loki (10–17.12): из 15 фраз, выброшенных эхо-окном,
11 начались позже хвоста — ответы и вейк владельца, разговор рядом, чужое устройство, пустые; эхо словами среди них одно
(«ха ха ха ха» — дубль фразы оператора, 4 из 4 слов) — его и снимет сверка слов. Начатая раньше хвоста — как было
(:data:`STOP_ONLY`).

Вейк в хвосте эха (#6557, живой робот на Lyrical 20.12): владелец спросил «робот, а как ты узнала, что меня Дэнчик
зовут…» через 0,476 с после конца реплики робота «Ты Денчик! …» — голос начался в хвосте эха, фраза ушла в
:data:`STOP_ONLY` и молча пропала: не стоп. Слова «робот» в реплике не было, а эхо не приносит слова, которого робот
не говорил, — то же правило, что у :func:`echo_of` (ревью #4161) и :func:`echo_before_wake` (#5522). Поэтому фраза
:data:`STOP_ONLY` с вейком, которого нет ни в одной звучавшей рядом реплике (:func:`unsaid_wake`), — человек: идёт
дальше, её слова сверяет :meth:`Admission.echo`. Текст реплики журналу неизвестен или реплик нет — что говорил робот,
не знаем: только стоп, как было. Короткий обрывок при звучащей речи (:data:`SHORT_STOP_ONLY`) — без изменений.

Эхо с ошибками распознавания (#6770, живой робот 21.12): робот сказал «Джойстик подключен по СБАС», STT распознал своё
же эхо как «джойстик подключен гос бас» — целых слов совпало два из четырёх, и фраза легла в бэклог репликой человека;
18.12 «Денчик! Доброе утро.» вернулось как «деньчик доброе утро», окно ответа приняло его, и робот ответил сам себе.
Слова STT в эхе рвёт и путает, а буквы почти те же. Поэтому после сверки словами фраза сверяется буквами
(:func:`letter_edits`): из :data:`ECHO_LETTER_WORDS` слов и :data:`ECHO_LETTERS_MIN` букв и длиннее, после не больше
доли :data:`ECHO_LETTER_EDITS` правок букв ставшая куском реплики, — эхо. Правило вейка то же, что у слов.
"""

from __future__ import annotations

import functools
import threading
import time
from dataclasses import dataclass, replace
from typing import AbstractSet, Any, Callable, Dict, FrozenSet, Optional, Sequence, Set, Tuple

from rob_box_core import speech_client
from rob_box_dialog import grammar
from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import Session
from rob_box_dialog.words import STOP_CLEAR, has_wake_word, name_tokens, stop_verdict, words_in_order

#: Где звучал голос: во время речи робота, в эхо-окне после её конца (робот молчит), в тишине.
SPEECH, GRACE, FREE = "speech", "grace", "free"

#: Вердикты :meth:`EchoWindow.admit`.
PASS = "pass"
#: Голос звучал только в эхо-окне после речи робота и начался в хвосте эха (:data:`ECHO_TAIL_S`) или неизвестно когда:
#: проходит только ясный стоп с вейком. Начатый позже хвоста — человек (#6111, :func:`_after_tail`).
STOP_ONLY = "stop_only"
#: Окно ответа открыто (#4509), голос фразы звучал рядом с речью робота и начался не позже хвоста эха
#: (:data:`ECHO_TAIL_S`) — кандидат в эхо: решают голос (узнан человек по имени — не эхо) и слова (строгая сверка).
REPLY = "reply_window"
#: Окно ответа открыто, голос фразы начался после конца речи робота позже хвоста эха — человек, слова не сверяются.
REPLY_AFTER = "reply_after_echo"
SHORT_STOP_ONLY = "short_stop_only"  # короткая фраза при звучащей речи (hardware-AEC)
DROP_SPEAKING = "drop_speaking"
#: Вердикты, после которых фраза идёт дальше только как ясный стоп с вейком (``Admission.keeps``).
STOP_ONLY_VERDICTS = (STOP_ONLY, SHORT_STOP_ONLY)

#: Короче этого фраза при звучащей речи робота — эхо/щелчок (hardware-AEC, #989).
SHORT_DURING_SPEECH_S = 0.8
#: Хвост эха (#4509): позже этого после конца звучания речи робота (``SpeechEvent`` finished/cancelled) эхо не
#: начинается. Замер по Loki (``voice-assistant`` на Sound Pi, 30.10 22:46 – 06.11 16:18 UTC: 1776 реплик робота, 1908
#: фраз ReSpeaker с фронтом VAD): все 11 фраз-эхо со словами робота (10 поймал #4145, 11-я — склейка #4509 в 16:14:06)
#: начались во время речи робота, через 0,25–3,98 с после ``started``; после конца речи — ни одной. Задержка тракта
#: (вывод PortAudio, комната, VAD ReSpeaker) от ``started`` до фронта VAD эха — не больше 0,25 с (минимум из 11). Конец
#: речи публикуется, когда PortAudio доиграл буфер (``audio_playback_manager.play_stream``, ``finished_callback``), а
#: pre-roll ``audio_node`` чистится на этом фронте: в фразу, начатую позже, речь робота не попадает. Отсюда 0,25 с
#: задержки тракта + 0,25 с запаса. Люди отвечали и раньше (через 0,18 и 0,28 с — «Добрый вечер, нет, не забыл про
#: тебя», «добрый вечер робот как дела», 06.11): такие фразы остаются кандидатами, их решают голос и слова. Пять фраз с
#: фронтом через 0,01–0,68 с после конца распознались пустыми — они молчат и так (``stt_node._handle_rejected_text``).
ECHO_TAIL_S = 0.5
#: Длинную речь audio_node режет на куски и шлёт их подряд (#3762): кусок без своих фронтов VAD берёт места
#: предыдущего куска той же фразы, если доехал не позже этого.
CHUNK_GAP_S = 1.0

#: Эхо словами (#4145): фраза повторяет звучавшую реплику робота, если не меньше стольких её слов идут в реплике по
#: порядку (:func:`~rob_box_dialog.words.words_in_order`) и это не меньше доли :data:`ECHO_WORD_SHARE` слов фразы.
#: Фраза короче — как раньше: пара слов человека («да, давай») совпасть с длинной речью робота может случайно.
ECHO_MIN_WORDS = 3
#: Доля слов фразы, совпавших с репликой робота: запас на ошибки STT в эхе (7 из 9 слов — эхо).
ECHO_WORD_SHARE = 0.6
#: Эхо начала реплики (#6418): в начале реплики аппаратное подавление эха ещё не сошлось, и её первые слова ReSpeaker
#: отдаёт короткой фразой. Фраза ровно из стольких слов, чей голос звучал поверх речи робота, — эхо, если это первые
#: слова реплики. Замер по Loki (15–19.12.2026: 821 реплика робота, 2373 принятые фразы): из 7 принятых фраз в одно-два
#: слова, чьи слова идут в реплике подряд, 6 — её начало (пять двухсловных и «добрый»), седьмая — ответ человека «да»
#: из середины реплики. Одно слово не трогаем: совпасть с первым словом реплики человек может запросто. Кроме реплики
#: из одного слова целиком (#6770): «Осторожно!» сторожа зоны 21.12 звучало 6 раз, 4 раза его эхо («осторожно»,
#: «осторожная») ушло в бэклог репликой человека.
ECHO_OPENING_WORDS = 2
#: Реплика из одного слова сверяется, только если в слове столько букв и больше: «да» и «нет» человек скажет
#: поверх такого же короткого ответа робота запросто.
ECHO_SINGLE_WORD_LETTERS = 4
#: Эхо буквами (#6770): фраза — эхо, если после правок букв (вставка, удаление, замена) не больше этой доли её букв она
#: становится куском реплики робота (:func:`letter_edits`). Замер по Loki (``voice-assistant``, 14–21.12.2026, всё, что
#: хранит Loki: 1904 принятые фразы, 135 рядом с речью робота): эхо с ошибками STT — 4–24 % правок («джойстик подключен
#: гос бас» на «Джойстик подключен по СБАС» — 1 правка на 23 буквы, «деньчик доброе утро» — 1 на 17, «Яндекс
#: распознавание речи не отличает» на «yandex (распознавание речи) не отвечает» — 8 на 33); фразы людей рядом с речью
#: — от 36 % правок и больше («робот а ты за кого себя держишь» — 9 на 25, без вейка «выключи оранжевый клип» — 8 на
#: 20).
ECHO_LETTER_EDITS = 0.25
#: Сверка буквами — только для фраз не короче стольких букв и слов (столько же слов, сколько у сверки словами):
#: пару слов человека («друзья, слышали?» на «Дорогие друзья! Слушайте… не слышали!», #4145) буквы совпадут с речью
#: робота запросто, а начало реплики в два слова снимает :func:`opening_of`.
ECHO_LETTERS_MIN = 12
ECHO_LETTER_WORDS = ECHO_MIN_WORDS
#: Склейка (#4509): эхо бывает хвостом одной реплики робота и началом следующей, поэтому фраза сверяется ещё и со
#: склейкой подряд идущих реплик, звучавших рядом с ней (окно по времени даёт журнал), — не больше стольких.
ECHO_JOIN_LINES = 3
#: Сколько последних реплик робота помнит журнал речи.
JOURNAL_SIZE = 32
#: Сколько последних голосов, узнанных по имени, помнит эхо-окно: опознание приходит раньше распознавания (#4509).
VOICES_KEPT = 64
#: Изменения профилей по фразе рядом с речью робота ждут вердикта ``stt_node`` не дольше (распознавание с повтором и
#: запасным Vosk). Не дождались — фраза не стала репликой человека (пустой или короткий текст STT, распознавание
#: зависло): профили не меняются. Результат опознания такой фразы уходит сразу, его срок не держит.
VERDICT_TIMEOUT_S = 20.0
#: Окно «рядом с речью» у биометрии шире, чем у ``stt_node``: то же PCM ноды получают с разницей в миллисекунды.
VERDICT_SLACK_S = 1.0
#: Сколько фраз рядом с речью помнит биометрия: вердикт мог прийти раньше эмбеддинга (холодный энкодер считает до
#: ~50 с, #2885), а эмбеддинг — позже срока; старейшие сверх этого забываются.
VERDICTS_KEPT = 64
#: Как часто биометрия снимает просроченное ожидание вердикта.
VERDICT_TICK_S = 1.0
#: Итог фразы рядом с речью робота у биометрии: реплика человека (профили меняются как раньше), эхо, вердикта нет.
HUMAN, ECHO, NO_VERDICT = "human", "echo", "no_verdict"

#: ``SpeakerResult.EVENT_MATCH`` — результат биометрии, а не ответ на служебную команду.
_EVENT_MATCH = 0

VAD_TOPIC = "/audio/vad"
#: Событие владельца окна ответа (``dialog_node``: окно ответа на приветствие, #4509): ``std_msgs/Float32`` — сколько
#: секунд окно ещё открыто, ``0`` — закрыто.
REPLY_WINDOW_TOPIC = "/dialog/reply_window"
#: Результат биометрии (``SpeakerResult``, владелец ``speaker_id_node``): голос фразы узнан по имени — человек (#4509).
SPEAKER_RESULT_TOPIC = "/voice/speaker/result"
#: Фраза ReSpeaker, признанная эхом речи робота (``Utterance``): её слушает биометрия (#4145).
ECHO_TOPIC = "/voice/stt/echo"
#: Фраза человека, ушедшая в диалог: для биометрии — вердикт «не эхо».
UTTERANCE_TOPIC = "/voice/stt/utterance"
_QOS_DEPTH = 10
#: Строки лога фронта речи робота: software-AEC глушит распознавание, hardware — XVF-3000 фильтрует эхо.
_SOFTWARE_EDGE_LOG = {
    True: "🔇 [software AEC] Робот говорит - распознавание отключено",
    False: "🎙️ [software AEC] Робот замолчал - распознавание включено",
}
_HARDWARE_EDGE_LOG = {
    True: "🎤 [hardware AEC] Робот говорит - XVF-3000 фильтрует эхо",
    False: "🎙️ [hardware AEC] Робот замолчал — эхо-окно {grace_s}с",
}


def stop_passes(text: str, wake_words: Sequence[str]) -> bool:
    """Фраза из эхо-окна проходит, только если это ясная стоп-команда с вейком.

    Правило то же, по которому диалог рвёт речь по ``/dialog/interrupt_request``: вейк (``has_wake_word``) и
    ``stop_verdict == clear`` — «Робот, хватит», «Робот, всё, хватит, замолчи». Эхо собственной речи без вейка
    и стоп-слова первым словом команды не проходит."""
    return has_wake_word(text, wake_words) and stop_verdict(text, wake_words) == STOP_CLEAR


def unsaid_wake(text: str, spoken: Sequence[Spoken], wake_words: Sequence[str]) -> bool:
    """Во фразе вейк, которого робот не говорил ни в одной реплике, звучавшей рядом (``spoken``, #6557): эхо такого
    слова не приносит — фразу сказал человек. Реплик нет или текст хоть одной журналу неизвестен (запроса не видел) —
    что говорил робот, не знаем: ``False``."""
    if not (wake_words and spoken and has_wake_word(text, wake_words)):
        return False
    return all(said.text and not has_wake_word(said.text, wake_words) for said in spoken)


@dataclass(frozen=True)
class Spoken:
    """Реплика робота из журнала речи: ``speech_id`` и её текст (``""`` — запроса журнал не видел)."""

    speech_id: str
    text: str


@dataclass(frozen=True)
class Echo:
    """Фраза — эхо собственной речи робота: дальше не идёт; ``note`` — строка лога, ``speech_id`` — чья речь
    (``""`` — голос звучал только в эхо-окне, #4072)."""

    note: str
    speech_id: str = ""


def _lines(spoken: Sequence[Spoken]) -> Tuple[Spoken, ...]:
    """С чем сверять фразу: каждая реплика робота и склейки подряд идущих (до :data:`ECHO_JOIN_LINES`, #4509)."""
    said = tuple(s for s in spoken if s.text)
    joined = tuple(
        Spoken("+".join(s.speech_id for s in said[i:j]), " ".join(s.text for s in said[i:j]))
        for i in range(len(said))
        for j in range(i + 2, min(i + ECHO_JOIN_LINES, len(said)) + 1)
    )
    return tuple(spoken) + joined


def _repeats(same: int, total: int, strict: bool) -> bool:
    """Слов совпало достаточно для эха: :data:`ECHO_MIN_WORDS` и доля :data:`ECHO_WORD_SHARE`; ``strict`` (окно
    ответа, #4509) — ещё и короткая фраза, все слова которой идут в речи робота по порядку."""
    if same >= ECHO_MIN_WORDS and same >= ECHO_WORD_SHARE * total:
        return True
    return strict and 0 < total == same


def _letters(text: str) -> str:
    """Буквы фразы подряд, без пробелов, цифр и знаков: нормализация слов та же (:func:`name_tokens`: нижний регистр,
    ё → е). Эхо STT рвёт и склеивает слова («джой стик», «гос бас» вместо «по сбас»), буквы при этом почти те же."""
    return "".join(ch for ch in "".join(name_tokens(text)) if ch.isalpha())


def substring_edits(needle: str, hay: str, limit: int) -> int:
    """Наименьшее число правок букв (вставка, удаление, замена), после которых ``needle`` — кусок ``hay`` (Селлерс, 1980).

    Больше ``limit`` не считаем: ответ ``limit + 1`` значит «больше ``limit``». Строки таблицы ниже последней, где правок
    не больше ``limit``, не пересчитываются (отсечка Укконена) — на реплике в сотни букв это в разы быстрее."""
    size, over = len(needle), limit + 1
    column = [min(row, over) for row in range(size + 1)]
    best = column[size]
    active = min(limit, size)  # последняя строка с правками не больше limit
    for ch in hay:
        diagonal, column[0] = column[0], 0
        bottom = min(size, active + 1)
        for row in range(1, bottom + 1):
            value = min(diagonal + (needle[row - 1] != ch), column[row] + 1, column[row - 1] + 1, over)
            diagonal, column[row] = column[row], value
        while bottom < size and column[bottom] < over:  # строка ниже отсечки тоже могла уложиться в limit
            bottom += 1
            column[bottom] = min(column[bottom] + 1, column[bottom - 1] + 1, over)
        active = bottom
        while active > 0 and column[active] >= over:
            active -= 1
        if bottom == size:
            best = min(best, column[size])
    return min(best, over)


def letter_edits(text: str, said: str) -> Optional[int]:
    """Сколько правок букв делают фразу ``text`` куском реплики ``said`` (#6770); ``None`` — фраза короче
    :data:`ECHO_LETTERS_MIN` букв или :data:`ECHO_LETTER_WORDS` слов либо правок больше доли :data:`ECHO_LETTER_EDITS`
    её букв: по буквам не эхо."""
    heard = _letters(text)
    if len(heard) < ECHO_LETTERS_MIN or len(name_tokens(text)) < ECHO_LETTER_WORDS:
        return None
    limit = int(ECHO_LETTER_EDITS * len(heard))
    edits = substring_edits(heard, _letters(said), limit)
    return edits if edits <= limit else None


def echo_of(
    text: str,
    spoken: Sequence[Spoken],
    wake_words: Sequence[str] = (),
    strict: bool = False,
) -> Optional[Echo]:
    """Реплика робота, чьи слова фраза в основном повторяет (#4145); ``None`` — не эхо, фраза идёт как раньше.

    Эхо — не меньше :data:`ECHO_MIN_WORDS` слов фразы идут в реплике по порядку и это не меньше
    :data:`ECHO_WORD_SHARE` её слов; нормализация слов одна — :mod:`rob_box_dialog.words`. Вейк во фразе, которого
    нет в реплике робота, — голос человека, не эхо: с такой репликой фраза не сверяется (ревью #4161: «робот а ты
    что» во время длинной речи совпадала служебными словами 3 из 4). Реплика — и склейка соседних реплик
    (:func:`_lines`, #4509). ``strict`` — фраза из эхо-окна при открытом окне ответа: эхо и короткая фраза, целиком
    повторяющая речь робота («добрый вечер» после «…Добрый вечер.»).

    Слова не совпали — фраза сверяется с той же репликой буквами (:func:`letter_edits`, #6770): эхо, которое STT
    распознал с ошибками («джойстик подключен гос бас» на «Джойстик подключен по СБАС»).
    """
    total = len(name_tokens(text))
    woken = bool(wake_words) and has_wake_word(text, wake_words)
    for said in _lines(spoken):
        if woken and not has_wake_word(said.text, wake_words):
            continue
        same = words_in_order(text, said.text)
        if _repeats(same, total, strict):
            return Echo(
                f"🔁 [echo] фраза совпадает с речью робота speech_id={said.speech_id} — не беру "
                f"(слов {same}/{total}: {text!r})",
                said.speech_id,
            )
        edits = letter_edits(text, said.text)
        if edits is not None:
            return Echo(
                f"🔁 [echo] фраза совпадает с речью робота буквами (#6770) speech_id={said.speech_id} — не беру "
                f"(правок букв {edits}/{len(_letters(text))}: {text!r}, робот: {said.text!r})",
                said.speech_id,
            )
    return None


def opening_of(text: str, over: Sequence[Spoken]) -> Optional[Echo]:
    """Эхо начала реплики (#6418): фраза из :data:`ECHO_OPENING_WORDS` слов — первые слова реплики робота, поверх
    которой звучал её голос (``over``). Или эхо реплики из одного слова целиком (#6770, «Осторожно!» сторожа зоны):
    фраза из одного слова — то же слово с точностью до :data:`ECHO_LETTER_EDITS` правок букв. ``None`` — не оно: фраза
    идёт как раньше."""
    said = tuple(name_tokens(text))
    for line in over:
        words = tuple(name_tokens(line.text))
        if len(said) == ECHO_OPENING_WORDS and words[: len(said)] == said:
            return Echo(
                f"🔁 [echo] фраза — первые слова речи робота speech_id={line.speech_id} — не беру ({text!r})",
                line.speech_id,
            )
        if _same_single_word(said, words):
            return Echo(
                f"🔁 [echo] фраза — вся реплика робота из одного слова (#6770) speech_id={line.speech_id} — не беру "
                f"({text!r}, робот: {line.text!r})",
                line.speech_id,
            )
    return None


def _same_single_word(said: Sequence[str], words: Sequence[str]) -> bool:
    """Фраза и реплика — по одному слову, и это одно слово с ошибкой STT не больше доли :data:`ECHO_LETTER_EDITS` букв
    («осторожная» на «Осторожно!» — 2 правки на 10 букв)."""
    if len(said) != 1 or len(words) != 1:
        return False
    heard, line = _letters(said[0]), _letters(words[0])
    limit = int(ECHO_LETTER_EDITS * len(heard))
    if len(heard) < ECHO_SINGLE_WORD_LETTERS or len(line) > len(heard) + limit:
        return False
    return substring_edits(heard, line, limit) <= limit


@dataclass(frozen=True)
class WakeCut:
    """Фраза для диалога (#5522): ``text`` — что уходит дальше; ``cut`` — срезанные слова робота перед вейком
    (``""`` — срезать нечего, ``text`` — фраза как распознана); ``speech_id`` — чью речь они повторяют."""

    text: str
    cut: str = ""
    speech_id: str = ""


def _squeezed(words: Sequence[str]) -> Tuple[str, ...]:
    """Слова без повторов подряд: эхо STT удваивает («девять десять десять» — счёт «Девять. Десять.»)."""
    return tuple(word for i, word in enumerate(words) if i == 0 or word != words[i - 1])


def _run_in(needle: Sequence[str], hay: Sequence[str]) -> bool:
    """Слова ``needle`` идут в ``hay`` подряд."""
    size = len(needle)
    return any(tuple(hay[i : i + size]) == tuple(needle) for i in range(len(hay) - size + 1))


@functools.lru_cache(maxsize=4)
def _blank_snapshot(wake_words: Tuple[str, ...]) -> Any:
    """Снимок пустой сессии Личности с вейками робота: грамматике Tier-1 нужен снимок, а хода у ``stt_node`` нет."""
    # owners=() явно (ADR-0167 Ш1в): эта сессия тулы не режет и не зовёт, ей нужен только снимок для грамматики
    return Session("personality", wake_words=wake_words, owners=()).snapshot


def tier1_command(text: str, wake_words: Sequence[str]) -> bool:
    """Узнаёт ли в ``text`` команду грамматика Tier-1 диалога (``grammar.match``: стоп, громкость, голос, …).

    Сессия пустая: правила, которым нужно состояние хода (ответ «да»/«нет» в окне вопроса), здесь молчат — во время
    речи робота таких окон нет."""
    return grammar.match(text, _blank_snapshot(tuple(wake_words))) is not None


def echo_before_wake(
    text: str,
    spoken: Sequence[Spoken],
    wake_words: Sequence[str],
    is_command: Optional[Callable[[str], bool]] = None,
) -> WakeCut:
    """Фраза без слов робота перед вейком (#5522).

    Слова до первого вейка срезаются, только если всё сразу:

    * вейк — отдельное слово не в начале и не в конце фразы: после него есть слова человека («хватит, робот» —
      команда перед вейком, её не трогаем);
    * слова до вейка (повторы подряд — одним словом) идут подряд в реплике робота из ``spoken`` или в склейке
      соседних реплик (:func:`_lines`): слово человека, которого робот не говорил, оставляет фразу целой;
    * ни слова до вейка, ни фраза целиком — не команда Tier-1 (``is_command``, по умолчанию
      :func:`tier1_command`): «Тише, робот, пожалуйста» остаётся командой, даже если робот в эту секунду сказал
      «тише». Спорный стоп из-за эха («четыре недели робот хватит читать») — тоже команда: его разбирает диалог по
      словам после вейка (``Addressed.command``), как раньше.
    """
    tokens = (text or "").split()
    at = next((i for i, token in enumerate(tokens) if wake_words and has_wake_word(token, wake_words)), None)
    if at is None or at == 0 or at == len(tokens) - 1:
        return WakeCut(text)
    before = " ".join(tokens[:at])
    said = _squeezed(name_tokens(before))
    line = next((s for s in _lines(spoken) if said and _run_in(said, _squeezed(name_tokens(s.text)))), None)
    if line is None:
        return WakeCut(text)
    command = is_command if is_command is not None else functools.partial(tier1_command, wake_words=wake_words)
    if command(before) or command(text):
        return WakeCut(text)
    return WakeCut(" ".join(tokens[at:]), before, line.speech_id)


def remember(table: Dict[str, Any], key: str, value: Any, size: int) -> None:
    """Записать ``key`` последним; старейшие записи сверх ``size`` забыть."""
    table.pop(key, None)
    table[key] = value
    while len(table) > size:
        table.pop(next(iter(table)))


class SpeechJournal:
    """Журнал речи робота (#4145): текст реплики — из ``SpeechRequest`` по ``speech_id``, когда она звучала — из
    ``SpeechEvent`` (``started`` … ``finished|cancelled|rejected``). Фронт «звучит / замолчал» отдаёт тот же
    :class:`~rob_box_core.speech_client.SpeakingWatch`, что у всех эхо-гейтов микрофона.

    ``plain`` — текст реплики без SSML (``speech_owner.plain_text`` у ``stt_node``)."""

    def __init__(
        self,
        grace_s: float,
        clock: Callable[[], float] = time.monotonic,
        plain: Callable[[str], str] = str,
        size: int = JOURNAL_SIZE,
    ) -> None:
        self.grace_s = float(grace_s)
        self._clock, self._plain, self._size = clock, plain, size
        self._texts: Dict[str, str] = {}
        self._spans: Dict[str, Tuple[float, float]] = {}
        self._speaking = speech_client.SpeakingWatch(speech_client.ANY_AGENT, clock)

    def on_request(self, msg: Any) -> None:
        """``SpeechRequest``: запомнить текст реплики (прогрев кэша ``commit=false`` — не речь)."""
        if getattr(msg, "commit", True):
            remember(
                self._texts,
                str(msg.speech_id or ""),
                self._plain(str(msg.text or "")),
                self._size,
            )

    def on_event(self, event: Any) -> Optional[bool]:
        """``SpeechEvent``: отметить начало/конец звучания реплики; вернуть фронт «звучит» (``None`` — фронта нет)."""
        sid, now = str(getattr(event, "speech_id", "") or ""), self._clock()
        if int(getattr(event, "kind", -1)) == speech_client.KIND_STARTED:
            remember(self._spans, sid, (now, float("inf")), self._size)
        elif speech_client.is_speech_end(event) and sid in self._spans:
            self._spans[sid] = (self._spans[sid][0], now)
        return self._speaking.on_event(event)

    def sounded(self, seconds: float) -> Tuple[Spoken, ...]:
        """Реплики, звучавшие за последние ``seconds`` или кончившиеся в эхо-окне перед ними, по порядку начала.
        Реплика без события конца дольше ``SPEAKING_STALE_S`` — отзвучала (событие потерялось).
        """
        since = self._clock() - float(seconds) - self.grace_s
        return tuple(
            Spoken(sid, self._texts.get(sid, ""))
            for sid, (start, end) in self._spans.items()
            if min(end, start + speech_client.SPEAKING_STALE_S) >= since
        )


@dataclass(frozen=True)
class Admission:
    """Решение по доставленной фразе ReSpeaker: ``verdict`` и строка лога ``note`` (``""`` — молча); ``spoken`` —
    реплики робота, звучавшие рядом с фразой: с ними после распознавания сверяются её слова (#4145).
    ``heard`` — где звучал голос (``SPEECH`` / ``GRACE`` / ``FREE``); пусто — места неизвестны (шлем, ``OPEN``).
    ``over`` — реплики робота, поверх которых звучал голос фразы (``SPEECH`` в ``heard``), дошёл он потом до тишины
    или нет: с ними сверяются только слова перед вейком (#5522, :meth:`for_dialog`).
    """

    verdict: str
    note: str = ""
    spoken: Tuple[Spoken, ...] = ()
    heard: FrozenSet[str] = frozenset()
    over: Tuple[Spoken, ...] = ()

    @property
    def dropped(self) -> bool:
        """Фраза отброшена до распознавания."""
        return self.verdict == DROP_SPEAKING

    def keeps(self, text: Optional[str], wake_words: Sequence[str]) -> bool:
        """После распознавания (и на каждом промежуточном результате STT): фраза идёт дальше? Из эхо-окна и короткая при
        звучащей речи — только ясный стоп с вейком; из эхо-окна ещё фраза с вейком, которого робот в звучавших рядом
        репликах не говорил (:func:`unsaid_wake`, #6557). Пока фраза не пропущена, диалог о ней не знает: ни
        результата, ни ``/dialog/interrupt_request`` (``stt_node._offer_interrupt``)."""
        if self.verdict not in STOP_ONLY_VERDICTS or stop_passes(text or "", wake_words):
            return True
        return self.verdict == STOP_ONLY and unsaid_wake(text or "", self.spoken, wake_words)

    def echo_note(self, text: Optional[str], duration_s: float) -> str:
        """Строка лога отброшенной после распознавания фразы: эхо-окно или короткий обрывок при речи робота."""
        if self.verdict == SHORT_STOP_ONLY:
            return (
                f"🔇 [hardware AEC] Короткая фраза {duration_s:.2f}с {text or ''!r} во время TTS и не стоп с вейком — "
                "молчу (эхо или щелчок)"
            )
        return (
            f"🔇 [issue 989/#4072] Эхо-окно: фраза {duration_s:.2f}с {text or ''!r} звучала только после речи "
            "робота, не стоп с вейком и без вейка, которого робот не говорил (#6557), — молчу (эхо собственного голоса)"
        )

    def echo(
        self,
        text: Optional[str],
        wake_words: Sequence[str],
        duration_s: float,
        human_voice: bool = False,
    ) -> Optional[Echo]:
        """Итог по распознанной фразе: эхо ли она собственной речи робота; ``None`` — идёт дальше, как раньше.

        * не прошла :meth:`keeps` (голос только в эхо-окне, #4072, или короткий обрывок при речи, ревью #4122) — эхо;
          из эхо-окна проходит и фраза с вейком, которого робот рядом не говорил (#6557), — дальше её сверяют слова;
        * ясный стоп с вейком (:func:`stop_passes`) идёт всегда — «стоп важнее»;
        * слова фразы в основном повторяют реплику робота, звучавшую рядом с ней (:func:`echo_of`, #4145), или её
          буквы с ошибками STT (:func:`letter_edits`, #6770) — эхо;
          фраза человека, не совпадающая со словами робота, и фраза с вейком, которого робот не говорил, идут как
          раньше (бэклог, перебивание);
        * окно ответа (#4509): фраза, начатая после хвоста эха (:data:`REPLY_AFTER`), — человек; кандидат в эхо
          (:data:`REPLY`), чей голос биометрия узнала по имени (``human_voice``), — человек; иначе слова сверяются
          строго;
        * два слова поверх речи робота, с которых начинается его реплика (:func:`opening_of`, #6418), — эхо, если
          биометрия не узнала в голосе человека по имени.

        Промежуточным результатам STT хватает :meth:`keeps`: по partial с вейком диалог рвёт речь, только если это
        ясный стоп, а он проходит и здесь.
        """
        text = text or ""
        if not self.keeps(text, wake_words):
            return Echo(self.echo_note(text, duration_s))
        if stop_passes(text, wake_words) or self.verdict == REPLY_AFTER:
            return None
        if self.verdict == REPLY and human_voice:
            return None
        found = echo_of(text, self.spoken, wake_words, strict=self.verdict == REPLY)
        if found is None and not human_voice:
            return opening_of(text, self.over)
        return found

    def for_dialog(
        self,
        text: Optional[str],
        wake_words: Sequence[str],
        is_command: Optional[Callable[[str], bool]] = None,
    ) -> WakeCut:
        """Фраза человека, как она уходит в диалог (#5522): слова робота перед вейком срезаны
        (:func:`echo_before_wake`). Голос не звучал поверх речи робота (``over`` пуст) — фраза как распознана."""
        return echo_before_wake(text or "", self.over, wake_words, is_command)


def _no_echo_sink(utterance_id: str, text: str) -> None:
    """Эхо-окно без ROS (тесты): вердикт «эхо» никому не публикуется."""


class EchoWindow:
    """Речь робота и эхо-окно после неё для одного микрофона; что звучало в окне, решает :meth:`admit`.

    Фронты речи — ``SpeechEvent`` через журнал речи (:class:`SpeechJournal`: реплика любого агента), фронты голоса —
    ``/audio/vad``. Всплеск VAD отмечает место на подъёме и на спаде, фронт речи робота посреди всплеска — тоже.
    Фраза доезжает после ``speech_continuation`` тишины, поэтому её всплески к доставке закрыты; открытый
    всплеск — уже следующая фраза, он остаётся ей. ``publish_echo(utterance_id, text)`` — фраза признана эхом
    (:data:`ECHO_TOPIC` у :func:`watch`).
    """

    def __init__(
        self,
        grace_s: float,
        aec_mode: str = "hardware",
        clock: Callable[[], float] = time.monotonic,
        publish_echo: Callable[[str, str], None] = _no_echo_sink,
        plain: Callable[[str], str] = str,
    ) -> None:
        self.grace_s = float(grace_s)
        self.aec_mode = aec_mode
        self.speaking = False
        self.ended_at = float("-inf")
        self.journal = SpeechJournal(self.grace_s, clock, plain)
        self.publish_echo = publish_echo
        self._clock = clock
        self._open: Optional[Set[str]] = None
        self._closed: Set[str] = set()
        self._began: Optional[float] = None
        self._last: Tuple[float, FrozenSet[str], Optional[float]] = (float("-inf"), frozenset(), None)
        self._reply_until = float("-inf")
        self._called_at = float("-inf")
        self._voices: Dict[str, bool] = {}

    def on_reply_window(self, seconds: float) -> None:
        """Событие владельца окна ответа (:data:`REPLY_WINDOW_TOPIC`): окно открыто ещё ``seconds`` (``0`` — закрыто)."""
        self._reply_until = self._clock() + max(0.0, float(seconds))

    def reply_open(self) -> bool:
        """Открыто ли окно ответа (#4509): фраза из эхо-окна тогда сверяется словами, а не молчит."""
        return self._clock() < self._reply_until

    def on_heard(self, text: str, wake_words: Sequence[str]) -> None:
        """Фраза с микрофона принята: позвали по имени — разговор идёт, хотя сам робот ещё молчит."""
        if has_wake_word(text, wake_words):
            self._called_at = self._clock()

    def quiet_s(self) -> float:
        """Сколько секунд назад кончился разговор — слова робота или зов: ``0`` — робот говорит сейчас."""
        return 0.0 if self.speaking else self._clock() - max(self.ended_at, self._called_at)

    def on_speaker(self, msg: Any) -> None:
        """``SpeakerResult`` биометрии (:data:`SPEAKER_RESULT_TOPIC`): фраза, чей голос узнан по имени, — голос человека
        (#4509). Кличка безымянного профиля не в счёт: «Наблюдатель» вырос из эха (#4145)."""
        utterance_id = str(getattr(msg, "utterance_id", "") or "")
        named = bool(getattr(msg, "is_known", False)) and bool(str(getattr(msg, "name", "") or ""))
        if named and utterance_id and int(getattr(msg, "event", 0) or 0) == _EVENT_MATCH:
            remember(self._voices, utterance_id, True, VOICES_KEPT)

    def human_voice(self, utterance_id: str) -> bool:
        """Голос фразы биометрия узнала по имени (опознание пришло до вердикта); иначе голос ничего не решает."""
        return bool(utterance_id) and self._voices.get(utterance_id, False)

    def where(self) -> str:
        """Где мы сейчас: говорит робот, эхо-окно после его речи или тишина.

        ``ended_at`` до первой речи — ``-inf``, поэтому «робот ещё не говорил» тоже ``FREE``, не эхо.
        """
        if self.speaking:
            return SPEECH
        return GRACE if self._clock() - self.ended_at < self.grace_s else FREE

    def on_speech(self, speaking: bool) -> None:
        """Фронт речи робота: конец открывает эхо-окно; всплеск голоса, идущий через фронт, отмечает новое место."""
        if not speaking:
            self.ended_at = self._clock()
        self.speaking = bool(speaking)
        if self._open is not None:
            self._open.add(self.where())

    def on_vad(self, active: bool) -> None:
        """Фронт ``/audio/vad``: подъём открывает всплеск, спад закрывает его (с местом конца)."""
        if active and self._open is None:
            self._open = {self.where()}
            if not self._closed and self._began is None:
                # начало голоса фразы: через сколько секунд после конца речи робота (-inf — робот ещё говорит)
                self._began = float("-inf") if self.speaking else self._clock() - self.ended_at
        elif not active and self._open is not None:
            self._closed |= self._open | {self.where()}
            self._open = None

    def on_far(self, began: float, ended: float) -> None:
        """Следующую фразу заметила не плата, а ухо (``core/far_calls.py``), всплесков VAD у неё нет: звучала от ``began`` до ``ended``,
        часы платы. Ухо слушает, только пока робот молчит: место - эхо-окно или тишина."""
        now = self._clock() - time.time()
        after = [moment + now - self.ended_at for moment in (began, ended)]
        self._closed = {GRACE if 0.0 <= seconds < self.grace_s else FREE for seconds in after}
        self._began = after[0]

    def heard(self) -> Tuple[FrozenSet[str], Optional[float]]:
        """Где звучал голос доставленной фразы и через сколько секунд после конца речи робота он начался (и забыть
        их). Фронтов VAD не было — кусок той же фразы (:data:`CHUNK_GAP_S`) или место в момент доставки (поведение до
        #4072), начало неизвестно (``None``)."""
        now = self._clock()
        if self._closed:
            places, began = frozenset(self._closed), self._began
        elif now - self._last[0] < CHUNK_GAP_S:
            places, began = self._last[1], self._last[2]
        else:
            places, began = frozenset({self.where()}), None
        self._closed, self._began = set(), None
        self._last = (now, places, began)
        return places, began

    def admit(self, duration_s: float) -> Admission:
        """Решение по доставленной фразе ReSpeaker (длина ``duration_s``) — до распознавания. Голос звучал только рядом
        с речью робота (во время неё или в эхо-окне) — к решению приложены реплики робота из журнала (#4145). Голос
        дошёл до тишины после эхо-окна — в фразе звучал человек (эхо собственного голоса за эхо-окном не звучит),
        слова с речью робота не сверяются: ответ «сказку про репку» на «Рассказать сказку про колобка или про
        репку?», начатый в эхо-окне, — реплика человека (ревью #4161).
        """
        heard, began = self.heard()
        admission = decide(
            heard,
            speaking=self.speaking,
            duration_s=duration_s,
            aec_mode=self.aec_mode,
            reply_open=self.reply_open(),
            began_s=began,
        )
        if SPEECH in heard:  # голос поверх речи робота: слова перед вейком могут быть её эхом (#5522)
            admission = replace(admission, over=self.journal.sounded(duration_s))
        if FREE not in heard:
            return replace(admission, spoken=self.journal.sounded(duration_s))
        return admission


#: Фраза шлема (ptt/wake): эхо-окно ReSpeaker не про неё.
OPEN = Admission(PASS)


def empty_reject_reason(admission: Admission) -> str:
    """Причина пустого STT из факта эхо-окна (SpeechEvent + VAD), без порога громкости (#4030).

    Голос фразы звучал во время речи робота (:data:`SPEECH`) — ``rejected_while_speaking``.
    Иначе пустой итог в тишине или без мест голоса — ``rejected_empty``. Музыку окно не знает
    (снимок плеера у ``audio_node``): отдельного reason нет.
    """
    heard = admission.heard or frozenset()
    if SPEECH in heard:
        return "rejected_while_speaking"
    return "rejected_empty"


def decide(
    heard: AbstractSet[str],
    *,
    speaking: bool,
    duration_s: float,
    aec_mode: str,
    reply_open: bool = False,
    began_s: Optional[float] = None,
) -> Admission:
    """Вердикт по местам голоса фразы ``heard`` и речи робота сейчас (``speaking``).

    ``reply_open`` — открыто окно ответа (#4509): фраза, звучавшая рядом с речью робота (во время неё или в эхо-окне),
    не молчит, а решается признаками звука (:func:`_reply`). ``began_s`` — через сколько секунд после конца речи робота
    начался голос фразы (``-inf`` — во время речи, ``None`` — неизвестно). Голос только в эхо-окне, начатый позже
    хвоста эха (:func:`_after_tail`, #6111), — человек: фраза идёт как фраза рядом с речью, её слова сверит
    :meth:`Admission.echo`.
    """
    software = aec_mode == "software"
    places = frozenset(heard)
    grace_only = bool(places) and places <= {GRACE}
    if software and speaking:
        return Admission(
            DROP_SPEAKING,
            f"🔇 [software AEC] Игнор фразы {duration_s:.2f}с: робот говорит",
            heard=places,
        )
    if reply_open and not speaking and heard and FREE not in heard:
        return replace(_reply(heard, duration_s, began_s), heard=places)
    if grace_only and not _after_tail(places, began_s):
        return Admission(
            STOP_ONLY,
            f"🔇 [issue 989/#4072] Фраза {duration_s:.2f}с звучала только в эхо-окне после речи робота — "
            "распознаю, пропущу стоп с вейком или вейк, которого робот не говорил (#6557)",
            heard=places,
        )
    if speaking and duration_s < SHORT_DURING_SPEECH_S:
        return Admission(
            SHORT_STOP_ONLY,
            f"🔇 [hardware AEC] Короткая фраза {duration_s:.2f}с при звучащем TTS — распознаю, пропущу только стоп "
            "с вейком",
            heard=places,
        )
    if speaking:
        return Admission(
            PASS,
            f"🎤 [hardware AEC] Фраза {duration_s:.2f}с во время TTS — обрабатываем (возможно прерывание)",
            heard=places,
        )
    return Admission(PASS, _after_tail_note(duration_s, began_s) if grace_only else "", heard=places)


def _after_tail(heard: AbstractSet[str], began_s: Optional[float]) -> bool:
    """Голос фразы начался после конца речи робота позже хвоста эха (:data:`ECHO_TAIL_S`): эхо так поздно не
    начинается — это человек (#4509 в окне ответа, #6111 в эхо-окне). Голос поверх речи робота или начало неизвестно —
    нет."""
    return SPEECH not in heard and began_s is not None and began_s >= ECHO_TAIL_S


def _after_tail_note(duration_s: float, began_s: Optional[float]) -> str:
    """Строка лога фразы из эхо-окна, начатой позже хвоста эха (#6111)."""
    return (
        f"💬 [issue 989/#6111] Фраза {duration_s:.2f}с звучала в эхо-окне, но началась через {began_s:.2f}с после "
        f"речи робота — позже хвоста эха {ECHO_TAIL_S}с: человек, слова сверю с речью робота"
    )


def _reply(heard: AbstractSet[str], duration_s: float, began_s: Optional[float]) -> Admission:
    """Окно ответа открыто (#4509), признак первый — время: голос начался позже хвоста эха (:data:`ECHO_TAIL_S`) после
    конца речи робота — человек (:data:`REPLY_AFTER`); начало перекрывает звучание или хвост, или неизвестно, —
    кандидат в эхо (:data:`REPLY`), его решают голос и слова (:meth:`Admission.echo`)."""
    if _after_tail(heard, began_s):
        return Admission(
            REPLY_AFTER,
            f"💬 [issue 989/#4509] Фраза {duration_s:.2f}с началась через {began_s:.2f}с после речи робота — позже "
            f"хвоста эха {ECHO_TAIL_S}с, окно ответа открыто: человек",
        )
    when = "во время речи робота" if SPEECH in heard else "в хвосте эха после речи робота"
    return Admission(
        REPLY,
        f"💬 [issue 989/#4509] Фраза {duration_s:.2f}с началась {when}, окно ответа открыто — распознаю, эхо отсею "
        "голосом и словами",
    )


def _dialog_msgs() -> Any:
    """Сообщения диалога (``rob_box_dialog_msgs``) — лениво, как у ``speech_client``: модуль живёт и без них."""
    from rob_box_dialog_msgs import msg

    return msg


def watch(
    node: Any,
    *,
    grace_s: float,
    aec_mode: str,
    vad_type: Any,
    clock: Callable[[], float] = time.monotonic,
    reply_type: Any = None,
) -> EchoWindow:
    """Подписать узел на речь робота (``SpeechRequest`` — текст, ``SpeechEvent`` — звучание) и ``/audio/vad``; эхо —
    в :data:`ECHO_TOPIC`. Вернуть эхо-окно узла.

    ``vad_type`` — ``std_msgs.msg.Bool``, ``reply_type`` — ``std_msgs.msg.Float32`` события окна ответа
    (:data:`REPLY_WINDOW_TOPIC`, #4509; ``None`` — не слушать): модуль ROS-сообщений не тянет. Текст реплики без SSML — тот же
    ``speech_owner.plain_text``, что у владельца речи (импорт здесь: модуль тянет ``std_msgs``).
    """
    from rob_box_voice.core.speech_owner import plain_text

    msgs = _dialog_msgs()
    echo_pub = node.create_publisher(msgs.Utterance, ECHO_TOPIC, _QOS_DEPTH)

    def publish_echo(utterance_id: str, text: str) -> None:
        msg = msgs.Utterance()
        msg.utterance_id = utterance_id or ""
        msg.text = text or ""
        msg.source = msgs.Utterance.SOURCE_RESPEAKER
        echo_pub.publish(msg)

    window = EchoWindow(grace_s, aec_mode, clock, publish_echo, plain_text)

    def on_speech(speaking: bool) -> None:
        window.on_speech(speaking)
        if aec_mode == "software":
            node.get_logger().info(_SOFTWARE_EDGE_LOG[speaking])
        else:
            node.get_logger().debug(_HARDWARE_EDGE_LOG[speaking].format(grace_s=window.grace_s))

    speech_client.watch_speaking(node, on_speech, watch=window.journal)
    node.create_subscription(
        msgs.SpeechRequest,
        speech_client.SPEECH_REQUEST_TOPIC,
        window.journal.on_request,
        _QOS_DEPTH,
    )
    node.create_subscription(vad_type, VAD_TOPIC, lambda msg: window.on_vad(bool(msg.data)), _QOS_DEPTH)
    if reply_type is not None:
        node.create_subscription(
            reply_type,
            REPLY_WINDOW_TOPIC,
            lambda msg: window.on_reply_window(float(msg.data)),
            _QOS_DEPTH,
        )
    node.create_subscription(msgs.SpeakerResult, SPEAKER_RESULT_TOPIC, window.on_speaker, _QOS_DEPTH)
    return window


# --- биометрия слушает то же решение (#4145) -------------------------------------------------------------------------


def _call(run: Callable[[], Any]) -> None:
    run()


def _ignore_front(_speaking: bool) -> None:
    """Биометрии нужен только журнал речи, фронт «звучит» ей не нужен."""


@dataclass
class _Held:
    """Фраза рядом с речью робота у биометрии: срок вердикта, вердикт (``None`` — ещё нет) и изменения профилей
    (``None`` — эмбеддинг ещё считается)."""

    deadline: float
    verdict: Optional[str] = None
    changes: Optional[Callable[[], Any]] = None


class EchoVerdicts:
    """Биометрия слушает решение ``stt_node`` об эхе (#4145). Результат опознания фразы рядом с речью робота уходит
    сразу — он профилей не меняет и доходит до диалога раньше её ``Utterance``, как у любой фразы (ревью #4161:
    адресация и собеседник хода берут голос фразы в момент её ``Utterance``). Ждут вердикта только изменения профилей
    (рост галереи, профиль без имени и его результат ``enroll``):

    * ``Utterance`` фразы в :data:`UTTERANCE_TOPIC` — реплика человека: профили меняются как раньше;
    * ``Utterance`` в :data:`ECHO_TOPIC` — эхо собственной речи робота: не меняется ничего;
    * вердикта нет за :data:`VERDICT_TIMEOUT_S` (пустой или короткий текст STT, распознавание зависло) — фраза не
      стала репликой человека: профили тоже не меняются, позднего результата в случайный момент нет.

    Фраза в тишине (журнал речи пуст рядом с ней) ничего не ждёт — как раньше. Сравнения здесь нет — решение одно, у
    ``stt_node`` (:meth:`Admission.echo`). ``submit`` — исполнитель биометрии (однопоточный пул ``speaker_id_node``):
    изменения по вердикту из ROS-колбэка исполняются там же, где считались эмбеддинги.
    """

    def __init__(
        self,
        grace_s: float,
        *,
        submit: Callable[[Callable[[], Any]], Any],
        log: Any,
        clock: Callable[[], float] = time.monotonic,
        timeout_s: float = VERDICT_TIMEOUT_S,
    ) -> None:
        self.journal = SpeechJournal(grace_s, clock)
        self.timeout_s = float(timeout_s)
        self._submit, self._log, self._clock = submit, log, clock
        self._lock = threading.Lock()
        self._held: Dict[str, _Held] = {}

    def heard(self, utterance_id: str, seconds: float) -> None:
        """Фраза доехала (PCM длиной ``seconds``): звучала рядом с речью робота — её изменения профилей ждут вердикта."""
        if utterance_id and self.journal.sounded(seconds + VERDICT_SLACK_S):
            with self._lock:
                held = _Held(self._clock() + self.timeout_s)
                remember(self._held, utterance_id, held, VERDICTS_KEPT)

    def waits(self, utterance_id: str) -> bool:
        """Изменения профилей по фразе ждут вердикта ``stt_node`` (фраза звучала рядом с речью робота)."""
        with self._lock:
            return utterance_id in self._held

    def settle(self, utterance_id: str, changes: Callable[[], Any]) -> None:
        """Эмбеддинг фразы готов: ``changes`` — сейчас (фраза в тишине или вердикт «человек» уже пришёл), после
        вердикта или никогда (эхо, вердикта нет в срок)."""
        with self._lock:
            held = self._held.get(utterance_id)
            if held is not None and held.verdict is None:
                held.changes = changes
                return
            self._held.pop(utterance_id, None)
        self._finish(utterance_id, HUMAN if held is None else held.verdict, changes, _call)

    def on_verdict(self, utterance_id: str, echo: bool) -> None:
        """Вердикт ``stt_node`` по фразе: человек — профили как раньше, эхо — не трогать."""
        verdict = ECHO if echo else HUMAN
        with self._lock:
            held = self._held.get(utterance_id)
            pending = held is not None and held.verdict is None
            if pending and held.changes is None:
                # эмбеддинг ещё считается: вердикт его дождётся
                held.verdict = verdict
                return
            if pending:
                del self._held[utterance_id]
        if not pending:
            self._unexpected(utterance_id, echo, late=held is not None)
            return
        self._finish(utterance_id, verdict, held.changes, self._submit)

    def expire(self) -> None:
        """Срок вердикта вышел: фраза не стала репликой человека — изменения профилей не исполняются. Итог помнится до
        вытеснения: его найдут и эмбеддинг, досчитанный позже срока, и вердикт, опоздавший к нему.
        """
        now = self._clock()
        with self._lock:
            due = [(u, h, h.changes) for u, h in self._held.items() if h.verdict is None and h.deadline <= now]
            for _utterance_id, held, _changes in due:
                held.verdict, held.changes = NO_VERDICT, None
        for utterance_id, _held, changes in due:
            if changes is not None:
                self._finish(utterance_id, NO_VERDICT, changes, _call)

    def forget(self, utterance_id: str) -> None:
        """Фраза до изменений профилей не дошла (эмбеддинга нет, фраза ушла в регистрацию по имени): ждать нечего."""
        with self._lock:
            self._held.pop(utterance_id, None)

    def _finish(
        self,
        utterance_id: str,
        verdict: Optional[str],
        changes: Callable[[], Any],
        call: Callable[[Callable[[], Any]], Any],
    ) -> None:
        if verdict == HUMAN:
            call(changes)
        elif verdict == ECHO:
            self._log.info(
                f"🔁 [echo] биометрия: фраза utterance_id={utterance_id} — эхо речи робота, профиль не завожу и не "
                "обновляю"
            )
        else:
            self._log.info(
                f"🔁 [echo] биометрия: вердикта по utterance_id={utterance_id} нет за {self.timeout_s:.0f}с — фраза "
                "рядом с речью робота не стала репликой человека, профиль не завожу и не обновляю"
            )

    def _unexpected(self, utterance_id: str, echo: bool, *, late: bool) -> None:
        """Вердикт по фразе, которой биометрия не ждала. Человек — обычное дело (фраза в тишине); человек после срока —
        профиль по ней не менялся; эхо — окна речи у нод разошлись, профиль мог измениться — громко.
        """
        if late and not echo:
            self._log.info(
                f"🔁 [echo] биометрия: вердикт «человек» по utterance_id={utterance_id} пришёл после срока "
                f"{self.timeout_s:.0f}с — профиль по фразе не менялся"
            )
        elif echo and utterance_id and not late:
            self._log.warning(
                f"⚠️ [echo] эхо utterance_id={utterance_id}, а биометрия его не ждала (окно речи разошлось) — "
                "профиль мог измениться"
            )


def listen(
    node: Any,
    *,
    submit: Callable[[Callable[[], Any]], Any],
    grace_s: float = kn.IDENTITY_MIC_GRACE_S,
    clock: Callable[[], float] = time.monotonic,
) -> EchoVerdicts:
    """Подписать биометрию на речь робота (``SpeechEvent`` через ``speech_client.watch_speaking``) и вердикты
    ``stt_node``: фраза человека (:data:`UTTERANCE_TOPIC`) и эхо (:data:`ECHO_TOPIC`); просроченное ожидание снимает
    таймер.
    """
    msgs = _dialog_msgs()
    verdicts = EchoVerdicts(grace_s, submit=submit, log=node.get_logger(), clock=clock)
    speech_client.watch_speaking(node, _ignore_front, watch=verdicts.journal)
    node.create_subscription(
        msgs.Utterance,
        UTTERANCE_TOPIC,
        lambda m: verdicts.on_verdict(m.utterance_id or "", False),
        _QOS_DEPTH,
    )
    node.create_subscription(
        msgs.Utterance,
        ECHO_TOPIC,
        lambda m: verdicts.on_verdict(m.utterance_id or "", True),
        _QOS_DEPTH,
    )
    node.create_timer(VERDICT_TICK_S, verdicts.expire)
    return verdicts


def _verdicts_of(node: Any) -> Optional[EchoVerdicts]:
    """Слушатель вердиктов биометрии; у ноды из тестов (``object.__new__``) его нет — всё как раньше."""
    return getattr(node, "_echo_verdicts", None)


def heard(node: Any, utterance_id: str, seconds: float) -> None:
    """Биометрия получила фразу: отметить, ждут ли её изменения профилей вердикта."""
    verdicts = _verdicts_of(node)
    if verdicts is not None:
        verdicts.heard(utterance_id, seconds)


def waits(node: Any, utterance_id: str) -> bool:
    """Изменения профилей по фразе ждут вердикта :meth:`EchoVerdicts.waits`; ноде без слушателя ждать нечего."""
    verdicts = _verdicts_of(node)
    return verdicts is not None and verdicts.waits(utterance_id)


def settle(node: Any, utterance_id: str, changes: Callable[[], Any]) -> None:
    """Изменения профилей по фразе: :meth:`EchoVerdicts.settle`; нода без слушателя — сразу, как раньше."""
    verdicts = _verdicts_of(node)
    if verdicts is None:
        changes()
        return
    verdicts.settle(utterance_id, changes)


def forget(node: Any, utterance_id: Optional[str]) -> None:
    """Фраза до изменений профилей не дошла: :meth:`EchoVerdicts.forget` (``None`` — у фразы нет id, ждать нечего)."""
    verdicts = _verdicts_of(node)
    if verdicts is not None and utterance_id:
        verdicts.forget(utterance_id)
