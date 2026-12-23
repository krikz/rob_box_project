#!/usr/bin/env python3
"""face_epithet.py — кличка лица при рождении записи (ADR-0164 §4.1, этап 6).

Шифу 05.11: модель зовём только по событиям — рождение лица и новая Встреча известного
(``on_known_meeting``); не по кадрам. Потолок в час — лишь предохранитель.

Шифу 05.11 (В2): новое лицо получает кличку сразу, по внешности. Порядок:

1. Сразу, синхронно — словарная кличка (одно слово, ``persona.fallback_epithet``). У записи всегда есть
   метка, даже если облака нет (тот же порядок, что у голоса: словарь в БД до запроса к LLM).
2. Если режим разрешает облако (``FaceStore.epithet_policy == vision``, только ``workshop``), снимок прошёл
   фильтр качества, vision-LLM настроена и потолок вызовов в час (``persona.CallBudget``) не выбран — в
   фоне описание по внешности и кличка из него. Ответ проверяет и решает ``rob_box_core.persona``, пишет
   ``FaceStore.set_epithet`` (ADR-0148).

Каждое решение — строка ``[лицо] кличка …`` в логе с причиной: тихой деградации нет (capability-honest).

Фильтр качества (ADR-0164 §4.1 «Цена и мусор»): вызывать модель только по снимку, на котором есть пять
точек лица и лицо не мельче ``min_face_px``. AprilTag и пустой кадр точек лица не дают.

Вызов модели не блокирует конвейер камеры: он уходит в ``runner`` (по умолчанию — один фоновый поток).
"""

from __future__ import annotations

import threading
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Callable, Dict, Iterable, Optional

from rob_box_core import persona

from rob_box_perception.face_look import LOOK_MIN_GAP_S, LOOK_PROMPT, LOOK_SCHEMA, before_after_jpeg, parse_look
from rob_box_perception import face_deeds
from rob_box_perception.face_store import EPITHET_POLICY_NONE, EPITHET_POLICY_VISION, previous_face_snapshot, record_dir

#: ``describer(jpeg, prompt, schema) -> ответ модели`` (строка JSON или dict).
Describer = Callable[[bytes, str, Dict[str, Any]], Any]

#: Длина плоского списка точек лица RetinaFace: 5 точек × (x, y).
LANDMARK_VALUES = 10
#: Минимальная короткая сторона лица для описания по внешности, px. Совпадает с порогом Встречи
#: ``min_face_px`` ноды (48): мельче — описывать нечего. Не калибровано на роботе.
DEFAULT_MIN_FACE_PX = 48.0

SKIP_MODE = 'mode'
SKIP_QUALITY = 'quality'
SKIP_UNCONFIGURED = 'unconfigured'
SKIP_BUDGET = 'budget'


def snapshot_quality_ok(snapshot: Optional[bytes], landmarks: Any, face_px: float,
                        min_face_px: float = DEFAULT_MIN_FACE_PX) -> bool:
    """Снимок годится для описания: JPEG есть, пять точек лица, лицо не мельче порога."""
    if not snapshot:
        return False
    try:
        if landmarks is None or len(landmarks) < LANDMARK_VALUES:
            return False
    except TypeError:
        return False
    return float(face_px) >= float(min_face_px)


class _ThreadRunner:
    """Один фоновый поток: вызовы модели идут по одному и не держат кадр."""

    def __init__(self) -> None:
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='face-epithet')

    def __call__(self, fn: Callable[[], None]) -> None:
        self._pool.submit(fn)

    def close(self) -> None:
        self._pool.shutdown(wait=False, cancel_futures=True)


class FaceEpithetNamer:
    """Выдаёт кличку новой лицевой записи и, где можно, уточняет её по внешности."""

    def __init__(
        self,
        store: Any,
        *,
        describer: Optional[Describer] = None,
        budget: Optional[persona.CallBudget] = None,
        session_id: str = '',
        min_face_px: float = DEFAULT_MIN_FACE_PX,
        foreign_taken: Optional[Callable[[], Iterable[str]]] = None,
        runner: Optional[Callable[[Callable[[], None]], None]] = None,
        clock: Callable[[], float] = time.time,
        log_fn: Optional[Callable[[str, str], None]] = None,
    ) -> None:
        self._store = store
        self._describer = describer
        self._budget = budget if budget is not None else persona.CallBudget()
        self._session_id = session_id or f'vision-face-{int(clock())}'
        self._min_face_px = float(min_face_px)
        # Клички голосовых профилей (второе хранилище). Обмен списком — этап 9; до него пусто.
        self._foreign_taken = foreign_taken or (lambda: ())
        self._runner = runner if runner is not None else _ThreadRunner()
        self._clock = clock
        self._log_fn = log_fn
        self._lock = threading.Lock()
        self._counts: Dict[str, int] = {
            'epithet_dictionary_total': 0,
            'epithet_vision_calls': 0,
            'epithet_vision_accepted': 0,
            'epithet_vision_rejected': 0,
            'epithet_vision_errors': 0,
            f'epithet_skip_{SKIP_MODE}': 0,
            f'epithet_skip_{SKIP_QUALITY}': 0,
            f'epithet_skip_{SKIP_UNCONFIGURED}': 0,
            f'epithet_skip_{SKIP_BUDGET}': 0,
            # Перемена во внешности (rob_box_project#6101): вызовы, реплики, отказы.
            'look_calls': 0,
            'look_remarks': 0,
            'look_errors': 0,
            'look_skip_budget': 0,
            'look_skip_compared': 0,
            # Дела человека с темы face_deeds.DEED_TOPIC (слово владельца 18.12.2026: кличка по делам).
            'deed_saved': 0,
            'deed_dropped': 0,
        }
        #: Реплики о перемене, готовые к публикации: ``(person_id, name, remark)``; забирает ``FaceRecognizer``.
        self._remarks: list = []
        #: С каким снимком «было» (время встречи) запись уже сравнивали: тот же снимок второй раз не сравниваем.
        self._compared: Dict[str, float] = {}

    # ------------------------------------------------------------------

    def _log(self, level: str, msg: str) -> None:
        if self._log_fn is not None:
            try:
                self._log_fn(level, f'[лицо] {msg}')
            except Exception:  # noqa: BLE001 — лог не роняет узнавание
                pass

    def _count(self, key: str) -> None:
        with self._lock:
            self._counts[key] += 1

    def _epithets(self) -> Dict[str, Optional[str]]:
        """Клички записей хранилища (``people()``) — без отдельного метода в FaceStore (ADR-0145)."""
        return {p['person_id']: p.get('epithet') for p in self._store.people()}

    def _current(self, person_id: str) -> Optional[str]:
        return self._epithets().get(person_id)

    def _current_reason(self, person_id: str) -> Optional[str]:
        """Причина последней смены клички записи (``FaceStore.people()['epithet_reason']``)."""
        return next((p.get('epithet_reason') for p in self._store.people() if p['person_id'] == person_id), None)

    def _taken(self, person_id: str) -> list:
        own = {pid: label for pid, label in self._epithets().items() if pid != person_id}
        return persona.taken_union(own.values(), self._foreign_taken())

    def _material(self, person_id: str, encounter_count: int, has_snapshot: bool) -> Any:
        # Дела человека (face_deeds) — факты материала: по ним persona.decide(anneal=True) меняет кличку и поздно.
        return persona.collect_material(
            person_id, self._session_id, has_snapshot=has_snapshot, encounter_count=encounter_count,
            facts=face_deeds.neutral_deeds(
                face_deeds.load_deeds(record_dir(self._store, person_id)), epithet=self._current(person_id),
            ),
        )

    def on_deed(self, payload: Any) -> Optional[str]:
        """Факт о делах человека с темы ``face_deeds.DEED_TOPIC`` — в файл дел его записи.

        Пишем только в режиме ``workshop`` (как и описание по снимку, ADR-0164 §4.1 «Приватность»). Дела идут в
        материал следующего описания (``_material``): кличка по делам проходит отжиг и на поздней встрече.

        Returns:
            Полный id записи, куда легло дело, или ``None`` — причина в строке лога и счётчике ``deed_dropped``.
        """
        person_id, note = face_deeds.save_deed(
            payload, self._epithets(), lambda pid: record_dir(self._store, pid),
            allowed=self._store.epithet_policy == EPITHET_POLICY_VISION,
        )
        self._count('deed_saved' if person_id else 'deed_dropped')
        self._log('info', f'дело {person_id[:8]}: «{note}»' if person_id else f'дело не записано ({note})')
        return person_id

    def _vision_skip(self, policy: str, quality_ok: bool) -> Optional[str]:
        if policy != EPITHET_POLICY_VISION:
            return SKIP_MODE
        if not quality_ok:
            return SKIP_QUALITY
        if self._describer is None:
            return SKIP_UNCONFIGURED
        if not self._budget.try_acquire(self._clock()):
            return SKIP_BUDGET
        return None

    # ------------------------------------------------------------------

    def on_encounter(self, match: Any, encounter: Any, snapshot: Optional[bytes]) -> str:
        """Встреча из ``FaceRecognizer``: новой записи — кличка сразу, известной — её кличка ('' — нет).

        Ошибка именования не роняет Встречу: строка в лог, маркер уходит без клички.
        """
        try:
            enc_best = getattr(encounter, 'best', None)
            landmarks = getattr(enc_best[0], 'landmarks', None) if enc_best else None
            if not match.is_new:
                # Поток один: реплика о перемене нужна, пока идёт приветствие, - её сравнение первым; кличка подождёт.
                self.on_known_look(
                    match.person_id, str(getattr(match, 'name', '') or ''), snapshot=snapshot, landmarks=landmarks,
                    face_px=float(getattr(encounter, 'max_face_px', 0.0)),
                )
                self.on_known_meeting(
                    match.person_id, snapshot=snapshot, landmarks=landmarks,
                    face_px=float(getattr(encounter, 'max_face_px', 0.0)),
                    encounter_count=int(match.encounter_count),
                )
                return self._current(match.person_id) or getattr(match, 'epithet', None) or ''
            label = self.on_new_face(
                match.person_id, snapshot=snapshot, landmarks=landmarks,
                face_px=float(encounter.max_face_px), encounter_count=int(match.encounter_count),
            )
        except Exception as exc:  # noqa: BLE001
            self._log('error', f'кличка {match.person_id[:8]}: {exc!r}')
            return ''
        return label or ''

    def on_new_face(
        self,
        person_id: str,
        *,
        snapshot: Optional[bytes],
        landmarks: Any,
        face_px: float,
        encounter_count: int = 1,
    ) -> Optional[str]:
        """Новая запись лица: словарная кличка сразу; описание по внешности — в фоне, если можно.

        Returns:
            Кличка, записанная сразу (``None`` — в этом режиме кличек нет или запись уже исчезла).
        """
        policy = self._store.epithet_policy
        if policy == EPITHET_POLICY_NONE:
            return None
        quality_ok = snapshot_quality_ok(snapshot, landmarks, face_px, self._min_face_px)
        skip = self._vision_skip(policy, quality_ok)
        material = self._material(person_id, encounter_count, has_snapshot=quality_ok)
        unavailable = f'описание по внешности не запрошено: {skip}' if skip else 'до ответа vision-LLM'
        decision = persona.decide(
            material, None, current=self._current(person_id),
            taken=self._taken(person_id), unavailable=unavailable,
        )
        if not self._store.set_epithet(person_id, decision.epithet, decision.reason):
            return None
        if decision.changed:
            self._count('epithet_dictionary_total')
        if skip:
            self._count(f'epithet_skip_{skip}')
        self._log('info', persona.decision_log_line(person_id[:8], decision))
        if skip is None:
            self._runner(lambda: self._describe(person_id, snapshot, material))
        return decision.epithet

    def on_known_meeting(
        self,
        person_id: str,
        *,
        snapshot: Optional[bytes],
        landmarks: Any,
        face_px: float,
        encounter_count: int = 1,
    ) -> bool:
        """Новая Встреча уже известного лица: один вызов модели, освежить описание (Шифу 05.11).

        Зовётся из ``on_encounter`` ровно один раз на Встречу (не на кадр и не на узнавание внутри неё).
        Кличку меняет только ``persona.decide`` (принятая > прежняя > словарь) с «отжигом»: на первых встречах
        кличка ещё может смениться, потом остывает и уступает только лучше обоснованной (дела и слова вместо
        внешности, ``persona.change_cost``/``anneal_threshold``). Нет облака, режим не
        ``workshop``, снимок негоден или потолок выбран — модель не зовём, причина в счётчике.

        Returns:
            ``True`` — вызов модели запрошен.
        """
        policy = self._store.epithet_policy
        if policy == EPITHET_POLICY_NONE:
            return False
        quality_ok = snapshot_quality_ok(snapshot, landmarks, face_px, self._min_face_px)
        skip = self._vision_skip(policy, quality_ok)
        if skip:
            self._count(f'epithet_skip_{skip}')
            return False
        material = self._material(person_id, encounter_count, has_snapshot=True)
        self._runner(lambda: self._describe(person_id, snapshot, material))
        return True

    def on_known_look(
        self,
        person_id: str,
        name: str,
        *,
        snapshot: Optional[bytes],
        landmarks: Any,
        face_px: float,
    ) -> bool:
        """Встреча знакомого по имени: сравнить прошлый снимок лица (не моложе ``LOOK_MIN_GAP_S``) с нынешним
        (rob_box_project#6101). Вызов модели — в фоне, один на встречу; режим, снимок, потолок — как у клички.

        Returns:
            ``True`` — вызов модели запрошен.
        """
        if not name or self._describer is None or self._store.epithet_policy != EPITHET_POLICY_VISION:
            return False
        if not snapshot_quality_ok(snapshot, landmarks, face_px, self._min_face_px):
            return False
        before = previous_face_snapshot(self._store, person_id, self._clock() - LOOK_MIN_GAP_S)
        if before is None:
            self._log('info', f'наряд {person_id[:8]}: снимка давностью от {LOOK_MIN_GAP_S / 3600:.0f} ч нет — '
                              'не сравниваю')
            return False
        if not self._claim_baseline(person_id, before[0]):
            self._count('look_skip_compared')
            return False
        if not self._budget.try_acquire(self._clock()):
            self._release_baseline(person_id, before[0])
            self._count('look_skip_budget')
            return False
        self._runner(lambda: self._look(person_id, name, before, snapshot))
        return True

    def _claim_baseline(self, person_id: str, baseline_ts: float) -> bool:
        """Снимок «было» этой записи ещё не сравнивали — занять его (стенд HIL 17–18.12.2026: «было» — последняя
        встреча старше 6 ч, весь день одна и та же, и каждая встреча звала модель заново: «Без шапки…» у Денчика 7 раз,
        «Новая причёска» у Максима 9 раз за полтора дня). Новый снимок «было» появится через 6 ч — сравним снова."""
        with self._lock:
            if self._compared.get(person_id) == baseline_ts:
                return False
            self._compared[person_id] = baseline_ts
            return True

    def _release_baseline(self, person_id: str, baseline_ts: float) -> None:
        """Сравнение не состоялось (потолок, ошибка сети или модели) — снимок «было» сравним на следующей встрече."""
        with self._lock:
            if self._compared.get(person_id) == baseline_ts:
                del self._compared[person_id]

    def _look(self, person_id: str, name: str, before: Any, now_jpeg: bytes) -> None:
        """Фон: «было | сейчас» → vision-LLM → проверка → реплика в очередь. ``before`` - ``(время встречи, JPEG)``.
        Ошибка — без реплики, строка в лог, снимок «было» освобождается для следующей встречи."""
        image = before_after_jpeg(before[1], now_jpeg)
        if image is None:
            self._log('warn', f'наряд {person_id[:8]}: картинку «было | сейчас» собрать не вышло')
            return
        self._count('look_calls')
        try:
            raw = self._describer(image, LOOK_PROMPT, LOOK_SCHEMA)
        except Exception as exc:  # noqa: BLE001 — сеть/деньги/таймаут: без реплики
            self._release_baseline(person_id, before[0])
            self._count('look_errors')
            self._log('warn', f'наряд {person_id[:8]}: vision-LLM не ответила ({exc!r})')
            return
        remark = parse_look(raw)
        if remark is None:
            self._log('info', f'наряд {person_id[:8]}: перемены нет или реплика отклонена ({str(raw)[:120]!r})')
            return
        with self._lock:
            self._remarks.append((person_id, name, remark))
        self._count('look_remarks')
        self._log('info', f'наряд {person_id[:8]} ({name}): «{remark}»')

    def drain_remarks(self) -> list:
        """Забрать готовые реплики о перемене (``(person_id, name, remark)``) — для публикации маркера."""
        with self._lock:
            ready, self._remarks = self._remarks, []
        return ready

    def _describe(self, person_id: str, snapshot: bytes, material: Any) -> None:
        """Фон: vision-LLM по снимку → проверка → решение → запись. Ошибка — прежняя кличка остаётся."""
        self._count('epithet_vision_calls')
        current = self._current(person_id)
        try:
            raw = self._describer(
                snapshot, persona.build_proposal_prompt(material, current_epithet=current),
                persona.PROPOSAL_SCHEMA,
            )
        except Exception as exc:  # noqa: BLE001 — сеть/деньги/таймаут: честная строка, кличка прежняя
            self._count('epithet_vision_errors')
            self._log('warn', f'кличка {person_id[:8]}: vision-LLM не ответила ({exc!r}), '
                              f'остаётся «{current}»')
            return
        verdict = persona.check_proposal(
            raw, material, taken=self._taken(person_id), now=self._clock(),
        )
        # Кличка «запекается» отжигом (слово владельца 18.12.2026): порог смены остывает со встречами,
        # поздно сменить её может только лучше обоснованная кличка (persona.change_cost / anneal_threshold).
        decision = persona.decide(
            material, verdict, current=current, taken=self._taken(person_id),
            anneal=True, current_reason=self._current_reason(person_id),
        )
        self._count('epithet_vision_accepted' if verdict.epithet else 'epithet_vision_rejected')
        description = decision.description.to_meta() if decision.description else None
        if self._store.set_epithet(person_id, decision.epithet, decision.reason,
                                   persona_meta=description):
            self._log('info', persona.decision_log_line(person_id[:8], decision))

    def stats(self) -> Dict[str, int]:
        with self._lock:
            out = dict(self._counts)
        out['epithet_vision_budget_left'] = self._budget.remaining(self._clock())
        return out

    def close(self) -> None:
        close = getattr(self._runner, 'close', None)
        if close is not None:
            close()


class _NoNamer:
    """Клички выключены: новым записям не выдаём, у известных отдаём ту, что уже есть."""

    def on_encounter(self, match: Any, encounter: Any, snapshot: Optional[bytes]) -> str:
        return getattr(match, 'epithet', None) or ''

    def on_deed(self, payload: Any) -> Optional[str]:
        """Кличек нет — и дела для них не копим."""
        return None

    def stats(self) -> Dict[str, int]:
        return {}


#: Неймер по умолчанию у ``FaceRecognizer`` — без ветвлений в самом распознавателе.
NO_NAMER = _NoNamer()


__all__ = [
    'DEFAULT_MIN_FACE_PX',
    'Describer',
    'FaceEpithetNamer',
    'NO_NAMER',
    'snapshot_quality_ok',
]
