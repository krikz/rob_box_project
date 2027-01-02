"""Unit-тесты для ``FaceStore`` (ADR-0123 «Режимы приватности лицевого
канала», issue #2599).

Чисто pytest + numpy, ``tmp_path`` вместо ``/data/faces`` — ADR-0123 §5:
«Тесты режимов — тесты FaceStore, без ROS и без камеры». Никакого ROS,
cv2 или Hailo здесь нет и быть не должно.

Покрываем:
  1. Узнавание: новый эмбеддинг создаёт запись, похожий — матчится
     без дубля (§3/§6).
  2. Рост галереи: что уходит при переполнении ``max_embeddings`` -
     повтор, а не редкий вид (§4.1).
  3. Ротация снимков встреч, эталон не ротируется (§4.1).
  4. Гейтинг по режимам: workshop/exhibition/strict (§2).
  5. Переходы режимов: workshop→exhibition, *→strict, «мягче ничего
     не восстанавливает» (§5).
  6. attach_name переживает рестарт (persist на диск).
  7. merge переносит эмбеддинги и снимки, удаляет drop.
  8. forget стирает всё в любом режиме (§5/§11).
  9. max_strangers вытесняет самого давнего незнакомца, не трогая
     знакомых (§10).
  10. Битые meta.json не роняют конструктор (§5, требование карточки).

Запуск:
    python -m pytest src/rob_box_perception/test/unit/test_face_store.py -q
"""

from __future__ import annotations

import importlib
import json
import logging
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

# ---------- import target under test (см. test_gaze_seam.py — тот же приём) --

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]


def _import_module():
    if str(_PKG_ROOT) not in sys.path:
        sys.path.insert(0, str(_PKG_ROOT))
    return importlib.import_module('rob_box_perception.face_store')


fs = _import_module()

DIM = 512  # реальный ArcFace HEF — см. докстринг face_store.py


# ============================================================================
# Хелперы построения детерминированных эмбеддингов
# ============================================================================

def _basis(index: int, dim: int = DIM) -> np.ndarray:
    """i-й вектор стандартного базиса — единичный, ортогональный
    остальным (косинус = 0), удобен как «явно другой человек»."""
    v = np.zeros(dim, dtype=np.float32)
    v[index] = 1.0
    return v


def _combo(theta: float, dim: int = DIM) -> np.ndarray:
    """Точка на единичной окружности в плоскости span(e0, e1).

    Косинус между ``_combo(a)`` и ``_combo(b)`` в точности ``cos(a - b)``
    — используем это для детерминированных, заранее просчитанных тестов
    близости (вместо случайных векторов, где пришлось бы гадать пороги).
    """
    e0 = _basis(0, dim)
    e1 = _basis(1, dim)
    return (np.cos(theta) * e0 + np.sin(theta) * e1).astype(np.float32)


def _noisy_copy(vec: np.ndarray, scale: float = 1e-4, seed: int = 0) -> np.ndarray:
    """«Почти тот же человек» — тот же вектор с исчезающе малым шумом,
    после нормировки косинус остаётся практически 1.0."""
    rng = np.random.RandomState(seed)
    noisy = vec + rng.normal(scale=scale, size=vec.shape).astype(np.float32)
    norm = np.linalg.norm(noisy)
    return (noisy / norm).astype(np.float32)


def _jpeg(tag: str) -> bytes:
    """Заглушка «уже закодированного JPEG» — модуль не смотрит внутрь."""
    return f'fake-jpeg:{tag}'.encode('utf-8')


# ============================================================================
# 1. Узнавание: новый vs. похожий
# ============================================================================

class TestIdentifyAndDedup:

    def test_unseen_embedding_creates_new_record(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        match = store.record_encounter(_basis(0))
        assert match.is_new is True
        assert match.similarity == 1.0
        assert match.encounter_count == 1
        assert match.name is None

    def test_near_identical_embedding_matches_no_duplicate(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        first = store.record_encounter(_basis(0))
        second = store.record_encounter(_noisy_copy(_basis(0)))

        assert second.is_new is False
        assert second.person_id == first.person_id
        assert second.encounter_count == 2
        assert len(store.people()) == 1

    def test_identify_is_read_only(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        created = store.record_encounter(_basis(0))

        match = store.identify(_noisy_copy(_basis(0)))
        assert match is not None
        assert match.person_id == created.person_id
        assert match.is_new is False
        # identify() не должен ничего дописывать
        assert store.identify(_noisy_copy(_basis(0))).encounter_count == 1
        assert len(store.gallery(created.person_id)) == 1

    def test_identify_unrelated_embedding_returns_none(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        store.record_encounter(_basis(0))
        assert store.identify(_basis(2)) is None

    def test_identify_reports_runner_up_candidate(self, tmp_path):
        """issue #2771: identify() должен отдавать второго кандидата с
        его score — та же диагностика, что speaker_id_node уже печатает
        для голоса (``best=... second=... gap=...``)."""
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        alice = store.record_encounter(_combo(0.0))
        store.attach_name(alice.person_id, 'Алиса')
        bob = store.record_encounter(_combo(1.2))
        store.attach_name(bob.person_id, 'Боб')

        # Запрос ближе к Алисе (theta=0.1), но не идентичен — Боб (theta=1.2,
        # далеко) должен остаться единственным «вторым кандидатом», раз
        # других записей в базе больше нет.
        match = store.identify(_combo(0.1))
        assert match is not None
        assert match.person_id == alice.person_id
        assert match.runner_up_person_id == bob.person_id
        assert match.runner_up_similarity == pytest.approx(
            math.cos(1.2 - 0.1), abs=1e-5
        )

    def test_identify_runner_up_is_none_with_single_known_person(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        store.record_encounter(_basis(0))
        match = store.identify(_noisy_copy(_basis(0)))
        assert match is not None
        assert match.runner_up_person_id is None
        assert match.runner_up_similarity is None


# ============================================================================
# 1b. Развод порогов identify/enroll (issue #2772)
# ============================================================================

class TestIdentifyEnrollThresholdSplit:

    def test_score_between_identify_and_enroll_names_but_does_not_enroll(
        self, tmp_path,
    ):
        """Косинус, который проходит identify_threshold, но не дотягивает
        до enroll_threshold: встреча называется по имени (и засчитывается),
        но эмбеддинг НЕ попадает в галерею — это и есть фикс #2772
        (раньше один и тот же порог одновременно называл имя и дописывал
        чужое лицо в эталон).

        ``gallery_warmup_size=1`` выключает прогрев (issue #2771) — этот
        тест про СТРОГИЙ режим, который действует на созревшей галерее.
        На молодой галерее поведение теперь другое и проверяется в
        ``TestGalleryWarmup`` ниже: пока векторов мало, дозапись идёт по
        факту узнавания, иначе запись не может вырасти дальше семени.
        """
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.9,
            gallery_warmup_size=1,
        )
        seed = store.record_encounter(_combo(0.0))
        store.attach_name(seed.person_id, 'Деньчик')

        theta = float(np.arccos(0.75))  # между identify (0.6) и enroll (0.9)
        match = store.record_encounter(_combo(theta))

        assert match.is_new is False
        assert match.person_id == seed.person_id
        assert match.name == 'Деньчик', 'имя называется — identify прошёл'
        assert match.similarity == pytest.approx(0.75, abs=1e-3)
        assert len(store.gallery(seed.person_id)) == 1, (
            'enroll не прошёл — галерея не должна вырасти'
        )
        assert store.stats()['enroll_rejected_total'] == 1

    def test_score_above_enroll_threshold_does_enroll(self, tmp_path):
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.9,
        )
        seed = store.record_encounter(_combo(0.0))
        theta = float(np.arccos(0.95))  # выше enroll_threshold
        store.record_encounter(_combo(theta))

        assert len(store.gallery(seed.person_id)) == 2
        assert store.stats()['enroll_rejected_total'] == 0

    def test_mature_gallery_still_rejects_below_enroll(self, tmp_path):
        """Прогрев не отменяет защиту #2772, а откладывает её: как только
        галерея набрала ``gallery_warmup_size``, двойное согласие снова
        обязательно."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.9,
            gallery_warmup_size=3,
        )
        # Ракурсы разносим шагом 0.5 рад: соседи дают cos(0.5)=0.878 —
        # выше identify (0.6), ниже enroll (0.9). Шаг обязателен: если
        # слать один и тот же вектор, он после первой же дозаписи совпадёт
        # сам с собой и best-of-gallery станет 1.0, что проверяло бы
        # артефакт теста, а не строгий режим.
        seed = store.record_encounter(_combo(0.0))
        store.record_encounter(_combo(0.5))
        store.record_encounter(_combo(1.0))
        assert len(store.gallery(seed.person_id)) == 3, 'прогрев набрал галерею'
        assert store.stats()['enroll_rejected_total'] == 0

        # Галерея созрела — такой же по величине косинус теперь отвергается.
        store.record_encounter(_combo(1.5))
        assert len(store.gallery(seed.person_id)) == 3, (
            'после прогрева двойное согласие снова в силе'
        )
        assert store.stats()['enroll_rejected_total'] == 1

    def test_first_embedding_of_new_record_is_always_seeded(self, tmp_path):
        """Новая запись сеется первым эмбеддингом безусловно — enroll_threshold
        к семени не применяется (сравнивать ещё не с чем)."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP, enroll_threshold=0.99,
        )
        match = store.record_encounter(_basis(0))
        assert match.is_new is True
        assert len(store.gallery(match.person_id)) == 1
        assert store.stats()['enroll_rejected_total'] == 0


# ============================================================================
# 1b. Прогрев галереи (issue #2771)
# ============================================================================


class TestGalleryWarmup:
    """Пока галерея молодая, дозапись идёт по факту УЗНАВАНИЯ.

    Почему это вообще понадобилось — живой замер на Vision Pi 22.09.2026.
    Один человек за пять минут превратился в ТРИ записи: анфас, опущенная
    голова и тёмные очки. Попарные косинусы между сохранёнными векторами —
    0.538, 0.582 и 0.461, то есть ВЕСЬ внутриперсонный разброс лёг ниже
    ``enroll_threshold`` (0.75). Ни одна галерея не выросла дальше семени
    (`gal=1` у всех трёх), и в сводке ноды копился ``enroll_отклонено``.

    Ключевой момент, который эти тесты и стерегут: запись, которую УЖЕ
    узнали (``sim=0.737`` в живом логе), не попадала в галерею только
    из-за второго порога — 0.737 < 0.75. Именно этот отказ и держал
    галерею размером 1, а галерея размером 1 не переживает смену ракурса.
    """

    def test_warmup_enrolls_score_below_enroll_threshold(self, tmp_path):
        """Косинус между identify и enroll: на молодой галерее дописываем."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.75,
            gallery_warmup_size=5,
        )
        seed = store.record_encounter(_combo(0.0))
        # 0.737 — ровно тот скор, который живой робот отверг 22.09.2026.
        theta = float(np.arccos(0.737))
        match = store.record_encounter(_combo(theta))

        assert match.is_new is False, 'узнали того же человека'
        assert match.person_id == seed.person_id
        assert len(store.gallery(seed.person_id)) == 2, (
            'на прогреве узнанный эмбеддинг обязан попасть в галерею'
        )
        assert store.stats()['enroll_rejected_total'] == 0
        assert store.stats()['enroll_warmup_total'] == 1

    def test_warmup_stops_at_cap(self, tmp_path):
        """Прогрев не бесконечен — ровно ``gallery_warmup_size`` векторов."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.99,
            gallery_warmup_size=4,
        )
        # Шаг 0.2 рад: ближайший сосед даёт cos(0.2)=0.980 — identify
        # (0.6) проходит всегда, enroll (0.99) не проходит никогда, так
        # что после потолка каждая встреча обязана быть отвергнутой.
        #
        # Верхняя граница k подобрана так, чтобы САМЫЙ дальний ракурс всё
        # ещё узнавался галереей, застывшей на [0, 0.2, 0.4, 0.6]:
        # cos(1.4 - 0.6) = 0.697 > identify. Уехав дальше, тест перестал бы
        # проверять прогрев одного человека и начал бы заводить второго —
        # чей прогрев подмешался бы в тот же счётчик. Поэтому ниже стоит и
        # явная проверка, что человек в базе ровно один.
        seed = store.record_encounter(_combo(0.0))
        for k in range(1, 8):
            store.record_encounter(_combo(0.2 * k))

        stats = store.stats()
        assert stats['people'] == 1, 'все встречи — один и тот же человек'
        assert len(store.gallery(seed.person_id)) == 4
        assert stats['enroll_warmup_total'] == 3, 'семя прогревом не считается'
        assert stats['enroll_rejected_total'] == 4, 'после потолка — строгий режим'

    def test_warmup_does_not_apply_to_identify(self, tmp_path):
        """Прогрев трогает ТОЛЬКО дозапись. Порог узнавания не ослабляется:
        кандидат ниже ``identify_threshold`` по-прежнему заводит новую
        запись, даже если галерея молодая. Это сознательная граница —
        иначе прогрев начал бы склеивать разных людей, а не наращивать
        ракурсы одного."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.75,
            gallery_warmup_size=5,
        )
        seed = store.record_encounter(_combo(0.0))
        theta = float(np.arccos(0.50))  # ниже identify_threshold
        match = store.record_encounter(_combo(theta))

        assert match.is_new is True, 'ниже identify — это другой человек'
        assert match.person_id != seed.person_id
        assert len(store.gallery(seed.person_id)) == 1
        assert store.stats()['enroll_warmup_total'] == 0

    def test_warmup_size_is_reported_in_stats(self, tmp_path):
        """Размер прогрева видно в сводке — иначе по логу не отличить
        «галереи молодые» от «прогрев выключен конфигом»."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP, gallery_warmup_size=7,
        )
        assert store.stats()['gallery_warmup_size'] == 7


# ============================================================================
# 1c. Именованная запись побеждает безымянный дубль (issue #2771,
#     живая проверка 23.09.2026: «в очках — незнакомец, без очков —
#     Дэнчик» — прогрев (TestGalleryWarmup выше) чинит РОСТ молодой
#     галереи, но не чинит уже заведённый дубль).
# ============================================================================

# ============================================================================
# 1c. Именованная запись побеждает безымянный дубль (issue #2771,
#     живая проверка 23.09.2026: «в очках — незнакомец, без очков —
#     Дэнчик» — прогрев (TestGalleryWarmup выше) чинит РОСТ молодой
#     галереи, но не чинит уже заведённый дубль).
# ============================================================================
class TestDisambiguateNamedBeatsDuplicate:
    """``_disambiguate``: если лучший best-of-gallery score достаётся
    БЕЗЫМЯННОЙ записи, но ИМЕНОВАННАЯ запись тоже проходит
    ``identify_threshold`` и отстаёт не больше чем на
    ``disambiguation_gap``, а галереи двух записей сами «слипаются»
    (кросс-сходство >= ``identify_threshold``) — отвечаем именем и не
    растим безымянный дубль.

    Геометрия тестов: все эмбеддинги лежат в плоскости span(e0, e1)
    (``_combo(theta)``), где косинус между двумя точками — ``cos(a-b)``
    ровно по построению — так же, как в остальном файле. Числа проверены
    отдельным numpy-расчётом (см. отчёт PR), не только «на глаз».
    """

    @staticmethod
    def _standalone_person(tmp_path, tag, thetas, name=None):
        """Строит ОДНОГО человека в отдельном изолированном хранилище
        (``identify_threshold=0.0``, ``enroll_threshold=0.0`` — единственная
        известная запись матчит сама себя всегда, поэтому ``thetas``
        ложатся в галерею ровно как переданы, без риска зацепить чужую
        запись). Возвращает путь к каталогу записи на диске и её
        ``person_id`` — для последующего ``shutil.copytree`` в общий
        ``root``, где уже будут действовать целевые (строгие) пороги
        теста."""
        src_root = tmp_path / f'src_{tag}'
        store = fs.FaceStore(
            root=str(src_root), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.0, enroll_threshold=0.0,
            gallery_warmup_size=1,
        )
        first = store.record_encounter(_combo(thetas[0]))
        for theta in thetas[1:]:
            store.record_encounter(_combo(theta))
        if name is not None:
            store.attach_name(first.person_id, name)
        return src_root / first.person_id, first.person_id

    def _combined_store(self, tmp_path, people, **store_kwargs):
        """``people`` — список ``(person_dir, person_id)`` от
        ``_standalone_person``. Копирует каждую запись в общий ``root`` и
        открывает НАД НИМ новый ``FaceStore`` с параметрами теста."""
        combined_root = tmp_path / 'combined'
        combined_root.mkdir()
        for person_dir, person_id in people:
            shutil.copytree(person_dir, combined_root / person_id)
        return fs.FaceStore(
            root=str(combined_root), mode=fs.MODE_WORKSHOP, **store_kwargs,
        )

    def test_close_gap_and_sticky_galleries_prefers_named(self, tmp_path):
        """Живой сценарий 07:07:48Z/23.09: дубль обходит именованную
        запись по max score, но зазор мал (0.030 в этом тесте, живой
        замер — 0.047) и галереи «слипаются» — правило обязано выбрать
        имя. Именованная запись выращена НЕСКОЛЬКИМИ ракурсами (0.0..1.0
        рад) — ровно то, что даёт прогрев (gallery_warmup_size) на живом
        роботе; дубль — один-единственный ракурс."""
        named_dir, named_pid = self._standalone_person(
            tmp_path, 'named', [0.0, 0.15, 0.3, 0.5, 1.0], name='Дэнчик',
        )
        dup_dir, dup_pid = self._standalone_person(tmp_path, 'dup', [1.6])

        store = self._combined_store(
            tmp_path, [(named_dir, named_pid), (dup_dir, dup_pid)],
            identify_threshold=0.6, enroll_threshold=0.75,
            disambiguation_gap=0.10,
        )

        match = store.record_encounter(_combo(1.35))

        assert match.name == 'Дэнчик', (
            'должны узнать по имени, а не остаться незнакомцем'
        )
        assert match.person_id == named_pid
        assert match.disambiguated is True
        assert match.is_new is False
        dup_summary = next(
            p for p in store.people() if p['person_id'] == dup_pid
        )
        assert dup_summary['encounter_count'] == 1, (
            'безымянный дубль не растёт этой встречей'
        )
        assert dup_summary['embeddings'] == 1
        assert store.stats()['disambig_named_total'] == 1

    def test_single_close_pair_is_not_a_duplicate_issue_4541(self, tmp_path):
        """issue #4541: живой случай «Кирилл» 0.667 против чужой безымянной
        записи 0.719. Из векторов именованной галереи лишь ОДИН близок
        (>= identify_threshold) к безымянной, остальные далеки (медиана
        ниже порога) - раньше максимум по одной паре «доказывал» дубль и
        встреча уходила именованной записи. Теперь решает медиана:
        победитель - безымянная запись, ``disambiguated=False``."""
        named_dir, named_pid = self._standalone_person(
            tmp_path, 'named', [0.0, 0.1, 0.2, 0.3, 1.5], name='Кирилл',
        )
        other_dir, other_pid = self._standalone_person(
            tmp_path, 'other', [1.3, 2.3, 2.4, 2.5, 2.6, 2.7],
        )
        store = self._combined_store(
            tmp_path, [(named_dir, named_pid), (other_dir, other_pid)],
            identify_threshold=0.6, enroll_threshold=0.99,
            disambiguation_gap=0.10,
        )
        # noqa: SLF001 - тест внутренностей намеренно
        cross = store._gallery_cross_similarity(
            store._records[other_pid], store._records[named_pid],
        )
        pair_max = max(
            float(np.dot(x, y))
            for x in store._records[other_pid].embeddings
            for y in store._records[named_pid].embeddings
        )
        assert pair_max >= 0.6, 'сетап: одна пара обязана пройти порог'
        assert cross < 0.6, 'сетап: медиана обязана остаться ниже порога'

        match = store.record_encounter(_combo(1.0))

        assert match.disambiguated is False
        assert match.person_id == other_pid
        assert match.name is None
        assert store.stats()['disambig_named_total'] == 0

    def test_real_duplicate_majority_of_pairs_still_merges_issue_4541(
        self, tmp_path,
    ):
        """Настоящий дубль: у БОЛЬШИНСТВА векторов меньшей (именованной)
        галереи есть близкая пара в безымянной - медиана >= порога,
        правило срабатывает, как раньше."""
        named_dir, named_pid = self._standalone_person(
            tmp_path, 'named', [0.0, 0.15, 0.3, 0.5, 1.0], name='Кирилл',
        )
        dup_dir, dup_pid = self._standalone_person(
            tmp_path, 'dup', [1.6, 1.2, 0.9, 0.4, 0.1, 1.4],
        )
        store = self._combined_store(
            tmp_path, [(named_dir, named_pid), (dup_dir, dup_pid)],
            identify_threshold=0.6, enroll_threshold=0.99,
            disambiguation_gap=0.10,
        )
        cross = store._gallery_cross_similarity(
            store._records[dup_pid], store._records[named_pid],
        )
        assert cross >= 0.6, 'сетап: галереи слипаются по медиане'

        match = store.record_encounter(_combo(1.35))

        assert match.disambiguated is True
        assert match.person_id == named_pid
        assert match.name == 'Кирилл'

    def test_identify_also_reports_disambiguation(self, tmp_path):
        """identify() (read-only) обязан согласовываться с
        record_encounter — иначе диагностика (Telegram/health) и реальное
        узнавание расходились бы во мнении, кто есть кто. И, в отличие
        от record_encounter, ничего не дописывает."""
        named_dir, named_pid = self._standalone_person(
            tmp_path, 'named', [0.0, 0.15, 0.3, 0.5, 1.0], name='Дэнчик',
        )
        dup_dir, dup_pid = self._standalone_person(tmp_path, 'dup', [1.6])

        store = self._combined_store(
            tmp_path, [(named_dir, named_pid), (dup_dir, dup_pid)],
            identify_threshold=0.6, enroll_threshold=0.75,
            disambiguation_gap=0.10,
        )
        gallery_before = len(store.gallery(named_pid))

        match = store.identify(_combo(1.35))

        assert match is not None
        assert match.name == 'Дэнчик'
        assert match.person_id == named_pid
        assert match.disambiguated is True
        assert len(store.gallery(named_pid)) == gallery_before, (
            'identify() ничего не дописывает'
        )

    def test_gap_too_large_keeps_duplicate_unresolved(self, tmp_path):
        """Живой сценарий 06:35:55Z/23.09: именованная запись (в этом
        тесте — 0.454) НЕ проходит identify_threshold вовсе — правило не
        должно её выбрать, человек остаётся незнакомцем (не покрытая
        пока часть issue #2771, см. докстринг DEFAULT_DISAMBIGUATION_GAP:
        настоящий sweep по ADR-0123 §6 решит и её)."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.75,
            disambiguation_gap=0.10,
        )
        named = store.record_encounter(_combo(0.0))
        store.attach_name(named.person_id, 'Дэнчик')
        duplicate = store.record_encounter(_combo(1.2))

        match = store.record_encounter(_combo(1.1))

        assert match.disambiguated is False
        assert match.person_id == duplicate.person_id
        assert match.name is None, (
            'именованная запись не прошла identify - остаётся незнакомец'
        )
        assert store.stats()['disambig_named_total'] == 0

    def test_unrelated_galleries_do_not_merge_despite_close_scores(
        self, tmp_path,
    ):
        """Защита от дыры «чужой получает имя хозяина» (исходный симптом
        issue #2771 - тёща опознана как «Деньчик»): даже если ОБЕ записи
        проходят identify_threshold с маленьким зазором, правило не
        срабатывает, когда сами галереи не похожи друг на друга (кросс-
        сходство ниже identify_threshold) - верный признак, что речь НЕ
        о дубле одного человека, а о случайном совпадении с двумя
        разными людьми в один момент."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.75,
            disambiguation_gap=0.10,
        )
        unnamed = store.record_encounter(_combo(0.0))
        named = store.record_encounter(_combo(1.5))
        store.attach_name(named.person_id, 'Деньчик')

        # noqa: SLF001 - тест внутренностей намеренно
        cross = store._gallery_cross_similarity(
            store._records[unnamed.person_id], store._records[named.person_id],
        )
        assert cross < 0.6, (
            'сетап теста должен обеспечивать несвязанные галереи'
        )

        match = store.record_encounter(_combo(0.7))

        assert match.disambiguated is False
        assert match.person_id == unnamed.person_id
        assert match.name is None, (
            'разные, непохожие друг на друга галереи не должны склеиваться '
            'в одно имя только из-за случайно близких score к query'
        )
        assert store.stats()['disambig_named_total'] == 0

    def test_stranger_below_threshold_never_gets_a_name(self, tmp_path):
        """Отрицательный тест минимального контракта: эмбеддинг, который
        вообще не проходит identify_threshold ни к одной записи, не
        должен получить имя ни при каких обстоятельствах - disambiguate
        применяется ТОЛЬКО когда лучший скор уже прошёл порог."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.75,
            disambiguation_gap=0.10,
        )
        named = store.record_encounter(_combo(0.0))
        store.attach_name(named.person_id, 'Дэнчик')

        far = _combo(float(np.pi / 2))  # cos(pi/2)=0.0 - далеко от всех
        match = store.record_encounter(far)

        assert match.is_new is True
        assert match.name is None
        assert match.disambiguated is False
        assert store.stats()['disambig_named_total'] == 0

    def test_named_already_on_top_is_unaffected(self, tmp_path):
        """Обычное узнавание (топ уже именован) не должно трогаться
        правилом вообще - regression-guard, что disambiguate не меняет
        поведение вне своего узкого случая."""
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.6, enroll_threshold=0.9,
            disambiguation_gap=0.10, gallery_warmup_size=1,
        )
        named = store.record_encounter(_combo(0.0))
        store.attach_name(named.person_id, 'Дэнчик')

        match = store.record_encounter(_noisy_copy(_combo(0.0)))
        assert match.disambiguated is False
        assert match.person_id == named.person_id
        assert match.name == 'Дэнчик'
        assert store.stats()['disambig_named_total'] == 0

    def test_named_candidate_further_down_scored_list_is_still_found(
        self, tmp_path,
    ):
        """Именованный кандидат необязательно второй в _score_all - если
        между ним и топом затесались ЕЩЁ безымянные дубли (здесь их два),
        правило обязано пройти дальше по списку, а не остановиться на
        первом безымянном runner-up."""
        named_dir, named_pid = self._standalone_person(
            tmp_path, 'named', [0.0, 0.15, 0.3, 0.5, 1.0], name='Дэнчик',
        )
        dup_a_dir, dup_a_pid = self._standalone_person(
            tmp_path, 'dup_a', [1.6],
        )
        dup_b_dir, dup_b_pid = self._standalone_person(
            tmp_path, 'dup_b', [1.3],
        )

        store = self._combined_store(
            tmp_path,
            [
                (named_dir, named_pid),
                (dup_a_dir, dup_a_pid),
                (dup_b_dir, dup_b_pid),
            ],
            identify_threshold=0.6, enroll_threshold=0.75,
            disambiguation_gap=0.10,
        )

        match = store.record_encounter(_combo(1.35))

        assert match.disambiguated is True
        assert match.person_id == named_pid
        assert match.name == 'Дэнчик'
        for dup_pid in (dup_a_pid, dup_b_pid):
            summary = next(
                p for p in store.people() if p['person_id'] == dup_pid
            )
            assert summary['encounter_count'] == 1, (
                'дубли не растут этой встречей'
            )


def _look(look: int, shot: int, closeness: float = 0.97) -> np.ndarray:
    """Кадр ``shot`` вида ``look``: два кадра одного вида похожи на ``closeness`` в квадрате (0.94), разных видов - никак."""
    vector = np.zeros(DIM, dtype=np.float32)
    vector[look] = closeness
    vector[10 + shot] = np.sqrt(1.0 - closeness ** 2)
    return vector


class TestGalleryEviction:
    """Какой вектор уходит из полной галереи (ADR-0123 §4.1, ``face_store.extra_vector``)."""

    def test_repeat_leaves_before_a_rare_look(self):
        """Прежде первым уходил самый непохожий: у Литвина из 431 встречи остался один поворот (робот, 28.12.2026)."""
        usual, rare = [_look(0, shot) for shot in range(4)], 0.6 * _basis(0) + 0.8 * _basis(1)
        gallery = [*usual, rare]
        gone = fs.extra_vector(gallery)
        assert gone < 4, 'редкий вид остаётся, уходит повтор привычного'

    def test_repeat_farther_from_the_medoid_leaves(self):
        """Из пары похожих остаётся тот, что ближе к середине: якорь галереи не вымывается (issue #2772)."""
        gallery = [_combo(theta) for theta in (0.0, 0.03, 0.05, 0.9)]
        assert fs.extra_vector(gallery) != 2, 'theta=0.05 - медоид'
        assert fs.extra_vector(gallery) in (0, 1)

    def test_nobody_like_him_leaves_first(self):
        """Одиночка, ни на кого в галерее не похожий, - след ошибочной склейки: уходит раньше повторов."""
        gallery = [_look(0, 0), _look(0, 1), _basis(5), _look(0, 2)]
        assert fs.extra_vector(gallery) == 2

    def test_two_shots_of_an_unlike_look_stay(self):
        """Маска в руке не похожа на ту же маску на кресле (0.20), но снята дважды: последние два кадра - не повтор."""
        gallery = [_combo(0.0), _look(2, 0), _combo(0.7), _look(2, 1), _combo(1.4)]
        gone = fs.extra_vector(gallery)
        assert gone in (0, 2, 4)

    def test_without_repeats_the_farthest_leaves(self):
        """Повторов нет - как раньше: самый далёкий от середины."""
        gallery = [_combo(theta) for theta in (0.0, 0.7, 1.4, 2.1)]
        assert fs.extra_vector(gallery) == 3

    def test_anchor_stays_when_only_one_fits(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP, max_embeddings=1)
        first = store.record_encounter(_basis(0))
        store.record_encounter(_combo(0.1))
        assert np.allclose(store.gallery(first.person_id)[0], _basis(0), atol=1e-6)

    def test_merged_look_is_not_forgotten(self, tmp_path):
        """«Это тоже он»: новый вид, который человек присоединил к полной галерее, остаётся - и через полсотни привычных встреч."""
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP, max_embeddings=20)
        known = store.record_encounter(_look(0, 0)).person_id
        store.attach_name(known, 'Литвин')
        for shot in range(1, 40):
            store.record_encounter(_look(0, shot))
        strangers = {store.record_encounter(_look(1, 40 + shot)).person_id for shot in range(3)}
        assert len(strangers) == 1 and known not in strangers

        assert store.merge(known, strangers.pop())
        assert store.identify(_look(1, 50)).name == 'Литвин'
        for shot in range(60, 110):
            assert store.record_encounter(_look(0, shot)).name == 'Литвин'
        assert store.identify(_look(1, 51)).name == 'Литвин'
        assert len(store.gallery(known)) == 20


# ============================================================================
# 3. Ротация снимков встреч (ADR-0123 §4.1)
# ============================================================================

class TestSnapshotRotation:

    def test_reference_never_rotates_encounters_do(self, tmp_path):
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP, keep_encounters=3,
        )
        base = _combo(0.0)
        ref_bytes = _jpeg('reference')
        match = store.record_encounter(base, snapshot=ref_bytes)
        person_dir = tmp_path / match.person_id

        assert (person_dir / 'reference.jpg').read_bytes() == ref_bytes

        # 5 дополнительных встреч, каждая со своим снимком — эталон не
        # должен ротироваться, а в encounters/ должно остаться не больше
        # keep_encounters файлов.
        for i in range(5):
            theta = 0.001 * (i + 1)  # исчезающе малое смещение — тот же человек
            store.record_encounter(_combo(theta), snapshot=_jpeg(f'enc-{i}'))

        assert (person_dir / 'reference.jpg').read_bytes() == ref_bytes, (
            'эталонный снимок не ротируется никогда'
        )
        encounter_files = list((person_dir / 'encounters').glob('*_face.jpg'))
        assert len(encounter_files) == 3

        meta = json.loads((person_dir / 'meta.json').read_text(encoding='utf-8'))
        assert len(meta['encounters']) == 3
        # Последние по времени снимки должны остаться (enc-2, enc-3, enc-4)
        kept_names = {e['face_snapshot'] for e in meta['encounters']}
        assert kept_names == {
            p.name for p in encounter_files
        }


# ============================================================================
# 4. Гейтинг по режимам (ADR-0123 §2)
# ============================================================================

class TestModeGating:

    def test_workshop_persists_strangers_across_restart(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        match = store.record_encounter(_basis(0), snapshot=_jpeg('a'))
        assert (tmp_path / match.person_id / 'meta.json').exists()
        assert (tmp_path / match.person_id / 'embeddings.npy').exists()

        restarted = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        found = restarted.identify(_basis(0))
        assert found is not None
        assert found.person_id == match.person_id

    def test_exhibition_strangers_are_memory_only(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_EXHIBITION)
        match = store.record_encounter(_basis(0), snapshot=_jpeg('a'))

        # ничего не должно было попасть на диск для незнакомца
        assert not (tmp_path / match.person_id).exists()
        assert store.people()[0]['has_snapshot'] is False

        restarted = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_EXHIBITION)
        assert restarted.identify(_basis(0)) is None
        assert restarted.people() == []

    def test_exhibition_named_person_persists_with_snapshot(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_EXHIBITION)
        match = store.record_encounter(_basis(0))
        store.attach_name(match.person_id, 'Денис')
        store.record_encounter(_noisy_copy(_basis(0)), snapshot=_jpeg('a'))

        person_dir = tmp_path / match.person_id
        assert person_dir.exists()
        assert (person_dir / 'reference.jpg').exists()

    def test_strict_mode_never_creates_strangers(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_STRICT)
        m1 = store.record_encounter(_basis(0))
        m2 = store.record_encounter(_basis(0))
        assert m1.is_new is True and m2.is_new is True, (
            'strict не запоминает — каждая встреча с незнакомцем эфемерна'
        )
        assert store.people() == []
        assert store.identify(_basis(0)) is None
        assert list(tmp_path.iterdir()) == []

    def test_strict_mode_known_person_gets_single_centroid_no_snapshots(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        match = store.record_encounter(_basis(0))
        store.attach_name(match.person_id, 'Денис')
        store.set_mode(fs.MODE_STRICT)

        store.record_encounter(_noisy_copy(_basis(0)), snapshot=_jpeg('x'))
        store.record_encounter(_noisy_copy(_basis(0), seed=1), snapshot=_jpeg('y'))

        gallery = store.gallery(match.person_id)
        assert len(gallery) == 1, 'strict хранит один центроид, не галерею'
        person_dir = tmp_path / match.person_id
        assert not (person_dir / 'reference.jpg').exists()
        assert not (person_dir / 'encounters').exists() or not list(
            (person_dir / 'encounters').iterdir()
        )


# ============================================================================
# 5. Переходы режимов (ADR-0123 §5)
# ============================================================================

class TestModeTransitions:

    def test_workshop_to_exhibition_drops_strangers_keeps_named(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        stranger = store.record_encounter(_basis(0))
        named = store.record_encounter(_basis(2))
        store.attach_name(named.person_id, 'Денис')

        store.set_mode(fs.MODE_EXHIBITION)

        ids = {p['person_id'] for p in store.people()}
        assert named.person_id in ids
        assert stranger.person_id not in ids
        assert not (tmp_path / stranger.person_id).exists()
        assert (tmp_path / named.person_id).exists()

    def test_any_mode_to_strict_deletes_snapshots_and_strangers_collapses_gallery(
        self, tmp_path,
    ):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        stranger = store.record_encounter(_basis(0))
        named = store.record_encounter(_basis(2), snapshot=_jpeg('ref'))
        store.attach_name(named.person_id, 'Денис')
        store.record_encounter(_noisy_copy(_basis(2)), snapshot=_jpeg('enc-1'))

        store.set_mode(fs.MODE_STRICT)

        assert store.identify(_basis(0)) is None
        assert stranger.person_id not in {p['person_id'] for p in store.people()}
        assert not (tmp_path / stranger.person_id).exists()

        named_dir = tmp_path / named.person_id
        assert named_dir.exists()
        assert not (named_dir / 'reference.jpg').exists()
        assert len(store.gallery(named.person_id)) == 1

    def test_softer_mode_restores_nothing(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        stranger = store.record_encounter(_basis(0))
        named = store.record_encounter(_basis(2), snapshot=_jpeg('ref'))
        store.attach_name(named.person_id, 'Денис')

        store.set_mode(fs.MODE_STRICT)
        store.set_mode(fs.MODE_WORKSHOP)  # обратно в мягкий режим

        assert store.identify(_basis(0)) is None, 'незнакомец не воскресает'
        assert len(store.gallery(named.person_id)) == 1, (
            'галерея не восстанавливается до множественной'
        )
        assert not (tmp_path / named.person_id / 'reference.jpg').exists()


# ============================================================================
# 6. attach_name переживает рестарт
# ============================================================================

class TestAttachNameAndPersistence:

    def test_attach_name_survives_restart(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        match = store.record_encounter(_basis(0))
        ok = store.attach_name(match.person_id, 'Денис', speaker_id='sp-1')
        assert ok is True

        restarted = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        found = restarted.identify(_basis(0))
        assert found is not None
        assert found.person_id == match.person_id
        assert found.name == 'Денис'
        assert restarted.find_by_speaker('sp-1') == match.person_id

    def test_attach_name_unknown_person_returns_false(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        assert store.attach_name('does-not-exist', 'Кто-то') is False


# ============================================================================
# 6a. Голос без имени (ADR-0164 §4.2, #3781)
# ============================================================================

class TestUnnamedVoice:
    """Человек ещё не представился: голос связан с лицом отдельным полем - до первого имени."""

    @staticmethod
    def _store(root, mode=fs.MODE_WORKSHOP):
        return fs.FaceStore(root=str(root), mode=mode)

    @staticmethod
    def _voices(store, person_id):
        person = next(p for p in store.people() if p['person_id'] == person_id)
        return person['name'], person['speaker_id'], person['unnamed_voice']

    def test_link_survives_restart_and_gives_no_name(self, tmp_path):
        store = self._store(tmp_path)
        face = store.record_encounter(_basis(0)).person_id
        assert self._voices(store, face) == (None, None, None)

        assert fs.link_voice(store, face, 'sp-guest', '') is True

        restarted = self._store(tmp_path)
        assert self._voices(restarted, face) == (None, None, 'sp-guest')
        assert restarted.find_by_speaker('sp-guest') is None, 'голос без имени лицо за собой не закрепляет'
        assert fs.link_voice(restarted, face, 'sp-guest', '') is False, 'связь уже есть - писать нечего'

    def test_voice_moves_to_the_last_proven_face(self, tmp_path):
        store = self._store(tmp_path)
        before = store.record_encounter(_basis(0)).person_id
        after = store.record_encounter(_basis(3)).person_id
        fs.link_voice(store, before, 'sp-guest', '')

        assert fs.link_voice(store, after, 'sp-guest', '') is True

        restarted = self._store(tmp_path)
        assert self._voices(restarted, before) == (None, None, None)
        assert self._voices(restarted, after) == (None, None, 'sp-guest')

    def test_voice_with_a_name_replaces_the_unnamed_link(self, tmp_path):
        """Человек представился: связь с именем главнее, а без имени этого голоса нет больше ни у одного лица."""
        store = self._store(tmp_path)
        face = store.record_encounter(_basis(0)).person_id
        other = store.record_encounter(_basis(3)).person_id
        fs.link_voice(store, face, 'sp-old', '')
        fs.link_voice(store, other, 'sp-denis', '')

        assert fs.link_voice(store, face, 'sp-denis', 'Денис') is True

        restarted = self._store(tmp_path)
        assert self._voices(restarted, face) == ('Денис', 'sp-denis', None)
        assert self._voices(restarted, other) == (None, None, None)
        assert restarted.find_by_speaker('sp-denis') == face

    def test_name_given_by_hand_keeps_the_link(self, tmp_path):
        store = self._store(tmp_path)
        face = store.record_encounter(_basis(0)).person_id
        fs.link_voice(store, face, 'sp-guest', '')

        store.attach_name(face, 'Денис')

        assert self._voices(self._store(tmp_path), face) == ('Денис', None, 'sp-guest')

    def test_unknown_face_takes_the_voice_from_nobody(self, tmp_path):
        store = self._store(tmp_path)
        face = store.record_encounter(_basis(0)).person_id
        fs.link_voice(store, face, 'sp-guest', '')

        assert fs.link_voice(store, 'does-not-exist', 'sp-guest', '') is False
        assert self._voices(store, face) == (None, None, 'sp-guest')

    def test_record_written_before_the_field_has_no_link(self, tmp_path):
        person_dir = tmp_path / 'legacy'
        person_dir.mkdir()
        _write_legacy_meta(person_dir, 'legacy')
        assert self._voices(self._store(tmp_path), 'legacy') == ('Деньчик', 'sp-denchik', None)

    def test_exhibition_keeps_the_link_in_memory_only(self, tmp_path):
        store = self._store(tmp_path, fs.MODE_EXHIBITION)
        face = store.record_encounter(_basis(0)).person_id

        assert fs.link_voice(store, face, 'sp-guest', '') is True

        assert self._voices(store, face) == (None, None, 'sp-guest')
        assert not (tmp_path / face).exists(), 'незнакомец выставки на диск не попадает и со связью'

    def test_epithet_is_shared_with_the_voice_the_person_speaks_with(self, tmp_path):
        """Оба голоса у записи - только когда голос с именем удалён: человек говорит безымянным."""
        store = self._store(tmp_path)
        face = store.record_encounter(_basis(0)).person_id
        fs.link_voice(store, face, 'sp-deleted', 'Денис')
        assert [row.speaker_id for row in fs.epithet_rows(store)] == ['sp-deleted']

        fs.link_voice(store, face, 'sp-guest', '')

        assert self._voices(store, face) == ('Денис', 'sp-deleted', 'sp-guest')
        assert [row.speaker_id for row in fs.epithet_rows(store)] == ['sp-guest']


# ============================================================================
# 7. merge
# ============================================================================

class TestMerge:

    def test_merge_moves_embeddings_and_snapshots_removes_drop(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        keep = store.record_encounter(_basis(0), snapshot=_jpeg('keep-ref'))
        store.attach_name(keep.person_id, 'Денис')
        drop = store.record_encounter(_basis(3), snapshot=_jpeg('drop-ref'))
        store.record_encounter(_noisy_copy(_basis(3)), snapshot=_jpeg('drop-enc'))

        ok = store.merge(keep.person_id, drop.person_id)
        assert ok is True

        assert not (tmp_path / drop.person_id).exists()
        ids = {p['person_id'] for p in store.people()}
        assert drop.person_id not in ids
        assert keep.person_id in ids

        gallery = store.gallery(keep.person_id)
        assert len(gallery) >= 2  # эмбеддинги drop'а перенесены

        keep_dir = tmp_path / keep.person_id
        assert (keep_dir / 'reference.jpg').read_bytes() == _jpeg('keep-ref')
        moved = list((keep_dir / 'encounters').glob('merged-*'))
        assert len(moved) >= 1

    def test_merge_unknown_ids_returns_false(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        real = store.record_encounter(_basis(0))
        assert store.merge(real.person_id, 'ghost') is False
        assert store.merge('ghost', real.person_id) is False
        assert store.merge(real.person_id, real.person_id) is False


# ============================================================================
# 8. forget
# ============================================================================

class TestForget:

    @pytest.mark.parametrize('mode', list(fs.VALID_MODES))
    def test_forget_removes_everything(self, tmp_path, mode):
        store = fs.FaceStore(root=str(tmp_path), mode=mode)
        match = store.record_encounter(_basis(0), snapshot=_jpeg('x'))
        if mode != fs.MODE_STRICT:
            # в strict незнакомец эфемерен — привяжем имя, чтобы было что забыть
            pass
        if mode == fs.MODE_STRICT:
            # strict не создаёт запись из незнакомца — сделаем известным заранее
            store2 = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
            match = store2.record_encounter(_basis(1))
            store2.attach_name(match.person_id, 'Денис')
            store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_STRICT)

        assert store.forget(match.person_id) is True
        assert match.person_id not in {p['person_id'] for p in store.people()}
        assert not (tmp_path / match.person_id).exists()
        assert store.forget(match.person_id) is False  # повторно — не падает


# ============================================================================
# 9. max_strangers
# ============================================================================

class TestMaxStrangers:

    def test_evicts_least_recently_seen_stranger_never_named(self, tmp_path):
        clock = {'t': 0.0}
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP, max_strangers=2,
            clock=lambda: clock['t'],
        )

        clock['t'] = 1.0
        named = store.record_encounter(_basis(5))
        store.attach_name(named.person_id, 'Денис')

        clock['t'] = 2.0
        oldest_stranger = store.record_encounter(_basis(0))
        clock['t'] = 3.0
        store.record_encounter(_basis(1))
        # третий незнакомец переполняет лимит (2) -> вытесняется самый давний
        clock['t'] = 4.0
        newest_stranger = store.record_encounter(_basis(2))

        ids = {p['person_id'] for p in store.people()}
        assert named.person_id in ids, 'знакомого никогда не вытесняют'
        assert oldest_stranger.person_id not in ids
        assert newest_stranger.person_id in ids
        strangers = [p for p in store.people() if p['is_stranger']]
        assert len(strangers) == 2


# ============================================================================
# 10. Битые метаданные не роняют конструктор
# ============================================================================

class TestCorruptMetadata:

    def test_corrupt_meta_json_is_skipped_not_fatal(self, tmp_path):
        good_dir = tmp_path / 'good-person'
        good_dir.mkdir()
        (good_dir / 'meta.json').write_text(
            json.dumps({
                'person_id': 'good-person',
                'name': 'Денис',
                'speaker_id': None,
                'created_at': 1.0,
                'encounter_count': 1,
                'last_encounter_ts': 1.0,
                'has_reference_snapshot': False,
                'encounters': [],
                'mode_recorded': 'workshop',
                # issue #2772/#2773: без совпадающей версии галерея этой
                # записи была бы отброшена при загрузке (см.
                # TestEmbeddingVersion ниже) — этот тест проверяет ДРУГОЕ
                # поведение (устойчивость к битым СОСЕДНИМ записям), поэтому
                # версия здесь намеренно актуальная.
                'embedding_version': fs.CURRENT_EMBEDDING_VERSION,
            }),
            encoding='utf-8',
        )
        np.save(good_dir / 'embeddings.npy', _basis(0).reshape(1, -1))

        bad_dir = tmp_path / 'bad-person'
        bad_dir.mkdir()
        (bad_dir / 'meta.json').write_text('{not valid json', encoding='utf-8')

        mismatched_dir = tmp_path / 'mismatched-person'
        mismatched_dir.mkdir()
        (mismatched_dir / 'meta.json').write_text(
            json.dumps({'person_id': 'someone-else'}), encoding='utf-8',
        )

        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)

        ids = {p['person_id'] for p in store.people()}
        assert ids == {'good-person'}
        found = store.identify(_basis(0))
        assert found is not None
        assert found.person_id == 'good-person'
        assert found.name == 'Денис'


# ============================================================================
# 11. Версия эмбеддинга (issue #2772, #2773)
# ============================================================================

def _write_legacy_meta(person_dir: Path, person_id: str, **overrides: object) -> None:
    """Записать meta.json «руками», как лежал бы он на диске ДО этой
    карточки — помогает тестам подделать старую/отсутствующую версию
    эмбеддинга, не проходя через актуальный ``FaceStore._persist_record``
    (который теперь всегда пишет ``embedding_version`` сам)."""
    payload = {
        'person_id': person_id,
        'name': 'Деньчик',
        'speaker_id': 'sp-denchik',
        'created_at': 1.0,
        'encounter_count': 23,
        'last_encounter_ts': 5.0,
        'has_reference_snapshot': True,
        'encounters': [],
        'mode_recorded': 'workshop',
    }
    payload.update(overrides)
    (person_dir / 'meta.json').write_text(
        json.dumps(payload), encoding='utf-8',
    )


class TestEmbeddingVersion:

    def test_stale_version_drops_gallery_keeps_identity(self, tmp_path, caplog):
        """issue #2772/#2773: запись с версией эмбеддинга, не совпадающей
        с текущей, теряет ГАЛЕРЕЮ (несравнимые вектора), но сохраняет имя,
        speaker_id, эталонный снимок и счётчик встреч — это по-прежнему
        тот же человек, просто без (пока ещё) ни одного вектора в новой
        системе координат."""
        person_dir = tmp_path / 'b49470e1'
        person_dir.mkdir()
        _write_legacy_meta(person_dir, 'b49470e1', embedding_version=1)
        np.save(
            person_dir / 'embeddings.npy',
            np.stack([_basis(0), _basis(1), _basis(2)]),
        )
        (person_dir / 'reference.jpg').write_bytes(_jpeg('ref'))

        with caplog.at_level(logging.WARNING):
            store = fs.FaceStore(
                root=str(tmp_path), mode=fs.MODE_WORKSHOP,
                embedding_version=2,
            )

        people = store.people()
        assert len(people) == 1
        person = people[0]
        assert person['person_id'] == 'b49470e1'
        assert person['name'] == 'Деньчик'
        assert person['has_snapshot'] is True
        assert person['embeddings'] == 0
        assert person['gallery_cohesion'] is None
        assert store.gallery('b49470e1') == []
        assert store.find_by_speaker('sp-denchik') == 'b49470e1'
        assert (person_dir / 'reference.jpg').exists()
        assert any(
            'b49470e1' in rec.message and '1' in rec.message and '2' in rec.message
            for rec in caplog.records
        ), 'предупреждение обязано называть person_id и обе версии'

    def test_missing_version_field_is_treated_as_stale(self, tmp_path):
        """meta.json старее самого поля ``embedding_version`` (до этой
        карточки) — трактуется как несовпадение, не как «версия 1 по
        умолчанию»: угадывать здесь опаснее, чем честно сбросить галерею."""
        person_dir = tmp_path / 'legacy-no-field'
        person_dir.mkdir()
        _write_legacy_meta(person_dir, 'legacy-no-field')  # без embedding_version
        np.save(person_dir / 'embeddings.npy', _basis(0).reshape(1, -1))

        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)

        person = store.people()[0]
        assert person['person_id'] == 'legacy-no-field'
        assert person['name'] == 'Деньчик'
        assert person['embeddings'] == 0

    def test_matching_version_keeps_gallery(self, tmp_path):
        person_dir = tmp_path / 'fresh-person'
        person_dir.mkdir()
        _write_legacy_meta(
            person_dir, 'fresh-person', embedding_version=fs.CURRENT_EMBEDDING_VERSION,
        )
        np.save(person_dir / 'embeddings.npy', _basis(0).reshape(1, -1))

        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)

        person = store.people()[0]
        assert person['embeddings'] == 1
        assert store.identify(_basis(0)) is not None

    def test_record_survives_restart_with_empty_gallery_after_drop(self, tmp_path):
        """После сброса галереи (версия устарела) запись не мертва и не
        теряется на следующей загрузке: имя/speaker_id/эталон пережили
        и первый, и повторный рестарт — пустая галерея персистентна, а
        не «забывается» откатом к диску. Заново копить эмбеддинги в неё
        может либо обычный ``record_encounter`` с достаточно похожим
        вектором (сработает как для любой галереи из 0 элементов — она
        не участвует в ``_score_all``, поэтому первая же встреча после
        сброса заведёт СВОЙ person_id, а не допишется сюда сама по
        себе), либо явный ``merge()`` от шва «Знакомый» — то и другое
        вне контракта этого теста."""
        person_dir = tmp_path / 'b49470e1'
        person_dir.mkdir()
        _write_legacy_meta(person_dir, 'b49470e1', embedding_version=1)
        np.save(person_dir / 'embeddings.npy', _basis(0).reshape(1, -1))

        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        assert store.gallery('b49470e1') == []

        restarted = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        person = restarted.people()[0]
        assert person['person_id'] == 'b49470e1'
        assert person['embeddings'] == 0
        assert person['name'] == 'Деньчик'


# ============================================================================
# 12. gallery_cohesion (issue #2772, #2775)
# ============================================================================

class TestGalleryCohesion:

    def test_none_for_zero_or_one_embeddings(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        store.record_encounter(_basis(0))

        person = store.people()[0]
        assert person['gallery_cohesion'] is None
        assert store.stats()['gallery_cohesion'] is None

    def test_is_median_pairwise_cosine(self, tmp_path):
        store = fs.FaceStore(
            root=str(tmp_path), mode=fs.MODE_WORKSHOP, enroll_threshold=0.5,
        )
        thetas = [0.0, 0.1, 0.2]
        store.record_encounter(_combo(thetas[0]))
        for t in thetas[1:]:
            store.record_encounter(_combo(t))

        # Косинус между _combo(a) и _combo(b) — ровно cos(a - b) (см.
        # докстринг _combo), независимая от модуля формула для ожидания.
        pairwise = sorted([
            math.cos(thetas[1] - thetas[0]),
            math.cos(thetas[2] - thetas[0]),
            math.cos(thetas[2] - thetas[1]),
        ])
        expected_median = pairwise[1]

        person = store.people()[0]
        assert person['gallery_cohesion'] == pytest.approx(expected_median, abs=1e-5)
        assert store.stats()['gallery_cohesion'] == pytest.approx(
            expected_median, abs=1e-5
        )

    def test_healthy_vs_poisoned_gallery_cohesion_contrast(self, tmp_path):
        """Синтетическая версия живого разбора issue #2772: здоровая
        галерея (один и тот же человек, микро-шум) должна давать
        cohesion в районе ~0.9+, отравленная (несколько ортогональных
        «личностей» под одним именем) — заметно ниже. Числа взяты из
        карточки: здоровая ~0.9, отравленная ~0.3."""
        healthy = fs.FaceStore(
            root=str(tmp_path / 'healthy'), mode=fs.MODE_WORKSHOP,
            enroll_threshold=0.5,
        )
        healthy.record_encounter(_basis(0))
        for seed in range(1, 6):
            healthy.record_encounter(_noisy_copy(_basis(0), scale=0.01, seed=seed))
        healthy_cohesion = healthy.people()[0]['gallery_cohesion']

        poisoned = fs.FaceStore(
            root=str(tmp_path / 'poisoned'), mode=fs.MODE_WORKSHOP,
            identify_threshold=0.0, enroll_threshold=0.0,
        )
        # identify_threshold=0.0 заставляет ВСЁ подряд матчиться в одну
        # запись — синтетическая имитация «трёх разных людей под одним
        # именем» из живого разбора #2772 (там порог 0.45 сделал то же
        # самое на реальных лицах).
        poisoned.record_encounter(_basis(0))
        poisoned.record_encounter(_basis(1))
        poisoned.record_encounter(_basis(2))
        poisoned_cohesion = poisoned.people()[0]['gallery_cohesion']

        assert healthy_cohesion > 0.9
        assert poisoned_cohesion < 0.3
        assert healthy_cohesion > poisoned_cohesion


# ============================================================================
# Разное: валидация входа
# ============================================================================

class TestValidation:

    def test_invalid_mode_raises(self, tmp_path):
        with pytest.raises(ValueError):
            fs.FaceStore(root=str(tmp_path), mode='ultra-secret')

    def test_embedding_dim_mismatch_raises(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        store.record_encounter(_basis(0))
        with pytest.raises(ValueError):
            store.record_encounter(np.zeros(10, dtype=np.float32))

    def test_stats_reports_mode_and_counts(self, tmp_path):
        store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
        match = store.record_encounter(_basis(0))
        store.attach_name(match.person_id, 'Денис')
        store.record_encounter(_basis(3))  # незнакомец

        stats = store.stats()
        assert stats['mode'] == fs.MODE_WORKSHOP
        assert stats['people'] == 2
        assert stats['named'] == 1
        assert stats['strangers'] == 1
        assert stats['embeddings'] == 2
        assert stats['disk_bytes'] >= 0
