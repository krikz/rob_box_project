#!/usr/bin/env python3
"""vision_face_node — детекция и узнавание лица на AI HAT+ (ADR-0089 Phase 2).

Сабкласс ``VisionHailoNode``: переиспользует всю инфраструктуру ноды
(шов «Взгляд» gaze.py, поллинг кадров, degraded-state policy, публикацию
``VisionEvent``), меняя только три вещи:

  1. HEF loader — ``make_face_loader`` (RetinaFace вместо YOLOv8n),
  2. имя ноды и дефолтный confidence threshold,
  3. **узнавание** (PR-B): поверх детектора надевается
     :class:`RecognizingFaceLoader`, который считает ArcFace-эмбеддинг,
     ведёт треки и превращает их во Встречи (ADR-0123 §3).

Публикует ``VisionEvent`` с ``event_type="face"`` + bbox на тот же топик
``/vision/hailo/events``. Начиная с PR-B там же приезжают:

* ``embedding_id`` — стабильный id человека в лицевом хранилище;
* ``display_name`` — имя, если оно уже привязано;
* ``attributes_json`` — на кадре, где ТРЕК СТАЛ ВСТРЕЧЕЙ, лежит маркер
  ``{"encounter": "start", ...}``. Это и есть повод заговорить
  (ADR-0102, ``Occasion(kind="meeting")``); потребитель обязан
  реагировать на маркер, а не на каждое ``event_type="face"``, иначе
  робот поздоровается пять раз в секунду (ADR-0123 §3).

**Почему узнавание живёт здесь, а не в шве идентичности.** Лицевая
биометрия — такой же адаптер, как голосовая (``VoiceIdentitySeam`` в
``rob_box_voice``): пакет, который владеет сырыми данными, владеет и их
сопоставлением. ``last_seen``/``seen_count`` эта нода НЕ ведёт — они
принадлежат шву «Знакомый» (ADR-0089 §8, ADR-0106, ADR-0123 §4.1), и
дублировать их в ``/data/faces/`` прямо запрещено: ровно так голос и
лицо разъехались бы по несвязанным ключам.

**Слияние с голосом** (ADR-0123 §6): нода слушает
``/voice/speaker/result`` и, если голос уверенно опознал человека, а
доказано, что говорит лицо в кадре (одно лицо всё окно фразы, рот
двигался, несколько фраз подряд — ``face_voice_binding``, issue #4357),
привязывает имя к лицевой записи. Два лица в кадре — слияния нет
(открытый вопрос ADR-0105 §3 п.4). Топик ``/voice/speaker/merge`` к
этому не относится: это склейка двух ГОЛОСОВЫХ профилей.

**Портрет — не человек** (``portrait_watch``): лицо, которое десять минут
не шелохнулось, уезжает событием ``event_type="portrait"`` и мимо
узнавания. Встречи, приветствия, взгляда и сна оно не касается.

Stub-режим (hailo_enabled=false): ``StubHEFLoader`` публикует
``event_type="stub"`` (маркер выдуманного события, ADR-0089 §2.2) —
выдумка не должна доезжать до Личности. Узнавание поверх stub'а не
надевается вовсе: узнавать нечего.

Touchpoints:
- ADR-0089 §2.1 Phase 2, ADR-0123 (режимы приватности, Встреча, слияние).
- Issue #2599 PR-A (детекция) / PR-B (эмбеддинги и узнавание).
- rob_box_perception.face_recognition / face_store / face_tracker / face_embedding.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

from rob_box_perception import night_sight
from rob_box_perception.face_quality import log_samples
from rob_box_perception.portrait_watch import PortraitWatch
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.vision_face_loader import make_face_loader
from rob_box_perception.vision_hailo_loader import HEFLoader
from rob_box_perception.vision_hailo_node import VisionHailoNode

#: Топик голосовой биометрии (std_msgs/String, JSON SpeakerMatch).
SPEAKER_RESULT_TOPIC = '/voice/speaker/result'
#: Сервис пульта по лицам (issue #4469): список, снимок, имя. Владелец - эта нода (FaceStore).
PEOPLE_SERVICE = '/perception/people'

#: Как часто печатать сводку узнавания в лог ноды. Режим приватности
#: обязан быть виден (ADR-0123 §2), а «сколько встреч и кого узнали» —
#: единственный способ понять, работает ли узнавание, не лазая в /data.
STATS_LOG_PERIOD_SEC = 60.0

#: Раз в сколько сводок повторять предупреждение «align_used=0» (issue
#: #2777). На живом роботе 22.09 инцидент разбирали по строке `[лицо]`,
#: где 59 кропов отброшено из 3 встреч и оба «пустых» трека не оставили
#: ни одного эмбеддинга — а выяснить, работает ли вообще выравнивание по
#: landmark'ам (issue #2773, единственный непроверенный на железе пункт
#: PR), было НЕЧЕМ: ни причин отказа кропа, ни align_used/align_fallback
#: в лог не попадали. Печатать предупреждение КАЖДУЮ сводку (раз в
#: ``STATS_LOG_PERIOD_SEC`` = 60с) — спам на весь день работы ноды;
#: не печатать вовсе — снова тот же слепой угол. Компромисс: первая
#: сводка предупреждает всегда (диагноз обязан быть виден сразу после
#: старта, не через 10 минут), дальше — раз в
#: ``ALIGN_DEAD_WARNING_PERIOD_CALLS`` сводок.
ALIGN_DEAD_WARNING_PERIOD_CALLS = 10


def _format_crop_reject_suffix(by_reason: Dict[str, int], kept_by_landmarks: int = 0) -> str:
    """Суффикс причин отказа кропа для строки `[лицо]` (issue #2774, #2777).

    Тот же приём, что уже применён к ``voice_merge_skip_*`` в
    :meth:`VisionFaceNode._log_stats` (issue #2748): печатаем ТОЛЬКО
    ненулевые причины, чтобы в спокойном режиме (кропы почти не
    отбраковываются) строка не пухла нулями. На инциденте 22.09 без этой
    разбивки ``кропов_отброшено=59`` не говорило вообще ничего — 59 могло
    быть «почти всё clipped геометрией» или «почти всё blurry», и это два
    разных фикса.

    Названия причин (``unlit``/``dark``/``flat``/``clipped_coverage``/``clipped_top``/``blurry``) — те же
    английские ключи, что в ``FaceRecognizer._crop_rejected_by_reason``,
    в тестах (``test_face_recognition.py``) и, если появится, в CLI
    (issue #2775). Решение: НЕ переводить их на русский, хотя остальная
    строка `[лицо]` русская — это внутренние коды причины (как код
    ошибки), а не текст для человека с улицы; их будут grep'ать вместе с
    тестами и кодом ворот качества, и вторая, переведённая, вокабулярка
    для одного и того же понятия только создала бы риск разъехаться.

    Args:
        by_reason: ``stats()['crop_rejected_by_reason']`` — уже
            copy-дикт, порядок ключей (unlit, dark, flat, clipped_coverage, clipped_top, blurry)
            наследуется от ``FaceRecognizer.__init__``.

    Returns:
        ``''``, если причин нет вовсе (все нули или пустой dict), иначе
        `` (clipped_top=51 blurry=8)`` — с ведущим пробелом, чтобы вызывающий
        код мог просто конкатенировать к ``кропов_отброшено=N``.
    """
    active_reasons = [f'{reason}={count}' for reason, count in by_reason.items() if count]
    if kept_by_landmarks:
        # Issue #4544: не отказ, а сколько лиц у края кадра спасено воротами по точкам.
        active_reasons.append(f'clipped_kept_by_landmarks={kept_by_landmarks}')
    if not active_reasons:
        return ''
    return ' (' + ' '.join(active_reasons) + ')'


def _align_dead_warning(
    align_used_total: int, align_fallback_total: int, log_stats_calls: int
) -> Optional[str]:
    """Текст предупреждения «выравнивание не работает», если пора его печатать.

    Условие диагноза: за всё время работы ноды ArcFace ни разу не получил
    выровненный по landmark'ам вход (``align_used_total == 0``), при этом
    фолбек на старый ``crop_face`` сработал хотя бы раз
    (``align_fallback_total > 0``). Это ровно то состояние, в котором
    выравнивание из issue #2773 либо не подключено, либо landmarks с
    живого HEF не декодируются (декод сверялся с эталонной реализацией
    RetinaFace офлайн — issue #2773 — но НЕ измерялся на железе; issue
    #2777 фиксирует это как главный непроверенный пункт PR).

    Троттлинг — см. :data:`ALIGN_DEAD_WARNING_PERIOD_CALLS`: срабатывает
    на первом вызове (``log_stats_calls == 1``) и затем каждые N вызовов.

    Args:
        align_used_total: ``stats()['align_used_total']``.
        align_fallback_total: ``stats()['align_fallback_total']``.
        log_stats_calls: порядковый номер вызова ``_log_stats`` (с 1).

    Returns:
        Текст warning'а или ``None``, если предупреждать рано/нечего.
    """
    if align_used_total != 0 or align_fallback_total <= 0:
        return None
    if log_stats_calls % ALIGN_DEAD_WARNING_PERIOD_CALLS != 1:
        return None
    return (
        "[лицо] выравнивание по landmark'ам НЕ РАБОТАЕТ ни разу с запуска "
        f'(align_used=0, align_fallback={align_fallback_total}): все кропы '
        'идут в ArcFace через старый путь crop_face без выравнивания '
        "(issue #2773). Проверить, декодируются ли landmarks с живого "
        'HEF — сверка со stub/офлайн-эталоном RetinaFace это не '
        'гарантирует (issue #2777).'
    )


def _mixed_gallery_warning(mixed: Sequence[Sequence[Any]]) -> str:
    """Текст предупреждения «в записи с именем смешаны разные лица» (issue #5803).

    ``mixed`` — ``FaceStore.stats()['mixed_named']``: ``(person_id, имя, сходство двух самых непохожих групп
    векторов, векторов)``, худшая запись первой (``face_store.mixed_named``). Запись с именем, в которой не один
    человек, называет этим именем посторонних; разброс поз одного человека (профиль, запрокинутая голова) сюда не
    попадает - по нему 14-15.12.2026 ложно помечались «Михаил» и «Виктор».
    """
    named = '; '.join(
        f'«{name}» ({str(person_id)[:8]}) - две группы векторов похожи друг на друга на {between:.2f} при {count} векторах'
        for person_id, name, between, count in mixed
    )
    return (
        f'[лицо] галерея: в записи с именем, похоже, смешаны разные лица: {named}. Такая запись называет этим '
        'именем посторонних. Проверить по снимкам встреч; сброс векторов (имя и снимок остаются): '
        'scripts/maintenance/face_store_admin.py reset-gallery <person_id> (issue #5803).'
    )


def _say_mixed_gallery(logger: Any, mixed: Sequence[Sequence[Any]], told: Dict[str, str]) -> Dict[str, str]:
    """Сказать о смешанных записях, только когда их состав изменился; вернуть, что теперь сказано.

    Повтор каждые десять минут за сутки складывался в 144 одинаковые строки, пока запись не разберут. Теперь строк
    столько, сколько было событий: запись добавилась или ушла. ``told`` — ``{person_id: имя}`` из прошлой строки.
    """
    now = {str(row[0]): str(row[1]) for row in mixed}
    if now.keys() == told.keys():
        return told
    if now:
        logger.warning(_mixed_gallery_warning(mixed))
    else:
        logger.info(f"[лицо] галерея: смешанных записей с именем больше нет (были: {', '.join(told.values())}).")
    return now


class RecognizingFaceLoader(HEFLoader):
    """Декоратор детектора: bbox'ы от RetinaFace + имена от ArcFace.

    Почему декоратор, а не правка ``_tick`` ноды: базовый класс уже
    отдаёт лоадеру и ``frame_id``, и сам кадр, а его degraded-state
    policy (ADR-0018, issue #2538 п.6) умеет гасить шторм ошибок. Если
    узнавание упадёт, оно упадёт внутри ``infer`` — и нода обойдётся с
    ним ровно так же, как с падением детектора, без второго набора
    правил.

    Args:
        inner: реальный детектор (``RetinaFaceLoader``).
        recognizer: :class:`~rob_box_perception.face_recognition.FaceRecognizer`.
        portraits: кто из них портрет; без него помнит только до перезапуска.
    """

    def __init__(self, inner: HEFLoader, recognizer: Any, portraits: Optional[PortraitWatch] = None) -> None:
        self._inner = inner
        self._recognizer = recognizer
        self._portraits = portraits or PortraitWatch()

    def infer(self, frame_id: str, image: Any) -> List[Dict[str, Any]]:
        detections = self._inner.infer(frame_id=frame_id, image=image)
        # Пустая комната — треки всё равно надо состарить, иначе ушедший человек останется «живым» и следующая
        # Встреча не поднимется. Узнавание возвращает и готовые маркеры реплик о перемене (#6101) — и в пустом кадре.
        # Портрет узнавать незачем: ни Встречи, ни приветствия, ни клички.
        faces, portraits = self._portraits.split(list(detections or []))
        return self._recognizer.process(faces, image) + portraits

    @property
    def recognizer(self) -> Any:
        return self._recognizer

    @property
    def portraits(self) -> int:
        """Сколько портретов в последнем кадре."""
        return self._portraits.count


class VisionFaceNode(VisionHailoNode):
    """Нода лица: детекция (RetinaFace) + узнавание (ArcFace)."""

    NODE_NAME: str = 'vision_face'

    #: В пустом кадре этого узла нет лиц; человек в нём может быть (#6955).
    ABSENT_CLASS: str = 'face'
    #: Кадры для слоя карты пишет детектор предметов.
    FRAMES_TOPIC: str = ''

    #: RetinaFace confidence threshold (hailo_models.yaml: 0.6).
    DEFAULT_CONFIDENCE_THRESHOLD: float = 0.6

    def __init__(self, **kwargs: Any) -> None:
        # Параметры узнавания объявляем ДО super().__init__(): базовый
        # класс собирает loader внутри себя (`_make_loader`), и к этому
        # моменту значения уже должны быть на руках.
        self._face_params_declared = False
        super().__init__(**kwargs)

        self._recognizer: Any = getattr(self._loader, 'recognizer', None)
        self._speaker_sub: Any = None
        self._stats_timer: Any = None
        # Issue #2748 — «слияний=0» в сводке не отличало «некого сливать»
        # (голос ещё не опознан / is_known=false) от «не с чем» (причины
        # внутри note_voice_identification — считает face_recognition.py).
        # Этот счётчик — та самая недостающая ПЕРВАЯ причина: она
        # обрывается ЗДЕСЬ, до вызова note_voice_identification, поэтому
        # recognizer её никогда не видит.
        self._speaker_unknown_total: int = 0
        #: Результаты из E2E-БД дикторов, не допущенные в галерею (#3876).
        self._e2e_voice_skip_total: int = 0
        #: Сколько раз уже сработал ``_log_stats`` — троттлинг предупреждения
        #: про мёртвое выравнивание (issue #2777) считает по этому счётчику,
        #: а не по времени: таймер и так тикает с фиксированным периодом
        #: ``STATS_LOG_PERIOD_SEC``, дополнительные часы не нужны.
        self._log_stats_calls: int = 0
        #: Смешанные записи, о которых уже сказано: ``{person_id: имя}`` (issue #5803).
        self._mixed_told: Dict[str, str] = {}

        if self._recognizer is not None:
            self._subscribe_speaker_result()
            self._people_srv = self._serve_people()
            # Имена знакомых темой: ядро сверяет имена find_person/approach_person до плана (доска 18.12 01:58Z).
            from rob_box_perception import people_names_topic

            self._people_names = people_names_topic.attach(self, self._face_store.people)
            # Дела человека от ядра диалога (/perception/face/deed) → файл дел записи → материал клички (отжиг,
            # слово владельца 18.12.2026: кличка «по смыслу взаимодействия — что говорит, что делает»).
            from rob_box_perception import face_deeds

            self._deed_sub = face_deeds.attach(self, self._namer.on_deed)
            # У лица и связанного с ним голоса кличка одна (#3781): список кличек голосу, его клички и речь - сюда.
            from rob_box_perception import epithet_exchange

            self._epithet_exchange = epithet_exchange.attach(self, self._face_store, self._namer)
            self._stats_timer = self.create_timer(
                STATS_LOG_PERIOD_SEC, self._log_stats
            )

    # ------------------------------------------------------------------
    # Параметры
    # ------------------------------------------------------------------

    def _declare_face_params(self) -> None:
        """Параметры узнавания (start_vision_face.sh отдаёт их из ENV/YAML)."""
        if self._face_params_declared:
            return
        self._face_params_declared = True
        self.declare_parameter('arcface_enabled', False)
        self.declare_parameter('arcface_hef_path', '')
        self.declare_parameter('face_store_root', '/data/faces')
        # журнал промахов узнавания (#4469 п. 2); пусто - face_misses.jsonl рядом с каталогом лиц (/data)
        self.declare_parameter('face_misses_path', '')
        self.declare_parameter('face_privacy_mode', 'workshop')
        # ЗАГЛУШКА до sweep по ADR-0123 §6 (issue #2771), не калиброванные
        # числа. Прежний дефолт 0.45 пускал чужих (тёща опознана как
        # «Деньчик» при score=0.483, issue #2771). identify — «похож
        # достаточно, чтобы назвать имя»; enroll — заметно строже,
        # «похож достаточно, чтобы дописать эмбеддинг в галерею» (issue
        # #2772) — см. докстринг конструктора FaceStore.
        self.declare_parameter('face_identify_threshold', 0.6)
        self.declare_parameter('face_enroll_threshold', 0.75)
        # issue #2771: сколько эмбеддингов запись набирает по одному лишь
        # факту узнавания, пока галерея молодая. См. большой комментарий
        # у face_store.DEFAULT_GALLERY_WARMUP_SIZE — без прогрева галерея
        # не может вырасти дальше семени, и каждый новый ракурс заводит
        # нового «человека».
        self.declare_parameter('face_gallery_warmup_size', 5)
        # issue #2771: максимальный зазор best-of-gallery score, при
        # котором FaceStore предпочитает ИМЕНОВАННУЮ запись безымянному
        # дублю (см. face_store.DEFAULT_DISAMBIGUATION_GAP - обоснование
        # цифры 0.10 живыми зазорами 0.047/0.087 из хронологии issue #2771,
        # 22-23.09.2026).
        self.declare_parameter('face_disambiguation_gap', 0.10)
        self.declare_parameter('min_track_sec', 2.0)
        self.declare_parameter('min_face_px', 48.0)
        # Ворота качества кропа (issue #2749): почти чёрное/плоское лицо
        # не эмбеддится и не пишется в FaceStore. Меряется вход сети, а
        # без точек лица — снимок (face_quality.judge); откуда 20.0/25.0 —
        # DEFAULT_MIN_CROP_MEAN/DEFAULT_MIN_CROP_CONTRAST в
        # face_recognition.py.
        self.declare_parameter('min_crop_mean', 20.0)
        self.declare_parameter('min_crop_contrast', 25.0)
        self.declare_parameter('max_embeds_per_frame', 4)
        self.declare_parameter('max_embeddings', 20)
        self.declare_parameter('keep_encounters', 10)
        self.declare_parameter('max_strangers', 500)

    # ------------------------------------------------------------------
    # Loader
    # ------------------------------------------------------------------

    def _make_loader(self) -> HEFLoader:
        self._declare_face_params()

        detector = make_face_loader(
            hailo_enabled=self.hailo_enabled,
            hef_path=self.hef_path,
            stub_period_sec=self.stub_period_sec,
            confidence_threshold=self.confidence_threshold,
            nms_iou_threshold=self.nms_iou_threshold,
            lift=self._night_sight,
        )

        arcface_enabled = bool(self.get_parameter('arcface_enabled').value)
        arcface_hef = str(self.get_parameter('arcface_hef_path').value).strip()

        if not self.hailo_enabled:
            # Stub-режим: узнавать нечего, выдумку метить именами нельзя.
            self.get_logger().info(
                'Узнавание лица выключено: нода в stub-режиме '
                '(hailo_enabled=false) — событий "face" не будет.'
            )
            return detector

        if not arcface_enabled or not arcface_hef:
            self.get_logger().warning(
                'Узнавание лица выключено (arcface_enabled=%s, hef=%r): '
                'детекция работает, имён не будет. Включается в '
                'docker/vision/.env → FACE_ARCFACE_ENABLED.'
                % (arcface_enabled, arcface_hef)
            )
            return detector

        try:
            recognizer = self._build_recognizer(arcface_hef)
        except Exception as exc:  # noqa: BLE001
            # Capability-honest (ADR-0018): не падаем и не выдумываем —
            # нода остаётся детектором, и в логе написано почему.
            self.get_logger().error(
                f'Не удалось поднять узнавание лица: {exc!r}. '
                f'Нода работает как детектор (bbox без имён).'
            )
            return detector

        memory = Path(str(self.get_parameter('face_store_root').value).strip() or '/data/faces').parent / 'portraits.json'
        return RecognizingFaceLoader(detector, recognizer, PortraitWatch(memory, self.get_logger().info))

    def _build_recognizer(self, arcface_hef: str) -> Any:
        """Собрать эмбеддер + хранилище + трекер. Импорты — локальные.

        Локальные, потому что тянут numpy/HailoRT: юнит-тесты ноды и
        ``--help`` не должны требовать железа.
        """
        from rob_box_perception.face_embedding import ArcFaceEmbedder
        from rob_box_perception.face_recognition import FaceRecognizer
        from rob_box_perception.face_store import FaceStore
        from rob_box_perception.face_tracker import FaceTracker

        mode = str(self.get_parameter('face_privacy_mode').value).strip() or 'workshop'
        root = str(self.get_parameter('face_store_root').value).strip() or '/data/faces'
        identify_threshold = float(
            self.get_parameter('face_identify_threshold').value
        )
        enroll_threshold = float(
            self.get_parameter('face_enroll_threshold').value
        )
        min_track_sec = float(self.get_parameter('min_track_sec').value)
        min_face_px = float(self.get_parameter('min_face_px').value)
        min_crop_mean = float(self.get_parameter('min_crop_mean').value)
        min_crop_contrast = float(self.get_parameter('min_crop_contrast').value)

        store = self._face_store = FaceStore(
            root=root,
            mode=mode,
            identify_threshold=identify_threshold,
            enroll_threshold=enroll_threshold,
            gallery_warmup_size=int(
                self.get_parameter('face_gallery_warmup_size').value
            ),
            disambiguation_gap=float(
                self.get_parameter('face_disambiguation_gap').value
            ),
            max_embeddings=int(self.get_parameter('max_embeddings').value),
            keep_encounters=int(self.get_parameter('keep_encounters').value),
            max_strangers=int(self.get_parameter('max_strangers').value),
        )
        tracker = FaceTracker(
            min_track_sec=min_track_sec,
            min_face_px=min_face_px,
        )
        embedder = ArcFaceEmbedder(hef_path=arcface_hef)
        namer = self._build_namer(store, min_face_px)
        self._namer = namer

        recognizer = FaceRecognizer(
            embedder=embedder,
            store=store,
            tracker=tracker,
            max_embeds_per_frame=int(
                self.get_parameter('max_embeds_per_frame').value
            ),
            min_crop_mean=min_crop_mean,
            min_crop_contrast=min_crop_contrast,
            sure_face=night_sight.SURE_FACE if self._night_sight else None,
            store_snapshots=(mode != 'strict'),
            namer=namer,
            log_fn=self._recognizer_log,
        )

        self.get_logger().info(
            'Узнавание лица включено: hef=%s, режим приватности=%s, '
            'хранилище=%s, identify_threshold=%.2f enroll_threshold=%.2f '
            '(заглушка до sweep #2771), Встреча≥%.1fс и ≥%.0fpx '
            '(ADR-0123). Людей в базе: %s.'
            % (
                arcface_hef,
                mode,
                root,
                identify_threshold,
                enroll_threshold,
                min_track_sec,
                min_face_px,
                store.stats().get('people', '?'),
            )
        )
        return recognizer

    def _build_namer(self, store: Any, min_face_px: float) -> Any:
        """Кличка новых лиц (ADR-0164 этап 6). Облако — только по env, иначе словарные, и лог об этом."""
        import os

        from rob_box_perception.face_epithet import FaceEpithetNamer
        from rob_box_perception.vision_llm import budget_from_env, describer_from_env

        describer, note = describer_from_env(os.environ, on_usage=self.get_logger().info)  # расход каждого вызова
        if describer is None:
            note += ' — только словарные'
        budget = budget_from_env(os.environ)
        self.get_logger().info(
            f'[лицо] клички: режим={store.epithet_policy}, {note}, '
            f'потолок={budget.per_window}/ч.'
        )
        return FaceEpithetNamer(
            store, describer=describer, budget=budget, min_face_px=min_face_px,
            log_fn=self._recognizer_log,
        )

    def _recognizer_log(self, level: str, msg: str) -> None:
        logger = self.get_logger()
        if level == 'error':
            logger.error(msg)
        elif level == 'warn':
            logger.warning(msg)
        else:
            logger.info(msg)

    # ------------------------------------------------------------------
    # Слияние с голосом (ADR-0123 §6)
    # ------------------------------------------------------------------

    def _subscribe_speaker_result(self) -> None:
        """Подписка на голосовую биометрию — источник имени для лица.

        Имя лицу неоткуда взяться самому: ArcFace знает «это тот же
        человек, что и вчера», но не знает, что его зовут Денис. Имя
        приходит от голоса — это и есть слияние каналов ADR-0123 §6.
        """
        try:
            from rob_box_dialog_msgs.msg import SpeakerResult
        except ImportError:  # pragma: no cover — вне ROS-окружения
            return
        try:
            self._speaker_sub = self.create_subscription(
                SpeakerResult, SPEAKER_RESULT_TOPIC, self._on_speaker_result, 10
            )
            self.get_logger().info(
                f'[слияние] подписка на {SPEAKER_RESULT_TOPIC} — имя для '
                f'лица приходит от голоса (ADR-0123 §6).'
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'Не удалось подписаться на {SPEAKER_RESULT_TOPIC}: {exc!r}. '
                f'Лица будут узнаваться, но без имён.'
            )

    def _serve_people(self) -> Any:
        """Сервис ``/perception/people``: пульт Telegram читает и правит лица только через владельца (#4469)."""
        try:
            from rob_box_perception_msgs.srv import People
        except ImportError:  # pragma: no cover — вне ROS-окружения
            return None
        from rob_box_perception.people_service import PeopleService, serve

        misses = str(self.get_parameter('face_misses_path').value).strip() or None
        service = PeopleService(self._face_store, misses_path=misses)
        return self.create_service(People, PEOPLE_SERVICE, lambda req, res: serve(service, req, res))

    def _on_speaker_result(self, msg: Any) -> None:
        if self._recognizer is None:
            return
        # ADR-0150 PR-2: типизированный SpeakerResult. Любое служебное событие
        # (registered/register_error/renamed/merged) - не сигнал присутствия
        # (тот же контракт, что у dialog_node/voice_adapter). Не считаем его
        # как «голос не опознан» - это отдельный, третий случай. EVENT_MATCH == 0.
        if int(getattr(msg, 'event', 0)) != 0:
            return
        if not msg.is_known:
            # Issue #2748 — причина №1, почему «слияний=0»: голос ЕЩЁ не
            # опознан (обычное identify() ниже порога, issue #2747) —
            # note_voice_identification() в этом случае вообще не
            # вызывается, поэтому считаем здесь, а не там.
            self._speaker_unknown_total += 1
            return
        speaker_id = str(msg.speaker_id or '')
        name = str(msg.name or '')
        # Без имени и без сомнений - человек ещё не представился: лицу нужна связь с его голосом (#3781). Без имени
        # из-за сомнений (tentative_kind) - чей это голос, неизвестно: связывать нечего.
        if not speaker_id or (not name and getattr(msg, 'tentative_kind', '')):
            return
        # Issue #3876 — профиль из E2E-БД дикторов (синтетические «Саша»,
        # «Борис») не живой человек: в боевую галерею /data/faces его не
        # копируем. Метку ставит единственная точка выхода speaker_id_node.
        if bool(getattr(msg, 'e2e_db', False)):
            self._e2e_voice_skip_total += 1
            self.get_logger().info(
                f'[face] голос из e2e-БД дикторов с лицом не связываю: {name or "без имени"} '
                f'(speaker_id={speaker_id[:8]})'
            )
            return
        # Issue #2748 / #4538 — источник ``source="register"`` (speaker_id_node,
        # момент регистрации): имя названо самим человеком, голос записан из
        # этой фразы. Доказательство «говорит это лицо» (issue #4357) для неё
        # то же (одно лицо, кадры, рот), но подтверждений нужно одно, а не
        # три. Признак передаём структурно: решает код (ADR-0148).
        self_introduced = str(getattr(msg, 'source', '') or '') == 'register'
        try:
            self._recognizer.note_voice_identification(
                speaker_id=speaker_id, name=name, self_introduced=self_introduced
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'Слияние голос→лицо упало: {exc!r}')

    # ------------------------------------------------------------------
    # Health
    # ------------------------------------------------------------------

    def _log_stats(self) -> None:
        if self._recognizer is None:
            return
        try:
            stats = self._recognizer.stats()
        except Exception:  # noqa: BLE001
            return
        self._log_stats_calls += 1
        store = stats.get('store', {}) or {}
        # crop_rejected_total (issue #2749): кропы, отброшенные воротами
        # качества (face_quality.judge) ДО эмбеддинга — без счётчика в
        # сводке тихий фильтр стал бы вторым источником "робот меня не
        # видит".
        #
        # Issue #2748 — «слияний=0» само по себе не говорит, ПОЧЕМУ. Причины
        # печатаем ТОЛЬКО когда есть хоть один пропуск — чтобы в спокойном
        # режиме (слияния идут штатно) строка не разбухала диагностикой,
        # которая никому не нужна.
        skip_reasons = (
            ('голос_не_опознан', self._speaker_unknown_total),
            ('e2e_голос', self._e2e_voice_skip_total),
            ('нет_лица', stats.get('voice_merge_skip_no_face', 0)),
            ('два+_лица', stats.get('voice_merge_skip_multi_face', 0)),
            ('устарело', stats.get('voice_merge_skip_stale', 0)),
            ('конфликт_профилей', stats.get('voice_merge_skip_conflict', 0)),
            # Issue #4357: лицо не говорило / пара копит подтверждения / у лица уже другое имя.
            ('лицо_не_говорило', stats.get('voice_merge_skip_not_speaking', 0)),
            ('ждёт_подтверждений', stats.get('voice_merge_pending', 0)),
            ('у_лица_другое_имя', stats.get('voice_merge_skip_named_other', 0)),
        )
        skip_suffix = ''
        active_reasons = [f'{label}={count}' for label, count in skip_reasons if count]
        if active_reasons:
            skip_suffix = ' (пропуски: ' + ' '.join(active_reasons) + ')'
        # gallery_cohesion (issue #2772/#2775): медиана попарного косинуса
        # внутри галерей — сторожевой показатель отравления. None ("н/д")
        # значит «пока нет ни одной записи с ≥2 эмбеддингами», а не ошибку.
        cohesion = store.get('gallery_cohesion')
        cohesion_str = f'{cohesion:.3f}' if cohesion is not None else 'н/д'
        # issue #2774 — та же «причины ТОЛЬКО когда есть пропуск» логика,
        # что и skip_suffix выше, применена к отказу кропа: суффикс сам по
        # себе пустой, если crop_rejected_by_reason весь в нулях.
        crop_reject_suffix = _format_crop_reject_suffix(
            stats.get('crop_rejected_by_reason', {}) or {},
            stats.get('crop_kept_by_landmarks', 0),
        )
        # #7610: портрет в кадре виден в сводке - «лицо есть, а робот с ним не здоровается» иначе искали бы в узнавании.
        portraits = getattr(getattr(self, '_loader', None), 'portraits', 0)
        self.get_logger().info(
            '[лицо] режим=%s встреч=%d узнано=%d новых=%d слияний=%d%s '
            'ошибок_эмбеддинга=%d кропов_отброшено=%d%s треков=%d%s | '
            'в базе: людей=%s с_именем=%s gallery_cohesion=%s '
            'enroll_отклонено=%d прогрев=%d/%s разрешено_неоднозначностей=%d'
            % (
                store.get('mode', '?'),
                stats.get('encounters_total', 0),
                stats.get('recognized_total', 0),
                stats.get('new_people_total', 0),
                stats.get('voice_merges_total', 0),
                skip_suffix,
                stats.get('embed_failures', 0),
                stats.get('crop_rejected_total', 0),
                crop_reject_suffix,
                stats.get('active_tracks', 0),
                f' портретов={portraits}' if portraits else '',
                store.get('people', '?'),
                store.get('named', '?'),
                cohesion_str,
                store.get('enroll_rejected_total', 0),
                store.get('enroll_warmup_total', 0),
                store.get('gallery_warmup_size', '?'),
                store.get('disambig_named_total', 0),
            )
        )
        # Issue #2777 — вторая строка, отдельно от «сколько встреч/узнано»:
        # align_used/align_fallback и embed_skipped_budget — это диагностика
        # ПОЧЕМУ, а не результат сам по себе, и первая строка и так на
        # пределе читаемости (её смотрят глазами в `docker logs`, не
        # парсером — см. код-ревью PR #2777). align_used/align_fallback
        # печатаются ВСЕГДА (а не только при пропусках, как skip_suffix
        # выше): «align_used=0» — это диагноз сам по себе, и его нельзя
        # прятать за условием «есть хоть один пропуск», иначе тихая
        # деградация выравнивания (issue #2773 — главный непроверенный на
        # живом HEF пункт PR) останется незаметной ровно так же, как
        # незаметен был crop_rejected_total до issue #2749.
        #
        # embed_skipped_budget (issue #2777, было в stats() и раньше, в
        # сводку не попадало) — печатаем тут же, а не как часть первой
        # строки: это НЕ отказ ворот качества (crop_rejected_*), а срез по
        # бюджету NPU (DEFAULT_MAX_EMBEDS_PER_FRAME) — трек всё равно
        # получит эмбеддинг на следующем кадре. Смешивать его со
        # crop_rejected_total было бы неверно диагностически (один — «кроп
        # никогда не будет годным», другой — «кроп будет эмбеднут позже»),
        # а полностью молчать о нём — снова слепое пятно: на кадре с толпой
        # он объясняет, почему у трека долго нет эмбеддинга без единой
        # причины отказа.
        self.get_logger().info(
            "[лицо] выравнивание: align_used=%d align_fallback=%d | "
            'бюджет NPU: embed_skipped_budget=%d | яркость кадра: %.0f %%'
            % (
                stats.get('align_used_total', 0),
                stats.get('align_fallback_total', 0),
                stats.get('embed_skipped_budget', 0),
                100.0 * self._light,
            )
        )
        # Третья строка - что ворота качества ИЗМЕРИЛИ за период сводки (последний годный кроп и последний
        # отброшенный по каждой причине): счётчик «blurry=8» не говорит, какой была резкость и при какой яркости.
        log_samples(self.get_logger(), stats.get('crop_samples', {}), STATS_LOG_PERIOD_SEC)
        warning = _align_dead_warning(
            stats.get('align_used_total', 0),
            stats.get('align_fallback_total', 0),
            self._log_stats_calls,
        )
        if warning:
            self.get_logger().warning(warning)
        self._mixed_told = _say_mixed_gallery(self.get_logger(), store.get('mixed_named', ()), self._mixed_told)


def main(args: Optional[List[str]] = None) -> None:
    """Entrypoint console_script (см. setup.py)."""
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = None
    try:
        # Конструктор ждёт первый кадр (first_frame_timeout_sec, до 120 с): сигнал остановки в это время -
        # ExternalShutdownException из spin_once, штатный выход, а не трасса и код 1.
        node = VisionFaceNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == '__main__':
    main()
