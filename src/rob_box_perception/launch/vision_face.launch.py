#!/usr/bin/env python3
"""vision_face.launch.py — декларативный запуск vision_face_node (ADR-0089 Phase 2).

Шим над общей фабрикой ``rob_box_perception.launch_factory.make_hailo_node_launch``
(ADR-0110 + issue #2658). Вся launch-конструкция
(``DeclareLaunchArgument`` × 9, ``OpaqueFunction`` pre-flight, ``Node``)
объявляется ровно в одном месте — в ``launch_factory.py``. Этот файл
только фиксирует отличия vision_face от vision_hailo:

- executable/name = ``vision_face`` (RetinaFace HEF),
- confidence_threshold по умолчанию 0.6 (retinaface score range),
- есть ``nms_iou_threshold`` (default 0.45, single-class),
- нет legacy ``input_topic`` (никогда не объявлялся для face),
- preflight WARN префикс ``vision_face``,
- смерть узла ``vision_face`` гасит launch (``OnProcessExit`` → ``Shutdown``): ``observe_node``
  (#6158) в том же launch не держит контейнер живым без узла лиц, Docker его перезапускает,
- ``extra_params=FACE_RECOGNITION_PARAMS`` — узнавание лица (ArcFace +
  FaceStore, ADR-0123, issue #2599 PR-B): без этого объявления
  ``ros2 launch`` отклонил бы ``arcface_enabled:=...`` и другие
  ``key:=value``, которые подставляет ``start_vision_face.sh`` из
  ENV/YAML (см. комментарий у ``FACE_RECOGNITION_PARAMS`` ниже).

Capability-honest (ADR-0018): при hailo_enabled=true, но без /dev/hailo0
или HEF — нода деградирует в stub-режим с WARN (pre-flight не блокирует).

Touchpoints:
- ADR-0089 §3 touchpoint #3 (vision_face_node как Phase 2 дополнение).
- ADR-0110 §2.1 (vision_hailo.launch.py SSoT — теперь shared factory).
- Issue #2599 PR-A (face events в /vision/hailo/events).
- Issue #2658 (DRY-рефакторинг launch-файлов).
- docker/vision/config/hailo_models.yaml (SSoT параметров).
"""

from launch import LaunchDescription
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from rob_box_perception.launch_factory import make_hailo_node_launch

#: Параметры узнавания лица (issue #2599 PR-B, ADR-0123).
#:
#: Дефолты здесь намеренно «выключено»: SSoT значений —
#: ``docker/vision/config/hailo_models.yaml`` (секция ``vision_face_node``),
#: откуда их достаёт ``start_vision_face.sh`` и передаёт в launch. Если
#: конфига нет (голый ``ros2 launch`` на столе), нода поднимается как
#: чистый детектор — узнавание не включается «само» и уж точно не пишет
#: на диск лица тех, кто не ожидал, что их запомнят.
FACE_RECOGNITION_PARAMS = {
    'arcface_enabled': 'false',
    'arcface_hef_path': '',
    # ADR-0123 §4: том, который переживает пересоздание контейнера.
    'face_store_root': '/data/faces',
    # ADR-0123 §2: режим приватности. Единственное место, где он
    # проверяется, — FaceStore; остальной код его не читает.
    'face_privacy_mode': 'workshop',
    # ЗАГЛУШКА до настоящего sweep по ADR-0123 §6 (issue #2771), НЕ
    # калиброванные значения — как голосовой в #2348, а не «на глаз».
    # Прежний дефолт 0.45 пускал чужих: тёща владельца опознана как
    # «Деньчик» при score=0.483 (issue #2771). identify — «похож
    # достаточно, чтобы назвать имя»; enroll — заметно строже, «похож
    # достаточно, чтобы дописать эмбеддинг в галерею» (issue #2772,
    # см. докстринг конструктора FaceStore.__init__).
    'face_identify_threshold': '0.6',
    'face_enroll_threshold': '0.75',
    # Прогрев галереи (issue #2771): пока векторов меньше, дозапись идёт
    # по факту узнавания — иначе галерея не выходит из размера 1 и каждый
    # ракурс заводит нового «человека». См. face_store.
    # DEFAULT_GALLERY_WARMUP_SIZE.
    'face_gallery_warmup_size': '5',
    # Правило Встречи (ADR-0123 §3): мелькнувшее лицо встречей не станет.
    'min_track_sec': '2.0',
    'min_face_px': '48.0',
    # Ворота качества кропа (issue #2749): confidence_threshold и
    # min_face_px проверяют только геометрию детекции — RetinaFace может
    # полчаса честно детектировать тень в тёмной комнате, бокс большой,
    # а кроп почти чёрный. ArcFace на таком входе не падает, а стабильно
    # отдаёт один и тот же вырожденный эмбеддинг, который ложится в
    # галерею как "человек" с аномально однородной (0.90+) близостью
    # векторов. Числа — живой замер на Vision Pi 22.09.2026 (issue #2749):
    # фантомная запись 8ffc2641-... (130 "встреч" тени) — средняя
    # яркость 6.4-7.4/255, контраст(p95-p5) 28-31; живой человек в той же
    # базе (b49470e1-...) — яркость 76.6-185.4/255, контраст 170-208.
    # Подробное обоснование чисел — DEFAULT_MIN_CROP_MEAN/
    # DEFAULT_MIN_CROP_CONTRAST в face_recognition.py.
    'min_crop_mean': '20.0',
    'min_crop_contrast': '25.0',
    # После прогрева ArcFace ~8-25 мс на лицо (замер 22.09.2026),
    # так что это не бюджет NPU, а защита от хвоста мелких лиц.
    'max_embeds_per_frame': '4',
    'max_embeddings': '20',
    'keep_encounters': '10',
    'max_strangers': '500',
}


def generate_launch_description() -> LaunchDescription:
    """Сформировать launch-описание vision_face_node и узла наблюдения (#6158)."""
    description = make_hailo_node_launch(
        executable='vision_face',
        confidence_threshold_default='0.6',
        include_nms_iou=True,
        include_input_topic=False,
        preflight_prefix='vision_face',
        extra_params=FACE_RECOGNITION_PARAMS,
    )
    face_node = next(entity for entity in description.entities if isinstance(entity, Node))
    # Смерть vision_face гасит весь launch (испытание Lyrical 20.12.2026, #6302). observe_node живёт в том же
    # launch, и без этого обработчика launch переживал узел лиц: после fail-fast «камера не дала кадр за 10 с»
    # (ADR-0018) контейнер не выходил, `restart: unless-stopped` не срабатывал, по unhealthy Docker сам не
    # перезапускает - лиц не было до ручного перезапуска (10:50:58Z -> 12:54Z). Теперь как у vision-hailo:
    # узел умер -> launch завершается -> Docker перезапускает контейнер, и тот ждёт камеру заново.
    description.add_action(RegisterEventHandler(OnProcessExit(
        target_action=face_node,
        on_exit=[Shutdown(reason='vision_face завершился - launch гаснет, контейнер перезапустится')],
    )))
    # #6158: «понаблюдай» - камера и детектор только на время наблюдения, модель - та же vision-LLM, что у кличек.
    description.add_action(Node(
        package='rob_box_perception',
        executable='observe_node',
        name='observe_node',
        output='screen',
    ))
    return description
