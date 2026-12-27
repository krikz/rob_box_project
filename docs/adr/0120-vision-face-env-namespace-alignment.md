# ADR-0120 — У лица и предметов на плате свои переменные, в контейнере имена общие

> **Статус:** действует. **Тема:** Зрение.
> **Суть:** У лица и предметов на плате свои переменные; внутри контейнера имена одинаковые.

Решено 16.09.2026 (#2655). Сжато 27.12.2026: прежнее решение, отменённое через день, — в [прежнем тексте][old], 13 КБ.
Номер §8 прежний, на него ссылаются настройки.

## 1. Что случилось

15.09 приставку `FACE_` в compose приняли за ошибку и убрали: пусть у обоих узлов будут общие `HAILO_ENABLED` и
`HEF_PATH`. Узел лиц стал получать модель предметов, `yolov8n.hef`, и лиц не видел. В журнале об этом — одна строка:
`ENV override wins: HEF_PATH`.

## 8. Как устроено

- **На плате** переменные разные: у предметов — `HAILO_ENABLED` и `HEF_PATH`, у лиц — `FACE_HAILO_ENABLED` и
  `FACE_HEF_PATH`, у узнавания — `FACE_ARCFACE_ENABLED` и `FACE_ARCFACE_HEF_PATH`.
- **В контейнере** имена общие, переводит их compose: `HAILO_ENABLED=${FACE_HAILO_ENABLED:-}`.
- **У лиц пусто — решает файл,** `docker/vision/config/hailo_models.yaml`. Поэтому умолчание в compose пустое, а не
  `false`, и скрипт ставит свои умолчания после чтения файла: раньше пустое превращалось в `false` и перебивало его.
- **У предметов умолчание — `false`,** файл его не перебьёт: включает их только `docker/vision/.env`.

Держит `src/rob_box_perception/test/unit/test_vision_face_env_namespace.py`.

[old]: https://github.com/krikz/rob_box_project/blob/2c509803c146fd63fec2be1ad02d6b3ac953cce2/docs/adr/0120-vision-face-env-namespace-alignment.md
