"""Внешние образы релиза должны попадать в compose по digest, а не плавающим тегом.

Релиз закрепляет cadvisor, promtail и прочие external_images по digest, и adopt
отказывает, если они не закреплены. Но stage подставляет digest только в
переменные *_TAG наших сервисов: сторонний образ в compose остаётся тегом.
Звено 1 (#4375) требует, чтобы итоговый compose config для каждой роли
использовал подписанные digest и для них.

Роутер zenoh — свой образ с постоянным тегом (ADR-0179): переменной *_TAG у него
нет, в релизе он назван в images под именем сервиса compose. Digest ему ставит
тот же override.
"""

from __future__ import annotations

from pathlib import Path

import yaml

from chuangong.stage import compose_digest_env, external_override


def test_external_override_pins_every_external_image() -> None:
    compose = yaml.safe_load(Path("docker/main/docker-compose.yaml").read_text(encoding="utf-8"))
    services = compose["services"]
    release = {
        "image_tag": "dev-test",
        "roles": {
            "main": {
                "images": {"nav2": "reg/rob_box@sha256:" + "a" * 64},
                "external_images": [
                    services["cadvisor"]["image"] + "@sha256:" + "b" * 64,
                    services["promtail"]["image"] + "@sha256:" + "c" * 64,
                ],
            }
        },
    }
    text = external_override(release, "main")
    doc = yaml.safe_load(text)
    images = {svc["image"] for svc in doc["services"].values()}
    assert set(release["roles"]["main"]["external_images"]) <= images
    assert all("@sha256:" in img for img in images)


def test_external_override_pins_the_router_image_by_its_service_name() -> None:
    """Свой образ с постоянным тегом закрепляется по имени сервиса compose — на каждой роли."""
    router_ref = "reg/rob_box@sha256:" + "d" * 64
    for role in ("main", "vision", "sound"):
        compose = yaml.safe_load(Path(f"docker/{role}/docker-compose.yaml").read_text(encoding="utf-8"))
        image = compose["services"]["zenoh-router"]["image"]
        assert image.startswith("${SERVICE_IMAGE_PREFIX:-") and "${" not in image.split("}:", 1)[1], image
        release = {
            "image_tag": "dev-test",
            "roles": {role: {"images": {"zenoh-router": router_ref}, "external_images": []}},
        }
        doc = yaml.safe_load(external_override(release, role))
        assert doc["services"]["zenoh-router"] == {"image": router_ref}, role
        # В переменные *_TAG роутер не попадает: у него их нет.
        assert compose_digest_env({"zenoh-router": router_ref}, image_tag="dev-test", service_vars={}) == {}


def test_compose_env_alone_leaves_external_images_unpinned() -> None:
    """Без override env stage закрепляет только наши сервисы — это и есть пробел."""
    env = compose_digest_env(
        {"nav2": "reg/rob_box@sha256:" + "a" * 64},
        image_tag="dev-test",
        service_vars={"nav2": "NAV2_TAG"},
    )
    assert set(env) == {"NAV2_TAG"}
