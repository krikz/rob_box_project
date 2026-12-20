"""scripts/build/release.py: сборка release.yaml из репо, бандлы, подпись/проверка, .image-versions, публикация.

Без сети и Docker: digest образов — из фейкового резолвера, реестр — фейк из host/chuangong/tests/fakes.py.
Ключ подписи генерируется в тесте.
"""

from __future__ import annotations

import copy
import gzip
import hashlib
import importlib.util
import io
import re
import sys
import tarfile
from pathlib import Path, PurePosixPath
from subprocess import CompletedProcess
from unittest.mock import Mock

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "host" / "chuangong"))
sys.path.insert(0, str(REPO_ROOT / "host" / "chuangong" / "tests"))

_SPEC = importlib.util.spec_from_file_location(
    "release_under_test", REPO_ROOT / "scripts" / "build" / "release.py"
)
release_py = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(release_py)

from chuangong import minisign  # noqa: E402
from chuangong import registry as registry_module  # noqa: E402
from chuangong import release_format as rf  # noqa: E402
from chuangong.agent import Config, Deps, tick  # noqa: E402
from chuangong.registry import Registry  # noqa: E402
from chuangong.stage import DockerCli, extract_bundle  # noqa: E402
from fakes import FakeDocker, FakeTransport, FakeZenoh  # noqa: E402

# Имя репозитория образов — из .env роли, как у сборщика: адрес реестра в тесте не повторяется (#4375).
PREFIX = rf.compose_image_prefix((REPO_ROOT / "docker" / "main" / ".env").read_text(encoding="utf-8"))
OTHER_PREFIX = "registry.in.robbox.tech/krikz/rob_box"
_MAIN_COMPOSE = yaml.safe_load((REPO_ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8"))
# Сторонний образ, который есть в compose каждой роли: по нему проверяется закрепление сторонних.
EXTERNAL_IMAGE = _MAIN_COMPOSE["services"]["promtail"]["image"]
# Свой образ роутера zenoh (ADR-0179): тег стоит в compose целиком, в манифесте сборки его нет.
ROUTER_SERVICE = "zenoh-router"
ROUTER_TAG = _MAIN_COMPOSE["services"][ROUTER_SERVICE]["image"].rsplit(":", 1)[1]


def _fake_digest(tag: str) -> str:
    return "sha256:" + hashlib.sha256(tag.encode()).hexdigest()


@pytest.fixture(scope="module")
def built():
    asked: list[str] = []

    def resolve(tag):
        asked.append(tag)
        return _fake_digest(tag)

    release, bundles = release_py.build_release(
        REPO_ROOT,
        "2026.11.09-1",
        "dev",
        "b704404",
        "dev-b704404",
        "dev",
        resolve,
        created="2026-11-09T00:00:00Z",
    )
    return release, bundles, asked


def _names(bundle: bytes) -> list[str]:
    with tarfile.open(fileobj=io.BytesIO(bundle), mode="r:gz") as tf:
        return tf.getnames()


def test_roles_take_images_from_their_compose(built):
    release, _, asked = built
    assert set(release["roles"]["vision"]["images"]) == {
        "ceiling-camera",
        "led-matrix",
        "oak-d",
        "vision-hailo",
        ROUTER_SERVICE,
    }
    assert {
        "voice-assistant",
        "supervisor",
        "telegram-bot",
        "supercollider",
        "perception",
        ROUTER_SERVICE,
    } == set(release["roles"]["sound"]["images"])
    assert (
        "teleop" in release["roles"]["main"]["images"]
        and "nav2" in release["roles"]["main"]["images"]
    )
    for role in rf.ROLES:
        for ref in release["roles"][role]["images"].values():
            assert re.match(rf"^{re.escape(PREFIX)}@sha256:[0-9a-f]{{64}}$", ref)
        # сторонние — digest, не плавающий тег (иначе adopt → external_images_unpinned)
        assert release["roles"][role]["external_images"], role
        for ext in release["roles"][role]["external_images"]:
            assert rf.is_pinned_ref(ext), ext
        assert any(
            ext.startswith(f"{EXTERNAL_IMAGE}@sha256:")
            for ext in release["roles"][role]["external_images"]
        )
        # Роутер zenoh — свой образ (ADR-0179): digest его постоянного тега из того же реестра, не сторонний.
        assert release["roles"][role]["images"][ROUTER_SERVICE] == f"{PREFIX}@{_fake_digest(ROUTER_TAG)}"
        assert not any("zenoh" in ext for ext in release["roles"][role]["external_images"]), role
    # *_TAG-сервисы — по SHA-тегу, остальные — по тегу канала (как compose берёт сегодня)
    assert "oak-d-lyrical-dev-b704404" in asked
    assert EXTERNAL_IMAGE in asked  # resolve ключ — полный ref compose
    assert ROUTER_TAG in asked  # постоянный тег — как есть, без канала и коммита
    assert (
        "supercollider-dev" in asked
        and "teleop-lyrical-dev-b704404" in asked
        and "telegram-bot-lyrical-dev-b704404" in asked
    )
    assert (
        release["roles"]["vision"]["images"]["oak-d"]
        == f"{PREFIX}@{_fake_digest('oak-d-lyrical-dev-b704404')}"
    )


def test_resource_pack_and_migrations(built):
    release, _, _ = built
    data = (
        (REPO_ROOT / release_py.RESOURCE_PACK_MANIFEST)
        .read_bytes()
        .replace(b"\r\n", b"\n")
    )
    for role in ("vision", "sound"):
        rp = release["roles"][role]["resource_pack"]
        assert rp["manifest"] == "docker/vision/scripts/resource_pack/manifest.yaml"
        assert rp["sha256"] == hashlib.sha256(data).hexdigest()
    assert release["roles"]["main"]["resource_pack"] is None
    assert release["roles"]["vision"]["migrations"] == [
        "scripts/setup/ensure_hailo_driver.sh"
    ]


def test_bundles_are_deterministic_and_have_no_secrets(built):
    release, bundles, _ = built

    def resolve(tag):
        return _fake_digest(tag)

    _, again = release_py.build_release(
        REPO_ROOT,
        "2026.11.09-1",
        "dev",
        "b704404",
        "dev-b704404",
        "dev",
        resolve,
        created="2026-11-09T00:00:00Z",
    )
    assert again == bundles
    for role in rf.ROLES:
        names = _names(bundles[role])
        assert f"docker/{role}/docker-compose.yaml" in names
        assert not [
            n for n in names if n.endswith(".env.secrets") or "/.env.local" in n
        ]
        assert (
            release["roles"][role]["bundle"]["sha256"]
            == hashlib.sha256(bundles[role]).hexdigest()
        )
    with tarfile.open(fileobj=io.BytesIO(bundles["main"]), mode="r:gz") as tf:
        assert {m.mtime for m in tf.getmembers()} == {0}
    assert gzip.decompress(bundles["main"])  # обычный gzip


def test_secret_like_file_is_refused():
    with pytest.raises(release_py.BuildError, match="секрет"):
        release_py.build_bundle([("docker/sound/.env.secrets", b"TOKEN=1", False)])


@pytest.mark.parametrize(
    ("role", "service", "tag_var"),
    [
        ("main", "nav2", "NAV2_TAG"),
        ("vision", "oak-d", "OAK_D_TAG"),
        ("sound", "voice-assistant", "VOICE_ASSISTANT_TAG"),
    ],
)
def test_compose_up_reads_staged_bundle_manifest(tmp_path, monkeypatch, built, role, service, tag_var):
    release, bundles, _ = built
    archive = tmp_path / "bundle.tar.gz"
    archive.write_bytes(bundles[role])
    staged = tmp_path / "staged"
    extract_bundle(archive, staged)

    docker = DockerCli()
    compose = Mock(return_value=CompletedProcess([], 0, "", ""))
    monkeypatch.setattr(docker, "_compose", compose)
    project_dir = staged / "docker" / role
    images = release["roles"][role]["images"]
    docker.compose_up(project_dir, images=images, image_tag=release["image_tag"])

    compose.assert_called_once()
    assert compose.call_args.args[0] == project_dir
    digest = images[service].split("@", 1)[1]
    assert compose.call_args.kwargs["env"][tag_var] == f"{release['image_tag']}@{digest}"


def test_compose_relative_paths_are_inside_role_bundle():
    """Всё, на что compose роли ссылается через ../, едет в бандле роли (иначе compose в бандле не встанет)."""
    for role in rf.ROLES:
        text = (REPO_ROOT / "docker" / role / "docker-compose.yaml").read_text(
            encoding="utf-8"
        )
        refs = set(re.findall(r"(\.\./[A-Za-z0-9_./-]+)", text))
        assert refs, role
        for ref in refs:
            path = PurePosixPath("docker", role, ref)
            parts: list[str] = []
            for part in path.parts:
                parts = parts[:-1] if part == ".." else parts + [part]
            target = "/".join(parts)
            assert any(
                target == p or target.startswith(p + "/")
                for p in release_py.BUNDLE_PATHS[role]
            ), f"{role}: {ref} → {target} не в BUNDLE_PATHS"


def test_image_versions_from_release_match_current_files(built):
    """Переходный период: .image-versions, сгенерированный из релиза, несёт те же поля, что файлы в репо сегодня.

    Пинов образов площадки в файлах нет: консоль quest сборка робота не собирает (site_only, #5848).
    """
    release, _, _ = built
    manifest = release_py.GBM.load_manifest(REPO_ROOT / release_py.BUILD_MANIFEST)
    for role in rf.ROLES:
        text = release_py.image_versions_text(release, role, manifest)
        got = dict(
            ln.split("=", 1)
            for ln in text.splitlines()
            if ln and not ln.startswith("#")
        )
        current = (REPO_ROOT / "docker" / role / ".image-versions.dev").read_text(
            encoding="utf-8"
        )
        want = {
            ln.split("=", 1)[0]
            for ln in current.splitlines()
            if ln.strip() and not ln.startswith("#")
        }
        assert set(got) == want, role
        assert set(got.values()) == {"dev-b704404"}
    pinned = release_py.image_versions_text(release, "vision", manifest, pinned=True)
    assert f"OAK_D_TAG=dev-b704404@{_fake_digest('oak-d-lyrical-dev-b704404')}" in pinned


def _signed_dir(tmp_path, built):
    release, bundles, _ = built
    out = tmp_path / "out"
    release_py.write_release_dir(out, release, bundles)
    secret, public = minisign.generate_keypair()
    release_py.sign_release_dir(out, secret)
    return out, public


def test_sign_and_verify(tmp_path, built):
    out, public = _signed_dir(tmp_path, built)
    assert release_py.verify_release_dir(out, public)["release"] == "2026.11.09-1"
    assert (
        "trusted comment: release:2026.11.09-1 channel:dev git:b704404"
        in (out / rf.SIGNATURE_FILE).read_text()
    )


def test_verify_refuses_substituted_digest(tmp_path, built):
    out, public = _signed_dir(tmp_path, built)
    path = out / rf.RELEASE_FILE
    text = path.read_text(encoding="utf-8")
    good = _fake_digest("nav2-lyrical-dev-b704404").split(":")[1]
    path.write_text(text.replace(good, "0" * 64), encoding="utf-8")
    with pytest.raises(minisign.SignatureError):
        release_py.verify_release_dir(out, public)


def test_verify_refuses_substituted_bundle(tmp_path, built):
    out, public = _signed_dir(tmp_path, built)
    release = built[0]
    (out / release["roles"]["sound"]["bundle"]["file"]).write_bytes(built[1]["main"])
    with pytest.raises(rf.ReleaseError, match="подмена"):
        release_py.verify_release_dir(out, public)


def test_release_names_images_the_way_each_role_compose_will(built):
    """Имя образа в релизе — SERVICE_IMAGE_PREFIX из .env роли: по нему compose на плате ищет образ."""
    release, bundles, _ = built
    for role in rf.ROLES:
        env_in_bundle = release_py.bundle_member(bundles[role], f"docker/{role}/.env")
        assert env_in_bundle is not None, f"{role}: .env не попал в бандл"
        want = rf.compose_image_prefix(env_in_bundle.decode("utf-8"))
        assert release_py.role_image_prefix(REPO_ROOT, role) == want
        named = {ref.split("@", 1)[0] for ref in release["roles"][role]["images"].values()}
        assert named == {want}, role
    assert release_py.images_repository(REPO_ROOT) == PREFIX.split("/", 1)[1]


def test_explicit_image_prefix_must_match_the_role_env():
    """--image-prefix — только сверка: другое имя, чем в .env роли, останавливает сборку."""
    with pytest.raises(release_py.BuildError, match="не совпал с SERVICE_IMAGE_PREFIX"):
        release_py.build_release(
            REPO_ROOT, "2026.11.09-p", "dev", "b704404", "dev-b704404", "dev", _fake_digest, image_prefix=OTHER_PREFIX
        )


def test_verify_refuses_release_whose_images_compose_would_not_find(tmp_path, built):
    """Релиз назвал образы не тем реестром, что .env в бандле: stage скачает одно, compose спросит другое."""
    release, bundles, _ = built
    renamed = copy.deepcopy(release)
    for role in rf.ROLES:
        images = renamed["roles"][role]["images"]
        renamed["roles"][role]["images"] = {svc: ref.replace(PREFIX, OTHER_PREFIX) for svc, ref in images.items()}
    out = tmp_path / "out"
    release_py.write_release_dir(out, renamed, bundles)
    secret, public = minisign.generate_keypair()
    release_py.sign_release_dir(out, secret)
    with pytest.raises(rf.ReleaseError, match="compose роли ждёт") as caught:
        release_py.verify_release_dir(out, public)
    assert OTHER_PREFIX in str(caught.value) and PREFIX in str(caught.value)


def test_unpinned_image_cannot_be_released(built):
    """Плавающий тег в images релиза — отказ (схема + сборка через require_digest)."""
    bad = copy.deepcopy(built[0])
    bad["roles"]["main"]["images"]["nav2"] = f"{PREFIX}:nav2-lyrical-dev"
    with pytest.raises(rf.ReleaseError):
        rf.dumps(bad)


def test_floating_tag_from_resolve_refuses_build():
    """resolve вернул плавающий тег / не digest — сборка отказывает, не пишет пусто."""
    with pytest.raises(release_py.BuildError, match="плавающий|digest"):
        release_py.build_release(
            REPO_ROOT,
            "2026.11.09-float",
            "dev",
            "b704404",
            "dev-b704404",
            "dev",
            lambda tag: "dev",
            created="2026-11-09T00:00:00Z",
        )


def test_missing_digest_refuses_build():
    """Образа нет в таблице digest — отказ сборки, не KeyError/пустая строка."""
    with pytest.raises(release_py.BuildError, match="нет digest"):
        release_py.build_release(
            REPO_ROOT,
            "2026.11.09-miss",
            "dev",
            "b704404",
            "dev-b704404",
            "dev",
            lambda tag: (_ for _ in ()).throw(KeyError(tag)),
            created="2026-11-09T00:00:00Z",
        )


def _tag_digests(release, role):
    manifest = release_py.GBM.load_manifest(REPO_ROOT / release_py.BUILD_MANIFEST)
    return release_py.tag_digest_map(release, role, manifest)


def test_bundle_image_versions_match_release_tags(built):
    """В бандле .image-versions.<docker_tag> = image_tag@digest сервиса, не устаревший git."""
    release, bundles, _ = built
    for role in rf.ROLES:
        digests = _tag_digests(release, role)
        release_py.check_bundle_image_versions(release, role, bundles[role], digests)
        path = release_py.image_versions_bundle_path(role, release["docker_tag"])
        raw = release_py.bundle_member(bundles[role], path)
        assert raw is not None, path
        text = raw.decode()
        assert f"сгенерировано из релиза {release['release']}" in text
        got = {}
        for line in text.splitlines():
            if not line.strip() or line.startswith("#") or "=" not in line:
                continue
            key, val = line.split("=", 1)
            assert val == f"{release['image_tag']}@{digests[key]}", (key, val)
            got[key] = val
        assert set(got) == set(digests)


def test_bundle_image_versions_mismatch_refused(built):
    """Бандл с чужим .image-versions — check/verify отказывают (бандл не врёт молча)."""
    release, bundles, _ = built
    role = "vision"
    path = release_py.image_versions_bundle_path(role, release["docker_tag"])
    lying = release_py.role_bundle(
        REPO_ROOT,
        role,
        overrides={path: b"# lie\nOAK_D_TAG=dev-d368fcb\nLED_MATRIX_TAG=dev-d368fcb\n"},
    )
    with pytest.raises(rf.ReleaseError, match="нет @sha256|плавающий"):
        release_py.check_bundle_image_versions(
            release, role, lying, _tag_digests(release, role)
        )


def test_bundle_image_versions_empty_file_refused(built):
    """Файл без переменных *_TAG — отказ (не «файл есть → ок»)."""
    release, _, _ = built
    role = "main"
    path = release_py.image_versions_bundle_path(role, release["docker_tag"])
    empty = release_py.role_bundle(
        REPO_ROOT, role, overrides={path: b"# only comment\n\n"}
    )
    with pytest.raises(rf.ReleaseError, match="нет переменных"):
        release_py.check_bundle_image_versions(
            release, role, empty, _tag_digests(release, role)
        )


def test_bundle_image_versions_tag_without_digest_refused(built):
    """Тег без @sha256 — отказ."""
    release, _, _ = built
    role = "main"
    path = release_py.image_versions_bundle_path(role, release["docker_tag"])
    floating = release_py.role_bundle(
        REPO_ROOT,
        role,
        overrides={
            path: (
                f"NAV2_TAG={release['image_tag']}\n"
                f"TELEOP_TAG={release['image_tag']}\n"
            ).encode()
        },
    )
    with pytest.raises(rf.ReleaseError, match="нет @sha256|плавающий"):
        release_py.check_bundle_image_versions(
            release, role, floating, _tag_digests(release, role)
        )


def test_bundle_image_versions_wrong_service_digest_refused(built):
    """NAV2_TAG с digest teleop — отказ: сверка сервис→digest, не «digest есть в релизе»."""
    release, _, _ = built
    role = "main"
    digests = _tag_digests(release, role)
    assert "NAV2_TAG" in digests and "TELEOP_TAG" in digests
    assert digests["NAV2_TAG"] != digests["TELEOP_TAG"]
    path = release_py.image_versions_bundle_path(role, release["docker_tag"])
    # все TAG верные, кроме NAV2_TAG ← digest teleop
    lines = [
        f"{key}={release['image_tag']}@"
        f"{digests['TELEOP_TAG'] if key == 'NAV2_TAG' else digest}"
        for key, digest in sorted(digests.items())
    ]
    swapped = release_py.role_bundle(
        REPO_ROOT, role, overrides={path: ("\n".join(lines) + "\n").encode()}
    )
    with pytest.raises(rf.ReleaseError, match="другого сервиса"):
        release_py.check_bundle_image_versions(release, role, swapped, digests)


def test_external_image_tag_without_digest_refuses_build():
    """Плавающий сторонний образ без digest в таблице — build_release отказывает."""

    def resolve(tag: str) -> str:
        # сервис-теги без «/»; compose external (grafana/promtail, …) — KeyError
        if "/" in tag:
            raise KeyError(tag)
        return _fake_digest(tag)

    with pytest.raises(release_py.BuildError, match="нет digest"):
        release_py.build_release(
            REPO_ROOT,
            "2026.11.09-ext",
            "dev",
            "b704404",
            "dev-b704404",
            "dev",
            resolve,
            created="2026-11-09T00:00:00Z",
        )


def test_cli_build_sign_verify(tmp_path):
    digests = {}
    manifest = release_py.GBM.load_manifest(REPO_ROOT / release_py.BUILD_MANIFEST)
    for name, spec in release_py.all_services(manifest).items():
        for tag in ("dev-b704404", "dev"):
            t = release_py.image_tag_for(name, spec, tag, tag, "lyrical")
            digests[t] = _fake_digest(t)
    # сторонние compose-образы — ключ = полный ref (как pin_external_image зовёт resolve)
    for role in rf.ROLES:
        compose = yaml.safe_load(
            (REPO_ROOT / "docker" / role / "docker-compose.yaml").read_text(
                encoding="utf-8"
            )
        )
        _, external = release_py.compose_images(compose)
        for img in external:
            digests[img] = _fake_digest(img)
        # свой образ с постоянным тегом — ключ = тег из compose
        for tag in release_py.compose_static_images(compose).values():
            digests[tag] = _fake_digest(tag)
    (tmp_path / "d.json").write_text(__import__("json").dumps(digests))
    secret, public = minisign.generate_keypair()
    (tmp_path / "k").write_text(secret)
    (tmp_path / "k.pub").write_text(public)
    out = str(tmp_path / "out")
    build = [
        "build",
        "--release",
        "r1",
        "--image-tag",
        "dev-b704404",
        "--git",
        "b704404",
        "--out",
        out,
    ]
    assert release_py.main(build + ["--digests", str(tmp_path / "d.json")]) == 0
    assert release_py.main(["sign", "--dir", out, "--key", str(tmp_path / "k")]) == 0
    assert (
        release_py.main(["verify", "--dir", out, "--pubkey", str(tmp_path / "k.pub")])
        == 0
    )
    other = minisign.generate_keypair()[1]
    (tmp_path / "other.pub").write_text(other)
    assert (
        release_py.main(
            ["verify", "--dir", out, "--pubkey", str(tmp_path / "other.pub")]
        )
        == 1
    )


@pytest.mark.parametrize(
    ("external_failure", "expected_error"),
    [
        (None, None),
        ("registry unavailable", "registry unavailable"),
        ("invalid digest", "invalid digest"),
        ("missing root digest", "Digest верхнего уровня: 0"),
        ("ambiguous root digest", "Digest верхнего уровня: 2"),
    ],
)
def test_cli_resolves_local_tags_and_external_refs(tmp_path, monkeypatch, capsys, external_failure, expected_error):
    registry = "http://localhost:5000"
    repo = PREFIX.split("/", 1)[1]
    transport = FakeTransport()
    manifest = release_py.GBM.load_manifest(REPO_ROOT / release_py.BUILD_MANIFEST)
    for name, spec in release_py.all_services(manifest).items():
        tag = release_py.image_tag_for(name, spec, "dev-b704404", "dev", manifest["defaults"]["ros_distro"])
        transport.manifests[(repo, tag)] = f'{{"tag":"{tag}"}}'.encode()
    transport.manifests[(repo, ROUTER_TAG)] = f'{{"tag":"{ROUTER_TAG}"}}'.encode()
    monkeypatch.setattr(registry_module.UrllibTransport, "open", lambda self, *args: transport.open(*args))

    external_commands = []
    run = release_py.subprocess.run

    def inspect_manifest(command, *args, **kwargs):
        if command[0] != "docker":
            return run(command, *args, **kwargs)
        external_commands.append(command)
        ref = command[-1]
        if external_failure == "registry unavailable":
            return release_py.subprocess.CompletedProcess(command, 1, "", external_failure)
        child_digest = _fake_digest("linux/arm64")
        root_digest = external_failure if external_failure == "invalid digest" else _fake_digest(ref)
        root_lines = {
            "missing root digest": [],
            "ambiguous root digest": [f"Digest:      {root_digest}", f"Digest:      {child_digest}"],
        }.get(external_failure, [f"Digest:      {root_digest}"])
        stdout = "\n".join(
            [
                f"Name:       docker.io/{ref}",
                "MediaType:  application/vnd.oci.image.index.v1+json",
                *root_lines,
                "",
                "Manifests:",
                f"  Name:       docker.io/{ref}@{child_digest}",
                f"  Digest:     {child_digest}",
                "  Platform:   linux/arm64",
            ]
        )
        return release_py.subprocess.CompletedProcess(command, 0, stdout, "")

    monkeypatch.setattr(release_py.subprocess, "run", inspect_manifest)
    result = release_py.main(
        [
            "build", "--release", "r1", "--image-tag", "dev-b704404", "--git", "b704404",
            "--out", str(tmp_path), "--resolve-registry", registry,
        ]
    )
    # Роли идут по порядку, сторонние образы роли — по алфавиту: отказ останавливает сборку на первом образе Main.
    ref = release_py.compose_images(_MAIN_COMPOSE)[1][0]
    assert [command[-1] for command in external_commands].count(ref) == 1
    # Свой образ роутера — в реестре площадки: Docker Buildx о нём не спрашивают.
    assert not any("zenoh" in command[-1] for command in external_commands)
    assert all(url.startswith(f"{registry}/v2/{repo}/manifests/") for _, url, _ in transport.calls)
    assert all(":" not in url.rsplit("/", 1)[1] for _, url, _ in transport.calls)
    output = tmp_path / rf.RELEASE_FILE
    if expected_error is not None:
        assert result == 1
        assert expected_error in capsys.readouterr().err
        assert not output.exists()
        return

    assert result == 0
    assert all(command[:-1] == ["docker", "buildx", "imagetools", "inspect", "--"] for command in external_commands)
    release = rf.loads(output.read_bytes())
    assert f"{ref}@{_fake_digest(ref)}" in release["roles"]["main"]["external_images"]
    tag = "nav2-lyrical-dev-b704404"
    digest = hashlib.sha256(transport.manifests[(repo, tag)]).hexdigest()
    assert release["roles"]["main"]["images"]["nav2"] == f"{PREFIX}@sha256:{digest}"
    router_digest = hashlib.sha256(transport.manifests[(repo, ROUTER_TAG)]).hexdigest()
    for role in rf.ROLES:
        assert release["roles"][role]["images"][ROUTER_SERVICE] == f"{PREFIX}@sha256:{router_digest}"


def test_publish_then_agent_sees_release(tmp_path, built):
    """Сквозной путь без сети: release.py publish → реестр → агент observe видит релиз и верную подпись."""
    out, public = _signed_dir(tmp_path, built)
    transport = FakeTransport()
    registry = Registry("http://10.1.1.249:5000", transport)
    digest = release_py.publish_release_dir(out, registry)
    assert (
        transport.manifests[(rf.RELEASE_REPO, "dev")]
        == transport.manifests[(rf.RELEASE_REPO, digest)]
    )

    (tmp_path / "release.pub").write_text(public)
    cfg = Config(
        robot_id="RBXU100001",
        node="sound",
        pubkey=tmp_path / "release.pub",
        state_dir=tmp_path / "state",
    )
    rec = tick(cfg, Deps(registry, FakeDocker(), FakeZenoh()))
    assert rec["state"] == "available", rec["reason"]
    assert rec["available"] == "2026.11.09-1" and rec["release_git"] == "b704404"


# --- ручные указатели: релиз, который надо уметь скачать после того, как канал ушёл вперёд (#6302)


def _published(tmp_path, built):
    out, _public = _signed_dir(tmp_path, built)
    transport = FakeTransport()
    registry = Registry("http://10.1.1.249:5000", transport)
    digest = release_py.publish_release_dir(out, registry)
    return registry, transport, digest


def test_point_puts_the_same_manifest_under_the_pointer(tmp_path, built):
    """Те же байты манифеста: digest указателя равен digest релиза, подпись и бандлы — те же блобы."""
    registry, transport, digest = _published(tmp_path, built)

    pointed, body = release_py.point_release(registry, "2026.11.09-1", "rollback")

    assert pointed == digest and body["release"] == "2026.11.09-1"
    assert transport.manifests[(rf.RELEASE_REPO, "rollback")] == transport.manifests[(rf.RELEASE_REPO, "2026.11.09-1")]
    assert registry.manifest_digest(rf.RELEASE_REPO, "rollback") == digest


def test_point_refuses_a_build_channel_and_an_unknown_name(tmp_path, built):
    """Каналы dev/test/stable двигает сборка: рукой их сдвигать нельзя, уборка и агент верят им как сборке."""
    registry, transport, _digest = _published(tmp_path, built)
    before = dict(transport.manifests)

    for pointer in ("dev", "stable", "my-pointer"):
        with pytest.raises(release_py.BuildError, match="руками ставятся только rollback, humble-final"):
            release_py.point_release(registry, "2026.11.09-1", pointer)

    assert transport.manifests == before


def test_point_needs_a_release_name_not_another_pointer(tmp_path, built):
    """`--release dev` поставил бы указатель на то, куда канал смотрит сейчас, без имени в журнале."""
    registry, _transport, _digest = _published(tmp_path, built)

    with pytest.raises(release_py.BuildError, match="это указатель, а не имя релиза"):
        release_py.point_release(registry, "dev", "rollback")


def test_point_refuses_what_is_not_a_release(tmp_path, built):
    registry, transport, _digest = _published(tmp_path, built)
    transport.manifests[(rf.RELEASE_REPO, "image-by-mistake")] = b'{"layers": [{"mediaType": "application/x"}]}'

    with pytest.raises(release_py.BuildError, match="лежит не релиз"):
        release_py.point_release(registry, "image-by-mistake", "rollback")
    with pytest.raises(registry_module.RegistryError, match="HTTP 404"):
        release_py.point_release(registry, "never-built", "rollback")


def test_pointers_show_where_each_one_looks(tmp_path, built):
    registry, _transport, _digest = _published(tmp_path, built)
    release_py.point_release(registry, "2026.11.09-1", "humble-final")

    state = dict(release_py.pointer_state(registry))

    assert list(state) == ["dev", "test", "stable", "rollback", "humble-final"]
    assert state["dev"]["release"] == "2026.11.09-1" and state["humble-final"]["release"] == "2026.11.09-1"
    assert state["test"] is None and state["stable"] is None and state["rollback"] is None


def test_cli_point_and_pointers(tmp_path, built, monkeypatch, capsys):
    registry, _transport, digest = _published(tmp_path, built)
    monkeypatch.setattr(release_py, "Registry", lambda _url: registry)

    assert release_py.main(["point", "--release", "2026.11.09-1", "--as", "rollback", "--registry", "http://x"]) == 0
    pointed = capsys.readouterr().out
    assert release_py.main(["pointers", "--registry", "http://x"]) == 0
    listed = capsys.readouterr().out
    assert release_py.main(["point", "--release", "never-built", "--as", "rollback", "--registry", "http://x"]) == 1
    failed = capsys.readouterr().err

    assert pointed.startswith("rollback → 2026.11.09-1 (git b704404, ") and pointed.rstrip().endswith(digest)
    assert "dev (канал сборки) → 2026.11.09-1 (git b704404, " in listed
    assert "rollback (ручной) → 2026.11.09-1 (git b704404, " in listed
    assert "humble-final (ручной): нет" in listed and "test (канал сборки): нет" in listed
    assert "ERROR: " in failed and "HTTP 404" in failed


def test_compose_images_rejects_unknown_template():
    with pytest.raises(release_py.BuildError):
        release_py.compose_images(
            yaml.safe_load("services:\n  x:\n    image: ${OTHER}:tag\n")
        )


_THREE_KINDS = (
    "services:\n"
    "  zenoh-router:\n"
    "    image: ${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:zenoh-router-1.10.2-pr2835\n"
    "  nav2:\n"
    "    image: ${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:nav2-${ROS_DISTRO:-humble}-${NAV2_TAG:-${IMAGE_TAG}}\n"
    "  supercollider:\n"
    "    image: ${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:supercollider-${IMAGE_TAG:-local}\n"
    "  promtail:\n"
    "    image: grafana/promtail:3.6.11\n"
)


def test_own_image_with_a_constant_tag_is_named_by_its_compose_service():
    """ADR-0179: тег без переменных — свой образ с постоянным тегом. Имя — сервис compose: по нему stage
    подставляет digest. Образ сборки и сторонний образ остаются там, где были."""
    compose = yaml.safe_load(_THREE_KINDS)
    assert release_py.compose_static_images(compose) == {"zenoh-router": "zenoh-router-1.10.2-pr2835"}
    assert release_py.compose_images(compose) == (["nav2", "supercollider"], ["grafana/promtail:3.6.11"])


def test_constant_tag_in_another_repository_is_not_ours():
    """Постоянный тег считается своим только в репозитории SERVICE_IMAGE_PREFIX: чужую переменную сборщик не знает."""
    compose = yaml.safe_load("services:\n  x:\n    image: ${BASE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box_base}:tool-1.0\n")
    assert release_py.compose_static_images(compose) == {}
    with pytest.raises(release_py.BuildError, match="не наш шаблон"):
        release_py.compose_images(compose)


def test_missing_router_image_refuses_build():
    """Образа роутера нет в реестре — релиз не собирается и называет тег: плата не получит compose без образа."""

    def resolve(tag: str) -> str:
        if tag == ROUTER_TAG:
            raise KeyError(tag)
        return _fake_digest(tag)

    with pytest.raises(release_py.BuildError, match=re.escape(ROUTER_TAG)):
        release_py.build_release(
            REPO_ROOT,
            "2026.12.11-router",
            "dev",
            "b704404",
            "dev-b704404",
            "dev",
            resolve,
            created="2026-12-11T00:00:00Z",
        )


def test_constant_tag_under_the_name_of_a_built_service_refuses_build(monkeypatch):
    """Сервис compose с постоянным тегом назван как сервис сборки: под одним именем было бы два digest."""
    monkeypatch.setattr(release_py, "compose_static_images", lambda compose: {"nav2": "nav2-9.9.9-fix"})
    with pytest.raises(release_py.BuildError, match="два digest под одним именем"):
        release_py.build_release(
            REPO_ROOT,
            "2026.12.11-clash",
            "dev",
            "b704404",
            "dev-b704404",
            "dev",
            _fake_digest,
            created="2026-12-11T00:00:00Z",
        )


def test_router_image_has_no_tag_variable_in_image_versions(built):
    """У образа с постоянным тегом нет *_TAG: в .image-versions роли он не попадает и сборку файла не ломает."""
    release, bundles, _ = built
    manifest = release_py.GBM.load_manifest(REPO_ROOT / release_py.BUILD_MANIFEST)
    for role in rf.ROLES:
        router_digest = release["roles"][role]["images"][ROUTER_SERVICE].split("@", 1)[1]
        assert router_digest not in release_py.tag_digest_map(release, role, manifest).values()
        assert router_digest not in release_py.image_versions_text(release, role, manifest, pinned=True)
        in_bundle = release_py.bundle_member(
            bundles[role], release_py.image_versions_bundle_path(role, release["docker_tag"])
        )
        assert in_bundle is not None and router_digest.encode() not in in_bundle
