"""Сторож #4375: адрес реестра образов записан в пути доставки одним значением.

Источник — ``REGISTRY`` в ``docker/<роль>/.env``: по нему compose на плате собирает имена образов, и из
него же ``scripts/build/release.py`` берёт имя образа для подписанного релиза. Остальные места повторяют
адрес как умолчание (переменные раннера, агент chuangong, ``daemon.json`` на плате, ресурсный пак).

Когда реестр получит имя или katana сменит адрес, менять придётся все места сразу. Этот тест называет
каждое, которое отстало, и ловит новое место, где адрес записан ещё раз. Он же — список для переезда.
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
ROLES = ("main", "vision", "sound")
# Переменная раннера с адресом реестра (L: Deploy and Verify и всё, что ходит в реестр с раннера).
RUNNER_VARIABLE = "ROBBOX_REGISTRY_HOST"
RUNNER_DEFAULT = r"\$\{ROBBOX_REGISTRY_HOST:-([^}]+)\}"

# Место → регулярка с одной группой: адрес реестра (хост[:порт]) без схемы. Группа должна найтись
# в файле хотя бы раз; каждое найденное значение сверяется с источником.
CONSUMERS: dict[str, str] = {
    # переменная раннера ROBBOX_REGISTRY_HOST: её умолчание — нынешний адрес
    ".github/workflows/L-Deploy and Verify.yml": RUNNER_DEFAULT,
    "scripts/ci/verify_prod_local_tags.sh": RUNNER_DEFAULT,
    # daemon.json на плате: insecure-registries
    "scripts/setup/setup_node.sh": r"LOCAL_REGISTRY=\"\$\{LOCAL_REGISTRY:-\$\{SOUND_LOCAL_REGISTRY:-([^}]+)\}\}\"",
    # агент chuangong: умолчания кода и пример /etc/chuangong/chuangong.env
    "host/chuangong/chuangong/agent.py": r"registry_url: str = \"http://([^\"]+)\"",
    "host/chuangong/chuangong/__main__.py": r"_env\(\"REGISTRY\", \"http://([^\"]+)\"\)",
    "host/chuangong/systemd/chuangong.env.example": r"(?m)^CHUANGONG_REGISTRY=http://(\S+)$",
    # ресурсный пак: откуда плата качает архив партитур и куда его кладёт сборка
    "docker/vision/scripts/resource_pack/score_library.lock.json": r"\"registry\": \"http://([^\"]+)\"",
    "scripts/music/build_score_library.py": r"(?m)^ROBOT_REGISTRY = \"http://([^\"]+)\"",
    # dependabot не трогает образы локального реестра; сценарий e2e тянет образ с него же
    ".github/dependabot.yml": r"dependency-name: \"([^\"/]+)/\*\"",
    ".github/e2e/scenarios/2089_quest_supervisor_msgs_smoke_v1.json": r"\"image\": \"([^\"/]+)/krikz/rob_box:",
}

# Файлы, где адрес стоит только в комментарии или в docstring: значение ни на что не влияет.
MENTIONS_ONLY = {
    "docker/vision/scripts/resource_pack/fetch_score_library.py",
    "docker/vision/scripts/resource_pack/manifest.yaml",
    "scripts/setup/setup_sound_pi.sh",
}


def _registry_of(role: str) -> str:
    text = (REPO_ROOT / "docker" / role / ".env").read_text(encoding="utf-8")
    found = re.findall(r"(?m)^REGISTRY=(\S+)\s*$", text)
    assert len(found) == 1, f"docker/{role}/.env: строк REGISTRY= — {len(found)}, ожидалась одна"
    return found[0]


def _source() -> str:
    return _registry_of("main")


def _is_code(path: str) -> bool:
    """Исполняемое и конфигурация. Документы, свидетельства и тесты адрес повторяют законно."""
    parts = path.split("/")
    if path.endswith(".md") or parts[0] in ("docs", ".agents", "evidence"):
        return False
    return not ("tests" in parts or "test" in parts or parts[-1].startswith("test_"))


def test_three_roles_name_one_registry() -> None:
    """Три платы тянут образы из одного реестра; сборщик релиза на это опирается."""
    named = {role: _registry_of(role) for role in ROLES}
    assert len(set(named.values())) == 1, f"docker/<роль>/.env называют реестр по-разному: {named}"


@pytest.mark.parametrize("path", sorted(CONSUMERS))
def test_consumer_repeats_the_registry_of_the_role_env(path: str) -> None:
    """Умолчание в каждом месте пути доставки равно ``REGISTRY`` из ``docker/<роль>/.env``."""
    found = re.findall(CONSUMERS[path], (REPO_ROOT / path).read_text(encoding="utf-8"))
    assert found, f"{path}: адрес реестра не найден — место переписали, поправьте правило в этом тесте"
    wrong = sorted({value for value in found if value != _source()})
    assert not wrong, (
        f"{path}: реестр назван {wrong}, а в docker/main/.env — {_source()!r}. "
        f"Адрес меняется сразу во всех местах: {sorted(CONSUMERS)}"
    )


def test_release_builder_has_no_registry_address_of_its_own() -> None:
    """Сборщик релиза берёт имя образа из ``.env`` роли; своя константа с адресом разошлась бы с ним."""
    text = (REPO_ROOT / "scripts" / "build" / "release.py").read_text(encoding="utf-8")
    assert _source() not in text, "в scripts/build/release.py снова записан адрес реестра"


def _tracked_with(needle: str) -> list[str]:
    """Отслеживаемые git файлы, где встречается строка. Вне чекаута git тест пропускается с причиной."""
    listed = subprocess.run(
        ["git", "-C", str(REPO_ROOT), "grep", "-l", "-I", "-F", "-e", needle, "--", "."],
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    if listed.returncode not in (0, 1):
        pytest.skip(f"git grep недоступен (код {listed.returncode}): проверка идёт только в чекауте git")
    return listed.stdout.splitlines()


def test_every_default_of_the_runner_variable_is_the_role_env_registry() -> None:
    """Где бы ни взяли ``ROBBOX_REGISTRY_HOST``, без переменной выходит тот же адрес, что в ``.env`` роли."""
    wrong = {}
    for path in _tracked_with(RUNNER_VARIABLE + ":-"):
        if not _is_code(path):
            continue
        defaults = set(re.findall(RUNNER_DEFAULT, (REPO_ROOT / path).read_text(encoding="utf-8")))
        if defaults != {_source()}:
            wrong[path] = sorted(defaults)
    assert not wrong, f"умолчание {RUNNER_VARIABLE} не равно {_source()!r} из docker/main/.env: {wrong}"


def _only_as_runner_default(path: str) -> bool:
    """Адрес в файле стоит только рядом с именем переменной раннера — как её умолчание или пояснение к нему."""
    lines = (REPO_ROOT / path).read_text(encoding="utf-8").splitlines()
    return all(RUNNER_VARIABLE in line for line in lines if _source() in line)


def test_registry_address_is_not_written_in_a_new_place() -> None:
    """Новый файл с адресом реестра — ещё одно место, которое забудут при переезде."""
    found = {path for path in _tracked_with(_source()) if _is_code(path)}
    known = set(CONSUMERS) | MENTIONS_ONLY | {f"docker/{role}/.env" for role in ROLES}
    extra = sorted(path for path in found - known if not _only_as_runner_default(path))
    assert not extra, (
        f"адрес реестра {_source()!r} записан в новом месте: {extra}. Возьмите его из REGISTRY в "
        f"docker/<роль>/.env или из переменной {RUNNER_VARIABLE}, либо добавьте файл в CONSUMERS этого теста "
        "с правилом сверки"
    )
    gone = sorted(known - found)
    assert not gone, f"в списке этого теста есть места, где адреса больше нет: {gone} — уберите их из списка"
