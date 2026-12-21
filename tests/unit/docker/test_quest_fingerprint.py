"""Отпечаток входов образа площадки ``quest`` полон (#6302).

Образ консоли площадки несёт меткой ``rob-box.source-hash`` отпечаток своих входов — тот ``SOURCE_HASH``, что
``scripts/build/build.py`` считает по группам ``source_hash`` записи ``quest`` в ``docker/build-manifest.yaml``
(формула — ``scripts/ci/source_hash.sh``). Шаг выкатки «консоль следует за чекаутом» считает тот же отпечаток по
чекауту и по метке решает, нужен ли консоли новый образ: равны — консоль та же по содержимому. Значит, отпечаток
обязан меняться от любой правки, которая меняет образ. До 20.12.2026 он не менялся от правки ``start_quest.sh``,
``Caddyfile``, ``setup.py``, стилей и моделей клиента шлема, пина ядра в Dockerfile, базы и пакетов сообщений, кроме
``rob_box_dialog_msgs``: шаг счёл бы такую консоль прежней.

Правила:

1. Каждый файл из git, который строка ``COPY`` (без ``--from``) берёт из контекста, покрыт группой: путь группы —
   сам файл или каталог над ним, имя подходит под шаблон группы (как ``find <путь> -name <шаблон>``). Кроме
   документации (``*.md``) и служебных файлов git — в образ они не попадают.
2. В отпечатке сам Dockerfile, образ сообщений — те же файлы, по которым считается его тег (``msgs_image_ref``), —
   и база ``ros2-zenoh``: её Dockerfile и то, что она копирует.
3. Метка — последними строками Dockerfile: ``ARG`` с именем из манифеста и ``LABEL rob-box.source-hash`` с ним.
   После этого ``ARG`` нет ни ``RUN``, ни ``COPY``: смена отпечатка меняет только метку, а не кеш слоёв.
4. Пути групп существуют: ``find`` по пропавшему пути молча дал бы неполный отпечаток.
5. Пуш, который меняет отпечаток, собирает образ сам: фильтр путей ``push`` у «L: Build Site Image» покрывает
   каждый файл групп, манифест (формулу отпечатка), скрипт сборки и сам workflow. Шаг выкатки берёт образ того
   же отпечатка из демона katana (#6743) — файл вне фильтра оставил бы консоль без образа до ручной сборки.

Сети и docker нет: читаются Dockerfile, манифест, workflow и список файлов git.
"""

from __future__ import annotations

import importlib.util
import re
import subprocess
from fnmatch import fnmatchcase
from functools import lru_cache
from pathlib import Path, PurePosixPath

import yaml

REPO = Path(__file__).resolve().parents[3]
MANIFEST = REPO / "docker" / "build-manifest.yaml"
SITE_WORKFLOW = REPO / ".github" / "workflows" / "L-Build Site Image.yml"
SITE_BUILDER = "scripts/ci/build_site_image.py"
# Ветки, чьи чекауты выкатывают с консолью площадки Lyrical: линия переноса и — после перехода — develop.
PUSH_BRANCHES = ["feature/lyrical", "develop"]
QUEST_DOCKERFILE = "docker/sound/quest/Dockerfile"
SERVICE = "quest"
LABEL_NAME = "rob-box.source-hash"
# Не попадают в образ: документация и служебные файлы git. Сборщик клиента (Vite) их не берёт в статику.
NOT_IN_IMAGE = ("*.md", ".gitignore", ".gitattributes")

_SPEC = importlib.util.spec_from_file_location(
    "gen_build_matrix_for_quest_fingerprint", REPO / "scripts" / "ci" / "gen_build_matrix.py"
)
assert _SPEC is not None and _SPEC.loader is not None
gen_build_matrix = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(gen_build_matrix)  # type: ignore[union-attr]


@lru_cache(maxsize=1)
def _tracked_files() -> tuple[str, ...]:
    listed = subprocess.run(  # noqa: S603 — аргументы постоянные
        ["git", "ls-files", "-z"], cwd=REPO, check=True, stdout=subprocess.PIPE
    ).stdout.decode("utf-8")
    return tuple(sorted(name for name in listed.split("\0") if name))


@lru_cache(maxsize=1)
def _manifest() -> dict:
    return yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))


@lru_cache(maxsize=1)
def _groups() -> tuple[tuple[tuple[str, ...], tuple[str, ...]], ...]:
    """Группы отпечатка так, как их отдаёт сборке gen_build_matrix: (пути, шаблоны find)."""
    manifest = gen_build_matrix.load_manifest(MANIFEST)
    services = gen_build_matrix.services_for_pi(manifest, "sound")
    context = gen_build_matrix.build_context(manifest, docker_tag="dev")
    spec = gen_build_matrix.matrix_entry(SERVICE, services, context)["source_hash_spec"]
    groups = []
    for line in spec.splitlines():
        paths, patterns = line.split("\t")
        groups.append((tuple(paths.split()), tuple(patterns.split())))
    return tuple(groups)


def _covered(path: str) -> bool:
    name = PurePosixPath(path).name
    for paths, patterns in _groups():
        under = any(path == root or path.startswith(root.rstrip("/") + "/") for root in paths)
        if under and any(fnmatchcase(name, pattern) for pattern in patterns):
            return True
    return False


def _instructions(dockerfile: Path) -> list[tuple[str, str]]:
    """Инструкции Dockerfile: (слово, остаток) — строки с продолжением ``\\`` склеены, комментарии убраны."""
    instructions: list[tuple[str, str]] = []
    pending = ""
    for raw in dockerfile.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not pending and (not line or line.startswith("#")):
            continue
        if pending and line.startswith("#"):
            continue
        if line.endswith("\\"):
            pending += line[:-1] + " "
            continue
        whole = (pending + line).strip()
        pending = ""
        word, _, rest = whole.partition(" ")
        instructions.append((word.upper(), rest.strip()))
    return instructions


def _copy_sources(dockerfile: Path) -> list[str]:
    """Источники строк COPY/ADD из контекста (без ``--from``): всё, кроме последнего слова — назначения."""
    sources: list[str] = []
    for word, rest in _instructions(dockerfile):
        if word not in {"COPY", "ADD"}:
            continue
        parts = rest.split()
        if any(part.startswith("--from=") for part in parts):
            continue
        arguments = [part for part in parts if not part.startswith("--")]
        sources += arguments[:-1]
    return sources


def _files_of(source: str, context: str = "") -> list[str]:
    """Файлы git, которые берёт источник COPY: сам файл, каталог целиком или шаблон вида ``package*.json``."""
    path = f"{context.rstrip('/')}/{source}" if context else source
    path = path.rstrip("/")
    if any(char in path for char in "*?["):
        pattern = path.split("/")
        return [
            name
            for name in _tracked_files()
            if len(name.split("/")) == len(pattern) and all(map(fnmatchcase, name.split("/"), pattern))
        ]
    if path in _tracked_files():
        return [path]
    return [name for name in _tracked_files() if name.startswith(path + "/")]


def _in_image(path: str) -> bool:
    return not any(fnmatchcase(PurePosixPath(path).name, pattern) for pattern in NOT_IN_IMAGE)


def test_groups_are_read_as_the_build_reads_them() -> None:
    """Страховка самого теста: группы пришли из манифеста, и в них есть код консоли."""
    assert any("src/rob_box_quest/rob_box_quest" in paths and "*.py" in patterns for paths, patterns in _groups())


def test_every_file_the_dockerfile_copies_changes_the_fingerprint() -> None:
    sources = _copy_sources(REPO / QUEST_DOCKERFILE)
    assert "docker/sound/scripts/quest/start_quest.sh" in sources, "разбор COPY потерял строки Dockerfile"
    missing: list[str] = []
    for source in sources:
        files = _files_of(source)
        assert files, f"COPY {source}: в git нет ни одного файла по этому пути — сборка упадёт"
        missing += [name for name in files if _in_image(name) and not _covered(name)]
    assert not missing, (
        "файлы, которые docker/sound/quest/Dockerfile копирует в образ, не покрыты группами source_hash записи quest "
        "(docker/build-manifest.yaml) — их правка не изменит отпечаток, и шаг выкатки сочтёт консоль прежней: "
        f"{missing[:20]}"
    )


def test_the_dockerfile_itself_is_in_the_fingerprint() -> None:
    """В Dockerfile живут пин ядра диалога и список apt-пакетов: его правка — новый образ."""
    assert _covered(QUEST_DOCKERFILE)


def test_the_messages_image_is_in_the_fingerprint() -> None:
    """Те же файлы, что тег образа сообщений: Dockerfile и пакеты целиком (msgs_image_ref)."""
    section = _manifest()["msgs_image"]
    files = [section["dockerfile"]]
    for package in section["packages"]:
        files += _files_of(f"src/{package}")
    missing = [name for name in files if not _covered(name)]
    assert not missing, f"файлы образа сообщений не покрыты отпечатком консоли: {missing[:20]}"


def test_the_base_image_is_in_the_fingerprint() -> None:
    """База ros2-zenoh: её Dockerfile (пин rmw_zenoh, #6446) и всё, что она копирует из своего контекста."""
    base = _manifest()["base_images"]
    family = _manifest()["msgs_image"]["base"]["family"]
    dockerfile = base["images"][family]["dockerfile"]
    files = [dockerfile]
    for source in _copy_sources(REPO / dockerfile):
        found = _files_of(source, context=base["build_context"])
        assert found, f"COPY {source} базы: в git нет файла"
        files += found
    missing = [name for name in files if not _covered(name)]
    assert not missing, f"файлы базы {family} не покрыты отпечатком консоли: {missing}"


def test_the_label_closes_the_dockerfile_and_carries_the_fingerprint() -> None:
    argument = _manifest()["pis"]["sound"]["services"][SERVICE]["source_hash"]["arg"]
    instructions = _instructions(REPO / QUEST_DOCKERFILE)
    declared = [
        index for index, (word, rest) in enumerate(instructions) if word == "ARG" and rest.split("=")[0] == argument
    ]
    assert declared, f"Dockerfile не объявляет ARG {argument}: сборка передаёт отпечаток в пустоту"
    # Первое объявление где угодно: ARG выше по файлу уже сбросил бы кеш слоёв под ним (и в другой стадии тоже).
    tail = instructions[declared[0] :]
    assert {word for word, _ in tail} <= {"ARG", "LABEL"}, (
        f"после ARG {argument} идут {[word for word, _ in tail if word not in {'ARG', 'LABEL'}]}: смена отпечатка "
        "сбросит кеш слоёв — метку ставят последними строками"
    )
    labels = " ".join(rest for word, rest in tail if word == "LABEL")
    assert re.search(rf'{re.escape(LABEL_NAME)}="\$\{{{argument}\}}"', labels), labels


def test_every_group_path_exists() -> None:
    """``find`` по пропавшему пути молча даёт неполный список файлов — и неполный отпечаток."""
    missing = [root for paths, _ in _groups() for root in paths if not (REPO / root).exists()]
    assert not missing, f"пути групп source_hash записи quest, которых нет в репозитории: {missing}"


def _push_filter() -> dict:
    # PyYAML читает ключ `on` как True.
    return yaml.safe_load(SITE_WORKFLOW.read_text(encoding="utf-8"))[True]["push"]


def _github_glob(pattern: str) -> re.Pattern[str]:
    """Шаблон пути фильтра GitHub: ``**`` — любые символы с ``/``, ``*`` и ``?`` — без ``/``."""
    expression = ""
    index = 0
    while index < len(pattern):
        if pattern.startswith("**", index):
            expression += ".*"
            index += 2
        elif pattern[index] == "*":
            expression += "[^/]*"
            index += 1
        elif pattern[index] == "?":
            expression += "[^/]"
            index += 1
        else:
            expression += re.escape(pattern[index])
            index += 1
    return re.compile(expression)


def _triggers_the_build(path: str) -> bool:
    return any(_github_glob(pattern).fullmatch(path) for pattern in _push_filter()["paths"])


def test_github_glob_reads_the_filter_as_github_does() -> None:
    """Страховка самого теста: ``**`` проходит каталоги, ``*`` — нет."""
    assert _github_glob("docker/msgs/**").fullmatch("docker/msgs/a/b.txt")
    assert _github_glob("src/*.py").fullmatch("src/a.py")
    assert not _github_glob("src/*.py").fullmatch("src/a/b.py")
    assert not _github_glob("docker/base/Dockerfile.ros2-zenoh").fullmatch("docker/base/Dockerfile_ros2-zenoh")


def test_a_push_that_changes_the_fingerprint_builds_the_site_image() -> None:
    push = _push_filter()
    assert push["branches"] == PUSH_BRANCHES
    inputs = [name for name in _tracked_files() if _covered(name)]
    assert QUEST_DOCKERFILE in inputs, "группы отпечатка потеряли Dockerfile консоли — тест ничего не сверяет"
    missing = [name for name in inputs if not _triggers_the_build(name)]
    assert not missing, (
        "файлы отпечатка консоли вне фильтра push «L: Build Site Image» — их правка сменит отпечаток, а образа "
        f"с ним не будет до ручной сборки: {missing[:20]}"
    )
    for name in (MANIFEST.relative_to(REPO).as_posix(), SITE_BUILDER, SITE_WORKFLOW.relative_to(REPO).as_posix()):
        assert _triggers_the_build(name), f"{name} вне фильтра push «L: Build Site Image»"


def test_the_push_filter_names_no_path_that_is_gone() -> None:
    """Шаблон, под который не подходит ни один файл git, — опечатка или переезд каталога: фильтр молча сузился."""
    dead = [
        pattern
        for pattern in _push_filter()["paths"]
        if not any(_github_glob(pattern).fullmatch(name) for name in _tracked_files())
    ]
    assert not dead, f"шаблоны фильтра push «L: Build Site Image» без единого файла в git: {dead}"
