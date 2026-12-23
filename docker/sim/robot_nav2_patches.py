#!/usr/bin/env python3
"""Nav2 чистого сима — с патчами робота: шаги берутся из docker/main/nav2/Dockerfile, а не копией (#4560, #6302).

Образ сима ставит Nav2 из apt, а образ робота (docker/main/nav2/Dockerfile) пересобирает контроллер, NavFn и слои
карты из исходников 1.5.4 со своими патчами. Без них сим ездил не тем Nav2, что робот: прогон в чистом симе ничего не
говорил о срыве контроллера, упёршемся корпусе и статическом слое. Второй копии шагов нет: сборка образа сима
читает Dockerfile робота и выполняет из него отрезок от ``ARG NAV2_PATCH_SET`` до ``COPY would_spin_on_stall.cpp`` —
патчи, скачивание, сборку, подмену библиотек и проверку ABI. Набор (``light``/``full``) — тоже оттуда.

    robot_nav2_patches.py build <docker/main/nav2> --mark <файл отметки>   # сборка образа (docker/sim/Dockerfile)
    robot_nav2_patches.py check <docker/main/nav2> --mark <файл отметки>   # перед стартом nav2 (nav2_plugin_fresh.sh)

``build`` после шагов пишет отметку: sha256 каждого патча и самих шагов. ``check`` считает то же по чекауту и называет,
что разошлось (код 1): образ собран с другими патчами. Комментарии и остальные слои Dockerfile робота на отметку не
влияют. Инструкцию, которую этот файл не умеет, он не пропускает, а останавливает сборку.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import shlex
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

#: Границы отрезка в Dockerfile робота: аргумент набора патчей и COPY исходников плагина дерева (его образ сима
#: собирает сам, со своей отметкой — #5484).
FIRST_ARG = "NAV2_PATCH_SET="
PLUGIN_SOURCE = "would_spin_on_stall.cpp"
#: Имя шагов в отметке: рядом с именами патчей.
STEPS_NAME = "Dockerfile:RUN"

_CONTINUED = re.compile(r"\\[ \t]*$")


class UnsupportedStep(ValueError):
    """В отрезке Dockerfile робота то, чего сборка сима повторить не умеет."""


@dataclass
class Steps:
    """Что образ робота делает с Nav2: значения ARG, пары (файлы, каталог) из COPY и тела RUN по порядку."""

    args: dict[str, str] = field(default_factory=dict)
    order: list[tuple[str, object]] = field(default_factory=list)

    @property
    def patches(self) -> list[str]:
        return [name for kind, item in self.order if kind == "COPY" for name in item[0]]

    @property
    def runs(self) -> list[str]:
        return [item for kind, item in self.order if kind == "RUN"]


def instructions(text: str) -> list[tuple[str, str]]:
    """Инструкции Dockerfile: (имя, тело одной строкой). Склейка — как у Docker: ``\\`` в конце строки убирается,
    комментарии и пустые строки внутри продолжения пропускаются."""
    out: list[tuple[str, str]] = []
    pending: str | None = None
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("#") or not stripped:
            continue
        body = line if pending is not None else line.lstrip()
        joined = (pending or "") + _CONTINUED.sub("", body)
        if _CONTINUED.search(body):
            pending = joined
            continue
        pending = None
        name, _, rest = joined.strip().partition(" ")
        out.append((name.upper(), rest.strip()))
    if pending is not None:
        name, _, rest = pending.strip().partition(" ")
        out.append((name.upper(), rest.strip()))
    return out


def _region(items: list[tuple[str, str]]) -> list[tuple[str, str]]:
    first = next((i for i, (name, rest) in enumerate(items) if name == "ARG" and rest.startswith(FIRST_ARG)), None)
    if first is None:
        raise UnsupportedStep(f"в Dockerfile робота нет ARG {FIRST_ARG}… — с чего начинаются патчи Nav2, неизвестно")
    last = next(
        (i for i, (name, rest) in enumerate(items) if i > first and name == "COPY" and PLUGIN_SOURCE in rest.split()),
        None,
    )
    if last is None:
        raise UnsupportedStep(f"в Dockerfile робота после патчей Nav2 нет COPY {PLUGIN_SOURCE} — где конец, неизвестно")
    return items[first:last]


def robot_steps(text: str) -> Steps:
    """Шаги патчей Nav2 из текста Dockerfile робота."""
    steps = Steps()
    for name, rest in _region(instructions(text)):
        if name == "ARG":
            key, sep, value = "".join(shlex.split(rest)).partition("=")
            if not sep:
                raise UnsupportedStep(f"ARG {rest}: без значения по умолчанию сим его не узнает")
            steps.args[key] = value
        elif name == "COPY" and not rest.startswith(("--", "[")):
            *sources, target = rest.split()
            steps.order.append(("COPY", (sources, target)))
        elif name == "RUN" and not rest.startswith(("--", "[", "<<")):
            steps.order.append(("RUN", rest))
        else:
            raise UnsupportedStep(f"{name} {rest[:80]}: такой инструкции среди шагов Nav2 сборка сима не умеет")
    if not steps.patches or not steps.runs:
        raise UnsupportedStep("среди шагов Nav2 в Dockerfile робота нет патчей или сборки")
    return steps


def mark(source: Path) -> dict[str, str]:
    """{имя: sha256} — патчи и сами шаги (ARG и RUN после склейки строк)."""
    steps = robot_steps((source / "Dockerfile").read_text(encoding="utf-8"))
    out = {name: hashlib.sha256((source / name).read_bytes()).hexdigest() for name in steps.patches}
    recipe = [f"{key}={value}" for key, value in steps.args.items()] + steps.runs
    out[STEPS_NAME] = hashlib.sha256("\n".join(recipe).encode("utf-8")).hexdigest()
    return out


def build(source: Path, mark_path: Path, shell: str = "/bin/sh") -> int:
    """Выполнить шаги робота по порядку; упавший останавливает сборку. Отметка пишется только после всех."""
    steps = robot_steps((source / "Dockerfile").read_text(encoding="utf-8"))
    marks = mark(source)
    env = {**os.environ, **steps.args}
    for kind, item in steps.order:
        if kind == "COPY":
            sources, target = item
            print(f"### Nav2 робота: COPY {' '.join(sources)} {target}", flush=True)
            Path(target).mkdir(parents=True, exist_ok=True)
            for name in sources:
                shutil.copyfile(source / name, Path(target) / Path(name).name)
            continue
        print(f"### Nav2 робота: RUN {item[:100]}…", flush=True)
        code = subprocess.run([shell, "-c", item], env=env, check=False).returncode
        if code != 0:
            print(f"шаг Nav2 из docker/main/nav2/Dockerfile вышел с кодом {code}: {item[:200]}…", file=sys.stderr)
            return code
    mark_path.parent.mkdir(parents=True, exist_ok=True)
    mark_path.write_text("".join(f"{digest}  {name}\n" for name, digest in marks.items()), encoding="utf-8")
    return 0


def changed(source: Path, mark_path: Path) -> list[str]:
    """Чем чекаут отличается от отметки образа: имена патчей и шагов, лишние и пропавшие тоже."""
    lines = mark_path.read_text(encoding="utf-8").splitlines()
    in_image = {name: digest for digest, name in (line.split(None, 1) for line in lines if line.strip())}
    in_checkout = mark(source)
    return sorted(name for name in in_image.keys() | in_checkout.keys() if in_image.get(name) != in_checkout.get(name))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("command", choices=("build", "check"))
    parser.add_argument("source", type=Path, help="каталог docker/main/nav2")
    parser.add_argument("--mark", type=Path, required=True, help="файл отметки в образе")
    args = parser.parse_args(argv)
    try:
        if args.command == "build":
            return build(args.source, args.mark)
        names = changed(args.source, args.mark)
    except (UnsupportedStep, OSError) as exc:
        print(exc, file=sys.stderr)
        return 1
    if names:
        print(" ".join(names))
    return 1 if names else 0


if __name__ == "__main__":
    sys.exit(main())
