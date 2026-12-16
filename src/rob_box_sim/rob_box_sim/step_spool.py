"""Очередь шагов стенда этажа (#5317): один процесс ROS в контейнере сима на блок вместо процесса на шаг.

На стенде HIL каждый новый процесс ROS в ``rob-box-hil-gazebo`` задерживает сканы у робота на 0.2–0.75 с: одометрия
ICP отстаёт на старте каждого шага (маршрут этажа ``t03``: 24 из 25 задержек от 0.2 с — у старта целей). Сторож
локализации (#5379) снимает цели, если ``/odom`` молчит дольше 0.5 с. Поэтому шаги исполняет один долгоживущий
процесс — ``building_step.py serve``, а этот модуль — его протокол, без ROS (его проверяют офлайн-тесты):

* **команда шага** — файл ``<метка>.cmd`` в каталоге очереди контейнера. Его кладёт ``building_remote.sh`` через
  ``docker cp``: в контейнере при этом не стартует ни один процесс. Формат — строки: ``HEADER``, метка, аргументы
  ``building_step.py`` по одному на строке, ``END``. Файл без ``END`` ещё пишется — сервер читает его позже;
* **вывод шага** — строки ``TAG<TAB>метка<TAB>текст`` в stdout сервера. ``building_remote.sh demux`` раскладывает
  их в ``out/building/steps/<метка>.log``, а строку ``RC<код>`` — в ``<метка>.rc``: файлы те же, что у процесса
  на шаг, оркестр и отчёт их читают как раньше. Строки вне шага (журнал zenoh, ``SERVER_READY``) идут в журнал
  сервера.
"""

from __future__ import annotations

import io
import re
from dataclasses import dataclass

#: Первая строка файла команды: версия формата.
HEADER = "building-step/1"
#: Последняя строка файла команды: без неё файл ещё пишется.
END = ".end"
#: Окончание имени файла команды в очереди.
SUFFIX = ".cmd"
#: Строка шага в stdout сервера: ``TAG<TAB>метка<TAB>текст``.
TAG = "@@STEP@@"
#: Текст строки шага: шаг начат (``demux`` начинает журнал шага заново).
BEGIN = "@@BEGIN@@"
#: Текст строки шага: шаг закончен с кодом, ``RC<код>``.
RC = "@@RC@@"
#: Недописанный файл команды старше этого — брошенный (``docker cp`` пишет его миллисекунды), сервер его убирает.
PARTIAL_GRACE_S = 10.0

_LABEL = re.compile(r"^[0-9A-Za-z_.-]{1,96}$")


def valid_label(label: str) -> bool:
    """Метка шага — имя файла журнала: буквы, цифры, ``_ . -``, без пути."""
    return bool(_LABEL.match(label)) and label not in {".", ".."}


@dataclass(frozen=True)
class Command:
    """Команда шага: метка (имя журнала) и аргументы ``building_step.py``."""

    label: str
    argv: tuple[str, ...]


def command_text(label: str, argv: list[str] | tuple[str, ...]) -> str:
    """Текст файла команды. Аргумент с переводом строки формат не передаёт — ``ValueError``."""
    if not valid_label(label):
        raise ValueError(f"метка шага {label!r}: нужны буквы, цифры, _ . -")
    if not argv:
        raise ValueError("у шага нет команды")
    if any("\n" in arg or "\r" in arg for arg in argv):
        raise ValueError("аргумент шага с переводом строки")
    return "\n".join([HEADER, label, *argv, END]) + "\n"


def parse_command(text: str, name: str | None = None) -> Command | None:
    """Команда из текста файла; ``None`` — файл ещё пишется или не команда.

    ``name`` — имя файла в очереди: метка в файле должна совпасть с ним, иначе журнал шага лёг бы не туда.
    """
    lines = text.split("\n")
    if lines and lines[-1] == "":
        lines.pop()
    if len(lines) < 4 or lines[0] != HEADER or lines[-1] != END:
        return None
    label, argv = lines[1], tuple(lines[2:-1])
    if not valid_label(label) or END in argv:
        return None
    if name is not None and name != label + SUFFIX:
        return None
    return Command(label, argv)


def pending(names: list[str]) -> list[str]:
    """Файлы команд из списка каталога очереди, по порядку меток."""
    return sorted(name for name in names if name.endswith(SUFFIX) and valid_label(name[: -len(SUFFIX)]))


def tag_line(label: str, text: str) -> str:
    """Строка шага для ``demux``."""
    return f"{TAG}\t{label}\t{text}"


class StepOutput(io.TextIOBase):
    """stdout сервера шагов: строки идущего шага — с меткой, вне шага — в никуда.

    Между шагами узел сервера крутится, и таймер ``route.Mon`` печатает TRACK/MAP пять раз в секунду. У процесса
    на шаг этих строк между шагами не было — их нет и здесь. Строки самого сервера идут через ``server()``.
    """

    def __init__(self, raw: io.TextIOBase) -> None:
        super().__init__()
        self._raw = raw
        self._partial = ""
        self.label: str | None = None

    def writable(self) -> bool:
        return True

    def write(self, text: str) -> int:
        if self.label is None:
            return len(text)
        self._partial += text
        *lines, self._partial = self._partial.split("\n")
        for line in lines:
            self._raw.write(tag_line(self.label, line) + "\n")
        return len(text)

    def flush(self) -> None:
        self._raw.flush()

    def server(self, line: str) -> None:
        """Строка сервера, не шага: в журнал сервера."""
        self._raw.write(line + "\n")
        self._raw.flush()

    def begin(self, label: str) -> None:
        if not valid_label(label):
            raise ValueError(f"метка шага {label!r}")
        self.label, self._partial = label, ""
        self._raw.write(tag_line(label, BEGIN) + "\n")
        self._raw.flush()

    def end(self, rc: int) -> None:
        if self.label is None:
            return
        if self._partial:
            self._raw.write(tag_line(self.label, self._partial) + "\n")
            self._partial = ""
        self._raw.write(tag_line(self.label, f"{RC}{int(rc)}") + "\n")
        self._raw.flush()
        self.label = None
