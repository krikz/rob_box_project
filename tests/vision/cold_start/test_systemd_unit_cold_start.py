"""Regression tests for ``robbox-vision.service`` systemd unit (cold-start contract).

Issues #2610, #4533 — после ребута Vision Pi systemd-юнит
``robbox-vision.service`` ОБЯЗАН:

1. Поднять весь compose-стек с локального кэша (``--pull never``),
   даже если katana build-registry offline.
2. Не делать pre-pull: образы обновляет деплой, автозапуск не ждёт registry.
3. Не падать на ``docker compose ps`` post-action — там нужен
   ``-`` префикс, чтобы диагностический вывод не валил unit.
4. Повторять запуск при сбое (``Restart=on-failure`` + ``RestartSec``)
   без предела числа повторов (``StartLimitIntervalSec=0``, issue #5324).
5. Корректно завершаться (``ExecStop=docker compose down``) при
   ``systemctl stop`` или reboot.
6. Не отменяться, когда docker не поднялся с первого раза
   (``Wants=docker.service``, не ``Requires=``; issue #5324).

Эти тесты жёстко привязаны к heredoc-блоку ``<< SERVICEEOF`` внутри
``scripts/setup/setup_vision_pi.sh``. Если кто-то уберёт один из
этих ключей (например, вернёт ``--pull always`` или уберёт
``Restart=on-failure``) — тесты красные.

Refs:
    * issue #2610 — запуск стека на локальном кэше
    * issue #4533 — pre-pull задерживал холодный старт
    * PR #2635 — фикс юнита
    * ADR-0111 — ликвидация отдельного образа voice-resources (образа и его
      init-контейнера больше нет; Renardo-сэмплы кладёт на хост Ресурсный пак
      в /opt/rob_box/samples, см. docker/vision/scripts/resource_pack/)
"""
from __future__ import annotations

import re
import subprocess
import tempfile
from pathlib import Path

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "setup" / "setup_vision_pi.sh"


# --------------------------------------------------------------------------- #
# Извлечение heredoc-тела
# --------------------------------------------------------------------------- #


_HEREDOC_RE = re.compile(
    r"<<\s*SERVICEEOF\s*\n(?P<body>.*?)\nSERVICEEOF",
    re.DOTALL,
)


def _extract_unit_template() -> str:
    """Извлечь systemd-unit (как heredoc-тело) из setup_vision_pi.sh.

    Используется тот же подход, что и в
    ``tests/unit/scripts/test_setup_vision_pi_systemd_unit.py`` —
    фиксированный маркер ``SERVICEEOF``.
    """
    text = SCRIPT.read_text(encoding="utf-8")
    match = _HEREDOC_RE.search(text)
    assert match is not None, (
        f"could not find SERVICEEOF heredoc in {SCRIPT}; "
        "the systemd-unit block was renamed or removed"
    )
    return match.group("body")


def _materialize_unit(template: str, compose_dir: str = "/tmp/vision", user: str = "ros2") -> str:
    """Подставить ``$COMPOSE_DIR`` и ``$USER``, как это делает сам скрипт."""
    return template.replace("$COMPOSE_DIR", compose_dir).replace("$USER", user)


# --------------------------------------------------------------------------- #
# 1. ExecStart: --pull never — обязателен
# --------------------------------------------------------------------------- #


def test_exec_start_uses_pull_never() -> None:
    """``ExecStart`` обязан использовать ``--pull never``.

    Без этого флага compose v2 при ``up -d`` попытается pull'нуть
    образ из registry. Если registry offline — стек зависает на
    pull-attempt и systemd падает. См. PR #2635 acceptance #1.
    """
    body = _extract_unit_template()
    assert re.search(r"^ExecStart=.*--pull\s+never", body, re.MULTILINE), (
        "ExecStart должен запускать стек с --pull never, иначе при "
        "недоступном registry (katana 10.1.1.249:5000) systemd упадёт "
        "с exit 1 и контейнеры не поднимутся (issue #2610)."
    )


def test_exec_start_does_not_use_pull_always() -> None:
    """Анти-регрессия: ``ExecStart`` НЕ должен использовать ``--pull always``.

    ``--pull always`` форсит pull при каждом старте → cold-start
    после reboot обречён на failure при offline registry.
    """
    body = _extract_unit_template()
    match = re.search(r"^ExecStart=(.+)$", body, re.MULTILINE)
    assert match is not None, "ExecStart отсутствует"
    exec_start = match.group(1)
    assert "--pull always" not in exec_start, (
        f"ExecStart содержит --pull always — регрессия cold-start. "
        f"Текущее: {exec_start!r}"
    )


# --------------------------------------------------------------------------- #
# 2. ExecStartPre: нет pull из registry
# --------------------------------------------------------------------------- #


def test_exec_start_pre_does_not_pull_images() -> None:
    """Автозапуск не ждёт registry: образы обновляет деплой (issue #4533)."""
    body = _extract_unit_template()
    pre_commands = re.findall(r"^ExecStartPre=(.+)$", body, re.MULTILINE)
    assert not any("docker compose pull" in command for command in pre_commands), (
        "ExecStartPre не должен вызывать docker compose pull: при недоступном "
        f"registry это задерживает холодный старт. Текущие команды: {pre_commands!r}"
    )


def test_unit_start_timeout_covers_healthy_wait() -> None:
    """``compose up -d`` с ``condition: service_healthy`` не должен упереться в дефолт 90 с.

    vision-hailo и vision-face ждут healthy у zenoh-router (start_period 30 с,
    interval 5 с, retries 20 — до ~130 с только на healthcheck). Дефолт
    TimeoutStartSec=90 с убивает ExecStart, Type=oneshot с StartLimitBurst=5
    сжигает попытки и оставляет юнит failed — лицо не зажигается. Sound/Main
    уже держат TimeoutStartSec=900 (issue #4533).
    """
    body = _extract_unit_template()
    service = re.search(r"\[Service\](.*?)(?=\n\[)", body, re.DOTALL)
    assert service is not None, "нет секции [Service]"
    match = re.search(r"^TimeoutStartSec=(\d+)", service.group(1), re.MULTILINE)
    assert match is not None, (
        "TimeoutStartSec отсутствует: дефолт systemd 90 с короче ожидания "
        "service_healthy у zenoh-router (issue #4533)"
    )
    assert int(match.group(1)) >= 300, (
        f"TimeoutStartSec={match.group(1)} меньше 300 с — не покрывает "
        "ожидание service_healthy на холодном старте (issue #4533)"
    )


def test_unit_does_not_order_after_network_online_without_wants() -> None:
    """LED-лицо не стоит в очереди за network-online.target (issue #4533).

    ``After=network-online.target`` без ``Wants=`` не заказывает сеть и не
    держит docker.service. Юнит ждёт, пока цель отпустит чужой заказчик
    (cloud-init / NetworkManager-wait-online), хотя контейнерам лица сеть
    не нужна. Если сеть снова понадобится юниту — только вместе с ``Wants=``.
    """
    body = _extract_unit_template()
    unit_section = re.search(r"\[Unit\](.*?)(?=\n\[)", body, re.DOTALL)
    assert unit_section is not None, "нет секции [Unit]"
    unit_text = unit_section.group(1)
    after = re.search(r"^After=(.*)$", unit_text, re.MULTILINE)
    wants = re.search(r"^Wants=(.*)$", unit_text, re.MULTILINE)
    assert after is not None, "After= отсутствует"
    after_units = after.group(1).split()
    wants_units = wants.group(1).split() if wants else []
    assert "docker.service" in after_units, f"юнит должен идти после docker.service: {after_units!r}"
    assert "network-online.target" not in after_units or "network-online.target" in wants_units, (
        "After=network-online.target без Wants= не поднимает сеть и задерживает "
        f"LED до чужого wait-online (issue #4533). After={after_units!r} Wants={wants_units!r}"
    )


# --------------------------------------------------------------------------- #
# 3. ExecStartPost: docker compose ps (диагностика) с ignore-error
# --------------------------------------------------------------------------- #


def test_exec_start_post_logs_ps_for_diagnostics() -> None:
    """``ExecStartPost`` обязан логировать ``docker compose ps``.

    Это acceptance #4 карточки t_708c5c05 — без post-action невозможно
    увидеть, что именно не поднялось и почему (exit codes). С
    ``-`` префиксом exit≠0 от ps не валит unit (Type=oneshot).
    """
    body = _extract_unit_template()
    match = re.search(r"^ExecStartPost=(.+)$", body, re.MULTILINE)
    assert match is not None, (
        "ExecStartPost отсутствует — нет логирования итогов docker compose ps. "
        "Без этого непонятно, какие именно сервисы упали и почему."
    )
    post_cmd = match.group(1)
    assert "docker compose ps" in post_cmd, (
        f"ExecStartPost должен запускать docker compose ps. Текущее: {post_cmd!r}"
    )
    assert "--format" in post_cmd, (
        f"ExecStartPost должен использовать --format (json) для парсимого "
        f"лога. Текущее: {post_cmd!r}"
    )
    assert post_cmd.startswith("-"), (
        f"ExecStartPost должен начинаться с '-' (ignore-error), иначе exit≠0 "
        f"от docker compose ps уронит unit. Текущее: {post_cmd.lstrip('-')!r}"
    )


# --------------------------------------------------------------------------- #
# 4. Restart=on-failure + RestartSec + rate limit
# --------------------------------------------------------------------------- #


def test_restart_policy_present() -> None:
    """``Restart=on-failure`` + ``RestartSec=`` обязательны (issue #2610 root fix)."""
    body = _extract_unit_template()
    assert re.search(r"^Restart=on-failure$", body, re.MULTILINE), (
        "Restart=on-failure отсутствует. Без него Type=oneshot после "
        "первого фейла больше не рестартует (issue #2610)."
    )
    match = re.search(r"^RestartSec=(\d+)", body, re.MULTILINE)
    assert match is not None, "RestartSec= не задан — нет задержки между рестартами"
    sec = int(match.group(1))
    # 5-120s — разумный диапазон. Меньше 5s — слишком агрессивно
    # (compose pull retry storm); больше 120s — слишком долго ждать
    # recovery после сбоя.
    assert 5 <= sec <= 120, (
        f"RestartSec={sec} вне разумного диапазона [5, 120]. "
        f"Слишком часто — retry storm; слишком редко — долго ждать recovery."
    )


def test_start_limit_keys_in_unit_section_not_service() -> None:
    """``StartLimitIntervalSec`` — в ``[Unit]``, не в ``[Service]``.

    Справочная проверка против известной регрессии: если ключ положить
    в ``[Service]``, systemd молча игнорирует ("Unknown key name … in
    section Service, ignoring"), и действует предел по умолчанию
    (5 стартов за 10 с).
    """
    body = _extract_unit_template()
    unit_section = re.search(r"\[Unit\](.*?)(?=\n\[)", body, re.DOTALL)
    service_section = re.search(r"\[Service\](.*?)(?=\n\[)", body, re.DOTALL)
    assert unit_section is not None, "нет секции [Unit]"
    assert service_section is not None, "нет секции [Service]"

    unit_text = unit_section.group(1)
    service_text = service_section.group(1)

    assert re.search(r"^StartLimitIntervalSec=\d+", unit_text, re.MULTILINE), (
        "StartLimitIntervalSec= должен быть в [Unit] (не в [Service], "
        "иначе systemd молча игнорирует)"
    )
    # Анти-регрессия: убедимся, что их нет в [Service].
    assert "StartLimitIntervalSec" not in service_text, (
        "StartLimitIntervalSec найден в [Service] — это регрессия! "
        "Должен быть только в [Unit]."
    )
    assert "StartLimitBurst" not in service_text, (
        "StartLimitBurst найден в [Service] — это регрессия! "
        "Должен быть только в [Unit]."
    )


def test_retries_have_no_start_limit() -> None:
    """Повторы без предела: ``StartLimitIntervalSec=0`` (issue #5324).

    Раньше стоял предел 5 стартов за 600 с — защита от шторма повторов,
    когда юнит на каждом старте тянул 17 образов. Pull из юнита убран
    (#4533), неудачный ``compose up`` теперь кончается за секунды. Юнит,
    упёршийся в предел, оставлял Vision Pi без стека до ручного запуска:
    на медленной загрузке docker поднимается позже пяти попыток.
    Так же сделано в robbox-main.service и robbox-sound.service.
    """
    body = _extract_unit_template()
    interval = re.search(r"^StartLimitIntervalSec=(\d+)", body, re.MULTILINE)
    assert interval is not None, "StartLimitIntervalSec= не задан"
    assert interval.group(1) == "0", (
        f"StartLimitIntervalSec={interval.group(1)}: предел повторов оставит плату без стека"
    )
    assert not re.search(r"^StartLimitBurst=", body, re.MULTILINE), (
        "StartLimitBurst= при StartLimitIntervalSec=0 ничего не значит и вводит в заблуждение"
    )


def test_failed_docker_start_does_not_cancel_the_unit() -> None:
    """``Wants=docker.service``, не ``Requires=`` (issue #5324).

    Vision Pi 10.12.2026: containerd не уложился в 90 с, docker упал и
    через 9 с поднялся сам. С ``Requires=`` systemd отменил задание
    юнита («Dependency failed») и больше не пробовал: ``Restart=`` действует
    только на сбой самого юнита. Проверено в контейнере с systemd 255:
    с ``Wants=`` первая попытка падает, вторая поднимает стек.
    """
    body = _extract_unit_template()
    assert re.search(r"^After=(.* )?docker\.service( |$)", body, re.MULTILINE), "нет After=docker.service"
    assert re.search(r"^Wants=(.* )?docker\.service( |$)", body, re.MULTILINE), "нет Wants=docker.service"
    for hard in ("Requires", "BindsTo", "Requisite"):
        assert not re.search(rf"^{hard}=(.* )?docker\.service( |$)", body, re.MULTILINE), (
            f"{hard}=docker.service отменяет юнит при сбое docker"
        )


# --------------------------------------------------------------------------- #
# 5. ExecStop — корректное завершение при рестарте/reboot
# --------------------------------------------------------------------------- #


def test_exec_stop_present() -> None:
    """``ExecStop=`` обязателен — иначе при рестарте/reboot контейнеры не завершатся корректно."""
    body = _extract_unit_template()
    match = re.search(r"^ExecStop=(.+)$", body, re.MULTILINE)
    assert match is not None, (
        "ExecStop= отсутствует — при рестарте/reboot контейнеры не "
        "завершатся корректно, могут остаться зомби-сокеты / volume locks."
    )
    stop_cmd = match.group(1)
    assert "docker compose" in stop_cmd and "down" in stop_cmd, (
        f"ExecStop должен вызывать 'docker compose down'. Текущее: {stop_cmd!r}"
    )


# --------------------------------------------------------------------------- #
# 6. systemd-analyze verify (материализованный unit)
# --------------------------------------------------------------------------- #


@pytest.mark.skipif(
    subprocess.run(["which", "systemd-analyze"], capture_output=True).returncode != 0,
    reason="systemd-analyze не установлен (типично для CI без systemd)",
)
def test_materialized_unit_passes_systemd_analyze_verify() -> None:
    """``systemd-analyze verify`` должен пройти без ошибок на нашем unit-е.

    Если кто-то занесёт синтаксически неверный ключ или поставит
    ``StartLimit*`` в ``[Service]`` — verify это поймает.
    """
    template = _extract_unit_template()
    unit_text = _materialize_unit(template)

    with tempfile.NamedTemporaryFile(
        mode="w", suffix=".service", delete=False, encoding="utf-8"
    ) as f:
        f.write(unit_text)
        path = f.name

    try:
        result = subprocess.run(
            ["systemd-analyze", "verify", path],
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert result.returncode == 0, (
            f"systemd-analyze verify завершился с rc={result.returncode}.\n"
            f"STDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}"
        )
        # Анти-регрессия: убедимся, что systemd НЕ игнорировал наши ключи.
        # 'Unknown key name ... in section Service' — типичный симптом
        # регрессии StartLimit* в [Service].
        assert "Unknown key name" not in result.stderr or "robbox-vision" not in result.stderr, (
            f"systemd проигнорировал ключ в нашем unit-е:\n{result.stderr}"
        )
    finally:
        Path(path).unlink(missing_ok=True)


# --------------------------------------------------------------------------- #
# 7. shellcheck -S error на setup_vision_pi.sh
# --------------------------------------------------------------------------- #


@pytest.mark.skipif(
    subprocess.run(["which", "shellcheck"], capture_output=True).returncode != 0,
    reason="shellcheck не установлен",
)
def test_setup_vision_pi_sh_passes_shellcheck_error_level() -> None:
    """shellcheck -S error не должен находить ошибок в setup_vision_pi.sh."""
    result = subprocess.run(
        ["shellcheck", "-S", "error", str(SCRIPT)],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, (
        f"shellcheck нашёл ошибки в {SCRIPT}:\n"
        f"STDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}"
    )
