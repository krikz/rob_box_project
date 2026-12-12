#!/usr/bin/env python3
"""
Test script to validate monitoring configuration files.
Checks YAML syntax and required fields.
"""

import os
import re
import sys
import yaml
import json
from pathlib import Path


def test_yaml_file(filepath, required_keys=None):
    """Test if YAML file is valid and contains required keys."""
    print(f"Testing {filepath}...")
    
    try:
        with open(filepath, 'r') as f:
            data = yaml.safe_load(f)
        
        if data is None:
            print(f"  ❌ File is empty")
            return False
            
        if required_keys:
            for key in required_keys:
                if key not in data:
                    print(f"  ❌ Missing required key: {key}")
                    return False
        
        print(f"  ✓ Valid")
        return True
        
    except yaml.YAMLError as e:
        print(f"  ❌ YAML syntax error: {e}")
        return False
    except FileNotFoundError:
        print(f"  ❌ File not found")
        return False
    except Exception as e:
        print(f"  ❌ Error: {e}")
        return False


def test_json_file(filepath):
    """Test if JSON file is valid."""
    print(f"Testing {filepath}...")
    
    try:
        with open(filepath, 'r') as f:
            data = json.load(f)
        
        if data is None:
            print(f"  ❌ File is empty")
            return False
            
        print(f"  ✓ Valid")
        return True
        
    except json.JSONDecodeError as e:
        print(f"  ❌ JSON syntax error: {e}")
        return False
    except FileNotFoundError:
        print(f"  ❌ File not found")
        return False
    except Exception as e:
        print(f"  ❌ Error: {e}")
        return False


def test_otel_self_telemetry_prometheus_target_consistency(project_root):
    """Регресс-страховка issue #1730.

    Порт, на который otel-collector отдаёт self-metrics
    (service.telemetry.metrics.address), должен совпадать с target'ом
    job_name='otel-collector' в prometheus.yml. Иначе prometheus не будет
    scrape'ить self-telemetry → потеря health pipeline.

    Исторически дефолт otelcol v0.105 — :8888, но на Katana build-deepseek-proxy
    (LiteLLM) занимает его под свои метрики, что приводит к crash-loop otel-collector.
    Перенесли на :8889; этот тест закрепляет синхронность двух файлов.
    """
    cfg_path = project_root / "docker/monitoring/config/otel-collector.yaml"
    prom_path = project_root / "docker/monitoring/config/prometheus.yml"

    cfg = yaml.safe_load(cfg_path.read_text())
    prom = yaml.safe_load(prom_path.read_text())

    addr = cfg.get("service", {}).get("telemetry", {}).get("metrics", {}).get("address")
    assert addr, f"otel-collector.yaml: service.telemetry.metrics.address не задан ({cfg_path})"

    # '0.0.0.0:8889' → ('0.0.0.0', '8889')
    host, _, port = addr.rpartition(":")
    assert host and port, f"Некорректный telemetry address: {addr!r}"
    assert port.isdigit(), f"Порт не число: {port!r}"
    expected_target = f"localhost:{port}"

    actual_target = None
    for job in prom.get("scrape_configs", []):
        if job.get("job_name") == "otel-collector":
            for sc in job.get("static_configs", []):
                targets = sc.get("targets", [])
                if targets:
                    actual_target = targets[0]
                    break
        if actual_target:
            break

    assert actual_target, (
        f"prometheus.yml: job_name='otel-collector' не найден или пустой targets"
    )
    assert actual_target == expected_target, (
        f"Порт рассогласован: otel self-telemetry {addr!r} → {expected_target}, "
        f"но prometheus scrape-target = {actual_target!r}. "
        f"См. issue #1730."
    )
    print(f"  ✓ otel self-telemetry {addr} == prometheus target {actual_target}")


# Единственный источник правды «какой хост какие IP занимает» для scrape-целей (ADR-0159).
# Какой сервис на каком хосте — определяет compose-каталог docker/<host>/ (сервис объявлен
# в docker-compose.yaml именно этого каталога); тест сверяет с ним scrape-конфиг (#4285).
HOST_IPS = {
    "main-pi": {"10.1.1.10", "localhost"},
    "vision-pi": {"10.1.1.11"},
    "sound-pi": {"10.1.1.12", "10.1.1.22"},
}
HOST_COMPOSE_DIR = {"main-pi": "main", "vision-pi": "vision", "sound-pi": "sound"}


# --- Цели на роботе: два набора file_sd с одними метками (issue #4375) --------------------------------------
# Prometheus ходит на платы либо прямо (машина мониторинга в сети робота), либо через пробросы портов на
# роутере робота. Адреса лежат в docker/monitoring/config/targets/<набор>/robot.yml; набор выбирает
# переменная ROBOT_SCRAPE_PATH в docker-compose.yaml.
ROBOT_TARGET_SETS = ("direct", "port-forward")
ROBOT_ROUTER_NAME = "robot-router"
# Задания, на которые опираются правила, панели и ТАРС. Новое задание добавляют сюда и в оба набора.
ROBOT_JOBS = {
    "cadvisor-main", "cadvisor-vision", "cadvisor-sound", "voice-assistant", "telegram-bot", "supercollider",
}
# Порты роутера робота, которые уже заняты пробросами деплоя и zenoh (docs/runbooks/katana-address-move.md §9.1).
ROUTER_PORTS_TAKEN = {2220, 2221, 2222, 7447, 7448, 8000, 8001}


def load_robot_target_set(project_root, name):
    """Набор целей → список (адрес цели, метки). В группе ровно одна цель: у каждой цели своя метка instance."""
    path = project_root / "docker/monitoring/config/targets" / name / "robot.yml"
    groups = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert isinstance(groups, list) and groups, f"{path}: ожидался непустой список групп целей"
    rows = []
    for group in groups:
        targets = group.get("targets") or []
        labels = group.get("labels") or {}
        assert len(targets) == 1, (
            f"{path}: в группе {targets!r} должно быть ровно по одной цели — метка instance задаётся на цель")
        for required in ("job", "instance", "host"):
            assert labels.get(required), f"{path}: у цели {targets[0]!r} нет метки {required!r}"
        unknown = set(labels) - {"job", "instance", "host", "service"}
        assert not unknown, f"{path}: у цели {targets[0]!r} лишние метки {sorted(unknown)}"
        rows.append((targets[0], labels))
    return rows


def test_prometheus_robot_targets_come_from_file_sd(project_root):
    """Адреса плат не записаны в prometheus.yml: задание robot читает их из каталога целей (#4375)."""
    prom = yaml.safe_load(
        (project_root / "docker/monitoring/config/prometheus.yml").read_text(encoding="utf-8"))
    jobs = {job["job_name"]: job for job in prom.get("scrape_configs", [])}
    assert "robot" in jobs, "prometheus.yml: нет задания 'robot' с file_sd_configs"
    files = [f for sd in jobs["robot"].get("file_sd_configs", []) for f in sd.get("files", [])]
    assert files == ["/etc/prometheus/targets/*.yml"], (
        f"prometheus.yml: задание robot читает {files!r}, а каталог целей подключён в /etc/prometheus/targets")
    assert not jobs["robot"].get("static_configs"), "prometheus.yml: у задания robot не должно быть static_configs"
    for name, job in jobs.items():
        for sc in job.get("static_configs", []):
            for target in sc.get("targets", []):
                host = target.rsplit(":", 1)[0]
                assert host == "localhost", (
                    f"prometheus.yml: задание {name!r} называет адрес {target!r} числом. Цели на роботе "
                    f"записывают в docker/monitoring/config/targets/*/robot.yml, в оба набора.")

    compose = yaml.safe_load(
        (project_root / "docker/monitoring/docker-compose.yaml").read_text(encoding="utf-8"))
    service = compose["services"]["prometheus"]
    mount = "./config/targets/${ROBOT_SCRAPE_PATH:-direct}:/etc/prometheus/targets:ro"
    assert mount in service.get("volumes", []), (
        f"docker-compose.yaml: prometheus должен подключать каталог целей строкой {mount!r} "
        f"(по умолчанию — набор direct)")
    hosts = service.get("extra_hosts", [])
    assert any(str(entry).startswith(f"{ROBOT_ROUTER_NAME}:${{ROBOT_ROUTER_ADDRESS:-") for entry in hosts), (
        f"docker-compose.yaml: имени {ROBOT_ROUTER_NAME!r} нужен адрес из ROBOT_ROUTER_ADDRESS "
        f"(extra_hosts): {hosts!r}")
    for name in ROBOT_TARGET_SETS:
        assert (project_root / "docker/monitoring/config/targets" / name / "robot.yml").is_file(), (
            f"нет набора целей {name!r}")
    print("  ✓ цели робота читаются из каталога целей; набор по умолчанию — direct")


def test_robot_target_sets_have_same_labels(project_root):
    """Оба набора описывают одни цели: метки job/instance/host/service совпадают до последней.

    Если наборы разойдутся, после смены пути ряды метрик получат другие метки: панели покажут разрыв,
    правило с absent() сработает на живом контейнере, ТАРС скажет «лежит».
    """
    identity = {}
    for name in ROBOT_TARGET_SETS:
        rows = load_robot_target_set(project_root, name)
        keys = [tuple(sorted(labels.items())) for _, labels in rows]
        assert len(keys) == len(set(keys)), f"набор {name!r}: две цели с одинаковыми метками"
        instances = [labels["instance"] for _, labels in rows]
        assert len(instances) == len(set(instances)), f"набор {name!r}: метка instance повторяется"
        identity[name] = set(keys)
    direct, forward = (identity[name] for name in ROBOT_TARGET_SETS)
    assert direct == forward, (
        "наборы целей direct и port-forward описывают разные цели:\n"
        f"  только в direct: {sorted(direct - forward)}\n"
        f"  только в port-forward: {sorted(forward - direct)}")
    jobs = {dict(key)["job"] for key in direct}
    assert jobs == ROBOT_JOBS, (
        f"задания в наборах целей {sorted(jobs)} не совпадают с ожидаемыми {sorted(ROBOT_JOBS)}")

    rules = yaml.safe_load(
        (project_root / "docker/monitoring/config/prometheus_rules.yml").read_text(encoding="utf-8"))
    expressions = [rule.get("expr", "") for group in rules.get("groups", []) for rule in group.get("rules", [])]
    rule_jobs = set(re.findall(r'job="([^"]+)"', "\n".join(expressions)))
    assert rule_jobs and rule_jobs <= jobs, (
        f"prometheus_rules.yml ссылается на задания {sorted(rule_jobs - jobs)}, которых нет в наборах целей")
    print(f"  ✓ наборы direct и port-forward: {len(direct)} целей, метки совпадают; правила знают свои задания")


def test_robot_targets_addresses(project_root):
    """direct ходит по адресу из метки instance; port-forward — на роутер робота, каждый порт один раз."""
    for target, labels in load_robot_target_set(project_root, "direct"):
        assert target == labels["instance"], (
            f"набор direct: цель {target!r} и метка instance {labels['instance']!r} должны совпадать")

    ports = {}
    for target, labels in load_robot_target_set(project_root, "port-forward"):
        host, _, port = target.rpartition(":")
        assert host == ROBOT_ROUTER_NAME and port.isdigit(), (
            f"набор port-forward: цель {target!r} должна быть вида {ROBOT_ROUTER_NAME}:<порт>. Адрес роутера "
            f"числом здесь не пишут: его задаёт ROBOT_ROUTER_ADDRESS.")
        port = int(port)
        assert port not in ports, (
            f"набор port-forward: порт роутера {port} назначен дважды — {ports[port]!r} и {labels['instance']!r}")
        assert port not in ROUTER_PORTS_TAKEN, (
            f"набор port-forward: порт роутера {port} уже занят пробросом деплоя или zenoh "
            f"({sorted(ROUTER_PORTS_TAKEN)})")
        ports[port] = labels["instance"]
    print(f"  ✓ direct: адрес цели равен instance; port-forward: {len(ports)} портов роутера без повторов")


def test_prometheus_service_targets_match_host_layout(project_root):
    """Регресс #4285: цель сервиса скрейпится по адресу хоста, где сервис живёт.

    После ADR-0159 voice-assistant/telegram-bot/supercollider живут на Sound Pi, но живой
    Prometheus ходил на Vision (.11) → ТАРС говорил «лежат» про здоровые контейнеры.
    Плату цели называет метка instance (адрес в сети робота): она одна и та же в обоих наборах.
    """
    checked = 0
    for name in ROBOT_TARGET_SETS:
        for _, labels in load_robot_target_set(project_root, name):
            service, host = labels.get("service"), labels["host"]
            assert host in HOST_COMPOSE_DIR, f"набор {name!r}: неизвестный host={host!r} у {labels['instance']!r}"
            ip = labels["instance"].rsplit(":", 1)[0]
            assert ip in HOST_IPS[host], (
                f"набор {name!r}: instance {labels['instance']!r} не принадлежит host={host!r} "
                f"(адреса {sorted(HOST_IPS[host])}) — #4285")
            if not service:
                continue
            compose = yaml.safe_load((project_root / "docker" / HOST_COMPOSE_DIR[host]
                                      / "docker-compose.yaml").read_text(encoding="utf-8"))
            assert service in (compose.get("services") or {}), (
                f"набор {name!r}: service={service!r} не объявлен в "
                f"docker/{HOST_COMPOSE_DIR[host]}/docker-compose.yaml, но помечен host={host!r}")
            checked += 1
    assert checked, "не нашлось ни одной цели с метками service+host — тест ничего не проверил"
    print(f"  ✓ {checked} целей сервисов в двух наборах соответствуют раскладке по хостам")


def test_monitoring_agents_deployed_and_loki_host_real(project_root):
    """Issue #3300: cadvisor/promtail сидят в profile 'monitoring', а деплой
    делал `compose up` без профиля и `docker rm -f` всего проекта — агенты
    пропадали навсегда. Плюс LOKI_HOST=monitoring-machine не резолвится.
    """
    wf = (project_root / ".github/workflows/L-Deploy and Verify.yml").read_text(encoding="utf-8")
    n = wf.count("compose --profile monitoring up -d cadvisor promtail")
    assert n >= 3, (
        f"L-Deploy and Verify.yml: шаг поднятия агентов мониторинга найден {n} раз, "
        f"нужен на всех трёх Pi (Main + Vision + Sound, ADR-0159). См. issue #3300."
    )
    for pi in ("main", "vision", "sound"):
        env = (project_root / f"docker/{pi}/.env").read_text(encoding="utf-8")
        loki = [l.split("=", 1)[1].strip() for l in env.splitlines() if l.startswith("LOKI_HOST=")]
        assert loki and loki[0] != "monitoring-machine", (
            f"docker/{pi}/.env: LOKI_HOST={loki!r} — плейсхолдер не резолвится, "
            f"promtail не достучится до Loki. См. issue #3300."
        )
    print("  ✓ деплой поднимает profile monitoring; LOKI_HOST задан реальным адресом")


def main():
    """Run all monitoring configuration tests."""
    print("=" * 60)
    print("Monitoring Configuration Validation")
    print("=" * 60)
    print()
    
    # Скрипт лежит в scripts/testing/ → корень репозитория на 3 уровня выше.
    project_root = Path(__file__).parent.parent.parent
    results = []
    
    # Test Main Pi configurations
    print("Main Pi configurations:")
    print("-" * 60)
    
    results.append(test_yaml_file(
        project_root / "docker/main/config/monitoring/prometheus.yml",
        required_keys=["global", "scrape_configs"]
    ))
    
    results.append(test_yaml_file(
        project_root / "docker/main/config/monitoring/loki-config.yaml",
        required_keys=["server", "schema_config", "limits_config"]
    ))
    
    results.append(test_yaml_file(
        project_root / "docker/main/config/monitoring/promtail-config.yaml",
        required_keys=["server", "clients", "scrape_configs"]
    ))
    
    results.append(test_yaml_file(
        project_root / "docker/main/config/monitoring/grafana-datasources.yaml",
        required_keys=["apiVersion", "datasources"]
    ))

    # Актуальный стек мониторинга (docker/monitoring/) — Prometheus с alert rules
    # (ADR-0017, SL-2): prometheus.yml подключает rule_files, rules-файл содержит
    # алерты на падение zenoh-router (Main/Vision Pi).
    results.append(test_yaml_file(
        project_root / "docker/monitoring/config/prometheus.yml",
        required_keys=["global", "rule_files", "scrape_configs"]
    ))

    results.append(test_yaml_file(
        project_root / "docker/monitoring/config/prometheus_rules.yml",
        required_keys=["groups"]
    ))

    # Наборы целей робота (file_sd, issue #4375): прямой путь и путь через пробросы портов.
    for target_set in ROBOT_TARGET_SETS:
        results.append(test_yaml_file(
            project_root / "docker/monitoring/config/targets" / target_set / "robot.yml"
        ))

    print()
    
    # Test Vision Pi configurations
    print("Vision Pi configurations:")
    print("-" * 60)
    
    results.append(test_yaml_file(
        project_root / "docker/vision/config/monitoring/promtail-config.yaml",
        required_keys=["server", "clients", "scrape_configs"]
    ))
    
    print()
    
    # Test docker-compose files
    print("Docker Compose files:")
    print("-" * 60)
    
    results.append(test_yaml_file(
        project_root / "docker/main/docker-compose.yaml",
        required_keys=["services"]
    ))
    
    results.append(test_yaml_file(
        project_root / "docker/vision/docker-compose.yaml",
        required_keys=["services"]
    ))
    
    print()
    
    # Check if scripts exist and are executable
    print("Management scripts:")
    print("-" * 60)
    
    scripts = [
        "docker/main/scripts/enable_monitoring.sh",
        "docker/main/scripts/disable_monitoring.sh",
        "docker/vision/scripts/enable_monitoring.sh",
        "docker/vision/scripts/disable_monitoring.sh",
    ]
    
    for script in scripts:
        path = project_root / script
        if path.exists() and os.access(path, os.X_OK):
            print(f"  ✓ {script}")
            results.append(True)
        else:
            print(f"  ❌ {script} (missing or not executable)")
            results.append(False)

    print()
    print("Consistency checks:")
    print("-" * 60)

    # Issue #1730 — синхронизация otel-collector self-telemetry и prometheus target.
    try:
        test_otel_self_telemetry_prometheus_target_consistency(project_root)
        results.append(True)
    except AssertionError as e:
        print(f"  ❌ {e}")
        results.append(False)
    except Exception as e:
        print(f"  ❌ Unexpected error: {e}")
        results.append(False)

    for check in (
        test_prometheus_robot_targets_come_from_file_sd,
        test_robot_target_sets_have_same_labels,
        test_robot_targets_addresses,
        test_prometheus_service_targets_match_host_layout,
    ):
        try:
            check(project_root)
            results.append(True)
        except AssertionError as e:
            print(f"  ❌ {e}")
            results.append(False)

    try:
        test_monitoring_agents_deployed_and_loki_host_real(project_root)
        results.append(True)
    except AssertionError as e:
        print(f"  ❌ {e}")
        results.append(False)
    except Exception as e:
        print(f"  ❌ Unexpected error: {e}")
        results.append(False)

    print()
    print("=" * 60)
    
    # Summary
    passed = sum(results)
    total = len(results)
    
    print(f"Results: {passed}/{total} tests passed")
    
    if passed == total:
        print("✓ All tests passed!")
        return 0
    else:
        print(f"❌ {total - passed} test(s) failed")
        return 1


if __name__ == "__main__":
    sys.exit(main())
