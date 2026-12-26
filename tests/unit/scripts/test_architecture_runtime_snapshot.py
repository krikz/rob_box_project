"""Tests for tools/architecture_runtime_snapshot.py.

Run 36422274238 stored every endpoint with the namespace of the *previous*
endpoint: ``ros2 topic info --verbose`` prints ``Node name:`` before
``Node namespace:``, and the old parser closed the endpoint on ``Node name:``.
288 of 581 endpoints in runtime-main.json had a wrong namespace.

The fixture is the real ``/scan`` output from that run.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
TOOL = REPO / "tools" / "architecture_runtime_snapshot.py"
FIXTURE = Path(__file__).parent / "fixtures" / "ros2_topic_info_verbose_scan.txt"

spec = importlib.util.spec_from_file_location("architecture_runtime_snapshot", TOOL)
snapshot = importlib.util.module_from_spec(spec)
sys.modules["architecture_runtime_snapshot"] = snapshot
spec.loader.exec_module(snapshot)


def test_namespace_belongs_to_its_own_endpoint():
    publishers, subscribers = snapshot.parse_topic_info(FIXTURE.read_text(encoding="utf-8"))

    assert [(e["namespace"], e["node"]) for e in publishers] == [("/", "lslidar_driver_node")]
    assert [(e["namespace"], e["node"]) for e in subscribers] == [
        ("/global_costmap", "global_costmap"),
        ("/local_costmap", "local_costmap"),
        ("/", "quest_node"),
        ("/rtabmap", "rtabmap"),
        ("/rtabmap", "icp_odometry"),
    ]


def test_type_and_qos_are_kept_per_endpoint():
    publishers, subscribers = snapshot.parse_topic_info(FIXTURE.read_text(encoding="utf-8"))

    assert publishers[0] == {
        "node": "lslidar_driver_node",
        "namespace": "/",
        "type": "sensor_msgs/msg/LaserScan",
        "endpoint_type": "PUBLISHER",
        "reliability": "RELIABLE",
        "durability": "VOLATILE",
    }
    assert [e["reliability"] for e in subscribers] == [
        "BEST_EFFORT",
        "BEST_EFFORT",
        "RELIABLE",
        "RELIABLE",
        "RELIABLE",
    ]
    assert {e["endpoint_type"] for e in subscribers} == {"SUBSCRIPTION"}


def test_empty_and_zero_count_output():
    assert snapshot.parse_topic_info("") == ([], [])
    raw = "Type: std_msgs/msg/String\n\nPublisher count: 0\n\nSubscription count: 0\n"
    assert snapshot.parse_topic_info(raw) == ([], [])


# --------------------------------------------------------------------------- batch mode
# One ssh + one docker exec for all topics (222 topics took ~5 min one ssh at a time).

ENV_ONLY = "for t in; do"


def fake_batch_output(blocks, env=None):
    out = "".join(f"=====ENV {k}={v}=====\n" for k, v in (env or {}).items())
    for topic, (raw, rc) in blocks.items():
        out += f"=====TOPIC {topic}=====\n{raw}=====RC {rc}=====\n"
    return out


class FakeRunner:
    """Replays canned results and records every call instead of running ssh."""

    def __init__(self, batch_stdout, batch_rc=0, single=None, env_only_stdout=""):
        self.batch_stdout = batch_stdout
        self.batch_rc = batch_rc
        self.single = single or {}
        self.env_only_stdout = env_only_stdout
        self.calls = []

    def __call__(self, args, timeout=30, **kwargs):
        self.calls.append(args)
        if args[:2] == ["bash", "-c"]:
            if ENV_ONLY in args[2]:
                return {"returncode": 0, "stdout": self.env_only_stdout, "stderr": ""}
            return {"returncode": self.batch_rc, "stdout": self.batch_stdout, "stderr": "boom" if self.batch_rc else ""}
        if args[:3] == ["ros2", "topic", "info"]:
            return {"returncode": 0, "stdout": self.single[args[3]], "stderr": ""}
        lists = {"node": "/a\n", "topic": "/scan\n/x\n", "service": "", "action": "", "daemon": ""}
        return {"returncode": 0, "stdout": lists[args[1]], "stderr": ""}


def test_split_batch_keeps_raw_bytes_and_env():
    scan = FIXTURE.read_text(encoding="utf-8")
    empty = "Type: std_msgs/msg/String\n\nPublisher count: 0\n\nSubscription count: 0\n\n"
    stdout = fake_batch_output(
        {"/scan": (scan, 0), "/x": (empty, 0)},
        {"ROS_DOMAIN_ID": "0", "RMW_IMPLEMENTATION": "rmw_zenoh_cpp"},
    )

    env, blocks = snapshot.split_batch(stdout)

    assert env == {"ROS_DOMAIN_ID": "0", "RMW_IMPLEMENTATION": "rmw_zenoh_cpp"}
    assert blocks["/scan"] == {"returncode": 0, "stdout": scan}
    assert blocks["/x"] == {"returncode": 0, "stdout": empty}
    assert snapshot.parse_topic_info(blocks["/scan"]["stdout"]) == snapshot.parse_topic_info(scan)


def test_split_batch_failed_empty_and_truncated_blocks():
    stdout = (
        "=====TOPIC /bad=====\n=====RC 1=====\n"
        "=====TOPIC /noeol=====\nType: x=====RC 0=====\n"
        "=====TOPIC /cut=====\nType: partial\n"
        "=====TOPIC /last=====\nType: y\n=====RC 0=====\n"
    )

    env, blocks = snapshot.split_batch(stdout)

    assert env == {}
    assert blocks["/bad"] == {"returncode": 1, "stdout": ""}
    assert blocks["/noeol"] == {"returncode": 0, "stdout": "Type: x"}
    assert "/cut" not in blocks
    assert blocks["/last"] == {"returncode": 0, "stdout": "Type: y\n"}


def test_batch_script_quotes_topics_and_reads_env_in_container():
    script = snapshot.batch_script(["/scan", "/we ird'topic"])

    assert "for t in /scan '/we ird'\"'\"'topic'; do" in script
    assert 'ros2 topic info "$t" --verbose' in script
    assert '"$ROS_DOMAIN_ID"' in script and '"$RMW_IMPLEMENTATION"' in script
    assert ENV_ONLY in snapshot.batch_script([])


def run_main(monkeypatch, tmp_path, runner, *extra):
    monkeypatch.setattr(snapshot, "remote_run", runner)
    monkeypatch.setattr(snapshot.time, "sleep", lambda _: None)
    monkeypatch.setenv("ROS_DOMAIN_ID", "99")  # the runner's env must not leak into the snapshot
    out = tmp_path / "runtime.json"
    argv = ["snapshot", "--output", str(out), "--remote-host", "pi", "--remote-container", "nav2", *extra]
    monkeypatch.setattr(sys, "argv", argv)
    snapshot.main()
    return json.loads(out.read_text(encoding="utf-8"))


def test_main_batch_mode_retries_only_failed_topics(monkeypatch, tmp_path):
    scan = FIXTURE.read_text(encoding="utf-8")
    runner = FakeRunner(
        fake_batch_output({"/scan": (scan, 0), "/x": ("", 1)}, {"ROS_DOMAIN_ID": "0"}),
        single={"/x": "Type: std_msgs/msg/String\n\nPublisher count: 0\n\nSubscription count: 0\n"},
    )

    data = run_main(monkeypatch, tmp_path, runner)

    assert data["ros_domain_id"] == "0"
    assert data["rmw_implementation"] is None
    assert data["topic_info"]["/scan"]["raw"] == scan
    assert data["topic_info"]["/scan"]["present"] is True
    assert data["topic_info"]["/x"]["present"] is True
    assert [c for c in runner.calls if c[:3] == ["ros2", "topic", "info"]] == [
        ["ros2", "topic", "info", "/x", "--verbose"]
    ]
    assert sum(c[:2] == ["bash", "-c"] for c in runner.calls) == 1


def test_main_batch_failure_falls_back_to_per_topic(monkeypatch, tmp_path):
    scan = FIXTURE.read_text(encoding="utf-8")
    runner = FakeRunner("", batch_rc=255, single={"/scan": scan, "/x": "Type: t\n"}, env_only_stdout="")

    data = run_main(monkeypatch, tmp_path, runner)

    assert data["ros_domain_id"] is None
    assert data["topic_info"]["/scan"]["raw"] == scan
    assert sorted(c[3] for c in runner.calls if c[:3] == ["ros2", "topic", "info"]) == ["/scan", "/x"]


def test_main_per_topic_flag_still_reads_env_from_container(monkeypatch, tmp_path):
    runner = FakeRunner(
        "", single={"/scan": "Type: a\n", "/x": "Type: b\n"}, env_only_stdout="=====ENV ROS_DOMAIN_ID=0=====\n"
    )

    data = run_main(monkeypatch, tmp_path, runner, "--per-topic")

    assert data["ros_domain_id"] == "0"
    assert data["topic_info"]["/x"]["raw"] == "Type: b\n"
    batch_calls = [c for c in runner.calls if c[:2] == ["bash", "-c"]]
    assert len(batch_calls) == 1 and ENV_ONLY in batch_calls[0][2]


# --------------------------------------------------------------------------- time budget
# The job limit is 15 min: a hung batch plus a full per-topic fallback must not blow it.


class ClockRunner:
    """Fake runner on a fake monotonic clock: the batch hangs until its timeout, each topic call costs 100 s."""

    def __init__(self, topics):
        self.now = 0.0
        self.topics = topics
        self.calls = []
        self.batch_timeouts = []

    def monotonic(self):
        return self.now

    def __call__(self, args, timeout=30, **kwargs):
        self.calls.append(args)
        if args[:2] == ["bash", "-c"]:
            if ENV_ONLY in args[2]:
                self.now += 1
                return {"returncode": 0, "stdout": "=====ENV ROS_DOMAIN_ID=0=====\n", "stderr": ""}
            self.batch_timeouts.append(timeout)
            self.now += timeout
            raise snapshot.subprocess.TimeoutExpired(args, timeout)
        if args[:3] == ["ros2", "topic", "info"]:
            self.now += 100
            return {"returncode": 0, "stdout": f"Type: t {args[3]}\n", "stderr": ""}
        topics = "".join(t + "\n" for t in self.topics)
        lists = {"node": "/a\n", "topic": topics, "service": "", "action": "", "daemon": ""}
        return {"returncode": 0, "stdout": lists[args[1]], "stderr": ""}


def inspected(runner):
    return [c[3] for c in runner.calls if c[:3] == ["ros2", "topic", "info"]]


def test_fallback_within_budget_inspects_everything(monkeypatch, tmp_path):
    runner = ClockRunner(["/t1", "/t2", "/t3", "/t4"])
    monkeypatch.setattr(snapshot.time, "monotonic", runner.monotonic)

    data = run_main(monkeypatch, tmp_path, runner, "--budget", "480")

    assert runner.batch_timeouts == [68]  # min(300, 60 + 2 s x 4 topics)
    assert inspected(runner) == ["/t1", "/t2", "/t3", "/t4"]  # 69 s + 4 x 100 s = 469 s < 480 s
    assert data["ros_domain_id"] == "0"
    assert not any(info.get("skipped") for info in data["topic_info"].values())


def test_budget_cuts_per_topic_fallback_after_batch_timeout(monkeypatch, tmp_path, capsys):
    runner = ClockRunner([f"/t{i}" for i in range(1, 11)])
    monkeypatch.setattr(snapshot.time, "monotonic", runner.monotonic)

    data = run_main(monkeypatch, tmp_path, runner, "--budget", "300")

    assert runner.batch_timeouts == [80]
    assert inspected(runner) == ["/t1", "/t2", "/t3"]  # clock 81 -> 181 -> 281 -> 381, then out of budget
    for topic in [f"/t{i}" for i in range(4, 11)]:
        assert data["topic_info"][topic] == {"present": False, "returncode": None, "skipped": "budget"}
    assert data["topic_info"]["/t1"]["present"] is True
    out = capsys.readouterr().out
    assert "::warning::" in out and "7 of 10 topics not inspected" in out
    assert json.loads(out.strip().splitlines()[-1])["skipped_topics"] == 7


def test_batch_timeout_is_capped_at_300s_and_default_budget_holds(monkeypatch, tmp_path):
    runner = ClockRunner([f"/t{i}" for i in range(222)])
    monkeypatch.setattr(snapshot.time, "monotonic", runner.monotonic)

    data = run_main(monkeypatch, tmp_path, runner)

    assert runner.batch_timeouts == [300]
    assert inspected(runner) == ["/t0", "/t1"]  # clock 301 -> 401 -> 501 > 480
    assert sum(info.get("skipped") == "budget" for info in data["topic_info"].values()) == 220
    assert runner.now == 501


# ── Команда на плате и ssh: 13.12.2026, аудит после переезда сборочной машины ────────────────────────────────────


def test_command_in_a_container_goes_through_the_tool_script_with_a_time_limit():
    """ros_tool.sh: режим client, срок по SIGINT. Срок на 5 с короче срока ssh: в контейнере ничего не остаётся."""
    assert snapshot.remote_command(["ros2", "node", "list"], "nav2", 30) == (
        "docker exec nav2 /ros_scripts/ros_tool.sh -t 25 ros2 node list"
    )
    batch = snapshot.remote_command(["bash", "-c", "for t in /a; do\n  ros2 topic info \"$t\" --verbose\ndone\n"], "nav2", 300)
    assert batch.startswith("docker exec nav2 /ros_scripts/ros_tool.sh -t 295 bash -c 'for t in /a; do")
    assert snapshot.remote_command(["ros2", "topic", "list"], "nav2", 3).split()[4:6] == ["-t", "1"], "срок не меньше секунды"
    assert "source /opt/ros" not in batch, "окружение ROS подключает сам ros_tool.sh"


def test_command_on_the_board_host_is_left_as_is():
    assert snapshot.remote_command(["hostname"], "", 30) == "hostname"


def test_ssh_calls_the_board_by_its_name_from_the_config_and_does_not_mark_packets():
    """После переезда плата видна через проброс порта: адрес и порт — в файле настроек ssh (#4375)."""
    argv = snapshot.ssh_command("ros2@robbox-main", "hostname", "/tmp/robbox_audit_ssh_config")

    assert argv[:3] == ["ssh", "-F", "/tmp/robbox_audit_ssh_config"]
    assert argv[-2:] == ["ros2@robbox-main", "hostname"]
    options = [argv[i + 1] for i, word in enumerate(argv) if word == "-o"]
    assert "IPQoS=none" in options and "ConnectTimeout=10" in options
    assert "-F" not in snapshot.ssh_command("ros2@10.1.1.10", "hostname"), "без файла настроек ключа -F нет"


def test_ssh_takes_only_the_given_key_and_never_asks_for_a_password(monkeypatch):
    """Вход на платы — ключом (#5400): пароль из окружения больше ничего не значит."""
    monkeypatch.setenv("SSHPASS", "secret")

    argv = snapshot.ssh_command("ros2@robbox-main", "hostname", "/tmp/config", "/tmp/key")

    assert argv[:7] == ["ssh", "-F", "/tmp/config", "-i", "/tmp/key", "-o", "IdentitiesOnly=yes"]
    assert "BatchMode=yes" in argv
    own_keys = snapshot.ssh_command("ros2@robbox-main", "hostname")
    assert own_keys[0] == "ssh" and "-i" not in own_keys, "без --ssh-key — ключи того, кто запустил"


class RecordingRunner(FakeRunner):
    """FakeRunner, который помнит и именованные параметры каждого вызова."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.kwargs = []

    def __call__(self, args, timeout=30, **kwargs):
        self.kwargs.append(kwargs)
        return super().__call__(args, timeout=timeout, **kwargs)


@pytest.mark.parametrize(
    ("option", "argument", "value"),
    [("--ssh-config", "ssh_config", "/tmp/robbox_audit_ssh_config"), ("--ssh-key", "ssh_key", "/tmp/robbox_audit_key")],
)
def test_ssh_options_reach_every_remote_call(monkeypatch, tmp_path, option, argument, value):
    scan = FIXTURE.read_text(encoding="utf-8")
    runner = RecordingRunner(fake_batch_output({"/scan": (scan, 0), "/x": (scan, 0)}))

    run_main(monkeypatch, tmp_path, runner, option, value)

    assert runner.kwargs and all(kwargs.get(argument) == value for kwargs in runner.kwargs)
    assert all(kwargs["host"] == "pi" and kwargs["container"] == "nav2" for kwargs in runner.kwargs)


def test_without_ssh_options_the_runner_is_called_as_before(monkeypatch, tmp_path):
    scan = FIXTURE.read_text(encoding="utf-8")
    runner = RecordingRunner(fake_batch_output({"/scan": (scan, 0), "/x": (scan, 0)}))

    run_main(monkeypatch, tmp_path, runner)

    assert all("ssh_config" not in kwargs and "ssh_key" not in kwargs for kwargs in runner.kwargs)


def test_ros2_daemon_is_stopped_before_the_first_call_and_after_the_last_one(monkeypatch, tmp_path):
    """Команды ros2 ходят через демон и запускают его: без остановки он остаётся в контейнере службы (#5516)."""
    scan = FIXTURE.read_text(encoding="utf-8")
    runner = FakeRunner(fake_batch_output({"/scan": (scan, 0), "/x": (scan, 0)}))

    run_main(monkeypatch, tmp_path, runner)

    stop = ["ros2", "daemon", "stop"]
    assert runner.calls[0] == stop and runner.calls[-1] == stop
    assert runner.calls.count(stop) == 2
    assert runner.calls[1] == ["ros2", "node", "list"]


class FailingRunner(FakeRunner):
    """Список узлов не читается: ssh отвечает кодом 255."""

    def __call__(self, args, timeout=30, **kwargs):
        if args[:3] == ["ros2", "node", "list"]:
            self.calls.append(args)
            return {"returncode": 255, "stdout": "", "stderr": "ssh: connect to host robbox-main port 2220: timed out"}
        return super().__call__(args, timeout=timeout, **kwargs)


def test_daemon_is_stopped_even_when_the_capture_fails(monkeypatch, tmp_path):
    runner = FailingRunner("")

    with pytest.raises(RuntimeError, match="ros2 node list failed after 3 attempts"):
        run_main(monkeypatch, tmp_path, runner)

    assert runner.calls[-1] == ["ros2", "daemon", "stop"]
    assert not (tmp_path / "runtime.json").exists()


class EmptyGraphRunner(FakeRunner):
    """Контейнер не видит граф: списки узлов и тем пусты, коды возврата нулевые."""

    def __call__(self, args, timeout=30, **kwargs):
        self.calls.append(args)
        return {"returncode": 0, "stdout": "", "stderr": ""}


def test_empty_graph_is_an_error_and_no_snapshot_is_written(monkeypatch, tmp_path):
    """Сломанный демон ros2 отвечает пустым списком и кодом 0: пустой снимок выглядел бы как «робот без узлов»."""
    runner = EmptyGraphRunner("")

    with pytest.raises(RuntimeError, match="does not see the ROS graph"):
        run_main(monkeypatch, tmp_path, runner)

    assert not (tmp_path / "runtime.json").exists()
    assert runner.calls[-1] == ["ros2", "daemon", "stop"]


def test_capture_on_the_runner_itself_leaves_its_daemon_alone(monkeypatch, tmp_path):
    """Без --remote-host команды идут на самой машине: её демон ros2 аудит не трогает."""
    calls = []

    def local(args, timeout=30):
        calls.append(args)
        lists = {"node": "/a\n", "topic": "/x\n", "service": "", "action": ""}
        if args[:3] == ["ros2", "topic", "info"]:
            return {"returncode": 0, "stdout": "Type: std_msgs/msg/String\n", "stderr": ""}
        return {"returncode": 0, "stdout": lists[args[1]], "stderr": ""}

    monkeypatch.setattr(snapshot, "local_run", local)
    out = tmp_path / "runtime.json"
    monkeypatch.setattr(sys, "argv", ["snapshot", "--output", str(out)])

    snapshot.main()

    assert ["ros2", "daemon", "stop"] not in calls
    assert json.loads(out.read_text(encoding="utf-8"))["captured_from"] == "local"
