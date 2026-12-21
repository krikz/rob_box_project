"""Проба хода диалога (``docker/sound/compose.turn-trial.yaml``): закрыта от всего и собрана из штатного (#6302).

Проба поднимает узлы голоса, супервизор ТАРС, арбитр и бота Telegram так же, как их поднимает плата, и гонит через них
ход диалога с подставными облаками. Она полезна, только пока в ней стоит то же, что у робота: тома конфигов, стартовые
скрипты, окружение ROS. И она безопасна, только пока закрыта: у неё свой роутер и пространство имён, а ключи —
заглушки. Тест держит оба свойства:

* у контейнера голоса сети нет, остальные сидят в его сетевом пространстве; портов, устройств, ``privileged`` и
  сокета Docker нет; ключи и токен — заглушки, вписанные в файл, из окружения машины не читается ничего, кроме
  образов и двух каталогов;
* имена контейнеров и том — свои; деплой и аудит архитектуры файл не подбирают;
* тома конфигов, стартовые скрипты, окружение ROS и остановка — как у служб ``docker/sound/docker-compose.yaml``;
* план, подставные облака, сверка и ``run.sh`` говорят об одном: отметки, тул, человек Telegram, имена контейнеров;
* модель пробы и сверка следов работают, как описано: отказ в следах даёт отказ пробы.

Docker и ROS тестам не нужны.
"""

from __future__ import annotations

import ast
import importlib
import json
import re
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SOUND = REPO / "docker" / "sound"
TRIAL = SOUND / "compose.turn-trial.yaml"
LIVE = SOUND / "docker-compose.yaml"
SCRIPTS = SOUND / "scripts" / "turn_trial"
WAKE_WORDS = SOUND / "config" / "wake_words.yaml"

#: Служба пробы → служба платы, с которой она сверяется.
PAIRS = {
    "turn-voice": "voice-assistant",
    "turn-router": "zenoh-router",
    "turn-supervisor": "supervisor",
    "turn-arbiter": "avatar-arbiter",
    "turn-telegram": "telegram-bot",
}
#: Переменные, которые у пробы заданы иначе намеренно: свой робот, роутер на петле, ключи-заглушки, пробный TLS.
OWN_VALUES = {"ROBOT_ID", "ZENOH_LISTEN_IP", "ZENOH_CONNECT_ENDPOINTS", "SSL_CERT_FILE", "TELEGRAM_BOT_TOKEN",
              "TELEGRAM_ALLOWED_USERS", "DEEPSEEK_API_KEY", "MINIMAX_API_KEY", "MINIMAX_GROUP_ID", "YANDEX_API_KEY",
              "YANDEX_FOLDER_ID"}
SECRET_WORDS = ("KEY", "TOKEN", "SECRET", "PASSWORD")


def _load(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _services(path: Path) -> dict:
    return _load(path)["services"]


def _environment(service: dict) -> dict[str, str]:
    """Окружение службы словарём: у платы это список ``K=V``, у пробы — словарь."""
    environment = service.get("environment", {})
    if isinstance(environment, list):
        return dict(item.split("=", 1) for item in environment)
    return {key: str(value) for key, value in environment.items()}


def _constants(path: Path) -> dict[str, object]:
    """Константы верхнего уровня скрипта, без запуска и без ROS."""
    values: dict[str, object] = {}
    for node in ast.parse(path.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign):
            targets = node.targets
        elif isinstance(node, ast.AnnAssign):
            targets = [node.target]
        else:
            continue
        if len(targets) == 1 and isinstance(targets[0], ast.Name) and node.value is not None:
            try:
                values[targets[0].id] = ast.literal_eval(node.value)
            except ValueError:
                continue
    return values


@pytest.fixture(scope="module")
def modules():
    """Подставные облака и сверка как модули: оба — стандартная библиотека, ROS им не нужен."""
    sys.path.insert(0, str(SCRIPTS))
    try:
        yield importlib.import_module("fake_services"), importlib.import_module("check")
    finally:
        sys.path.remove(str(SCRIPTS))
        for name in ("fake_services", "check"):
            sys.modules.pop(name, None)


# ── закрытость ──────────────────────────────────────────────────────────────────────────────────────────────────────


def test_the_trial_has_no_network_and_no_hardware() -> None:
    services = _services(TRIAL)
    assert set(services) == set(PAIRS)
    assert services["turn-voice"]["network_mode"] == "none", "у контейнера голоса сети нет вовсе"
    for name, service in services.items():
        if name != "turn-voice":
            assert service["network_mode"] == "service:turn-voice", f"{name}: только сетевое пространство пробы"
        for key in ("privileged", "devices", "ports", "cap_add", "ipc", "pid", "env_file", "networks"):
            assert key not in service, f"{name}: {key} пробе не нужен"
        assert service["restart"] == "no", f"{name}: проба сама не перезапускается"
        for volume in service["volumes"]:
            assert "docker.sock" not in volume and not volume.startswith("/dev"), f"{name}: {volume}"


def test_the_trial_reads_only_images_and_two_directories_from_the_machine() -> None:
    text = TRIAL.read_text(encoding="utf-8")
    code = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))
    variables = set(re.findall(r"\$\{([A-Z_]+)", code))
    assert variables == {"TURN_TRIAL_VOICE_IMAGE", "TURN_TRIAL_ROUTER_IMAGE", "TURN_TRIAL_SUPERVISOR_IMAGE",
                         "TURN_TRIAL_TELEGRAM_IMAGE", "TURN_TRIAL_MODELS", "TURN_TRIAL_OUT"}
    for name, service in _services(TRIAL).items():
        for volume in service["volumes"]:
            source = volume.split(":", 1)[0]
            from_branch_or_trial = source.startswith(("./", "../", "${TURN_TRIAL_MODELS", "${TURN_TRIAL_OUT"))
            assert from_branch_or_trial or source == "turn-data", f"{name}: том {volume} — не из ветки и не из пробы"
        if name != "turn-voice" and any(v.startswith("${TURN_TRIAL_OUT") for v in service["volumes"]):
            out = next(v for v in service["volumes"] if v.startswith("${TURN_TRIAL_OUT"))
            assert out.endswith(":/out:ro"), f"{name}: следы пробы соседям только на чтение"


def test_keys_and_token_are_stubs_written_in_the_file() -> None:
    for name, service in _services(TRIAL).items():
        for key, value in _environment(service).items():
            if any(word in key for word in SECRET_WORDS) and not key.endswith("_FILE"):
                assert "turn-trial" in value and "not-a-" in value, f"{name}: {key} должен быть заглушкой пробы"
                assert "$" not in value, f"{name}: {key} не читается из окружения машины"


def test_names_and_volume_are_not_the_live_ones() -> None:
    trial = _services(TRIAL)
    live_names = {service["container_name"] for service in _services(LIVE).values()}
    names = {service["container_name"] for service in trial.values()}
    assert not names & live_names
    assert all(name.startswith("turn-trial-") for name in names), names
    assert _load(TRIAL)["name"] == "turn-trial"
    assert list(_load(TRIAL)["volumes"]) == ["turn-data"]
    for name, service in trial.items():
        data = [volume for volume in service["volumes"] if volume.endswith(":/data")]
        assert data in ([], ["turn-data:/data"]), f"{name}: /data пробы — свой том, а не каталог робота"


def test_deploy_and_architecture_audit_do_not_pick_the_file_up() -> None:
    assert TRIAL.name not in {path.name for path in SOUND.glob("docker-compose*.y*ml")}


def test_cloud_names_lead_to_the_fake_clouds(modules) -> None:
    hosts = _constants(SCRIPTS / "orchestrate.py")["CLOUD_HOSTS"]
    assert _services(TRIAL)["turn-voice"]["extra_hosts"] == [f"{host}:127.0.0.1" for host in hosts]
    assert {"api.deepseek.com", "api.telegram.org"} <= set(hosts)  # имена из списка, не разбор URL (CodeQL #123/#124)


# ── то же, что у платы ──────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("trial_name, live_name", sorted(PAIRS.items()))
def test_config_and_script_volumes_are_the_board_ones(trial_name: str, live_name: str) -> None:
    trial, live = _services(TRIAL)[trial_name], _services(LIVE)[live_name]
    branch_mounts = [volume for volume in live["volumes"]
                     if volume.startswith(("./config", "../common/", "./scripts/")) and "asound" not in volume]
    assert branch_mounts, live_name
    for volume in branch_mounts:
        assert volume in trial["volumes"], f"{trial_name}: нет тома платы {volume}"


@pytest.mark.parametrize("trial_name, live_name", sorted(PAIRS.items()))
def test_ros_environment_is_the_board_one(trial_name: str, live_name: str) -> None:
    trial, live = _environment(_services(TRIAL)[trial_name]), _environment(_services(LIVE)[live_name])
    shared = {key for key in trial if key in live and key not in OWN_VALUES and "$" not in live[key]}
    if trial_name != "turn-router":
        assert {"RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "ZENOH_SESSION_CONFIG_URI"} <= shared
    for key in sorted(shared):
        assert trial[key] == live[key], f"{trial_name}: {key}={trial[key]!r}, у платы {live[key]!r}"
    missing = {key for key in live if key not in trial and "$" not in live[key]}
    assert not missing, f"{trial_name}: у платы заданы, у пробы нет: {sorted(missing)}"


def test_services_start_by_the_board_scripts() -> None:
    trial, live = _services(TRIAL), _services(LIVE)
    for trial_name in ("turn-supervisor", "turn-arbiter", "turn-telegram"):
        board_start = " ".join(live[PAIRS[trial_name]]["command"])
        script = trial[trial_name]["command"][0]
        assert script.endswith(f"exec {board_start}"), f"{trial_name}: штатный вход платы — {board_start}"
        assert "/out/marks/ready" in script, f"{trial_name}: старт после подставных облаков"
    assert trial["turn-router"]["entrypoint"] == live["zenoh-router"]["entrypoint"]
    voice_entry = _constants(SCRIPTS / "orchestrate.py")["VOICE_ENTRY"]
    assert voice_entry == live["voice-assistant"]["command"], "голос в пробе стартует штатным входом платы"


def test_side_containers_stop_the_way_the_board_stops_them() -> None:
    trial, live = _services(TRIAL), _services(LIVE)
    for trial_name in ("turn-supervisor", "turn-arbiter", "turn-telegram"):
        board = live[PAIRS[trial_name]]
        assert trial[trial_name]["init"] is True and board["init"] is True
        assert trial[trial_name]["stop_signal"] == board["stop_signal"] == "SIGINT"
        assert _environment(trial[trial_name])["TINI_KILL_PROCESS_GROUP"] == "1"
        assert trial[trial_name]["mem_limit"] == board["mem_limit"], f"{trial_name}: предел памяти как у платы"


# ── план, облака, сверка и run.sh говорят об одном ──────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("plan_name", ["plan.json", "plan.voice.json"])
def test_plans_speak_the_language_of_the_fake_clouds(modules, plan_name: str) -> None:
    fake, _ = modules
    plan = json.loads((SCRIPTS / plan_name).read_text(encoding="utf-8"))
    wake_words = _load(WAKE_WORDS)["personality"]
    assert [step["at_s"] for step in plan["steps"]] == sorted(step["at_s"] for step in plan["steps"])
    for step in plan["steps"]:
        text = step.get("say") or step.get("tars") or ""
        if "say" in step:
            assert any(word in text.lower() for word in wake_words), f"реплика без вейка не адресована роботу: {text}"
        if "tool" in step:
            assert step["tool"] == fake.TOOL_NAME and fake.TOOL_MARK in text.lower()
        else:
            assert fake.TOOL_MARK not in text.lower()
        if "mark" in step:
            assert step["mark"] == fake.TELEGRAM_GO_MARK
    assert any("say" in step for step in plan["steps"])


def test_telegram_person_and_side_containers_match(modules) -> None:
    fake, _ = modules
    trial = _services(TRIAL)
    assert _environment(trial["turn-telegram"])["TELEGRAM_ALLOWED_USERS"] == str(fake.TELEGRAM_USER_ID)
    run_sh = (SCRIPTS / "run.sh").read_text(encoding="utf-8")
    sides = re.search(r"^SIDES=\(([^)]*)\)", run_sh, flags=re.M).group(1).split()
    assert sorted(sides) == sorted(service["container_name"] for service in trial.values() if "profiles" in service)
    driver = _constants(SCRIPTS / "turn_driver.py")
    assert driver["DIALOG_NODE"] == "dialog_node" and driver["UTTERANCE_TOPIC"] == "/voice/stt/utterance"


# ── модель пробы ────────────────────────────────────────────────────────────────────────────────────────────────────


def _chat(text: str, tools=("command", "get_current_time")) -> dict:
    messages = [{"role": "system", "content": "…"}, {"role": "user", "content": text}]
    return {"model": "deepseek-flash", "messages": messages,
            "tools": [{"type": "function", "function": {"name": name}} for name in tools]}


def test_the_trial_model_speaks_and_calls_the_tool_once(modules) -> None:
    fake, _ = modules
    state = {"awaiting_tool_result": False}
    assert fake.decide(_chat("привет"), state) == ("command", {"speech": fake.REPLY_SPEECH})
    assert fake.decide(_chat("Который час?"), state) == ("command", {"actions": [{"tool": fake.TOOL_NAME, "args": {}}]})
    assert fake.decide(_chat("Который час?"), state) == ("command", {"speech": fake.AFTER_TOOL_SPEECH})
    assert state == {"awaiting_tool_result": False}
    assert fake.decide(_chat("привет", tools=()), state) == ("text", fake.PLAIN_TEXT)


def test_the_trial_model_answers_in_the_openai_shape(modules) -> None:
    fake, _ = modules
    whole, stream = fake.completion({"model": "deepseek-flash"}, 7, "command", {"speech": "да"})
    call = whole["choices"][0]["message"]["tool_calls"][0]
    assert call["function"] == {"name": "command", "arguments": '{"speech": "да"}'}
    assert whole["choices"][0]["finish_reason"] == "tool_calls"
    pieces = "".join(delta["function"].get("arguments", "") for chunk in stream for choice in chunk["choices"]
                     for delta in choice["delta"].get("tool_calls", []))
    assert json.loads(pieces) == {"speech": "да"} and stream[-1]["usage"]["total_tokens"] > 0


def test_telegram_messages_wait_for_the_mark_and_for_the_offset(modules) -> None:
    fake, _ = modules
    first = fake.TELEGRAM_FIRST_UPDATE_ID
    assert fake.telegram_updates(0, since_go_s=-1.0) == []
    assert [update["update_id"] for update in fake.telegram_updates(0, since_go_s=0.0)] == [first]
    later = fake.telegram_updates(first + 1, since_go_s=fake.TELEGRAM_SECOND_AFTER_S)
    assert [update["message"]["text"] for update in later] == [fake.TELEGRAM_TEXTS[1]]
    assert fake.telegram_updates(first + 2, since_go_s=1000.0) == []
    sent = fake.telegram_result("sendMessage", {"chat_id": "4242", "text": "ответ"}, 0.0, 101)
    assert (sent["message_id"], sent["chat"]["id"], sent["text"]) == (101, 4242, "ответ")
    assert fake.telegram_result("setMessageReaction", {}, 0.0, 102) is True


# ── сверка следов ───────────────────────────────────────────────────────────────────────────────────────────────────

LAUNCH_LOG = "\n".join(
    [f"[INFO] [{node}-{i}]: process started with pid [{100 + i}]"
     for i, node in enumerate(("audio_node", "dialog_node", "tts_node", "stt_node", "mcp_server"), 1)]
    + [f"[INFO] [{node}-{i}]: process has finished cleanly [pid {100 + i}]"
       for i, node in enumerate(("audio_node", "dialog_node", "tts_node", "stt_node", "mcp_server"), 1)])


def _event(topic: str, data: dict) -> dict:
    return {"t": 1.0, "wall": "00:00:01.000", "topic": topic, "type": "", "data": data}


def _string(payload: dict) -> dict:
    return {"data": json.dumps(payload, ensure_ascii=False)}


def _good_traces(check, fake):
    """Следы пробы, где всё дошло: два хода голосом (второй с тулом), две команды ТАРС, два сообщения Telegram."""
    plan = json.loads((SCRIPTS / "plan.json").read_text(encoding="utf-8"))
    speeches = [("s1", "Привет!"), ("s2", "Время узнал."), ("s3", "Привет, оператор."), ("s4", "Время узнал.")]
    events = [_event("driver", {"event": "dialog_ready"})]
    for _ in range(2):
        events.append(_event("/dialog/turn_event", {"agent": "personality", "stage": "done", "status": "finished"}))
    for speech_id, text in speeches:
        events.append(_event("/voice/speech/request", {"speech_id": speech_id, "text": text, "commit": True}))
        events.append(_event("/voice/speech/event", {"speech_id": speech_id, "kind": check.KIND_FINISHED}))
    for request_id in ("r1", "r2", "r3"):
        events.append(_event("/mcp/execute", _string({"tool_name": fake.TOOL_NAME, "request_id": request_id})))
        events.append(_event("/mcp/result", _string({"request_id": request_id, "result": {"success": True}})))
    events.append(_event("/avatar/command_result", _string({"ok": True, "tool_calls": []})))
    events.append(_event("/avatar/command_result",
                         _string({"ok": True, "tool_calls": [{"name": fake.TOOL_NAME, "status": "done"}]})))
    events.append(_event("/avatar/tts/audio", {"audio": "first message"}))
    updates = fake.telegram_updates(0, since_go_s=1000.0)
    clouds = [{"service": "telegram", "path": "/bot/getUpdates", "fields": {}, "result": updates},
              {"service": "telegram", "path": "/bot/sendMessage", "fields": {"text": "<i>• Думаю…</i>"},
               "result": None},
              {"service": "telegram", "path": "/bot/sendRichMessage", "fields": {}, "result": None},
              {"service": "telegram", "path": "/bot/sendRichMessage", "fields": {}, "result": None}]
    sides = {name: {"exit_code": 0, "oom": False, "stop_s": 1}
             for name in ("turn-trial-supervisor", "turn-trial-telegram")}
    return check.Traces(plan=plan, voice_log=LAUNCH_LOG, events=events, clouds=clouds,
                        summary={"steps": [{"step": "voice_stopped", "rc": 0, "seconds": 2.5}]}, sides=sides,
                        side_logs={name: "" for name in sides})


def _failed(check, traces) -> list[str]:
    return [item.name for item in check.verdict(traces) if not item.ok]


def test_traces_of_a_full_turn_pass(modules) -> None:
    fake, check = modules
    assert _failed(check, _good_traces(check, fake)) == []


def test_a_speech_that_never_finished_fails_the_trial(modules) -> None:
    """Дефект #6450 в следах: реплика синтезирована, но до ``finished`` не дошла."""
    fake, check = modules
    traces = _good_traces(check, fake)
    stuck = [event for event in traces.events
             if not (event["topic"] == "/voice/speech/event" and event["data"]["speech_id"] == "s2")]
    unspoken = ["реплики робота прозвучали до конца"]
    assert _failed(check, check.Traces(**{**traces.__dict__, "events": stuck})) == unspoken
    rejected = [*stuck, _event("/voice/speech/event", {"speech_id": "s2", "kind": check.KIND_REJECTED})]
    assert _failed(check, check.Traces(**{**traces.__dict__, "events": rejected})) == unspoken


def test_a_tool_call_without_an_answer_fails_the_trial(modules) -> None:
    fake, check = modules
    traces = _good_traces(check, fake)
    events = [event for event in traces.events
              if event["topic"] != "/mcp/result" or '"r2"' not in event["data"]["data"]]
    assert _failed(check, check.Traces(**{**traces.__dict__, "events": events})) == ["вызовы тулов получили ответ"]


def test_a_restarted_or_crashed_node_and_a_traceback_fail_the_trial(modules) -> None:
    fake, check = modules
    traces = _good_traces(check, fake)
    log = LAUNCH_LOG.replace("[INFO] [tts_node-3]: process has finished cleanly [pid 103]",
                             "[ERROR] [tts_node-3]: process has died [pid 103, exit code 1, cmd 'tts_node']")
    log += "\n[INFO] [stt_node-4]: process started with pid [204]\n[stt_node-4] Traceback (most recent call last):"
    failed = _failed(check, check.Traces(**{**traces.__dict__, "voice_log": log}))
    assert failed == ["узлы голоса стартовали по одному разу", "узлы голоса не падали и остановились",
                      "трасс Python нет"]


def test_a_node_finished_by_sigterm_is_a_note_not_a_failure(modules) -> None:
    """Launch добил узел SIGTERM через пять секунд после SIGINT: на занятой машине так выходит и здоровый узел."""
    fake, check = modules
    traces = _good_traces(check, fake)
    log = LAUNCH_LOG.replace("[INFO] [mcp_server-5]: process has finished cleanly [pid 105]",
                             "[ERROR] [mcp_server-5]: process has died [pid 105, exit code -15, cmd 'mcp_server']")
    checks = check.verdict(check.Traces(**{**traces.__dict__, "voice_log": log}))
    notes = [item for item in checks if item.note]
    assert [item.name for item in notes] == ["узлы, добитые SIGTERM через 5 с после SIGINT"]
    assert "mcp_server" in notes[0].detail and all(item.ok for item in checks)


def test_a_node_that_never_stopped_fails_the_trial(modules) -> None:
    fake, check = modules
    traces = _good_traces(check, fake)
    log = LAUNCH_LOG.replace("[INFO] [tts_node-3]: process has finished cleanly [pid 103]\n", "")
    stopped = check.Traces(**{**traces.__dict__, "voice_log": log})
    assert _failed(check, stopped) == ["узлы голоса не падали и остановились"]


def test_silent_tars_dead_bot_and_bad_exit_codes_fail_the_trial(modules) -> None:
    fake, check = modules
    traces = _good_traces(check, fake)
    events = [event for event in traces.events if not event["topic"].startswith("/avatar/")]
    sides = {**traces.sides, "turn-trial-telegram": {"exit_code": 137, "oom": True, "stop_s": 30}}
    broken = check.Traces(**{**traces.__dict__, "events": events, "clouds": traces.clouds[:2], "sides": sides,
                             "summary": {"steps": [{"step": "voice_stopped", "rc": "killed", "seconds": 60}]}})
    assert not any(item.note for item in check.verdict(broken))
    assert _failed(check, broken) == [
        "ТАРС ответил на команды оператора", "ответ ТАРС ушёл звуком в шлем", "бот Telegram забрал сообщения и ответил",
        "штатный вход голоса вышел с кодом 0", "соседние контейнеры остановились с кодом 0"]


def test_voice_only_plan_skips_tars_and_telegram_checks(modules) -> None:
    fake, check = modules
    traces = _good_traces(check, fake)
    plan = json.loads((SCRIPTS / "plan.voice.json").read_text(encoding="utf-8"))
    events = [event for event in traces.events if not event["topic"].startswith("/avatar/")]
    voice_only = check.Traces(**{**traces.__dict__, "plan": plan, "events": events, "clouds": [], "sides": {},
                                 "side_logs": {}})
    names = [item.name for item in check.verdict(voice_only)]
    assert not any("ТАРС" in name or "Telegram" in name or "соседние" in name for name in names)
    assert _failed(check, voice_only) == []


def test_check_reads_a_directory_and_says_when_the_dialog_never_came_up(modules, tmp_path, capsys) -> None:
    _, check = modules
    assert check.main(["check.py", str(tmp_path)]) == 2
    assert "диалог не поднялся" in capsys.readouterr().out
