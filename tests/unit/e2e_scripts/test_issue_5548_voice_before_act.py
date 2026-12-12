"""Issue #5548 -- после акта E2E возвращается голос, стоявший ДО акта, а не дефолт провайдера.

12.12.2026 владелец дважды за час остался без своего голоса: он выбрал роботу ``Russian_ReliableMan``, а прогон
``L: E2E Voice Test`` (сценарий «Химера на слух», run 48959991751; затем акты 8-9 марафона), в котором акт менял
голос, в конце ставил дефолт провайдера ``male-qn-qingse``:

    >>> 🎙️ TTS: акт менял голос — возвращён дефолт set_voice в обход LLM: provider=minimax voice=
    [set_voice] voice='male-qn-qingse' provider=minimax default=male-qn-qingse switched=False status=applied

Причина возврата к дефолту (#3248) -- «выбранный голос живёт в памяти mcp_server и снаружи не читается» -- исчезла:
выбор хранит tts_node (``VoiceOwner``) в файле ``voice_state_file``. Харнесс читает его до первого шага акта
(``remember_robot_tts_voice``) и возвращает прочитанное тем же подписанным ``set_voice`` (``restore_robot_tts_default``).

Вторая причина нашлась на живом прогоне 48974601581 (12.12, 12:33Z): акт голос не менял вовсе, но изоляция акта
сбрасывает сессию диалога, а сброс по ADR-0150 A10 возвращает роботу голос по умолчанию -- просьбой ``dialog_node``
владельцу голоса, без тула и без его строки в журнале:

    [dialog_node]: 🎭 [scene] голос возвращается: minimax:male-qn-qingse
    >>> 🎙️ TTS: за прогон голос/провайдер не меняли — робот не трогаем

Поэтому после акта сверяется сам файл выбора, а не только строки журнала.

Здесь настоящие функции харнесса идут против фейк-робота ``fake_robot_ssh.sh``: файл выбора голоса -- файл в
``$FAKE_ROBOT_STATE``, тул ``set_voice`` -- фейковый rclpy из ``ros_stubs`` (пишет файл, как владелец голоса),
``robot_ros`` -- настоящий (два уровня разбора оболочкой), код для контейнера исполняется настоящим python3.

Run:
    python3 -m pytest tests/unit/e2e_scripts/test_issue_5548_voice_before_act.py -v -o addopts=""
"""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

from tests.unit.e2e_scripts.test_e2e_voice_test_gate1 import robot_events, use_fake_robot
from tests.unit.e2e_scripts.test_issue_3857_run_step import extract_function

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPTS_DIR = REPO_ROOT / "scripts" / "ci" / "e2e"
E2E_SCRIPT = SCRIPTS_DIR / "e2e_voice_test.sh"
LIB = SCRIPTS_DIR / "e2e_voice_lib.sh"
FAKE = Path(__file__).resolve().parent / "fake_robot_ssh.sh"
TTS_NODE_YAML = REPO_ROOT / "docker" / "sound" / "config" / "voice_assistant" / "tts_node.yaml"

needs_bash = pytest.mark.skipif(shutil.which("bash") is None or shutil.which("python3") is None,
                                reason="нужны bash и python3")

OWNER = {"provider": "minimax", "requested": "надёжного мужчины", "applied": "Russian_ReliableMan"}
CAST_VOICE = "Chinese (Mandarin)_Gentle_Senior"  # голос каста марафона: пробелы и скобки в id


def act_sets_voice(provider: str, voice: str) -> str:
    """Акт сменил голос: tts_node записал выбор, mcp_server оставил строку вызова в журнале контейнера."""
    state = json.dumps({"provider": provider, "requested": voice, "applied": voice}, ensure_ascii=False)
    line = ("[mcp_server-10] [INFO] [1797069000.1] [mcp_server]: [set_voice] voice='%s' provider=%s "
            "default=x switched=True status=applied" % (voice, provider))
    return "\n".join([
        "cat > \"$FAKE_ROBOT_STATE/tts_voice_state.json\" <<'ACT_STATE'\n%s\nACT_STATE" % state,
        "cat >> \"$FAKE_ROBOT_LOG\" <<'ACT_LOG'\n%s\nACT_LOG" % line,
    ])


def run_harness(tmp_path: Path, body: str, *, voice_before: dict | None = OWNER, env: dict | None = None):
    """``body`` -- строки bash после загрузки библиотеки харнесса; робот -- фейк с состоянием в ``tmp_path/state``."""
    state = tmp_path / "state"
    state.mkdir()
    if voice_before is not None:
        (state / "tts_voice_state.json").write_text(json.dumps(voice_before, ensure_ascii=False), encoding="utf-8")
    robot_log = tmp_path / "voice_assistant.log"
    robot_log.write_text("[dialogue_node-4]   tools(61): add_music_material, set_voice, speak_text\n", encoding="utf-8")
    script = "\n".join([
        "set -u",
        'export FAKE_ROBOT_STATE="%s"' % state.as_posix(),
        'export FAKE_ROBOT_LOG="%s"' % robot_log.as_posix(),
        *("export %s='%s'" % kv for kv in (env or {}).items()),
        'ROBOT_SSH="bash %s"' % FAKE.as_posix(),
        'SCRIPT_DIR_E2E="%s"' % SCRIPTS_DIR.as_posix(),
        'log() { echo ">>> $*"; }',
        LIB.read_text(encoding="utf-8").replace("\r\n", "\n"),
        extract_function("robot_ros"),
        extract_function("reset_dialog_v2_session_for_act"),
        'E2E_RUN_BEFORE="2026-12-12T09:50:00Z"',
        body,
    ])
    proc = subprocess.run(["bash", "-s"], input=script.encode("utf-8"), capture_output=True, timeout=120)
    return proc.returncode, proc.stdout.decode("utf-8", "replace"), proc.stderr.decode("utf-8", "replace"), state


def tool_calls(state: Path) -> list[dict]:
    calls = state / "mcp_calls"
    return [json.loads(line) for line in calls.read_text(encoding="utf-8").splitlines()] if calls.exists() else []


def voice_now(state: Path) -> tuple[str, str] | None:
    """Выбор голоса на фейк-роботе после прогона -- то, чем tts_node заговорил бы после рестарта."""
    path = state / "tts_voice_state.json"
    if not path.exists():
        return None
    saved = json.loads(path.read_text(encoding="utf-8"))
    return saved["provider"], saved["applied"]


@needs_bash
def test_owner_voice_comes_back_after_act_that_changed_it(tmp_path):
    """Инцидент 12.12: до прогона Russian_ReliableMan, акт сказал «говори химерой» -- после акта снова Russian_ReliableMan."""
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        act_sets_voice("chimera", "chimera_male"),
        "restore_robot_tts_default",
    ]))
    assert rc == 0, (out, err)
    assert ">>> 🧪 голос до акта: minimax/Russian_ReliableMan" in out, out
    assert tool_calls(state) == [{"tool": "set_voice", "signed": True,
                                  "parameters": {"voice": "Russian_ReliableMan", "provider": "minimax"}}]
    assert voice_now(state) == ("minimax", "Russian_ReliableMan")
    assert "возвращён голос до акта (set_voice в обход LLM): provider=minimax voice=Russian_ReliableMan" in out, out
    assert "возвращён дефолт" not in out


@needs_bash
def test_session_reset_at_act_start_is_undone_after_act(tmp_path):
    """Run 48974601581: акт голос не менял, строк тула в журнале нет -- а голос владельца сбросила изоляция акта.
    Настоящая функция сброса сессии харнесса; фейк-робот на сброс ставит голос по умолчанию, как SceneDirector."""
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        "reset_dialog_v2_session_for_act",
        'echo "ПОСЛЕ_СБРОСА $(cat "$FAKE_ROBOT_STATE/tts_voice_state.json")"',
        "restore_robot_tts_default",
    ]))
    assert rc == 0, (out, err)
    assert 'ПОСЛЕ_СБРОСА {"provider": "minimax", "requested": "male-qn-qingse", "applied": "male-qn-qingse"}' in out, out
    assert tool_calls(state) == [{"tool": "set_voice", "signed": True,
                                  "parameters": {"voice": "Russian_ReliableMan", "provider": "minimax"}}]
    assert voice_now(state) == ("minimax", "Russian_ReliableMan")
    assert "после акта голос minimax/male-qn-qingse — возвращён голос до акта (set_voice в обход LLM)" in out, out
    assert "не меняли" not in out


@needs_bash
def test_owner_voice_survives_the_whole_harness_run(tmp_path, monkeypatch):
    """Харнесс целиком на фейк-роботе: изоляция акта сбрасывает сессию (голос -> по умолчанию), шаг падает на синтезе
    с подставным ключом, trap EXIT возвращает голос владельца."""
    monkeypatch.setenv("YANDEX_API_KEY", "fake-key-for-test")
    monkeypatch.setenv("E2E_PRESYNTH", "0")
    state = use_fake_robot(monkeypatch, tmp_path)
    state.mkdir(parents=True, exist_ok=True)
    (state / "tts_voice_state.json").write_text(json.dumps(OWNER, ensure_ascii=False), encoding="utf-8")
    scenario = tmp_path / "scenario.json"
    scenario.write_text(json.dumps({"steps": [{"label": "s1", "text": "test", "voice": "anton"}]}), encoding="utf-8")
    result = subprocess.run([str(E2E_SCRIPT), "--scenario", str(scenario), "--acceptance-skip"],
                            capture_output=True, text=True, timeout=90)
    events = robot_events(state)
    assert "RESET /dialog_node" in events, (events, result.stdout[-2000:], result.stderr[-2000:])
    assert not [event for event in events if event.startswith("UNSUPPORTED")], events
    assert "голос до акта: minimax/Russian_ReliableMan" in result.stdout, result.stdout[-3000:]
    assert "возвращён голос до акта (set_voice в обход LLM): provider=minimax voice=Russian_ReliableMan" in result.stdout, (
        result.stdout[-3000:])
    assert voice_now(state) == ("minimax", "Russian_ReliableMan")


@needs_bash
def test_inheriting_act_runs_in_robot_default_voice_then_owner_voice_returns(tmp_path):
    """Акт с ``inherits_previous_act=true`` сессию не сбрасывает -- голос по умолчанию к нему сам не возвращается, а
    прошлый акт серии вернул голос владельца. Харнесс ставит голос робота по умолчанию на время акта и возвращает
    голос владельца после него: акты марафона идут на одном голосе, владелец после каждого слышит свой."""
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        "use_robot_default_voice_for_act",
        'echo "В_АКТЕ $(cat "$FAKE_ROBOT_STATE/tts_voice_state.json")"',
        "restore_robot_tts_default",
    ]))
    assert rc == 0, (out, err)
    assert 'В_АКТЕ {"provider": "minimax", "requested": "male-qn-qingse", "applied": "male-qn-qingse"}' in out, out
    assert [c["parameters"] for c in tool_calls(state)] == [
        {"voice": "default"}, {"voice": "Russian_ReliableMan", "provider": "minimax"}]
    assert "на время акта голос робота по умолчанию: provider=minimax voice=male-qn-qingse" in out, out
    assert voice_now(state) == ("minimax", "Russian_ReliableMan")


@needs_bash
def test_inheriting_act_without_chosen_voice_calls_nothing(tmp_path):
    """Голос не выбирали: робот и так на голосе по умолчанию -- лишнего вызова на старте наследующего акта нет."""
    rc, out, err, state = run_harness(tmp_path, "remember_robot_tts_voice\nuse_robot_default_voice_for_act",
                                      voice_before=None)
    assert rc == 0, (out, err)
    assert tool_calls(state) == []


def test_inheriting_branch_of_act_isolation_sets_default_voice():
    """Вызов стоит в ветке наследующего акта: там, где сброс сессии пропущен намеренно, а не рядом со сбросом."""
    script = E2E_SCRIPT.read_text(encoding="utf-8")
    isolate = script[script.index("isolate_act_start() {"):script.index("# --- issue #2809")]
    skipped_at = isolate.index("сброс сессии пропущен намеренно")
    call_at = isolate.index("use_robot_default_voice_for_act")
    reset_at = isolate.index("reset_dialog_v2_session_for_act")
    assert skipped_at < call_at < reset_at


@needs_bash
def test_chimera_before_act_comes_back_too(tmp_path):
    """Списка провайдеров в харнессе нет: стояла Химера -- вернётся Химера (до #5548 её не было в белом списке)."""
    chimera = {"provider": "chimera", "requested": "химера детская", "applied": "chimera_child"}
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        act_sets_voice("minimax", "Russian_BrightHeroine"),
        "restore_robot_tts_default",
    ]), voice_before=chimera)
    assert rc == 0, (out, err)
    assert tool_calls(state)[-1]["parameters"] == {"voice": "chimera_child", "provider": "chimera"}
    assert voice_now(state) == ("chimera", "chimera_child")


@needs_bash
def test_voice_id_with_spaces_and_brackets_survives_both_shells(tmp_path):
    """id голоса идёт в контейнер base64-строкой: настоящий robot_ros (printf %q + eval на роботе) его не ломает."""
    cast = {"provider": "minimax", "requested": CAST_VOICE, "applied": CAST_VOICE}
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        act_sets_voice("yandex", "alena"),
        "restore_robot_tts_default",
    ]), voice_before=cast)
    assert rc == 0, (out, err)
    assert tool_calls(state)[-1]["parameters"] == {"voice": CAST_VOICE, "provider": "minimax"}, (out, err)
    assert voice_now(state) == ("minimax", CAST_VOICE)


@needs_bash
def test_no_choice_before_act_falls_back_to_provider_default(tmp_path):
    """Голос не выбирали (файла нет): прежний путь #3248 -- дефолт провайдера из /tts_node provider, и в логе почему."""
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        act_sets_voice("yandex", "alena"),
        "restore_robot_tts_default",
    ]), voice_before=None)
    assert rc == 0, (out, err)
    assert "пуст или не прочитан" in out, out
    # дефолт берёт код в контейнере из настоящего каталога голосов (rob_box_dialog_host.tts_voice_registry)
    assert tool_calls(state)[-1]["parameters"] == {"voice": "male-qn-qingse", "provider": "minimax"}, (out, err)
    assert "возвращён дефолт set_voice в обход LLM: provider=minimax voice=male-qn-qingse (голос до акта не прочитан" in out


@needs_bash
def test_act_that_left_voice_alone_calls_nothing(tmp_path):
    """Имя тула в дампе каталога tools(N) -- не смена голоса: ни одного вызова, выбор владельца не переписан."""
    rc, out, err, state = run_harness(tmp_path, "remember_robot_tts_voice\nrestore_robot_tts_default")
    assert rc == 0 and "за прогон голос/провайдер не меняли" in out, (out, err)
    assert tool_calls(state) == []
    assert voice_now(state) == ("minimax", "Russian_ReliableMan")


@needs_bash
def test_series_of_acts_ends_on_voice_before_first_act(tmp_path):
    """Серия (марафон): каждый акт возвращает голос, стоявший перед ним, -- после серии звучит голос до первого акта."""
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        act_sets_voice("yandex", "alena"),
        "restore_robot_tts_default",
        "remember_robot_tts_voice",          # второй акт серии читает уже возвращённый голос
        act_sets_voice("chimera", "chimera_female"),
        "restore_robot_tts_default",
    ]))
    assert rc == 0, (out, err)
    assert out.count(">>> 🧪 голос до акта: minimax/Russian_ReliableMan") == 2, out
    assert [c["parameters"] for c in tool_calls(state)] == [{"voice": "Russian_ReliableMan", "provider": "minimax"}] * 2
    assert voice_now(state) == ("minimax", "Russian_ReliableMan")


@needs_bash
def test_refused_restore_is_loud_and_names_the_voice(tmp_path):
    """set_voice отказал -- акт не валим (он закончился), но в логе названо, какой голос не вернулся (ADR-0018)."""
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        act_sets_voice("yandex", "alena"),
        "restore_robot_tts_default",
    ]), env={"FAKE_VOICE_REJECT": "1"})
    assert rc == 0, (out, err)
    assert "❌ ВНИМАНИЕ: TTS — голос до акта (minimax/Russian_ReliableMan) НЕ возвращён (voice_unavailable)" in out, out
    assert voice_now(state) == ("yandex", "alena")


@needs_bash
def test_fake_robot_knows_every_command_of_the_voice_path(tmp_path):
    """Фейк-робот не получил ни одной команды, которую не умеет: чтение файла выбора, журнал, параметр, set_voice."""
    rc, out, err, state = run_harness(tmp_path, "\n".join([
        "remember_robot_tts_voice",
        act_sets_voice("yandex", "alena"),
        "restore_robot_tts_default",
    ]), voice_before=None)
    events = (state / "events").read_text(encoding="utf-8") if (state / "events").exists() else ""
    assert "UNSUPPORTED" not in events, events
    assert "не поддержано" not in err, err


def test_harness_reads_the_file_tts_node_writes():
    """Путь файла выбора в харнессе -- тот же, что в конфиге tts_node на роботе: разошлись -- возврат молча станет дефолтом."""
    lib = LIB.read_text(encoding="utf-8")
    configured = [line.split("voice_state_file:")[1].split("#")[0].strip()
                  for line in TTS_NODE_YAML.read_text(encoding="utf-8").splitlines() if "voice_state_file:" in line]
    assert configured == ["/data/tts_voice_state.json"]
    assert 'E2E_TTS_VOICE_STATE_FILE="${E2E_TTS_VOICE_STATE_FILE:-%s}"' % configured[0] in lib


def test_voice_is_read_before_the_exit_trap_in_every_mode():
    """Снимок голоса берётся до trap EXIT и вне условий: одиночная фраза «говори голосом …» тоже меняет голос."""
    lines = E2E_SCRIPT.read_text(encoding="utf-8").splitlines()
    read_at = lines.index("remember_robot_tts_voice")  # с начала строки -- не под if сценария
    trap_at = next(i for i, line in enumerate(lines) if line.startswith("trap 'restore_robot_tts_default"))
    assert read_at < trap_at
    run_before_at = next(i for i, line in enumerate(lines) if line.startswith("E2E_RUN_BEFORE="))
    assert run_before_at < read_at  # журнал «за прогон» начинается раньше снимка
    # ...и до изоляции акта: её сброс сессии сам возвращает роботу голос по умолчанию (ADR-0150 A10)
    isolate_at = next(i for i, line in enumerate(lines) if line.strip() == 'isolate_act_start "$SCENARIO_FILE"')
    assert read_at < isolate_at
