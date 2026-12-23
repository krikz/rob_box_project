"""Агент чата студии (#6765, ADR-0177 фаза 2): задача в песочнице, проверка итога кодом, черновик с кнопками.

21.12 Шифу переслал PLY-сканы мастерской: ответчик без инструментов ответил «нажми animate», кнопки не было. Шифу:
«не надо делать самому — учи студию работать со всем; Гермес сделал бы без вопросов». Hermes и Telegram — подставки.
"""

import json
import re
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_agent as agent  # noqa: E402
import studio_engine_pins as engine_pins  # noqa: E402
import studio_state as st  # noqa: E402

BODY = (
    "<b>Робот снял мастерскую в 3D</b>\n\nРобот повернулся на месте, а камера глубины записала комнату.\n\n"
    "<blockquote expandable>Кадры нарисованы по точкам скана, это не съёмка камерой.</blockquote>\n\n"
    "#роббокс #какэтоработает"
)


class Bot:
    def __init__(self):
        self.calls = []

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.calls.append(("sendMessage", text, keyboard))
        return {"ok": True, "result": {"message_id": 700 + len(self.calls)}}

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        self.calls.append(("editMessageText", text, keyboard))
        return {"ok": True}

    def send_chat_action(self, chat_id, action):
        return {"ok": True}

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.calls.append(("sendMedia", str(path), caption, keyboard))
        return {"ok": True, "result": {"message_id": 801}}

    def texts(self):
        return [call[1] for call in self.calls if call[0] in ("sendMessage", "editMessageText")]


@pytest.fixture
def env(tmp_path, monkeypatch):
    run = tmp_path / "run"
    run.mkdir()
    monkeypatch.setattr(agent, "JOBS", tmp_path / "jobs")
    monkeypatch.setenv("STUDIO_TMP", str(run))
    monkeypatch.setattr(agent.cs, "SHIFU_CHAT_ID", 1)
    original = agent.sp.Progress.__init__

    def fast(self, *args, **kwargs):
        kwargs.setdefault("min_interval", 0.0)
        kwargs.setdefault("sleep", lambda _s: None)
        original(self, *args, **kwargs)

    monkeypatch.setattr(agent.sp.Progress, "__init__", fast)
    monkeypatch.setattr(agent, "engine_ready", lambda run=None: "")
    monkeypatch.setattr(agent, "sweep", lambda: 0)  # тесты не ходят в docker машины, где запущены
    scan = tmp_path / "inbox" / "352-cloud.ply"
    scan.parent.mkdir()
    scan.write_bytes(b"ply\nformat binary_little_endian 1.0\n")
    return tmp_path, scan


def hermes(tmp_path, post=None, answer="Сделал пролёт по скану: ролик 15 с и пост, черновик выше.", calls=None):
    """Подставка запуска Hermes: пишет итог в out/ задачи, как это делает агент в песочнице."""

    def runner(cmd, **kwargs):
        root = Path(cmd[cmd.index("--in") + 1])
        if calls is not None:
            calls.append((cmd, (root / "prompt.md").read_text(encoding="utf-8")))
        out = root / "out"
        (out / "answer.txt").write_text(answer, encoding="utf-8")
        if post is not None:
            (out / "flight.mp4").write_bytes(b"\x00" * 2048)
            data = post(len(calls or [])) if callable(post) else post
            (out / "post.json").write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
        return subprocess.CompletedProcess(cmd, 0, "готово", "")

    return runner


def test_the_task_reaches_the_agent_with_his_words_files_and_the_sandbox_paths(env):
    tmp_path, scan = env
    files = [{"path": str(scan), "caption": "Сокол: облако"}]
    root = agent.prepare("a20261221-162656", ["Сделай пролёт изнутри кабинета"], files, ["Шифу: где пост?"])
    assert (root / "in" / "352-cloud.ply").read_bytes() == scan.read_bytes()
    prompt = (root / "prompt.md").read_text(encoding="utf-8")
    assert "/jobs/a20261221-162656/in/352-cloud.ply" in prompt and "подпись: «Сокол: облако»" in prompt
    assert "«Сделай пролёт изнутри кабинета»" in prompt and "Шифу: где пост?" in prompt
    assert "{JOB}" not in prompt and "/jobs/a20261221-162656/out/answer.txt" in prompt
    assert (root / "work").is_dir() and (root / "out").is_dir(), "оба каталога бриф обещает готовыми"
    assert "не проси его нажимать кнопки" in prompt, "бриф агента — из репозитория"


def test_hermes_runs_in_the_agent_profile_with_the_terminal_only(env, monkeypatch):
    tmp_path, scan = env
    calls = []
    envs = []
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:secret")
    root = agent.prepare("a1", ["пролёт"], [], [])
    inner = hermes(tmp_path, calls=calls)

    def runner(cmd, **kwargs):
        envs.append(kwargs["env"])
        return inner(cmd, **kwargs)

    result = agent.run(root, runner)
    assert "TG_STUDIO_BOT_TOKEN" not in envs[0] and "PATH" in envs[0], "токены studio-watch агенту не передаются"
    cmd = calls[0][0]
    assert result["code"] == 0 and cmd[cmd.index("--profile") + 1] == "studioagent"
    assert cmd[cmd.index("-t") + 1] == "terminal", "file, code_execution и браузер работали бы вне песочницы"
    assert "--yolo" in cmd and (root / "hermes.out").read_text(encoding="utf-8") == "готово"


def test_a_good_post_becomes_a_draft_with_buttons_and_his_answer(env):
    tmp_path, scan = env
    path = tmp_path / "state.json"
    bot = Bot()
    post = {"title": "Робот снял мастерскую в 3D", "body_html": BODY, "media": "out/flight.mp4"}
    assert agent.handle(bot, path, ["Сделай пролёт"], [{"path": str(scan), "caption": ""}], lambda *_: None,
                        runner=hermes(tmp_path, post), quota=lambda: None) is True  # fmt: skip
    (sent,) = [call for call in bot.calls if call[0] == "sendMedia"]
    assert sent[1].startswith(str(tmp_path / "run" / "media" / "agent")) and "Робот снял мастерскую в 3D" in sent[2]
    assert sent[3], "у черновика кнопки"
    state = st.load_state(path)
    (record,) = state["posts"].values()
    assert record["status"] == "proposed" and record["tags"] == ["#роббокс", "#какэтоработает"]
    assert bot.texts()[-1] == "Сделал пролёт по скану: ролик 15 с и пост, черновик выше."
    assert "Нажми" not in " ".join(bot.texts())


def test_the_video_goes_out_with_its_own_cover(env, monkeypatch):
    """23.12: `deliver` копировал один ролик, `ride.cover.jpg` оставалась в задаче — в ленте был бы первый кадр."""
    tmp_path, _scan = env
    jobs = iter(f"a20261223-05{minute}50" for minute in range(10, 60))
    monkeypatch.setattr(agent, "job_id", lambda: next(jobs))
    bot, path = Bot(), tmp_path / "state.json"

    def task(words, video, cover=None, **fields):
        post = dict({"title": "Робот снял мастерскую в 3D", "body_html": BODY, "media": "out/flight.mp4"}, **fields)
        inner = hermes(tmp_path, post)

        def runner(cmd, **kwargs):
            done = inner(cmd, **kwargs)
            out = Path(cmd[cmd.index("--in") + 1]) / "out"
            (out / "flight.mp4").write_bytes(video)
            if cover is not None:
                (out / "flight.cover.jpg").write_bytes(cover)
            return done

        assert agent.handle(bot, path, [words], [], lambda *_: None, runner=runner, quota=lambda: None,
                            targets=[fields.get("replaces")]) is True  # fmt: skip
        sent = [Path(call[1]) for call in bot.calls if call[0] == "sendMedia"][-1]
        return sent.stem, agent.lib.video_cover(sent)

    post_id, cover = task("пролёт", b"\x00" * 2048, cover=b"first")
    assert cover.read_bytes() == b"first"
    # переделан только текст: ролик агент взял из in/drafts как есть, без обложки — она остаётся прежней
    again, cover = task("короче", b"\x00" * 2048, replaces=post_id)
    assert again == post_id and cover.read_bytes() == b"first"
    # ролик новый и без обложки — чужая ему не достаётся; имя файла своё: прежний вариант цел, пока новый не дошёл
    fresh, cover = task("другой ролик", b"\x01" * 2048, replaces=post_id)
    assert fresh.startswith(f"{post_id}-20261223-05") and cover is None


def test_a_cover_from_outside_the_task_is_refused(env):
    tmp_path, scan = env
    root = agent.prepare("a3", ["пролёт"], [], [])
    video, secret = root / "out" / "flight.mp4", tmp_path / "secret.jpg"
    video.write_bytes(b"\x00")
    secret.write_bytes(b"\x00")
    (root / "out" / "flight.cover.jpg").symlink_to(secret)
    assert agent._cover(root, video) is None, "ссылка из песочницы наружу не ведёт"


def test_a_post_with_problems_goes_back_to_the_agent_once(env):
    tmp_path, scan = env
    kitchen = "<b>Пост</b>\n\nPR #6241 влит. #роббокс #какэтоработает"
    bad = {"title": "x", "body_html": kitchen, "media": "out/flight.mp4"}
    good = {"title": "Пост", "body_html": BODY, "media": "out/flight.mp4"}
    calls = []
    bot = Bot()
    ok = agent.handle(bot, tmp_path / "state.json", ["пролёт"], [], lambda *_: None,
                      runner=hermes(tmp_path, lambda n: bad if n == 1 else good, calls=calls),
                      quota=lambda: None)  # fmt: skip
    assert ok is True and len(calls) == 2
    assert "## Проверка нашла в out/post.json" in calls[1][1]


@pytest.mark.parametrize("broken", ["{не json", "[]"])
def test_an_unreadable_post_is_fixed_by_the_agent_or_honestly_refused(env, broken):
    """Ответ «сделал, черновик выше» при нечитаемом post.json уходил Шифу как «Готово», а черновика не было."""
    tmp_path, _scan = env
    good = {"title": "Пост", "body_html": BODY, "media": "out/flight.mp4"}
    calls = []

    def runner(fixed):
        inner = hermes(tmp_path, good, calls=calls)

        def run(cmd, **kwargs):
            done = inner(cmd, **kwargs)
            if len(calls) == 1 or not fixed:
                (Path(cmd[cmd.index("--in") + 1]) / "out" / "post.json").write_text(broken, encoding="utf-8")
            return done

        return run

    bot = Bot()
    assert agent.handle(bot, tmp_path / "state.json", ["пролёт"], [], lambda *_: None, runner=runner(True),
                        quota=lambda: None) is True  # fmt: skip
    assert len(calls) == 2 and "- post.json " in calls[1][1], "агент узнал, что не так"
    calls.clear()
    bot = Bot()
    assert agent.handle(bot, tmp_path / "state.json", ["пролёт"], [], lambda *_: None, runner=runner(False),
                        quota=lambda: None) is False  # fmt: skip
    assert any("пост не прошёл проверку: post.json" in text for text in bot.texts())
    assert not [call for call in bot.calls if call[0] == "sendMedia"]


def test_media_outside_the_task_is_refused(env):
    tmp_path, scan = env
    root = agent.prepare("a2", ["пролёт"], [], [])
    draft = root / "out" / "post.json"
    draft.write_text(json.dumps({"title": "t", "body_html": BODY, "media": "/etc/passwd"}), encoding="utf-8")
    (root / "out" / "answer.txt").write_text("Готово, черновик выше.", encoding="utf-8")
    answer, post, found = agent.collect(root)
    assert post["media_path"] == "" and found and "не в out/" in found[0]
    (tmp_path / "secret.mp4").write_bytes(b"\x00" * 2048)
    draft.write_text(json.dumps({"title": "t", "body_html": BODY, "media": "../../../secret.mp4"}), encoding="utf-8")
    assert (root / "out" / "../../../secret.mp4").is_file() and agent.collect(root)[2], "выход по ../ не проходит"
    # файл, который прислал Шифу, — тоже медиа: копировать его в out/ незачем
    draft.write_text(json.dumps({"title": "t", "body_html": BODY, "media": "in/x.mp4"}), encoding="utf-8")
    (root / "in" / "x.mp4").write_bytes(b"\x00" * 2048)
    _answer, post, found = agent.collect(root)
    assert found == [] and Path(post["media_path"]) == (root / "in" / "x.mp4").resolve()


def test_no_answer_and_no_post_is_an_honest_failure(env):
    tmp_path, _scan = env
    bot = Bot()

    def silent(cmd, **kwargs):
        return subprocess.CompletedProcess(cmd, 1, "", "API error: 529 overloaded")

    assert agent.handle(bot, tmp_path / "state.json", ["пролёт"], [], lambda *_: None, runner=silent,
                        quota=lambda: None) is False  # fmt: skip
    assert "Не вышло" in bot.texts()[-1] and "529 overloaded" in bot.texts()[-1]


def test_the_switch_is_off_by_default(monkeypatch):
    monkeypatch.delenv("STUDIO_AGENT", raising=False)
    assert agent.enabled() is False
    monkeypatch.setenv("STUDIO_AGENT", "1")
    assert agent.enabled() is True


def test_the_agent_profile_keeps_tokens_and_network_out_of_the_sandbox():
    config = (REPO / "docker" / "studio" / "agent" / "config.yaml.in").read_text(encoding="utf-8")
    assert "backend: docker" in config and "docker_network: false" in config
    assert ".env.secrets" not in config and "/docker/studio:" not in config, "секреты студии в песочницу не монтируются"
    setup = (REPO / "docker" / "studio" / "agent" / "setup.sh").read_text(encoding="utf-8")
    assert "grep -v '^MINIMAX_API_KEY$'" in setup, "в .env профиля — только ключ модели"


QUOTA = {"model_remains": [
    {"model_name": "general", "end_time": 1797883200000, "current_interval_used_percent": "100%",
     "current_weekly_used_percent": "11%"},
    {"model_name": "video", "end_time": 1797897600000, "current_interval_used_percent": "0%"},
]}  # fmt: skip


def test_the_model_window_is_read_from_the_plan():
    """21.12 проба агента съела 5-часовое окно MiniMax за 18 мин: до сброса молчали студия и Hermes на ключе."""
    window = agent.quota_used(fetch=lambda: QUOTA)
    assert window["percent"] == 100 and window["week"] == 11 and window["reset"] == "20:00 UTC"
    assert agent.quota_used(fetch=lambda: {"model_remains": []}) is None, "окна нет — сторож не мешает"


def test_the_agent_is_stopped_when_the_window_fills_up(env, monkeypatch):
    tmp_path, _scan = env
    root = agent.prepare("a3", ["пролёт"], [], [])
    monkeypatch.setattr(agent, "_command", lambda root: [sys.executable, "-c", "import time; time.sleep(60)"])
    monkeypatch.setattr(agent, "POLL", 0.1)
    result = agent.run(root, quota=lambda: {"percent": 65, "week": 11, "reset": "20:00 UTC", "seconds": 60})
    assert result["code"] == -1 and "занято на 65 %" in result["reason"] and result["seconds"] < 30
    assert "модель нужна роботу" in result["reason"]


def test_the_sandbox_is_swept_before_the_agent_and_after_it_however_it_ends(env, monkeypatch):
    tmp_path, _scan = env
    root = agent.prepare("a4", ["пролёт"], [], [])
    order = []
    monkeypatch.setattr(agent, "sweep", lambda: order.append("уборка"))
    monkeypatch.setattr(agent, "_watched", lambda *args: order.append("агент") or ("", "", -1, "срок"))
    assert agent.run(root, quota=lambda: None)["reason"] == "срок"
    assert order == ["уборка", "агент", "уборка"]

    def broken(*args):
        raise OSError("hermes не запустился")

    monkeypatch.setattr(agent, "_watched", broken)
    with pytest.raises(OSError):
        agent.run(root, quota=lambda: None)
    assert order[3:] == ["уборка", "уборка"]


class Host:
    """Подставка pgrep и docker: контейнеры профиля агента и жив ли рядом другой Hermes этого профиля."""

    def __init__(self, containers, hermes_alive=False):
        self.containers, self.hermes_alive = list(containers), hermes_alive

    def __call__(self, cmd, **kwargs):
        code, stdout = 0, ""
        if cmd[0] == "pgrep":
            assert "--profile studioagent chat" in cmd[-1]
            code = 0 if self.hermes_alive else 1
        elif cmd[:2] == ["docker", "ps"]:
            assert "label=hermes-profile=studioagent" in cmd, "контейнеры других профилей Hermes — не наши"
            stdout = "\n".join(self.containers)
        elif cmd[:3] == ["docker", "rm", "-f"]:
            self.containers = [name for name in self.containers if name not in cmd[3:]]
        return subprocess.CompletedProcess(cmd, code, stdout, "")


def test_a_sandbox_that_outlived_its_agent_is_removed():
    """22.12: пробу агента остановил срок, а рендер в её контейнере занимал хост ещё восемь часов."""
    host = Host(["99b660a7", "0c1d2e3f"])
    assert agent.sweep(host) == 2 and host.containers == []
    assert agent.sweep(host) == 0, "убирать нечего — docker rm не зовётся"


def test_the_sandbox_of_a_living_agent_stays():
    host = Host(["99b660a7"], hermes_alive=True)
    assert agent.sweep(host) == 0 and host.containers == ["99b660a7"]


def test_no_docker_does_not_break_the_task(capsys):
    def missing(cmd, **kwargs):
        raise FileNotFoundError(cmd[0])

    assert agent.sweep(missing) == 0
    assert "песочница не убрана" in capsys.readouterr().out


def test_a_spent_week_is_not_postponed_but_left_to_shifu(env):
    tmp_path, _scan = env
    bot = Bot()
    week = {"percent": 5, "week": 75, "reset": "20:00 UTC", "seconds": 600}
    assert agent.handle(bot, tmp_path / "s.json", ["пролёт"], [], lambda *_: None, quota=lambda: week) is False
    assert "недельный запас модели израсходован на 75 %" in bot.texts()[-1]


def test_the_profile_compresses_context_early():
    config = (REPO / "docker" / "studio" / "agent" / "config.yaml.in").read_text(encoding="utf-8")
    assert "compression:\n  enabled: true\n  threshold: 0.2" in config and "max_turns: 40" in config


def test_the_agent_finds_earlier_files_and_the_flight_tool():
    """22.12: «Вот тебе материалы… сделай пролёт, будто мы муха» — скан пришёл днём раньше, а не с этим сообщением."""
    config = (REPO / "docker" / "studio" / "agent" / "config.yaml.in").read_text(encoding="utf-8")
    assert "docker/studio/run/media/inbox:/inbox:ro" in config, "прежние файлы Шифу — в песочнице, только чтение"
    brief = (REPO / "scripts" / "telegram" / "studio_agent_brief.md").read_text(encoding="utf-8")
    assert "/inbox" in brief and "--style fly" in brief and "--seed" in brief


def test_the_agent_draws_a_ride_from_its_data():
    """Проезд робота — ролик по данным прогона: инструмент, папка прогонов и числа для текста — в брифе (#6310)."""
    assert engine_pins.pinned_pr() >= 42, "команда ride — feed-studio#42"
    config = (REPO / "docker" / "studio" / "agent" / "config.yaml.in").read_text(encoding="utf-8")
    assert "feed-studio-media/robbox:/media:ro" in config, "прогоны лежат в медиатеке: /media/rides"
    assert "  timeout: 600\n" in config, "рендер ~4 мин: терминал не должен оборвать его раньше"
    brief = (REPO / "scripts" / "telegram" / "studio_agent_brief.md").read_text(encoding="utf-8")
    for words in ("feedstudio.cli ride /media/rides/", "--json {JOB}/work/ride.json", "`simulated: true`"):
        assert words in brief


def test_a_channel_video_has_music_unless_shifu_wants_silence():
    """23.12: ролик про обход склада агент сделал без звука и предложил «добавить музыку» — музыка нужна сразу."""
    assert engine_pins.pinned_pr() >= 43, "cloud --music и трек по имени данных — feed-studio#43"
    brief = (REPO / "scripts" / "telegram" / "studio_agent_brief.md").read_text(encoding="utf-8")
    commands = re.findall(r"`[^`]*feedstudio\.cli (post|render|cloud|ride) ([^`]*)`", brief)
    assert [name for name, _rest in commands] == ["post", "render", "cloud", "ride"]
    assert all("--music /inbox" in rest for _name, rest in commands) and "просил тишину" in brief


def test_a_ready_clip_becomes_a_post_with_one_command():
    """23.12 пост из готового ролика медиатеки занял 15 минут: раскадровку агент писал сам, вызовов модели — 21."""
    assert engine_pins.pinned_pr() >= 46, "команда post с раскадровкой и повтором — feed-studio#45, #46"
    brief = (REPO / "scripts" / "telegram" / "studio_agent_brief.md").read_text(encoding="utf-8")
    for words in ("feedstudio.cli post {JOB}/out/post.mp4", "--board-out {JOB}/out/post.board.json", "library-list",
                  "--media /media", "<клип>@12+8", "<клип>=подпись", '"media": "none"'):  # fmt: skip
        assert words in brief
    assert "library.json" not in brief, "список клипов — командой: в файле есть и запрещённые"


def test_the_engine_is_put_on_the_pinned_version_before_the_agent_starts(monkeypatch):
    calls = []

    def run(cmd, **kwargs):
        calls.append(cmd[3:])
        stdout = "old\n" if cmd[3:4] == ["rev-parse"] else ""
        return subprocess.CompletedProcess(cmd, 0, stdout, "")

    monkeypatch.setattr(agent.feed_reel, "load_config", lambda: {"dir": "/fs", "ref": "a" * 40})
    assert agent.engine_ready(run) == ""
    assert ["checkout", "-q", "--detach", "a" * 40] in calls, "инструменты брифа есть только в закреплённой версии"
