"""Просьба Шифу к агенту студии переживает перезапуск сервиса (#7045).

Выкатка кода студии перезапускает studio-watch. Очередь агента жила в памяти процесса: перезапуск посреди работы (она
идёт до 25 минут) терял просьбу, а индикатор навсегда оставался на «Работаю над ней». Hermes и Telegram — подставки.
"""

import fcntl
import functools
import re
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_studio as cs  # noqa: E402
import studio_agent as agent  # noqa: E402
import studio_state as st  # noqa: E402
from test_telegram_studio_agent import BODY, Bot, env, hermes  # noqa: E402,F401

HANDLE = agent.handle
POST = {"title": "Робот снял мастерскую в 3D", "body_html": BODY, "media": "out/flight.mp4"}
BUSY = {"percent": 64, "week": 11, "reset": "20:00 UTC", "seconds": 600}


class Killed(BaseException):
    """Процесс убит посреди работы: дальше в нём не выполняется ничего."""


class Chat(Bot):
    """Личка студии. ``shown`` — что Шифу видит сейчас, по номерам сообщений (у медиа — подпись)."""

    def __init__(self):
        super().__init__()
        self.shown = {}

    def send_message(self, chat_id, text, **kwargs):
        sent = super().send_message(chat_id, text, **kwargs)
        self.shown[sent["result"]["message_id"]] = text
        return sent

    def edit_message_text(self, chat_id, message_id, text, **kwargs):
        self.shown[message_id] = text
        return super().edit_message_text(chat_id, message_id, text, **kwargs)

    def send_media(self, chat_id, path, caption="", **kwargs):
        super().send_media(chat_id, path, caption, **kwargs)
        message_id = 800 + len(self.calls)
        self.shown[message_id] = caption
        return {"ok": True, "result": {"message_id": message_id}}

    def delete_message(self, chat_id, message_id):
        self.shown.pop(message_id)
        return {"ok": True}

    def drafts(self):
        return [call for call in self.calls if call[0] == "sendMedia"]


class Jobs:
    """Исполнитель студии: ответы уходят сразу, работы копятся, ``run`` выполняет их без ожиданий."""

    def __init__(self):
        self.items = []

    def submit(self, key, func, *args):
        if key == "reply":
            func(*args)
        else:
            self.items.append((func, args))

    def run(self):
        while self.items:
            func, args = self.items.pop(0)
            func(*args, sleep=lambda _s: None)


class Studio:
    """Сервис студии: личка, состояние на диске и работы текущего процесса."""

    def __init__(self, folder, monkeypatch):
        self.monkeypatch, self.path, self.chat = monkeypatch, folder / "state.json", Chat()
        self.prompts, self.timers = [], []
        self.restart()

    def restart(self):
        """Новый процесс: от прежнего осталось только состояние на диске."""
        self.jobs = Jobs()
        self.monkeypatch.setattr(agent, "_WORKER", {"running": False, "timer": None})

    def agent(self, runner, window=None):
        def noted(cmd, **kwargs):
            self.prompts.append((Path(cmd[cmd.index("--in") + 1]) / "prompt.md").read_text(encoding="utf-8"))
            return runner(cmd, **kwargs)

        self.monkeypatch.setattr(agent, "handle", functools.partial(HANDLE, runner=noted, quota=lambda: window))

    def ask(self, note="", **fields):
        agent.take(self.chat, self.path, self.jobs, note=note, out=lambda *_: None, **fields)

    def resume(self):
        return agent.resume(self.chat, self.path, self.jobs, out=lambda *_: None)

    def queue(self):
        return st.load_state(self.path).get(agent.QUEUE) or []


@pytest.fixture
def studio(env, monkeypatch):  # noqa: F811
    folder, _scan = env
    monkeypatch.setenv(agent.ENABLE_ENV, "1")
    monkeypatch.setattr(agent, "SETTLE", 0.0)
    monkeypatch.setattr(agent.sp.ChatAction, "set", lambda self, action: None)  # «убитый» индикатор не печатает вечно
    service = Studio(folder, monkeypatch)

    class Timer:
        def __init__(self, delay, func, args=()):
            self.delay, self.func, self.args = delay, func, args

        def start(self):
            service.timers.append(self)

        def cancel(self):
            service.timers.remove(self)

    monkeypatch.setattr(agent.threading, "Timer", Timer)
    return service


def killed(cmd, **kwargs):
    raise Killed()


def never(cmd, **kwargs):
    raise AssertionError("агент не должен был запуститься")


def test_words_and_files_arriving_together_are_one_task(studio, env):  # noqa: F811
    folder, scan = env
    studio.agent(hermes(folder))
    studio.ask("Сделай пролёт")
    with st.state_transaction(studio.path) as state:  # файлы ставит в ту же очередь studio_pack
        assert agent.enqueue(state, [], [{"path": str(scan), "caption": "Сокол: облако"}], []) is None
    assert len(studio.jobs.items) == 1, "вторая порция ждёт ту же задачу"
    studio.jobs.run()
    (prompt,) = studio.prompts
    assert "«Сделай пролёт»" in prompt and "подпись: «Сокол: облако»" in prompt
    assert studio.queue() == [] and agent._WORKER["running"] is False


def test_a_restart_in_the_middle_of_the_work_does_not_lose_the_request(studio, env):  # noqa: F811
    folder, _scan = env
    studio.agent(killed)
    studio.ask("Сделай пролёт")
    with pytest.raises(Killed):
        studio.jobs.run()
    (indicator,) = studio.chat.shown.values()
    assert "⏳ Работаю над ней" in indicator, "на этом месте просьба и пропадала"

    studio.restart()
    studio.agent(hermes(folder, POST))
    assert studio.resume() is True
    studio.jobs.run()
    assert len(studio.chat.drafts()) == 1 and "«Сделай пролёт»" in studio.prompts[-1]
    (indicator,) = [text for text in studio.chat.shown.values() if "Студия: Сделай пролёт" in text]
    assert "Студия перезапустилась посреди работы — начинаю заново" in indicator and "Готово" in indicator
    assert studio.queue() == [] and studio.resume() is False


def test_a_restart_after_the_draft_does_not_send_a_second_one(studio, env, monkeypatch):  # noqa: F811
    folder, _scan = env
    studio.agent(hermes(folder, POST))
    monkeypatch.setattr(agent.cs, "_say", lambda bot, text: killed(None))
    studio.ask("Сделай пролёт")
    with pytest.raises(Killed):
        studio.jobs.run()
    assert len(studio.chat.drafts()) == 1 and studio.queue() == []


def test_a_request_that_arrives_during_the_work_is_the_next_task(studio, env):  # noqa: F811
    folder, _scan = env
    inner = hermes(folder)

    def runner(cmd, **kwargs):
        if len(studio.prompts) == 1:
            studio.ask("А теперь короче", post_id="p1")
        return inner(cmd, **kwargs)

    studio.agent(runner)
    studio.ask("Сделай пролёт")
    studio.jobs.run()
    first, second = studio.prompts
    assert "«Сделай пролёт»" in first and "короче" not in first
    assert "«А теперь короче»" in second and "«Сделай пролёт»" not in second
    assert studio.queue() == []


def test_words_said_during_the_work_are_about_the_draft_it_brings(studio, env, monkeypatch):  # noqa: F811
    """«Только покороче», пока агент рисует: черновика ещё нет — второй пост лёг бы рядом, а Шифу ждал бы молча."""
    folder, _scan = env
    jobs = iter(["a20261223-070001", "a20261223-070002"])
    monkeypatch.setattr(agent, "job_id", lambda: next(jobs))

    def runner(cmd, **kwargs):
        if len(studio.prompts) == 1:
            studio.ask("Только покороче")
            studio.ask("И без музыки")
            return hermes(folder, POST)(cmd, **kwargs)
        return hermes(folder, dict(POST, replaces="p20261223-070001"))(cmd, **kwargs)

    studio.agent(runner)
    studio.ask("Сделай пролёт")
    studio.jobs.run()
    (said,) = [text for text in studio.chat.texts() if text.startswith("Принял")]
    assert "Сейчас работаю над «Сделай пролёт», это сделаю следующим" in said
    _first, second = studio.prompts
    assert "«Только покороче»" in second and "«И без музыки»" in second
    assert "p20261223-070001 «Робот снял мастерскую в 3D» — Шифу говорит о нём" in second
    assert list(st.load_state(studio.path)["posts"]) == ["p20261223-070001"]
    assert len(studio.chat.drafts()) == 2
    assert len([text for text in studio.chat.shown.values() if "камера глубины" in text]) == 1, "прежний черновик убран"


def test_he_sees_that_the_request_is_received_while_the_studio_waits_for_more(studio, env, monkeypatch):  # noqa: F811
    folder, _scan = env
    seen = []
    monkeypatch.setattr(agent, "SETTLE", 0.05)
    monkeypatch.setattr(agent.sp.ChatAction, "set", lambda self, action: seen.append((action, len(studio.chat.calls))))
    studio.agent(hermes(folder))
    studio.ask("Сделай пролёт")
    studio.jobs.run()
    assert seen[0] == ("typing", 0), "«печатает…» — раньше первого сообщения индикатора"


def test_a_long_request_is_named_by_whole_words(studio, env):  # noqa: F811
    folder, _scan = env
    studio.agent(hermes(folder, POST))
    studio.ask("Собери короткий пост с готовым роликом обхода склада из медиатеки")
    studio.jobs.run()
    (indicator,) = [text for text in studio.chat.shown.values() if "Готово" in text]
    assert "Студия: Собери короткий пост с готовым роликом обхода склада из…" in indicator


def test_a_busy_model_window_postpones_the_request_with_its_draft(studio, env):  # noqa: F811
    """Отложенная просьба держалась на таймере в памяти, и после сброса окна агент не знал, о каком она черновике."""
    folder, _scan = env
    with st.state_transaction(studio.path) as state:
        state["posts"] = {"p1": {"status": "proposed", "title": "Обход склада", "body_html": BODY, "message_id": 77}}
    studio.agent(never, window=BUSY)
    studio.ask("Сделай короче", post_id="p1")
    studio.jobs.run()
    assert "занято на 64 % — начну сам после сброса в 20:00 UTC" in studio.chat.texts()[-1]
    studio.ask("И музыку поспокойнее")
    studio.jobs.run()
    (waiting,) = studio.queue()
    assert waiting["notes"] == ["Сделай короче", "И музыку поспокойнее"] and waiting["targets"] == ["p1"]
    (timer,) = studio.timers
    assert 700 < timer.delay <= 720, "сброс через 600 с и две минуты запаса"

    studio.restart()
    studio.timers.clear()
    assert studio.resume() is True
    studio.jobs.run()
    (timer,) = studio.timers
    assert 700 < timer.delay <= 720 and not studio.prompts, "после перезапуска ждёт тот же срок"

    with st.state_transaction(studio.path) as state:
        state[agent.QUEUE][0]["after"] = time.time() - 1
    studio.agent(hermes(folder), window=dict(BUSY, percent=3))
    timer.func(timer.args[0], timer.args[1], studio.jobs, timer.args[3])
    studio.jobs.run()
    (prompt,) = studio.prompts
    assert "«Сделай короче»" in prompt and "«И музыку поспокойнее»" in prompt
    assert "p1 «Обход склада» — Шифу говорит о нём" in prompt and studio.queue() == []


def test_a_request_the_restart_broke_twice_is_not_started_again(studio):
    studio.agent(killed)
    studio.ask("Сделай пролёт")
    for _attempt in range(agent.MAX_TRIES):
        with pytest.raises(Killed):
            studio.jobs.run()
        studio.restart()
        assert studio.resume() is True
    studio.agent(never)
    studio.jobs.run()
    assert studio.queue() == [] and len(studio.prompts) == agent.MAX_TRIES
    indicator, answer = studio.chat.shown.values()
    assert "Не вышло" in indicator and "⏳" not in indicator
    assert answer.startswith("Просьбу «Сделай пролёт» не сделал: начинал дважды") and "напиши её ещё раз" in answer


def test_a_request_older_than_a_day_waits_for_his_word(studio):
    studio.agent(never)
    studio.ask("Сделай пролёт")
    with st.state_transaction(studio.path) as state:
        state[agent.QUEUE][0]["at"] = time.time() - agent.STALE - 60
    studio.restart()
    studio.resume()
    studio.jobs.run()
    (answer,) = studio.chat.shown.values()
    assert "больше суток" in answer and studio.queue() == []


def test_a_crashed_task_closes_its_indicator_and_lets_the_next_one_go(studio, env):  # noqa: F811
    """Упавшая задача оставляла «⏳ Работаю над ней…» и вечное «печатает…»."""
    folder, _scan = env

    def broken(cmd, **kwargs):
        raise OSError("hermes не запустился")

    studio.agent(broken)
    studio.ask("Сделай пролёт")
    studio.jobs.run()
    indicator, answer = studio.chat.shown.values()
    assert "Не вышло</b> на шаге «Работаю над ней" in indicator and "hermes не запустился" in indicator
    assert "Студия не справилась с задачей" in answer and studio.queue() == []
    studio.agent(hermes(folder))
    studio.ask("Ещё раз")
    studio.jobs.run()
    assert "«Ещё раз»" in studio.prompts[-1] and studio.queue() == []


def test_nothing_to_resume_starts_nothing(studio, monkeypatch):
    assert studio.resume() is False, "просьб нет"
    studio.ask("Сделай пролёт")
    studio.restart()
    monkeypatch.delenv(agent.ENABLE_ENV)
    assert studio.resume() is False and not studio.jobs.items, "агент выключен"
    assert len(studio.queue()) == 1, "просьба дождётся включения"


def test_the_service_picks_the_queue_up_when_it_starts(tmp_path, monkeypatch):
    resumed = []
    monkeypatch.setattr(agent, "resume", lambda bot, path, runner, out: resumed.append(path))
    monkeypatch.setattr(cs, "poll_once", lambda *args, **kwargs: 0)
    path = tmp_path / "state.json"
    assert cs.watch(None, path, once=True, out=lambda *_: None, lock_path=tmp_path / "poll.lock") == 0
    assert resumed == [path]


def test_the_rollout_sees_that_the_agent_is_at_work(studio, env):  # noqa: F811
    folder, _scan = env
    inner, seen = hermes(folder), []
    lock_path = folder / "run" / agent.BUSY_NAME

    def free():
        with open(lock_path, encoding="utf-8") as lock:
            try:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return False
            return True

    def runner(cmd, **kwargs):
        seen.append(free())
        return inner(cmd, **kwargs)

    studio.agent(runner)
    studio.ask("Сделай пролёт")
    studio.jobs.run()
    assert seen == [False] and free(), "замок взят, пока агент работает, и снят после"
    sync = (REPO / "scripts" / "telegram" / "studio_sync.sh").read_text(encoding="utf-8")
    assert f'AGENT_LOCK="$STATE_DIR/{agent.BUSY_NAME}"' in sync, "выкатка смотрит на тот же файл"
    minutes = int(re.search(r"^AGENT_BUSY_MIN=(\d+)$", sync, re.MULTILINE).group(1))
    assert minutes * 60 > 2 * agent.TIMEOUT, "работа с правкой поста — два запуска агента: это ещё не зависшая задача"
