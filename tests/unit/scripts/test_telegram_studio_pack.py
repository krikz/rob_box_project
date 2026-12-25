"""Пачка файлов от Шифу становится одним постом (#6310, разбор 24.12).

Шифу прислал боту студии десять видео и следом: «Это все файлы на новый пост про то, как теперь поёт Химера хором, нужно
собрать из всего один ролик». Студия десять раз спросила «куда этот файл?», помнила только последний, и пост вышел из
одного видео. Здесь вся цепочка — от getUpdates до задачи агента и черновика — настоящая; Telegram, Hermes и часы —
подставки.
"""

import functools
import json
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_studio as cs  # noqa: E402
import studio_agent as agent  # noqa: E402
import studio_engine_pins as engine_pins  # noqa: E402
import studio_file_look as look  # noqa: E402
import studio_pack as pack  # noqa: E402
import studio_state as st  # noqa: E402
from test_telegram_studio_agent import BODY, env  # noqa: E402,F401

HANDLE = agent.handle
WORDS = "Это все файлы на новый пост про то как теперь поет химера хором, нужно собрать из всего один водиск кайфовый"
POST = {"title": "Химера поёт хором", "body_html": BODY, "media": "out/flight.mp4"}
ANSWER = "Собрал ролик из присланного: 48 секунд, звук родной."
DRAFT = "p20261224-204"
BUSY = {"percent": 64, "week": 11, "reset": "20:00 UTC", "seconds": 600}
MB = 1024 * 1024
HEAVY = 30 * MB


class Chat:
    """Личка студии. ``shown`` — что Шифу видит сейчас, по номерам сообщений; ``keyboards`` — кнопки под ними."""

    def __init__(self):
        self.updates, self.downloads, self.media = [], [], []
        self.shown, self.keyboards, self.failures = {}, {}, {}
        self.last = 400

    def number(self):
        self.last += 1  # в личке один счёт на обоих: сообщения Шифу и студии идут подряд
        return self.last

    def _put(self, text, keyboard):
        number = self.number()
        self.shown[number], self.keyboards[number] = text, keyboard
        return {"ok": True, "result": {"message_id": number}}

    def get_updates(self, offset, timeout=30):
        updates, self.updates = self.updates, []
        return [update for update in updates if update["update_id"] >= offset]

    def answer_callback(self, callback_id, text=""):
        return {"ok": True}

    def send_chat_action(self, chat_id, action):
        return {"ok": True}

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        return self._put(text, keyboard)

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.media.append(Path(path))
        return self._put(caption, keyboard)

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        assert message_id in self.shown, "правят сообщение, которого в чате нет"
        self.shown[message_id], self.keyboards[message_id] = text, keyboard
        return {"ok": True}

    def delete_message(self, chat_id, message_id):
        del self.shown[message_id]
        return {"ok": True}

    def get_file(self, file_id):
        if self.failures.get(file_id):
            self.failures[file_id] -= 1
            return {"ok": False, "description": "Bad Gateway"}
        return {"ok": True, "result": {"file_path": f"videos/{file_id}.mp4", "file_size": 4 * MB}}

    def download_file(self, file_path, dest):
        self.downloads.append(Path(file_path).stem)
        dest.write_bytes(file_path.encode())
        return ""

    def buttons(self):
        """Кнопки вопроса о файлах, которые Шифу видит сейчас: (подпись, данные, номер сообщения)."""
        shown = [(number, (self.keyboards[number] or {}).get("inline_keyboard", [])) for number in self.shown]
        keys = [(key, number) for number, rows in shown for row in rows for key in row]
        asked = [(key["text"], key["callback_data"], number) for key, number in keys]
        return [row for row in asked if row[1].endswith(f":{cs.ACTION_PACK}")]


class Jobs:
    """Исполнитель студии в одном потоке: ответы — сразу, работы — по очереди; ключ занят, пока работа не кончилась."""

    def __init__(self, day):
        self.day, self.queue, self.keys = day, [], set()

    def claim(self, key):
        free = key not in self.keys
        self.keys.add(key)
        return free

    def submit(self, key, func, *args):
        if key == "reply":
            func(*args)
            return
        self.keys.add(key)
        self.queue.append((key, func, args))

    def step(self):
        key, func, args = self.queue.pop(0)
        func(*args, **({"sleep": self.day.sleep} if func is agent._loop else {}))
        self.keys.discard(key)


class News:
    """Пауза пачки: пока она ждёт тишины, часы идут и приходят письма Шифу; новое будит её раньше срока."""

    def __init__(self, day):
        self.day, self.flag = day, False

    def set(self):
        self.flag = True

    def clear(self):
        self.flag = False

    def wait(self, seconds):
        end = self.day.now + seconds
        while not self.flag and self.day.mail and self.day.mail[0][0] <= end:
            self.day.deliver()
        if not self.flag:
            self.day.now = end


class Day:
    """День студии: часы, письма Шифу по расписанию, сервис и агент. Ждать по-настоящему не нужно."""

    def __init__(self, folder, monkeypatch):
        self.monkeypatch, self.path, self.chat = monkeypatch, folder / "state.json", Chat()
        self.now, self.mail, self.log, self.timers = 1_800_000_000.0, [], [], []
        self.tasks, self.plans, self.window = [], [], None  # задачи агента; что он сделает; окно модели
        self.update_id = self.files = 0
        jobs = iter(f"a20261224-{number:06d}" for number in range(1, 100))
        monkeypatch.setattr(time, "time", lambda: self.now)
        monkeypatch.setattr(pack, "_NEWS", News(self))
        monkeypatch.setattr(agent, "job_id", lambda: next(jobs))
        monkeypatch.setattr(agent, "handle", functools.partial(HANDLE, runner=self._hermes, quota=lambda: self.window))
        monkeypatch.setattr(agent.sp.ChatAction, "set", lambda self, action: None)
        monkeypatch.setattr(agent, "_wake", lambda wait, *_args: self.timers.append(wait) if wait else None)
        self.restart()

    def restart(self):
        """Выкатка: процесс новый, от прежнего осталось только состояние на диске."""
        self.jobs = Jobs(self)
        self.monkeypatch.setattr(agent, "_WORKER", {"running": False, "timer": None})
        self.monkeypatch.setattr(pack, "_WORKER", {"running": False})
        cs._resume_all(self.chat, self.path, self.jobs, self.log.append)

    # ---- Шифу

    def say(self, text, after=0.0, reply_to=None):
        return self._message(after, reply_to, text=text)

    def video(self, seconds, size=4 * MB, after=0.0, caption="", reply_to=None):
        self.files += 1
        media = {"file_id": f"file_{self.files}", "file_size": size, "duration": seconds}
        return self._message(after, reply_to, video=media, caption=caption)

    def _message(self, after, reply_to, **fields):
        """Сообщение через ``after`` с после прошлого; номер оно получает, когда приходит."""
        message = {"chat": {"id": 1, "type": "private"}, "from": {"id": 1}, **fields}

        def arrive():
            message.update(message_id=self.chat.number(), date=int(self.now))
            if reply_to is not None:
                number = reply_to["message_id"] if isinstance(reply_to, dict) else reply_to
                message["reply_to_message"] = {"message_id": number}
            return {"message": message}

        self._at(after, arrive)
        return message

    def press(self, label, after=0.0):
        def arrive():
            data, number = next((data, number) for text, data, number in self.chat.buttons() if text.startswith(label))
            message = {"chat": {"id": 1}, "message_id": number}
            return {"callback_query": {"id": "1", "from": {"id": 1}, "message": message, "data": data}}

        self._at(after, arrive)

    def _at(self, after, arrive):
        self.mail.append((max([self.now, *(when for when, _arrive in self.mail)]) + after, arrive))

    # ---- ход времени

    def deliver(self):
        when, arrive = self.mail.pop(0)
        self.now, self.update_id = max(self.now, when), self.update_id + 1
        self.chat.updates = [dict(arrive(), update_id=self.update_id)]
        cs.poll_once(self.chat, self.path, timeout=0, out=self.log.append, runner=self.jobs)

    def sleep(self, seconds):
        end = self.now + seconds
        while self.mail and self.mail[0][0] <= end:
            self.deliver()
        self.now = max(self.now, end)

    def work(self):
        while self.jobs.queue:
            self.jobs.step()

    def play(self):
        """До конца: работы, а когда их нет — следующее письмо."""
        while self.jobs.queue or self.mail:
            self.work()
            if self.mail:
                self.deliver()

    # ---- агент

    def _hermes(self, cmd, **_kwargs):
        """Что сделает агент — ``plans`` по очереди: пост, слова без поста или None (упал). Плана нет — пост."""
        root = Path(cmd[cmd.index("--in") + 1])
        self.tasks.append((root / "prompt.md").read_text(encoding="utf-8"))
        plan = self.plans.pop(0) if self.plans else POST
        made = plan() if callable(plan) else plan
        if made is None:
            return subprocess.CompletedProcess(cmd, 1, "", "HTTP 529: overloaded")
        answer = made if isinstance(made, str) else ANSWER
        (root / "out" / "answer.txt").write_text(answer, encoding="utf-8")
        if isinstance(made, dict):
            (root / "out" / "flight.mp4").write_bytes(b"\x00" * 2048)
            (root / "out" / "post.json").write_text(json.dumps(made, ensure_ascii=False), encoding="utf-8")
        return subprocess.CompletedProcess(cmd, 0, "готово", "")

    # ---- что видно

    def draft(self, post_id=DRAFT, title="Теперь Химера поёт хором", age=0.0):
        """Черновик на обсуждении: Шифу видит его в чате с кнопками. Возвращает номер сообщения."""
        number = self.chat.send_message(1, title)["result"]["message_id"]
        record = {"id": post_id, "title": title, "body_html": BODY, "status": "proposed", "message_id": number,
                  "message_kind": "text", "active_at": self.now - age}  # fmt: skip
        with st.state_transaction(self.path) as state:
            state.setdefault("posts", {})[post_id] = record
        return number

    def state(self):
        return st.load_state(self.path)

    def texts(self):
        """Что Шифу видит сейчас, кроме индикаторов работы."""
        return [text for text in self.chat.shown.values() if not text.startswith("<b>Студия:")]

    def last_task(self):
        """Последняя задача агента без брифа."""
        return self.tasks[-1].split("## Задача", 1)[1]


@pytest.fixture
def day(env, monkeypatch):  # noqa: F811
    monkeypatch.setenv(agent.ENABLE_ENV, "1")
    service = Day(env[0], monkeypatch)
    yield service
    assert not [line for line in service.log if "не удалось:" in line or "упал" in line], "сбой в журнале студии"


def given(task):
    """Файлы Шифу в задаче агента — по именам, в том порядке, в каком названы."""
    lines = [line for line in task.splitlines() if line.startswith("- /jobs/") and "/in/" in line]
    return [line.split("/in/", 1)[1].split(" ", 1)[0] for line in lines]


def named(*messages):
    """Имена файлов в задаче по сообщениям, в которых они пришли."""
    return [f"{message['message_id']}-{message['video']['file_id']}.mp4" for message in messages]


# --------------------------------------------------------------------------- одна пачка — одна задача


def test_ten_videos_and_the_words_after_them_are_one_task(day):
    """24.12 как было: паузы до 48 с, четыре видео тяжелее 20 МБ, слова — через полминуты после последнего."""
    sent = [(53, HEAVY, 0), (99, HEAVY, 20), (77, MB, 48), (115, HEAVY, 15), (64, MB, 5), (105, HEAVY, 41), (21, MB, 3),
            (141, MB, 4), (152, MB, 35), (99, MB, 9)]  # fmt: skip
    videos = [day.video(seconds, size=size, after=after) for seconds, size, after in sent]
    day.say(WORDS, after=33)
    day.play()
    (task,) = day.tasks
    light = [video for video, (_seconds, size, _after) in zip(videos, sent) if size < HEAVY]
    assert given(task) == named(*light) and f"«{WORDS}»" in task
    assert "Не скачались (боту доступны файлы до 20 МБ), Шифу об этом уже сказано: 0:53, 1:55, 1:45." in task
    # Шифу: вопросов в чате не осталось — на месте последнего то, что ушло в работу; ниже один черновик и ответ
    said = (
        "Беру в работу 6 файлов. Без этих: 0:53, 1:55, 1:45 — тяжелее 20 МБ, боту не скачать. "
        "1:39 посчитал копией того, что не скачалось."  # последнее видео — той же длины, что и второе, тяжёлое
    )
    assert [text for text in day.texts() if "файл" in text] == [said] and not day.chat.buttons()
    assert len(day.chat.media) == 1 and day.texts()[-1] == ANSWER
    assert not day.state().get(pack.KEY) and not day.state().get(agent.QUEUE)
    assert sorted(day.chat.downloads) == sorted(video["video"]["file_id"] for video in light), "каждый скачан один раз"


def test_words_said_before_the_files_wait_for_them(day):
    """«Сейчас пришлю…» — агент ещё не начал: просьба и файлы — одна задача, вопросов нет."""
    words = "Сейчас пришлю два видео, собери из них ролик про хор"
    day.say(words)
    videos = [day.video(30, after=8), day.video(40, after=10)]
    day.play()
    (task,) = day.tasks
    assert given(task) == named(*videos) and f"«{words}»" in task
    assert [text for text in day.texts() if "файл" in text] == [], "ни вопроса, ни «беру»: всё скачалось и ясно"


def test_old_words_waiting_for_the_agent_are_not_about_the_new_file(day):
    """Агент занят, просьба о другом ждёт очереди десять минут — присланное потом видео её не забирает."""

    def meanwhile():
        day.say("Напиши пост про новый лидар")
        day.video(30, after=600)
        day.sleep(700)
        day.work()
        return POST

    day.plans = [meanwhile]
    day.say("Сделай пост про зрение робота")
    day.play()
    assert len(day.tasks) == 2 and "«Напиши пост про новый лидар»" in day.last_task() and not given(day.last_task())
    assert len(day.state()[pack.KEY]["files"]) == 1 and day.chat.buttons(), "видео ждёт своих слов"


def test_a_caption_is_the_words(day):
    videos = [day.video(30, caption="Собери из этих двух один ролик"), day.video(40, after=2)]
    day.play()
    (task,) = day.tasks
    assert given(task) == named(*videos) and "байт) — подпись: «Собери из этих двух один ролик»" in task
    assert not [text for text in day.texts() if text.startswith("Получил")], "подпись есть — спрашивать не о чем"


def test_a_late_file_joins_until_the_agent_starts(day):
    """Слова сказаны между файлами: работа ждёт минуту тишины после последнего файла, а не после слов."""
    first = day.video(30)
    day.say("Собери из них ролик", after=5)
    second = day.video(40, after=50)
    third = day.video(50, after=50)
    day.play()
    (task,) = day.tasks
    assert given(task) == named(first, second, third)


def test_files_and_words_that_came_apart_are_named_so(day):
    """Утренний файл остался без ответа, а через сорок минут пришли новые со словами — агент узнаёт, какие о чём."""
    day.video(30)
    day.video(40, after=40 * 60)
    day.say("Сделай пост из этого", after=5)
    day.play()
    (task,) = day.tasks
    first, second = [line for line in task.splitlines() if line.startswith("- /jobs/") and "/in/" in line]
    assert ", прислан 41 мин назад)" in first and ", прислан 1 мин назад)" in second
    assert "Файлы пришли в разное время: слова Шифу — прежде всего о последних." in task


def test_half_a_day_later_it_is_a_new_pack(day):
    day.video(30)
    fresh = day.video(40, after=pack.OPEN + 60)
    day.say("Собери пост", after=5)
    day.play()
    (task,) = day.tasks
    assert given(task) == named(fresh)


# --------------------------------------------------------------------------- вопрос


def test_one_question_about_all_files_and_a_lighter_copy_takes_its_place(day):
    day.video(30)
    day.video(99, size=HEAVY, after=2)
    day.play()
    (question,) = day.texts()
    assert question == (
        "Получил 2 файла, скачал 1. Тяжелее 20 МБ боту не скачать: 1:39 — пришли его качеством пониже, добавлю. "
        "Напиши, какой пост с ним сделать, или жми кнопку."
    )
    assert [text for text, _data, _number in day.chat.buttons()] == [pack.NEW_POST] and day.tasks == []
    day.video(100, after=600)  # сжатая копия: длительность та же с точностью до секунды
    day.play()
    asked = (
        "Получил 2 файла. 1:40 посчитал копией того, что не скачалось. "
        "Напиши, какой пост из них собрать, или жми кнопку."
    )
    assert day.texts() == [asked], "прежний вопрос убран"
    assert [item["media"]["seconds"] for item in day.state()[pack.KEY]["files"]] == [30, 100]


def test_a_video_of_the_same_length_is_another_file_when_the_first_one_is_here(day):
    videos = [day.video(30), day.video(30, after=1)]
    day.say("Собери ролик", after=1)
    day.play()
    assert given(day.last_task()) == named(*videos)


def test_all_files_too_heavy_with_words_wait_for_a_lighter_copy(day):
    day.video(53, size=HEAVY)
    day.video(99, size=HEAVY, after=3)
    day.say(WORDS, after=2)
    day.play()
    assert day.texts() == [
        "Получил 2 файла. Тяжелее 20 МБ боту не скачать: 0:53, 1:39 — пришли их качеством пониже, добавлю. "
        "Слова записал: придёт файл — сразу соберу."
    ]
    assert not day.chat.buttons() and day.tasks == [], "собирать не из чего: кнопок нет, агент не запущен"
    light = day.video(53, after=300)
    day.play()
    (task,) = day.tasks
    assert given(task) == named(light) and f"«{WORDS}»" in task and "уже сказано: 1:39." in task


def test_words_after_the_refusal_start_the_agent_without_the_files(day):
    day.video(53, size=HEAVY, caption="Хор поёт")
    day.say("Ладно, сделай пост без видео", after=120)
    day.play()
    (task,) = day.tasks
    assert given(task) == [] and "«Ладно, сделай пост без видео»" in task and "уже сказано: 0:53." in task
    assert "Беру в работу твои слова, файлов нет. Без этих: 0:53 — тяжелее 20 МБ, боту не скачать." in day.texts()


def test_a_copy_is_named_even_when_there_was_no_question(day):
    """Вдруг это другая запись той же длины: что студия её заменила, Шифу узнаёт сразу."""
    day.video(99, size=HEAVY)
    light = day.video(100, after=3)
    day.say("Собери ролик", after=2)
    day.play()
    assert given(day.last_task()) == named(light)
    assert "Беру в работу 1 файл. 1:40 посчитал копией того, что не скачалось." in day.texts()


def test_a_refusal_for_weight_is_not_asked_twice(day, monkeypatch):
    """Размера в сообщении нет, о тяжести говорит сам Telegram: повтор ничего не даст."""
    asked = []

    def too_big(file_id):
        asked.append(file_id)
        return {"ok": False, "description": "Bad Request: file is too big"}

    monkeypatch.setattr(day.chat, "get_file", too_big)
    day.video(53, size=0)
    day.play()
    assert asked == ["file_1"] and "Тяжелее 20 МБ боту не скачать: 0:53" in day.texts()[0]


def test_a_network_failure_is_retried_and_only_then_named(day):
    day.chat.failures = {"file_1": 1, "file_2": 2}
    first, second = day.video(30), day.video(64, after=1)
    day.play()
    assert day.texts() == [
        "Получил 2 файла, скачал 1. Из-за сбоя не скачалось: 1:04 — пришли ещё раз. "
        "Напиши, какой пост с ним сделать, или жми кнопку."
    ]
    again = day.video(64, after=60)
    day.say("Собери ролик", after=1)
    day.play()
    assert given(day.last_task()) == named(first, again) and named(second)[0] not in day.last_task()


# --------------------------------------------------------------------------- кнопки и ответы


def test_the_new_post_button_is_about_a_new_post(day):
    """Рядом свежий черновик: слова могли быть и о нём, кнопка «новый пост» — нет."""
    day.draft()
    videos = [day.video(30), day.video(40, after=1)]
    day.press(pack.NEW_POST, after=45)
    day.play()
    (task,) = day.tasks
    assert given(task) == named(*videos) and f"«{pack.NEW_POST}»" in task
    assert "Черновики на обсуждении" not in task.split("## Задача", 1)[1]
    assert "Беру в работу 2 файла." in day.texts() and not day.chat.buttons()


def test_after_the_button_nothing_is_waited_for(day):
    """Кнопка — ответ на вопрос: минута тишины «вдруг пришлёт ещё» уже не нужна."""
    started, asked_at = [], day.now + pack.ASK_AFTER
    day.plans = [lambda: started.append(day.now) or POST]
    day.video(30)
    day.press(pack.NEW_POST, after=pack.ASK_AFTER + 1)
    day.play()
    assert started == [asked_at + 1 + agent.SETTLE]


def test_the_words_may_be_about_the_draft_shown_just_now(day):
    day.draft()
    day.video(30)
    day.say("Собери заново вот с этим", after=5)
    day.play()
    task = day.last_task()
    assert f"- {DRAFT} «Теперь Химера поёт хором» — речь о нём, если слова Шифу не просят новый пост" in task


def test_the_draft_button_sends_all_files_into_that_draft(day):
    number = day.draft()
    day.draft("p20261220-1", "Старый черновик", age=86400)
    videos = [day.video(30), day.video(40, after=1)]
    day.plans = [dict(POST, replaces=DRAFT)]
    day.press(f"{DRAFT}: Теперь Химера", after=45)
    day.play()
    (task,) = day.tasks
    assert given(task) == named(*videos) and f"«{pack.INTO_DRAFT}»" in task
    assert f"- {DRAFT} «" in task and "p20261220-1" not in task.split("## Задача", 1)[1]
    posts = day.state()["posts"]
    assert sorted(posts) == ["p20261220-1", DRAFT] and posts[DRAFT]["title"] == "Химера поёт хором"
    assert number not in day.chat.shown and posts[DRAFT]["message_id"] in day.chat.shown, "черновик в чате один"


@pytest.mark.parametrize("way", ["reply", "button"])
def test_one_file_without_words_becomes_the_media_of_the_draft(day, way):
    """Файл один и черновик назван — агент не нужен: файл уже скачан и встаёт в черновик."""
    number = day.draft()
    if way == "reply":
        video = day.video(30, reply_to=number)
    else:
        video = day.video(30)
        day.press(DRAFT, after=45)
    day.play()
    assert day.tasks == [] and day.chat.downloads == ["file_1"], "второй раз не качаем"
    record = day.state()["posts"][DRAFT]
    assert Path(record["media_path"]).name == named(video)[0] == day.chat.media[0].name
    assert number not in day.chat.shown and record["message_id"] in day.chat.shown
    assert not day.state().get(pack.KEY) and not day.chat.buttons()
    assert (f"Ставлю в черновик {DRAFT}." in day.texts()) is (way == "button")


def test_a_file_for_a_draft_in_work_says_so(day):
    number = day.draft()
    day.jobs.claim(f"post:{DRAFT}")  # «Короче» ещё переписывает его
    day.video(30, reply_to=number)
    day.play()
    assert day.texts()[-1] == pack.BUSY and not day.state()["posts"][DRAFT].get("media_path")


def test_a_button_whose_files_are_gone_says_so(day):
    day.video(30)
    day.play()
    day.now += pack.OPEN + 60
    day.press(pack.NEW_POST)
    day.play()
    assert day.tasks == [] and day.texts()[-1] == pack.LOST


def test_a_refusal_drops_the_pack(day):
    day.video(30)
    day.say("Не надо, передумал", after=40)
    day.play()
    assert day.tasks == [] and day.texts()[-1] == pack.CANCELLED and not day.state().get(pack.KEY)


def test_a_refusal_in_reply_to_a_draft_is_not_about_the_files(day):
    number = day.draft()
    day.video(30)
    day.say("Не надо", after=pack.DRAFT_FIRST + 60, reply_to=number)
    day.play()
    assert pack.CANCELLED not in day.texts() and len(day.state()[pack.KEY]["files"]) == 1


@pytest.mark.parametrize("words", ["Опубликуй", "Пришли пост"])
def test_a_command_to_the_drafts_leaves_the_files_waiting(day, words):
    day.draft()
    day.video(30)
    day.say(words, after=40)
    day.play()
    assert day.tasks == [] and len(day.state()[pack.KEY]["files"]) == 1 and not day.state()[pack.KEY]["notes"]


def test_an_answer_to_a_draft_right_after_the_files_is_about_both(day):
    number = day.draft()
    video = day.video(30)
    day.say("вот это сюда добавь", after=5, reply_to=number)
    day.play()
    (task,) = day.tasks
    assert given(task) == named(video) and f"- {DRAFT} «" in task and "«вот это сюда добавь»" in task


def test_an_answer_to_a_draft_much_later_is_about_the_draft_alone(day):
    number = day.draft()
    day.video(30)
    day.say("сделай пободрее", after=pack.DRAFT_FIRST + 60, reply_to=number)
    day.play()
    (task,) = day.tasks
    assert given(task) == [] and f"- {DRAFT} «Теперь Химера поёт хором» — Шифу говорит о нём" in task
    assert len(day.state()[pack.KEY]["files"]) == 1, "файлы ждут своих слов"


def test_shorter_after_a_new_draft_is_about_the_draft(day):
    """Файл лежит без слов, позже пришёл черновик: «короче» — о черновике, а «собери» — о файле."""
    day.video(30)
    day.play()
    day.now += 60
    day.draft()
    day.say("Короче")
    day.play()
    assert given(day.last_task()) == [] and f"- {DRAFT} «" in day.last_task()
    day.say("Собери пост из этого видео")
    day.play()
    assert len(given(day.last_task())) == 1


def test_an_answer_to_the_file_is_about_the_file_even_when_it_reads_like_a_command(day):
    day.draft()
    video = day.video(30)
    day.say("Опубликуй это отдельным постом", after=5, reply_to=video)
    day.play()
    assert given(day.last_task()) == named(video)


# --------------------------------------------------------------------------- агент не справился, занят или прерван


def test_after_a_failure_the_files_and_words_come_back(day):
    """Агент упал: Шифу не присылает десять видео заново. Само по себе ничего не повторяется."""
    day.plans = [None, None]
    videos = [day.video(30), day.video(40, after=1)]
    day.say("Собери ролик про хор", after=2)
    day.play()
    assert len(day.tasks) == 1 and day.texts() == [agent.FILES_KEPT], "без вопроса «какой пост»: слова уже сказаны"
    day.say("Попробуй ещё", after=300)
    day.play()
    assert len(day.tasks) == 2 and day.texts().count(agent.FILES_KEPT) == 2
    day.say("И ещё раз", after=300)
    day.play()
    task = day.last_task()
    assert len(day.tasks) == 3 and given(task) == named(*videos) and len(day.chat.media) == 1
    assert "«Собери ролик про хор»\n«Попробуй ещё»\n«И ещё раз»" in task
    assert len(day.chat.downloads) == 2 and not day.state().get(pack.KEY)


def test_an_answer_without_a_post_keeps_the_files_quietly(day):
    question = "Поставить первой Нирвану или Металлику?"
    day.plans = [question]
    video = day.video(30, caption="Собери ролик")
    day.play()
    assert day.texts() == [question]
    day.say("Нирвану", after=60)
    day.play()
    assert given(day.last_task()) == named(video) and "«Нирвану»" in day.last_task()
    assert "подпись: «Собери ролик»" in day.last_task()


def test_words_said_while_the_agent_works_get_the_files_if_there_is_no_post(day):
    def meanwhile():
        day.say("И добавь титры с названиями")
        day.sleep(30)
        return None

    day.plans = [meanwhile]
    video = day.video(30, caption="Собери ролик")
    day.play()
    assert "Принял. Сейчас работаю над «Собери ролик», это сделаю следующим. Допишешь до того — войдёт туда же." in (
        day.texts()
    )
    assert len(day.tasks) == 2 and given(day.last_task()) == named(video) and agent.FILES_KEPT not in day.texts()
    assert not day.state().get(pack.KEY)


def test_words_said_while_the_agent_works_are_about_its_draft(day):
    def meanwhile():
        day.say("Только покороче, секунд двадцать")
        day.sleep(30)
        return POST

    day.plans = [meanwhile]
    day.video(30, caption="Собери ролик")
    day.play()
    assert len(day.tasks) == 2 and "- p20261224-000001 «Химера поёт хором» — Шифу говорит о нём" in day.last_task()
    assert given(day.last_task()) == []


def test_files_sent_while_the_agent_works_are_the_next_pack(day):
    late = []

    def meanwhile():
        late.append(day.video(64, caption="Ещё вот это, отдельным постом"))
        day.sleep(100)
        day.work()
        return None

    day.plans = [meanwhile]
    first = day.video(30, caption="Собери ролик")
    day.play()
    assert len(day.tasks) == 2 and given(day.last_task()) == named(first, *late), "пост не вышел — его файл не потерян"


def test_words_said_later_follow_the_ones_that_failed(day):
    """Пока агент работал и упал, Шифу прислал ещё файл со словами: в новой задаче всё по порядку разговора."""
    late = []

    def meanwhile():
        late.append(day.video(64))
        day.say("И этот туда же", after=5)
        day.sleep(10)
        return None

    day.plans = [meanwhile]
    first = day.video(30)
    day.say("Собери ролик про хор", after=2)
    day.play()
    assert len(day.tasks) == 2 and given(day.last_task()) == named(first, *late)
    assert "«Собери ролик про хор»\n«И этот туда же»" in day.last_task()


def test_a_request_put_off_by_the_window_is_not_about_the_next_file(day):
    """Окно модели занято, просьба отложена, и Шифу об этом сказано — присланное потом видео её не забирает."""
    day.window = BUSY
    day.say("Напиши пост про новый лидар")
    day.play()
    day.video(30, after=1)
    day.play()
    (task,) = day.state()[agent.QUEUE]
    assert task["notes"] == ["Напиши пост про новый лидар"] and not task["files"] and task["after"]
    assert not day.state()[pack.KEY]["notes"] and day.chat.buttons(), "о видео — свой вопрос"


def test_a_busy_model_window_keeps_the_files(day):
    day.window = BUSY
    video = day.video(30, caption="Собери ролик")
    day.play()
    assert day.tasks == [] and day.timers == [BUSY["seconds"] + 120] and agent.FILES_KEPT not in day.texts()
    day.window = None
    day.sleep(day.timers[0])
    agent._start(day.chat, day.path, day.jobs, day.log.append)
    day.play()
    assert given(day.last_task()) == named(video)


@pytest.mark.parametrize("moment", ["до скачивания", "ждёт слов", "слова сказаны"])
def test_a_restart_does_not_lose_the_pack(day, moment):
    """Выкатка кода студии перезапускает сервис в любой момент."""
    video = day.video(30)
    day.deliver()
    if moment != "до скачивания":
        day.jobs.step()
    if moment == "слова сказаны":
        day.say("Собери ролик")
        day.deliver()
    day.restart()
    day.play()
    assert len(day.chat.downloads) == 1, "скачанное второй раз не качаем"
    if moment != "слова сказаны":
        assert day.tasks == [] and len(day.chat.buttons()) == 1, "вопрос один"
        day.say("Собери ролик", after=60)
        day.play()
    (task,) = day.tasks
    assert given(task) == named(video) and "«Собери ролик»" in task


def test_the_worker_that_waits_hears_about_the_new_file_at_once(day, monkeypatch):
    news = News(day)
    monkeypatch.setattr(pack, "_NEWS", news)
    monkeypatch.setattr(pack, "_WORKER", {"running": True})
    pack.start(day.chat, day.path, day.jobs, day.log.append)
    assert news.flag and not day.jobs.queue, "второй разбор не нужен"


# --------------------------------------------------------------------------- что агент знает о файлах


def test_the_agent_reads_what_is_seen_and_heard(day, monkeypatch):
    """24.12 агент не знал, где в записи поют, и подложил чужую мелодию."""
    about = {"what": "видео", "bytes": 1, "errors": [], "seconds": 77.0, "size": [480, 852], "sound": True,
             "loud": [[0, 4], [10, 77]], "peak": [26, 36], "speech": [[0.0, 3.5, "спой Нирвану хором"]],
             "seen": "Светятся глаза и рот робота.", "people": True, "screen_text": ""}  # fmt: skip
    robot = [[0, 4, "говорят роботу «робот спой нирвану хором»"], [10, 77, "поёт хор «Come As You Are»"]]
    monkeypatch.setenv("STUDIO_FILE_LOOK", "1")
    monkeypatch.setattr(look, "describe", lambda path, out_dir: dict(about))
    monkeypatch.setattr(agent.robot_log, "attach", lambda files: [item["about"].update(robot=robot) for item in files])
    video = day.video(77, caption="Собери ролик")
    day.play()
    task = day.last_task()
    first = task.index(named(video)[0])
    assert task.index("  видео 77 с, 480×852, со звуком") > first
    assert "  речь (распознана автоматически, слова могут быть неверны): 0–3.5 с «спой Нирвану хором»" in task
    assert (
        "  по журналу робота (слова и названия точные, время ±2 с): 0–4 с говорят роботу «робот спой нирвану хором»; "
        "10–77 с поёт хор «Come As You Are»\n"
    ) in task
    assert "  звучит: 0–4, 10–77 с; громче всего 26–36 с" in task
    progress = [text for text in day.chat.shown.values() if text.startswith("<b>Студия:")][-1]
    assert "Готово: черновик выше, кнопки на нём. Модель видит в кадре людей — проверь до публикации" in progress


def test_the_brief_tells_how_to_make_one_reel_with_the_native_sound():
    brief = agent.BRIEF.read_text(encoding="utf-8")
    assert "Пачка файлов от Шифу" in brief and "--own-sound" in brief
    assert engine_pins.pinned_pr() >= 47, "--own-sound есть в движке с PR #47"
    assert "«по журналу робота»" in brief, "теми же словами, что в задаче (studio_file_look.told)"


def test_a_file_of_shifu_can_be_the_media_as_is(env):  # noqa: F811
    folder, _scan = env
    root = agent.prepare("a1", ["поставь как есть"], [], [])
    (root / "in" / "440-file_23.mp4").write_bytes(b"\x00" * 2048)
    (root / "out" / "post.json").write_text(json.dumps(dict(POST, media="in/440-file_23.mp4")), encoding="utf-8")
    _answer, post, found = agent.collect(root)
    assert found == [] and post["media_path"] == str((root / "in" / "440-file_23.mp4").resolve())


# --------------------------------------------------------------------------- что не пачка


def test_a_track_is_music_until_there_is_a_pack(day):
    audio = {"file_id": "song", "file_size": MB, "duration": 180, "file_name": "song.mp3"}
    day._message(0, None, audio=audio)
    day.play()
    assert day.state()["music"]["name"].endswith("song.mp3") and not day.state().get(pack.KEY)
    day.video(30, after=60)
    day._message(5, None, audio=dict(audio, file_id="other", file_name="other.mp3"))
    day.say("Собери ролик под этот трек", after=5)
    day.play()
    assert [name.split("-", 1)[1] for name in given(day.last_task())] == ["file_1.mp4", "other.mp3"]


def test_without_the_agent_files_go_the_old_way(day, monkeypatch):
    monkeypatch.setenv(agent.ENABLE_ENV, "0")
    day.video(30, caption="Робот поёт хором")
    day.deliver()
    ((key, func, _args),) = day.jobs.queue
    assert func is pack.inbox.attach_job and key.startswith("file:") and pack.KEY not in day.state()
