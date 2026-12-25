#!/usr/bin/env python3
"""Порядок очереди канала: что и когда выйдет, и перестановка постов по слову Шифу (#6310).

Разбор 24.12. Шифу одобрил пост про хор, и студия поставила его за четырьмя другими — на 05.01. «Поставь этот пост
раньше» она не умела: порядок одобрения и был порядком выхода, переставить посты мог только человек на хосте.

Порядок выхода — это сроки ``not_before`` в файлах очереди. Перестановка меняет сроки, а не файлы и не тексты:

  * посты расходятся по тем же слотам, новых дней не появляется (``redated``);
  * файлы и записи черновиков меняются вместе, под замком публикатора и замком состояния (``rearrange``);
  * посты из репозитория (номер меньше 900) студия не двигает: изменённый файл из git остановил бы studio-sync;
  * ответ Шифу — порядок, который публикатор увидит на диске, и кнопка «Вернуть как было».

Снятый с очереди пост (``withdraw``) не пропадает: он снова черновик на обсуждении, его можно править и одобрить заново.

Слова разбирает ``studio_queue_words``, решает код (ADR-0148). То же руками на хосте:

    python3 scripts/telegram/studio_queue.py                      # что и когда выйдет
    python3 scripts/telegram/studio_queue.py --say "хор первым"   # как студия поймёт слова; ничего не меняет
    python3 scripts/telegram/studio_queue.py --order 909 905      # эти посты первыми, остальные за ними
"""

from __future__ import annotations

import argparse
import fcntl
import json
import os
import sys
import time
from contextlib import contextmanager
from datetime import date, datetime
from pathlib import Path
from typing import Callable, Iterator, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_file_post as file_post  # noqa: E402
import studio_intent as intent  # noqa: E402
import studio_queue_words as words  # noqa: E402
import studio_state as st  # noqa: E402

LOCK = "/tmp/studio-publish.lock"  # замок публикатора (studio_publish.sh)
LOCK_WAIT = 240.0  # с: публикатор держит его, пока ролик уходит в Telegram
PENDING = "queue_request"  # ключ состояния: просьба, в которой Шифу выбирает пост кнопкой
UNDO = "queue_undo"  # ключ состояния: порядок до последней перестановки
SHOWN = 10  # постов в ответе
CHOICES = 6  # кнопок «какой пост?»
WEEKDAYS = ("пн", "вт", "ср", "чт", "пт", "сб", "вс")

APPROVE_FIRST = (
    "Этот пост ещё не в очереди: он на обсуждении. Нажми под ним «Опубликовать» — под моим ответом будет кнопка "
    "«Поставить первым»."
)
LOST = "Эту просьбу я уже выполнил или забыл. Напиши ещё раз, какой пост куда поставить."
UNCLEAR = "Не понял, какой порядок нужен, очередь не менял. Напиши проще, например: «пост про хор первым»."
EMPTY = "Очередь пуста: одобренных постов нет."


class Refused(ValueError):
    """Очередь не переставлена; текст — причина словами для Шифу."""


# --------------------------------------------------------------------------- порядок


def current(now: Optional[datetime] = None) -> list:
    """План выхода по файлам очереди: [(пост, слот)]."""
    return cs.publication_plan(lib.load_queue(cs.channel_queue()), now)


def redated(plan: list, order: list) -> list:
    """Новый порядок постов по слотам прежнего плана: [(пост, слот)].

    Пост на новом месте берёт слот этого места. Слот далеко, а ближе есть свободный — свободный: иначе пост, уступивший
    место тому, что ждал середины января, сам уехал бы туда. Кто места не менял, остаётся при своём слоте.
    """
    result: list = []
    for (before, slot), post in zip(plan, order):
        if post is not before and result:
            slot = min(slot, cs.next_slot(result[-1][1]))
        result.append((post, slot))
    return result


def ordered(posts: list, request: dict) -> list:
    """Посты в новом порядке по просьбе (поля — ``studio_queue_words.read``)."""
    if request["do"] == "head":
        return _head(posts, request["posts"])
    post = _find(posts, request["post"])
    rest = [item for item in posts if item is not post]
    if request["do"] == "swap":
        other = _find(posts, request["other"])
        swapped = {post.name: other, other.name: post}
        return [swapped.get(item.name, item) for item in posts]
    if request["do"] == "place":
        place = request["index"]
    elif request["do"] == "shift":
        place = max(0, posts.index(post) + request["by"])
    else:
        place = rest.index(_find(rest, request["other"])) + (request["do"] == "after")
    rest.insert(place, post)
    return rest


def _find(posts: list, name: str):
    found = next((post for post in posts if post.name == name), None)
    if found is None:
        raise Refused("Этого поста в очереди уже нет: он вышел или снят. Очередь не менял.")
    return found


def _head(posts: list, names: list) -> list:
    """Названные посты — первыми и в этом порядке, остальные — за ними, как стояли."""
    first = [post for name in names for post in posts if post.name == name]
    return first + [post for post in posts if post.name not in names]


@contextmanager
def publisher_lock(wait: float = LOCK_WAIT) -> Iterator[None]:
    """Замок публикатора: пост не уйдёт в канал посреди перестановки. Публикатор работает — ждём его."""
    until = time.monotonic() + wait
    with open(os.environ.get("STUDIO_PUBLISH_LOCK") or LOCK, "a+", encoding="utf-8") as lock:
        while True:
            try:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except OSError:
                if time.monotonic() >= until:
                    raise Refused("Прямо сейчас выходит пост, очередь не менял. Повтори через пару минут.") from None
                time.sleep(0.5)
        yield


def rearrange(state_path: Path, change: Callable[[list], list], now: Optional[datetime] = None) -> tuple:
    """Переставить очередь: ``change`` получает посты в порядке выхода и возвращает их же в новом.

    Возвращает (план до, план после); «после» прочитан с диска — это то, что увидит публикатор. Прежний порядок
    запоминается для «вернуть как было».
    """
    with publisher_lock(), st.state_transaction(state_path) as state:
        before = current(now)
        if _write(state, before, change([post for post, _slot in before])):
            state[UNDO] = {"order": [post.name for post, _slot in before], "at": time.time()}
        return before, current(now)


def _write(state: dict, before: list, order: list) -> list:
    """Сроки нового порядка — в файлы и в записи черновиков; возвращает сдвинутые посты. Зовётся под обоими замками."""
    moved = [(post, slot) for (post, slot), (old, _slot) in zip(redated(before, order), before) if post is not old]
    _own([post for post, _slot in moved])
    records = _records(state)
    for post, slot in moved:
        stamp = slot.strftime("%Y-%m-%dT%H:%M:%SZ")
        lib.set_front_matter(post.path, not_before=stamp)
        if post.name in records:
            records[post.name][1]["not_before"] = stamp
    return moved


def _own(posts: list) -> None:
    """Все посты — студии. Файл из git менять нельзя: на изменённом клоне studio-sync встаёт."""
    for post in posts:
        if lib.number_of(post) < cs.STUDIO_FIRST:
            raise Refused(
                f"Пост «{lib.headline(post.body)}» пришёл из репозитория: его срок меняют там, студия такие файлы не "
                "трогает. Очередь не менял."
            )


def withdraw(state_path: Path, names: list, now: Optional[datetime] = None) -> tuple:
    """Снять посты с очереди: они снова черновики на обсуждении, остальные подвигаются на их место.

    Файл очереди удаляется, а пост остаётся в записи черновика целиком: «Опубликовать» под ним соберёт файл заново.
    Возвращает (id снятых, план до, план после).
    """
    with publisher_lock(), st.state_transaction(state_path) as state:
        before = current(now)
        gone = [_find([post for post, _slot in before], name) for name in names]
        _own(gone)
        records = _records(state)
        lost = next((post for post in gone if not records.get(post.name, ("", {}))[1].get("body_html")), None)
        if lost is not None:
            raise Refused(f"У поста «{lib.headline(lost.body)}» нет черновика, снять его некуда. Очередь не менял.")
        _write(state, before, [post for post, _slot in before if post not in gone])
        for post in gone:
            record = records[post.name][1]
            for key in ("queue_file", "not_before", "queued_at"):
                record.pop(key, None)
            record.update(status="proposed", active_at=time.time())
            post.path.unlink()
        state.pop(UNDO, None)
        return [records[post.name][0] for post in gone], before, current(now)


def _records(state: dict) -> dict:
    """Имя файла очереди → (id черновика, его запись)."""
    return {
        Path(record["queue_file"]).name: (post_id, record)
        for post_id, record in (state.get("posts") or {}).items()
        if isinstance(record, dict) and record.get("queue_file")
    }


# --------------------------------------------------------------------------- слова и кнопки Шифу


def hears(state: dict, note: str, message: dict) -> Optional[dict]:
    """Просьба об очереди или None — слова о другом. Зовётся под замком состояния, без сети.

    Рядом с очередью у Шифу бывает и другая работа: черновик показан только что, присланные файлы ждут слов. Тогда
    «хор первым» может быть о кадрах — просьба об очереди только та, где названы «пост» или «очередь».
    """
    plan = current()
    reply = message.get("reply_to_message") or {}
    about, since = _about(state, reply, plan)
    undo = time.time() - float((state.get(UNDO) or {}).get("at") or 0) <= intent.LAST_SHOWN_WINDOW
    request = words.read(note, plan, about, undo=undo)
    if request is None or request["do"] == "undo":
        return request
    busy = _other_work(state, note, reply.get("message_id"), since)
    if request.get("post", "") or request.get("choice", True):  # пост назван — или просьба не об одном посте
        return request if request["named"] or not busy else None
    if busy:
        return {"do": "approve"} if request["do"] in ("place", "offer") else None
    return dict(request, choice=[post.name for post, _slot in plan if post.name != request.get("other")])


def _about(state: dict, reply: dict, plan: list) -> tuple:
    """(пост, о котором речь и без названия; с какого момента, эпоха). Шифу ответил на сообщение о нём — «сейчас»;
    без ответа — последний одобренный за ``LAST_SHOWN_WINDOW``."""
    quoted, now = str(reply.get("text") or reply.get("caption") or ""), time.time()
    records, approved = _records(state), [(0.0, "")]
    for post, _slot in plan:
        post_id, record = records.get(post.name, ("", {}))
        if not post_id:
            continue
        if reply and (reply.get("message_id") in intent.message_ids(record) or post_id in quoted):
            return post.name, now
        at = float(record.get("queued_at") or 0)
        if not reply and now - at <= intent.LAST_SHOWN_WINDOW:
            approved.append((at, post.name))
    since, name = max(approved)
    return name, since


def _other_work(state: dict, note: str, reply_to: Optional[int], since: float) -> bool:
    """Позже ``since`` Шифу занялся другим: ответил на черновик, получил его или прислал файлы и ещё не сказал о них."""
    import studio_pack  # здесь: он тянет studio_agent

    fresh = max(since, time.time() - intent.LAST_SHOWN_WINDOW)
    for _post_id, record in intent.drafts(state):
        if reply_to in intent.message_ids(record) or intent.activity(record) > fresh:
            return True
    files = studio_pack.opened(state)
    return bool(files and files["at"] > since) or file_post.takes(state, note, reply_to)


def pressed(state: dict, item: str, action: str) -> dict:
    """Кнопка → просьба: «Поставить первым», выбранный пост, «Вернуть как было». Зовётся под замком состояния."""
    if action == "undo":
        return {"do": "undo"}
    try:
        name = next((post.name for post, _slot in current() if str(lib.number_of(post)) == item), item)
    except (OSError, ValueError):
        name = item  # очередь не читается: об этом Шифу скажет сама работа
    if action == "first":
        return {"do": "place", "index": 0, "post": name}
    request = state.pop(PENDING, None)
    return dict(request, post=name) if request else {"do": "lost"}


def first_button(state: dict, post_id: str) -> Optional[dict]:
    """«Поставить первым» под ответом об одобрении. Пост и так первый или в очередь не встал — кнопки нет."""
    name = Path(((state.get("posts") or {}).get(post_id) or {}).get("queue_file") or "").name
    try:
        waiting = [post.name for post, _slot in current()][1:]
    except (OSError, ValueError):
        return None
    return cs.keyboard([[_button("Поставить первым", name, "first")]]) if name in waiting else None


def _button(text: str, name: str, action: str) -> dict:
    return {"text": text[:60], "callback_data": f"studio:queue:{lib.queue_number(name)}:{action}"}


# --------------------------------------------------------------------------- ответ


def listing(plan: list, before: list = ()) -> str:
    """Порядок выхода строками; у сдвинутых постов — прежний день."""
    if not plan:
        return EMPTY
    was = {post.name: slot for post, slot in before}
    lines = []
    for post, slot in plan[:SHOWN]:
        old = was.get(post.name, slot)
        moved = f" (было {_day(old)})" if old != slot else ""
        lines.append(f"— {_day(slot)}: «{lib.headline(post.body)}»{moved}")
    if len(plan) > SHOWN:
        lines.append(f"…и ещё {len(plan) - SHOWN}")
    lines.append(f"Выходят в {plan[0][1].astimezone(lib.SHIFU_TZ):%H:%M} по GMT+1.")
    return "\n".join(lines)


def _day(slot: datetime) -> str:
    moment = slot.astimezone(lib.SHIFU_TZ)
    return f"{WEEKDAYS[moment.weekday()]} {moment:%d.%m}"


def job(bot, state_path: Path, request: dict, out=print) -> None:
    """Выполнить просьбу и показать Шифу, что вышло. Не вышло — причина словами: молчания студия не допускает."""
    try:
        text, buttons = _done(state_path, request)
    except Refused as exc:
        text, buttons = str(exc), None
    except (OSError, ValueError) as exc:
        out(f"[studio-queue] {request['do']}: {type(exc).__name__}: {exc}")
        text, buttons = "Очередь канала не читается, переставить не смог. Причина — в журнале студии.", None
    bot.send_message(cs.SHIFU_CHAT_ID, text, keyboard=buttons, parse_mode=None)
    with st.state_transaction(state_path) as state:
        state.setdefault("messages", []).append({"at": None, "role": "studio", "text": text[:2000]})
    out(f"[studio-queue] {request['do']}: " + text.replace("\n", " | ")[:400])


def _done(state_path: Path, request: dict) -> tuple:
    """(ответ, кнопки)."""
    said = {"approve": APPROVE_FIRST, "lost": LOST, "unclear": UNCLEAR}.get(request["do"])
    if said:
        return said, None
    if request["do"] == "show":
        return _shown(), None
    if request["do"] == "undo":
        return _undone(state_path), None
    if request["do"] == "offer" or not (request.get("post") or request.get("posts")):
        return _asked(state_path, request)
    if request["do"] == "drop":
        return _dropped(state_path, request.get("posts") or [request["post"]])
    before, after = rearrange(state_path, lambda posts: ordered(posts, request))
    if [post.name for post, _slot in before] == [post.name for post, _slot in after]:
        return "Так и стоит:\n" + listing(after), None
    undo = cs.keyboard([[{"text": "Вернуть как было", "callback_data": "studio:queue:all:undo"}]])
    return "Переставил:\n" + listing(after, before), undo


def _dropped(state_path: Path, names: list) -> tuple:
    ids, before, after = withdraw(state_path, names)
    titles = {post.name: lib.headline(post.body) for post, _slot in before}
    said = "Снял с очереди: " + ", ".join(f"«{titles[name]}»" for name in names) + ". Текст и ролик целы: это снова"
    said += " черновик." if len(ids) == 1 else " черновики."
    rows = [
        [
            {"text": "Вернуть в очередь", "callback_data": f"studio:post:{post_id}:{cs.ACTION_PUBLISH}"},
            {"text": "Отклонить совсем", "callback_data": f"studio:post:{post_id}:{cs.ACTION_REJECT}"},
        ]
        for post_id in ids
    ]
    return f"{said} Остаются:\n{listing(after, before)}" if after else f"{said} {EMPTY}", cs.keyboard(rows)


def _shown() -> str:
    plan = current()
    hint = "\nПереставить — напиши, например: «пост про хор первым», «рэп после хора», «склад на субботу»."
    return "Очередь канала:\n" + listing(plan) + hint if plan else EMPTY


def _undone(state_path: Path) -> str:
    names = (st.load_state(state_path).get(UNDO) or {}).get("order") or []
    if not names:
        return "Возвращать нечего — перестановок не было. Очередь:\n" + listing(current())
    before, after = rearrange(state_path, lambda posts: _head(posts, names))
    with st.state_transaction(state_path) as state:
        state.pop(UNDO, None)
    return "Вернул как было:\n" + listing(after, before)


def _asked(state_path: Path, request: dict) -> tuple:
    """Переспросить: какой пост — или подойдёт ли ближайший день, если на названный слота нет."""
    plan = current()
    if not plan:
        return EMPTY, None
    if request["do"] == "offer":
        day = date.fromisoformat(request["day"])
        near = _day(plan[request["index"]][1])
        text = f"На {day:%d.%m} в очереди слота нет: посты выходят по вт, чт и сб. Ближайший — {near}."
        request = {"do": "place", "index": request["index"], "post": request["post"], "choice": request["choice"]}
        if request["post"]:
            rows = [[_button(f"Поставить на {near}", request["post"], "pick")]]
            return _wait(state_path, request, text, rows)
    else:
        text = "Какой пост снять с очереди?" if request["do"] == "drop" else "Какой пост переставить?"
    names = {post.name: lib.headline(post.body) for post, _slot in plan if post.name in request["choice"]}
    rows = [[_button(title, name, "pick")] for name, title in list(names.items())[:CHOICES]]
    return _wait(state_path, request, text + " Выбери кнопкой.", rows)


def _wait(state_path: Path, request: dict, text: str, rows: list) -> tuple:
    with st.state_transaction(state_path) as state:
        state[PENDING] = request
    return text, cs.keyboard(rows)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--state", type=Path, default=cs.STATE_PATH, help="состояние студии (state.json)")
    ap.add_argument("--say", metavar="СЛОВА", help="показать, как студия поймёт эти слова; очередь не меняется")
    ap.add_argument("--order", nargs="+", type=int, metavar="НОМЕР", help="эти посты первыми, остальные за ними")
    args = ap.parse_args()
    if args.say:
        print(json.dumps(words.read(args.say, current()), ensure_ascii=False))
        return 0
    if args.order:
        names = {lib.number_of(post): post.name for post, _slot in current()}
        missing = [number for number in args.order if number not in names]
        if missing:
            print(f"в очереди нет постов {missing}; есть {sorted(names)}", file=sys.stderr)
            return 1
        rearrange(args.state, lambda posts: _head(posts, [names[number] for number in args.order]))
    print(listing(current()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
