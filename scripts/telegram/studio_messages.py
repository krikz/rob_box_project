"""Сообщения Шифу в личке студии: каждое — в работу или честный ответ, молча ничего (#4513).

Маршрут решает код (ADR-0148), по порядку:
  1. не из чата Шифу — не наше: только сдвигаем смещение;
  1а. материал для другого канала (примета канала в подписи или в недавнем тексте, studio_channels) →
      в медиатеку этого канала; в черновики и ящик РОББОКСа он не попадает (#6374); просьба или вопрос
      про другой канал и ответ на черновик его выпуска → запись в его requests.jsonl и честный ответ;
  2. файл (фото, видео, GIF, документ; подпись — в ``caption``) → studio_inbox.attach_job: ответом на черновик
     или пока с черновиком работают — в него; иначе кнопки «в черновик или новый пост»; черновиков нет — файл
     становится заявкой на пост (studio_file_post), и следующие слова Шифу — его описание, а не разговор.
     С агентом студии — studio_pack: файлы копятся, слова Шифу до них и после — описание всех сразу;
  3. стикер, голосовое и прочее, что студия не принимает → «такое пока не умею», с перечнем, что умею;
  4. текст (или подпись) с просьбой о действии (studio_intent.classify) → работа над черновиком
     (studio_intent.target); черновиков несколько и неясно, над каким, → кнопки «к какому черновику?»;
  5. правило к постам («в постах не пиши про …», studio_rules) → код сохраняет его в состояние,
     сам отвечает, что записал, и переписывает по нему черновик на обсуждении;
  5а. порядок очереди канала («хор поставь первым», «что в очереди?», studio_queue) → код переставляет посты и
     отвечает новым порядком; просьба, в которой понято не каждое слово, идёт дальше;
  6. reply на черновик (или на его ролик) без слова-действия → правка текста по его словам;
  7. остальное — вопрос: отвечает модель-мост (channel_studio.reply_to_shifu).

С агентом студии (``STUDIO_AGENT=1``, #6765) разговор, присланные файлы и просьбы словами над черновиком (видео,
анимация, медиа, короче, проще, подача, правка) делает агент Hermes в песочнице (слово Шифу 22.12); публикация,
«пришли пост», правила, один файл в черновик и кнопки — код.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Optional

import channel_studio as cs
import studio_channels as channels
import studio_file_post as file_post
import studio_inbox as inbox
import studio_intent as intent
import studio_library_intake as intake
import studio_queue as queue
import studio_rules as rules

CAN_DO = "текст, фото, видео, GIF и документы (до 20 МБ)"


def route(bot, state_path: Path, state: Optional[dict], update_id: int, message: Optional[dict], runner, out) -> int:
    """Разобрать одно сообщение. Возвращает 1, если оно от Шифу (обработано), иначе 0."""
    decision = cs._with_state(state_path, state, lambda cur: decide(cur, update_id, message or {}))
    kind = decision["kind"]
    if kind == "skip":
        return 0
    out(f"сообщение от Шифу ({kind}): {decision.get('note', '')[:60]}")
    if _for_agent(decision):
        import studio_agent  # здесь: studio_agent сам тянет channel_studio и studio_reply

        # Слово Шифу 22.12: студия — агент Hermes с инструментами, а не код, который учат каждой просьбе. Просьбу
        # словами над черновиком («сделай пролёт, будто мы муха») делает агент; кнопки и публикация — по-прежнему код.
        studio_agent.take(bot, state_path, runner, note=decision["note"], out=out, post_id=decision.get("post_id") or "")
        return 1
    if kind in ("unsupported", "nodraft", "channel_target"):
        runner.submit("reply", cs._say, bot, decision["answer"])
    elif kind == "ask":
        runner.submit("reply", _ask, bot, decision)
    elif kind == "queue":
        runner.submit("queue", queue.job, bot, state_path, decision["request"], out)
    elif kind == "pack":
        import studio_pack  # здесь: он тянет studio_agent

        studio_pack.start(bot, state_path, runner, out)
    elif kind == "file":
        key = f"post:{decision['post_id']}" if decision["post_id"] else f"file:{decision['message_id']}"
        args = (
            bot,
            state_path,
            decision["post_id"],
            decision["media"],
            decision["caption"],
            decision["message_id"],
            out,
        )
        _submit(runner, bot, key, (inbox.attach_job,) + args)
    elif kind == "library_upload":
        key = f"library-upload:{decision['message_id']}"
        if runner.claim(key):
            runner.submit(
                key, intake.job, bot, cs.SHIFU_CHAT_ID, decision["media"],
                decision["caption"], decision["message_id"], out,
            )
    elif kind == "channel_request":
        runner.submit(
            "reply", channels.request_job, bot, cs.SHIFU_CHAT_ID, decision["channel"], decision["note"],
            decision["message_id"], out,
        )  # fmt: skip
    elif kind == "channel_upload":
        key = f"channel-upload:{decision['message_id']}"
        if runner.claim(key):
            runner.submit(
                key, channels.job, bot, state_path, cs.SHIFU_CHAT_ID, decision["channel"], decision["media"],
                decision["caption"], decision["message_id"], out, decision.get("remark", ""),
            )  # fmt: skip
    elif kind == "describe":
        # Слова о присланном файле. Сборка уже идёт (ждёт тишины) — она возьмёт и эти слова; нет — начинаем.
        key = file_post.job_key(decision["file_message"])
        if runner.claim(key):
            runner.submit(key, file_post.build, bot, state_path, decision["file_message"], out)
    elif kind == "action":
        _action(bot, state_path, decision, runner, out)
    elif kind == "confirm":
        runner.submit("reply", _confirm, bot, decision)
    elif kind == "rule":
        runner.submit("reply", cs._say, bot, decision["answer"])
        if decision.get("post_id"):
            _action(bot, state_path, decision, runner, out)
    else:
        # reply_to едет и в разговор: по нему и по словам Шифу ответ и кнопка выбирают черновик (#5251).
        runner.submit("reply", cs.reply_to_shifu, bot, state_path, decision["note"], out, decision.get("reply_to"))
    return 1


# Просьбы словами, которые при включённом агенте делает он: работа над черновиком или новый пост. Публикация,
# «пришли пост», правила, файлы в черновик и кнопки остаются кодом.
AGENT_ACTIONS = (
    intent.ACTION_VIDEO, intent.ACTION_ANIMATE, intent.ACTION_MEDIA, intent.ACTION_SHORTER, intent.ACTION_SIMPLER,
    intent.ACTION_ANGLE, intent.ACTION_EDIT,
)  # fmt: skip


def _for_agent(decision: dict) -> bool:
    """Просьба словами или разговор: #6765 — их получает агент с инструментами, а не ответчик без рук."""
    about_draft = decision["kind"] in ("action", "ask", "nodraft") and decision.get("action") in AGENT_ACTIONS
    return (about_draft or decision["kind"] == "talk") and _agent_on()


def _agent_on() -> bool:
    import studio_agent  # здесь: studio_agent сам тянет channel_studio и studio_reply

    return studio_agent.enabled()


def decide(state: dict, update_id: int, message: dict) -> dict:
    """Решение по сообщению под замком состояния (быстро, без сети)."""
    cs._advance_offset(state, update_id)
    if (message.get("chat") or {}).get("id") != cs.SHIFU_CHAT_ID:
        return {"kind": "skip"}
    media = inbox.media_of(message)
    caption = intake.caption_of(message.get("caption") or message.get("text") or "")
    if caption is not None:
        chat = message.get("chat") or {}
        sender = message.get("from") or {}
        if chat.get("type") != "private" or sender.get("id") != cs.SHIFU_CHAT_ID:
            return {"kind": "skip"}
        if not media or not intake.extension(media):
            return {"kind": "unsupported", "answer": intake.HOW}
        return {"kind": "library_upload", "media": media, "caption": caption, "message_id": message.get("message_id")}
    try:
        other = channels.decide(state, message, media)
    except Exception as exc:  # noqa: BLE001 — сбой маршрута другого канала не оставляет сообщение без ответа
        print(f"[studio-channels] маршрут не разобран, иду обычным путём: {type(exc).__name__}: {exc}", file=sys.stderr)
        other = None
    if other is not None:
        # материал другого канала: в историю разговора о черновиках РОББОКСа не пишем и к ним не примеряем
        return other
    note = cs.capture_message(state, message)
    reply_to = (message.get("reply_to_message") or {}).get("message_id")
    base = {"note": note, "message_id": message.get("message_id")}
    if media is not None:
        return _to_pack(state, base, media, reply_to) or _decide_file(state, base, media, reply_to)
    if not note:
        what = inbox.unsupported_kind(message) or "такое сообщение"
        answer = f"Получил {what}, но такое пока не умею принимать. Умею: {CAN_DO}."
        return dict(base, kind="unsupported", note=what, answer=answer)
    if rules.is_rule(note):
        return _decide_rule(state, base, reply_to)
    about_queue = _about_queue(state, base, message)
    if about_queue:
        return about_queue
    about_file = _to_pack(state, base, None, reply_to) or _about_file(state, base, reply_to)
    if about_file:
        return about_file
    action = intent.classify(note)
    if not action:
        post_id, _candidates = intent.target(state, note, reply_to)
        replied = reply_to and post_id and reply_to in intent.message_ids((state.get("posts") or {}).get(post_id, {}))
        if not replied:
            return dict(base, kind="talk", reply_to=reply_to, post_id=_just_shown(state, post_id, reply_to))
        action = intent.ACTION_EDIT
    return _decide_action(state, base, action, reply_to)


def _to_pack(state: dict, base: dict, media: Optional[dict], reply_to: Optional[int]) -> Optional[dict]:
    """Файл или слова о присланных файлах — в пачку для агента (24.12: десять видео на один пост). None — не о ней."""
    if not _agent_on():
        return None
    import studio_pack  # здесь: он тянет studio_agent

    if media is None:
        heard = studio_pack.hears(state, base["note"], reply_to)
        if heard == "cancel":
            return dict(base, kind="nodraft", answer=studio_pack.CANCELLED)
        return dict(base, kind="pack") if heard else None
    if media["kind"] == "audio" and not studio_pack.opened(state):
        return None  # трек без пачки — музыка под ролик, его принимает studio_inbox
    studio_pack.add(state, media, base["message_id"], base["note"], reply_to)
    return dict(base, kind="pack", note=base["note"] or media.get("name") or media["kind"])


def _about_queue(state: dict, base: dict, message: dict) -> Optional[dict]:
    """Просьба о порядке очереди канала (studio_queue). None — слова о другом."""
    try:
        request = queue.hears(state, base["note"], message)
    except Exception as exc:  # noqa: BLE001 — нечитаемая очередь не оставляет сообщение без ответа
        print(f"[studio-queue] слова не разобраны, иду обычным путём: {type(exc).__name__}: {exc}", file=sys.stderr)
        return None
    return dict(base, kind="queue", request=request) if request else None


def _about_file(state: dict, base: dict, reply_to: Optional[int]) -> Optional[dict]:
    """Слова о файле, который ждёт их без агента (studio_file_post). None — не о нём."""
    note = base["note"]
    if file_post.answers_question(state, note, reply_to) and not intent.classify(note):
        # Студия ждёт кнопки «в черновик или новый пост», а Шифу пишет, что на файле: слова уйдут вместе с файлом.
        pending = state["pending_request"]
        pending["text"] = f"{pending.get('text') or ''} {note}".strip()
        return dict(base, kind="nodraft", answer=file_post.QUESTION_ANSWER)
    if not file_post.takes(state, note, reply_to) or _about_drafts(note, reply_to, state):
        return None
    if file_post.cancels(note):
        file_post.close(state)
        return dict(base, kind="nodraft", answer=file_post.CANCEL_ANSWER)
    request = file_post.add_note(state, note)
    return dict(base, kind="describe", file_message=request.get("message_id"))


def _just_shown(state: dict, post_id: str, reply_to: Optional[int]) -> str:
    """Черновик, о котором разговор агенту: reply на него или единственный, показанный только что.

    «А сделай другой маршрут» через минуту после черновика агента — о нём, а не новый пост: без этого агент
    собрал бы второй такой же пост рядом. Черновик лежит дольше ``intent.LAST_SHOWN_WINDOW`` — разговор общий."""
    record = (state.get("posts") or {}).get(post_id) or {}
    if not post_id or record.get("status") != "proposed":
        return ""
    if reply_to and reply_to in intent.message_ids(record):
        return post_id
    return post_id if time.time() - intent.activity(record) <= intent.LAST_SHOWN_WINDOW else ""


def _about_drafts(note: str, reply_to: Optional[int], state: dict) -> bool:
    """«Опубликуй», «пришли пост» — команды черновикам, а не описание присланного файла.

    Пока файл ждёт слов (до получаса), всё остальное Шифу пишет о нём: «без музыки», «обрежь начало» — тоже. Но
    публикация и «пришли пост» про файл не бывают: без reply на файл они идут черновикам обычным путём. Черновиков
    нет — описанием остаётся и это.
    """
    request = state.get("intake") or {}
    if reply_to is not None and reply_to in (request.get("message_id"), request.get("ask_message_id")):
        return False
    return intent.classify(note) in (intent.ACTION_PUBLISH, intent.ACTION_POST) and bool(intent.drafts(state))


def _decide_rule(state: dict, base: dict, reply_to: Optional[int]) -> dict:
    """Правило к постам: сохраняет код; черновик на обсуждении переписывается по нему."""
    rule, is_new = rules.remember(state, base["note"])
    post_id, candidates = intent.target(state, base["note"], reply_to)
    if candidates:
        post_id = ""
    answer = rules.reply_text(rule, is_new, post_id, len(rules.active(state)), several=bool(candidates))
    return dict(base, kind="rule", action=cs.ACTION_FREEFORM, post_id=post_id, answer=answer)


def _decide_file(state: dict, base: dict, media: dict, reply_to: Optional[int]) -> dict:
    """Куда файл: в черновик, о котором речь, или в новый пост.

    В черновик без вопроса — когда файл прислан ответом на него или с ним прямо сейчас работают
    (``LAST_SHOWN_WINDOW``). Черновик лежит давно — файл может быть и не про него: 20.12 видео для нового поста
    пришло бы в утренний черновик дневника, останься тот на обсуждении. Тогда выбор кнопками. MP3 — не медиа
    поста, а трек: его студия принимает без вопросов.
    """
    post_id, candidates = intent.target(state, base["note"], reply_to)
    record = (state.get("posts") or {}).get(post_id) or {}
    replied = bool(reply_to) and reply_to in intent.message_ids(record)
    in_work = time.time() - intent.activity(record) <= intent.LAST_SHOWN_WINDOW
    if post_id and not (replied or in_work or media.get("kind") == "audio"):
        post_id, candidates = "", [post_id]
    if candidates:
        state["pending_request"] = {
            "action": cs.ACTION_FILE,
            "media": media,
            "text": base["note"],
            "message_id": base["message_id"],
            "at": time.time(),
        }
        keyboard = _pick(state, candidates, cs.ACTION_FILE)
        data = f"studio:post:{cs.FILE_NEW_POST}:{cs.ACTION_FILE}"
        keyboard["inline_keyboard"].append([{"text": "Новый пост с этим файлом", "callback_data": data}])
        return dict(base, kind="ask", action=cs.ACTION_FILE, candidates=candidates, keyboard=keyboard)
    if not post_id and media.get("kind") != "audio":
        # Файл для нового поста: заявка открывается уже сейчас — слова, дописанные, пока он качается,
        # не уйдут в разговор.
        file_post.expect(state, media, base["message_id"], base["note"])
    note = base["note"] or media.get("name") or media["kind"]
    return dict(base, kind="file", post_id=post_id, media=media, caption=base["note"], note=note)


def _decide_action(state: dict, base: dict, action: str, reply_to: Optional[int]) -> dict:
    post_id, candidates = intent.target(state, base["note"], reply_to)
    label = intent.LABELS.get(action, action)
    if candidates:
        state["pending_request"] = {"action": action, "text": base["note"], "at": time.time()}
        return dict(base, kind="ask", action=action, candidates=candidates, keyboard=_pick(state, candidates, action))
    if not post_id:
        answer = f"Понял: {label}. Но черновика на обсуждении нет — делать не над чем. Пришлю, как соберу новый."
        return dict(base, kind="nodraft", action=action, answer=answer)
    if action == intent.ACTION_PUBLISH:
        return dict(base, kind="confirm", action=action, post_id=post_id, title=_title(state, post_id))
    return dict(base, kind="action", action=action, post_id=post_id)


def _title(state: dict, post_id: str) -> str:
    record = (state.get("posts") or {}).get(post_id) or {}
    return (record.get("title") or post_id)[:80]


def _confirm(bot, decision: dict) -> None:
    """«Публикуем» словами: код называет черновик и даёт кнопку, публикует кнопка (как у черновика).

    Разбор 09.11: на «Отлично! публикуем!» модель ответила «Публикуем» — ничего не опубликовав —
    и дала кнопку к другому черновику. Теперь ответ строит код и черновик назван прямо.
    """
    post_id = decision["post_id"]
    text = (
        f"Публикую черновик {post_id} «{decision['title']}»? Кнопка ниже ставит его в очередь канала "
        "на ближайший свободный слот (вт/чт/сб 11:00). Если не тот — ответь на нужный черновик словом «публикуем»."
    )
    keyboard = {
        "inline_keyboard": [
            [{"text": f"Опубликовать {post_id}", "callback_data": f"studio:post:{post_id}:{cs.ACTION_PUBLISH}"}]
        ]
    }
    bot.send_message(cs.SHIFU_CHAT_ID, text, keyboard=keyboard, parse_mode=None)


def _pick(state: dict, candidates: list, action: str) -> dict:
    return intent.pick_keyboard(state, candidates, action)


def _ask(bot, decision: dict) -> None:
    if decision["action"] == cs.ACTION_FILE:
        text = "Куда этот файл: в черновик на обсуждении или в новый пост? Выбери кнопкой."
    else:
        label = intent.LABELS.get(decision["action"], decision["action"])
        text = f"К какому черновику: {label}? Черновиков на обсуждении несколько — выбери кнопкой."
    bot.send_message(cs.SHIFU_CHAT_ID, text, keyboard=decision["keyboard"], parse_mode=None)


def _submit(runner, bot, key: str, args: tuple) -> None:
    if not runner.claim(key):
        bot.send_message(cs.SHIFU_CHAT_ID, "Уже работаю над этим черновиком — пришли, когда закончу.", parse_mode=None)
        return
    runner.submit(key, *args)


def _action(bot, state_path: Path, decision: dict, runner, out) -> None:
    import studio_jobs as jobs

    post_id, action = decision["post_id"], decision["action"]
    instruction = decision["note"] if action in (cs.ACTION_FREEFORM, cs.ACTION_VIDEO, cs.ACTION_ANIMATE) else ""
    args = (jobs.refine_job, bot, state_path, post_id, action, decision["message_id"], out, instruction)
    _submit(runner, bot, f"post:{post_id}", args)
