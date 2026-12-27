#!/usr/bin/env python3
"""Подставные облака пробы хода диалога: модель, озвучка и Telegram на 127.0.0.1:443 (#6302).

Проба (``docker/sound/compose.turn-trial.yaml``) идёт без сети. Имена ``api.deepseek.com``, ``api.minimax.io`` и
``api.telegram.org`` в её контейнерах ведут сюда (``extra_hosts``), сертификат подписан пробным корнем, который узлы
берут из ``SSL_CERT_FILE``. Код продукта при этом тот же, что на роботе: тот же SDK, те же адреса, тот же TLS.

Что отвечает:

* ``POST …/chat/completions`` (DeepSeek и MiniMax, формат OpenAI) — команда хода тулом ``command``:
  на реплику со словами «который час» сначала действие ``get_current_time``, следующим запросом — речь;
  на любую другую — речь. Запрос без тула ``command`` получает короткий текст. Проба спрашивает «который час в
  Токио»: на просто «который час» робот отвечает сам, без модели (``clock_ask`` ядра);
* ``GET /user/balance`` — баланс DeepSeek (его спрашивает сторож здоровья провайдеров);
* ``POST /v1/t2a_v2`` и прочие пути MiniMax — 503: озвучка MiniMax «лежит», узел речи уходит на запасной синтез;
* ``POST /bot<токен>/<метод>`` — Telegram Bot API: ``getMe``, ``getUpdates``, ``sendMessage`` и остальные методы.
  Сообщения человека ``getUpdates`` отдаёт, когда в каталоге состояния появилась отметка ``telegram_go``
  (её ставит узел пробы, когда диалог готов), второе — через ``TELEGRAM_SECOND_AFTER_S`` секунд после первого.

Каждый запрос — строкой JSON в журнал ``fake_services.jsonl``; тело запроса к модели целиком — в
``llm_request_NNN.json``. Только стандартная библиотека.

Запуск: ``fake_services.py <cert.pem> <key.pem> <каталог журнала> <каталог отметок>``
"""

from __future__ import annotations

import json
import ssl
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Tuple

#: Речь модели на обычную реплику и после данных тула.
REPLY_SPEECH = "Привет! Я на связи, слышу тебя хорошо."
AFTER_TOOL_SPEECH = "Время узнал, всё в порядке."
PLAIN_TEXT = "Проба: ответ текстом."
#: Слова реплики, на которые модель пробы зовёт тул, и сам тул.
TOOL_MARK = "который час"
TOOL_NAME = "get_current_time"
#: Telegram: человек пробы (он же в ``TELEGRAM_ALLOWED_USERS`` контейнера бота) и его сообщения.
TELEGRAM_USER_ID = 4242
TELEGRAM_TEXTS = ("привет, это проба чата", "который час в Токио?")
TELEGRAM_FIRST_UPDATE_ID = 1001
TELEGRAM_SECOND_AFTER_S = 25.0
TELEGRAM_GO_MARK = "telegram_go"
#: Сколько держать пустой ``getUpdates``: бот опрашивает длинным запросом.
TELEGRAM_POLL_HOLD_S = 3.0
#: Методы Bot API, чей ответ — сообщение.
TELEGRAM_MESSAGE_METHODS = ("sendMessage", "sendRichMessage", "editMessageText")
JOURNAL_NAME = "fake_services.jsonl"

_lock = threading.Lock()
_state: Dict[str, Any] = {"llm_requests": 0, "awaiting_tool_result": False, "telegram_message_id": 100,
                          "telegram_go_at": None}
_journal_dir = Path(".")
_marks_dir = Path(".")


def text_of(content: Any) -> str:
    """Текст сообщения чата: строка как есть, список частей — их тексты подряд."""
    if isinstance(content, str):
        return content
    if isinstance(content, list):
        return " ".join(str(part.get("text", "")) for part in content if isinstance(part, dict))
    return "" if content is None else str(content)


def journal(record: Dict[str, Any]) -> None:
    now = time.time()
    record["wall"] = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(now)) + f".{int(now * 1000) % 1000:03d}Z"
    with _lock:
        with (_journal_dir / JOURNAL_NAME).open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")


def decide(body: Dict[str, Any], state: Dict[str, Any]) -> Tuple[str, Any]:
    """Ответ модели пробы на запрос чата: ``("command", поля команды)`` или ``("text", строка)``.

    ``state["awaiting_tool_result"]`` помнит, что прошлый ответ был действием: следующий запрос несёт данные тула,
    и модель отвечает речью.
    """
    tool_names = [str((tool.get("function") or {}).get("name", "")) for tool in body.get("tools") or []]
    messages = body.get("messages") or []
    last_user = next((text_of(m.get("content")) for m in reversed(messages) if m.get("role") == "user"), "")
    if "command" not in tool_names:
        wants_json = (body.get("response_format") or {}).get("type") == "json_object"
        return "text", json.dumps({"speech": REPLY_SPEECH}, ensure_ascii=False) if wants_json else PLAIN_TEXT
    if state["awaiting_tool_result"]:
        state["awaiting_tool_result"] = False
        return "command", {"speech": AFTER_TOOL_SPEECH}
    if TOOL_MARK in last_user.lower():
        state["awaiting_tool_result"] = True
        return "command", {"actions": [{"tool": TOOL_NAME, "args": {}}]}
    return "command", {"speech": REPLY_SPEECH}


def completion(body: Dict[str, Any], number: int, kind: str, payload: Any
               ) -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
    """Ответ ``chat.completion`` целиком и тот же ответ кусками потока."""
    base = {"id": f"chatcmpl-trial-{number}", "created": int(time.time()), "model": body.get("model", "trial-model")}
    usage = {"prompt_tokens": 1000, "completion_tokens": 20, "total_tokens": 1020,
             "prompt_cache_hit_tokens": 0, "prompt_cache_miss_tokens": 1000}
    if kind == "command":
        arguments = json.dumps(payload, ensure_ascii=False)
        call_id = f"call_trial_{number}"
        message = {"role": "assistant", "content": None, "tool_calls": [
            {"id": call_id, "type": "function", "function": {"name": "command", "arguments": arguments}}]}
        finish = "tool_calls"
        deltas = [
            {"role": "assistant", "content": None, "tool_calls": [
                {"index": 0, "id": call_id, "type": "function", "function": {"name": "command", "arguments": ""}}]},
            {"tool_calls": [{"index": 0, "function": {"arguments": arguments}}]},
        ]
    else:
        message = {"role": "assistant", "content": payload}
        finish = "stop"
        deltas = [{"role": "assistant", "content": payload}]
    whole = {**base, "object": "chat.completion", "usage": usage,
             "choices": [{"index": 0, "finish_reason": finish, "message": message}]}
    chunks = [{"delta": delta, "finish_reason": None} for delta in deltas] + [{"delta": {}, "finish_reason": finish}]
    stream = [{**base, "object": "chat.completion.chunk", "choices": [{"index": 0, **chunk}]} for chunk in chunks]
    stream.append({**base, "object": "chat.completion.chunk", "choices": [], "usage": usage})
    return whole, stream


def telegram_updates(offset: int, since_go_s: float) -> List[Dict[str, Any]]:
    """Сообщения человека, которым пришло время и которые бот ещё не подтвердил (``offset`` — первый неподтверждённый).

    ``since_go_s`` — сколько секунд назад появилась отметка ``telegram_go``; отрицательное — её ещё нет.
    """
    if since_go_s < 0:
        return []
    person = {"id": TELEGRAM_USER_ID, "is_bot": False, "first_name": "Проба", "language_code": "ru"}
    chat = {"id": TELEGRAM_USER_ID, "type": "private", "first_name": "Проба"}
    updates = []
    for index, text in enumerate(TELEGRAM_TEXTS):
        update_id = TELEGRAM_FIRST_UPDATE_ID + index
        if since_go_s >= index * TELEGRAM_SECOND_AFTER_S and update_id >= offset:
            updates.append({"update_id": update_id, "message": {
                "message_id": index + 1, "date": int(time.time()), "chat": chat, "from": person, "text": text}})
    return updates


def telegram_result(method: str, fields: Dict[str, Any], since_go_s: float, message_id: int) -> Any:
    """Ответ Bot API на метод — то, что python-telegram-bot разбирает без ошибок."""
    if method == "getMe":
        return {"id": 1, "is_bot": True, "first_name": "trial", "username": "turn_trial_bot", "can_join_groups": True,
                "can_read_all_group_messages": False, "supports_inline_queries": False}
    if method == "getUpdates":
        return telegram_updates(int(fields.get("offset") or 0), since_go_s)
    if method in TELEGRAM_MESSAGE_METHODS:
        chat_id = int(fields.get("chat_id") or TELEGRAM_USER_ID)
        return {"message_id": message_id, "date": int(time.time()), "chat": {"id": chat_id, "type": "private"},
                "from": {"id": 1, "is_bot": True, "first_name": "trial", "username": "turn_trial_bot"},
                "text": str(fields.get("text", ""))}
    if method == "getMyCommands":
        return []
    return True


def _since_telegram_go() -> float:
    """Секунды с появления отметки ``telegram_go`` (момент запоминается при первом взгляде); ``-1`` — отметки нет."""
    with _lock:
        if _state["telegram_go_at"] is None and (_marks_dir / TELEGRAM_GO_MARK).exists():
            _state["telegram_go_at"] = time.monotonic()
        started = _state["telegram_go_at"]
    return -1.0 if started is None else time.monotonic() - started


def _fields(content_type: str, raw: bytes) -> Dict[str, Any]:
    if content_type.startswith("application/json"):
        return json.loads(raw.decode("utf-8") or "{}")
    if content_type.startswith("application/x-www-form-urlencoded"):
        return {key: values[-1] for key, values in urllib.parse.parse_qs(raw.decode("utf-8")).items()}
    return {}


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_args: Any) -> None:
        """Журнал сервера — свой, строками JSON."""

    def _send_json(self, status: int, payload: Any) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    def _note(self, path: str, **extra: Any) -> None:
        journal({"method": self.command, "host": self.headers.get("Host", ""), "path": path, **extra})

    def _body(self) -> bytes:
        length = int(self.headers.get("Content-Length", "0") or 0)
        return self.rfile.read(length) if length else b""

    def _telegram(self, raw: bytes) -> None:
        method = self.path.split("?")[0].rsplit("/", 1)[-1]
        fields = _fields(self.headers.get("Content-Type", ""), raw)
        with _lock:
            _state["telegram_message_id"] += 1
            message_id = _state["telegram_message_id"]
        result = telegram_result(method, fields, _since_telegram_go(), message_id)
        if method == "getUpdates" and not result:
            time.sleep(TELEGRAM_POLL_HOLD_S)
        else:  # токен бота в журнал не идёт: путь записывается без него
            shown = {key: str(value)[:300] for key, value in fields.items() if key != "reply_markup"}
            self._note(f"/bot/{method}", service="telegram", fields=shown,
                       result=result if method == "getUpdates" else None)
        self._send_json(200, {"ok": True, "result": result})

    def _chat(self, raw: bytes) -> None:
        body = json.loads(raw.decode("utf-8"))
        with _lock:
            _state["llm_requests"] += 1
            number = _state["llm_requests"]
            kind, payload = decide(body, _state)
        (_journal_dir / f"llm_request_{number:03d}.json").write_text(
            json.dumps(body, ensure_ascii=False, indent=1), encoding="utf-8")
        whole, stream = completion(body, number, kind, payload)
        messages = body.get("messages") or []
        self._note(
            self.path, service="llm", number=number, model=body.get("model"), stream=bool(body.get("stream")),
            tools=len(body.get("tools") or []), tool_choice=body.get("tool_choice"), thinking=body.get("thinking"),
            roles="".join(str(m.get("role", "?"))[0] for m in messages),
            last_text=text_of(messages[-1].get("content"))[-300:] if messages else "",
            answer_kind=kind, answer=payload)
        if not body.get("stream"):
            self._send_json(200, whole)
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "close")
        self.end_headers()
        for chunk in stream:
            self.wfile.write(b"data: " + json.dumps(chunk, ensure_ascii=False).encode("utf-8") + b"\n\n")
        self.wfile.write(b"data: [DONE]\n\n")
        self.wfile.flush()
        self.close_connection = True

    def do_HEAD(self) -> None:  # noqa: N802 - имя задаёт http.server
        self._note(self.path, answer=200)
        self._send_json(200, {})

    def do_GET(self) -> None:  # noqa: N802
        if self.path.startswith("/bot"):
            self._telegram(b"")
        elif self.path.startswith("/user/balance"):
            self._note(self.path, service="balance")
            self._send_json(200, {"is_available": True, "balance_infos": [
                {"currency": "CNY", "total_balance": "110.00", "granted_balance": "0.00",
                 "topped_up_balance": "110.00"}]})
        elif self.path in ("/", "/v1", "/v1/"):
            self._note(self.path, answer=200)
            self._send_json(200, {})
        else:
            self._note(self.path, answer=404)
            self._send_json(404, {"error": {"message": "turn trial: unknown path", "type": "not_found"}})

    def do_POST(self) -> None:  # noqa: N802
        raw = self._body()
        if self.path.startswith("/bot"):
            self._telegram(raw)
        elif self.path.split("?")[0].endswith("/chat/completions"):
            self._chat(raw)
        else:
            self._note(self.path.split("?")[0], answer=503, body_bytes=len(raw))
            self._send_json(503, {"error": {"message": "turn trial: this endpoint is not served",
                                            "type": "unavailable"}})


def main() -> None:
    global _journal_dir, _marks_dir
    cert_file, key_file = sys.argv[1], sys.argv[2]
    _journal_dir, _marks_dir = Path(sys.argv[3]), Path(sys.argv[4])
    _journal_dir.mkdir(parents=True, exist_ok=True)
    server = ThreadingHTTPServer(("127.0.0.1", 443), Handler)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2  # TLS 1.0/1.1 клиентам робота не нужны (CodeQL #122)
    context.load_cert_chain(cert_file, key_file)
    server.socket = context.wrap_socket(server.socket, server_side=True)
    journal({"event": "listening", "address": "127.0.0.1:443"})
    server.serve_forever()


if __name__ == "__main__":
    main()
