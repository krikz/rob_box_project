"""Фейковый rclpy для fake_robot_ssh.sh (issue #3871): ``docker exec voice-assistant python3 -c ...``.

Харнесс гоняет внутри контейнера настоящий python (подписанный /mcp/execute, снимок /voice/music/state).
Здесь вместо ROS -- файловый «плеер» в $FAKE_ROBOT_STATE:

* ``music_state.json`` -- последний latched-снимок /voice/music/state (нет файла -- плеер ничего не публиковал);
* ``mcp_calls`` -- по JSON-строке на каждый /mcp/execute (с признаком подписи);
* стоп-тул (``stop_music`` / ``dj_set`` action=stop) переводит плеер в idle через FAKE_MUSIC_STOP_DELAY секунд;
  FAKE_MUSIC_STUCK=1 -- плеер стоп игнорирует (тул отвечает ok, а музыка играет).

Сессия диалога (issue #3989): ``session_state.json`` -- последний latched-снимок /dialog/session (нет файла -- нода
ничего не публиковала); реплика в /voice/stt/utterance пишется строкой в ``utterances``, «говори» снимает кадры
``Silence`` (как Tier-1 unsilence у dialog_node); FAKE_UNSILENCE_STUCK=1 -- тишина не снимается.

Голос (issue #5548): тул ``set_voice`` пишет ``tts_voice_state.json`` (``{"provider", "requested", "applied"}``, как
``VoiceOwner`` в tts_node) и отвечает данными исхода (``voice_applied``); FAKE_VOICE_REJECT=1 -- отказ, файл не тронут.

Инъекция харнесса (#4951, решение Шифу 19.11): реплика с ``provider="e2e_harness"`` -- не микрофон, а харнесс;
робот на неё отвечает как на обычную команду. Шаблон ``inject_reaction`` (строки лога с метками ``{NOW-x}``)
дописывается в ``reaction_log``, fake_robot_ssh.sh отдаёт его в ``docker logs`` ПОСЛЕ строки приёма -- так
проверяется, что харнесс судит ход после инъекции, а не только факт публикации.
"""

import json
import os
import time

_STATE = os.environ.get("FAKE_ROBOT_STATE", "")
_STATE_FILE = os.path.join(_STATE, "music_state.json")
_CALLS_FILE = os.path.join(_STATE, "mcp_calls")
_SESSION_FILE = os.path.join(_STATE, "session_state.json")
_UTTERANCES_FILE = os.path.join(_STATE, "utterances")
_REACTION_FILE = os.path.join(_STATE, "inject_reaction")
_REACTION_LOG = os.path.join(_STATE, "reaction_log")
_VOICE_FILE = os.path.join(_STATE, "tts_voice_state.json")

_pending_stops = []  # (due, tool)
_queued_results = []  # (due, json_text)
_nodes = []


def _read_state(path=_STATE_FILE):
    try:
        with open(path, encoding="utf-8") as fh:
            return fh.read()
    except OSError:
        return None


def _on_utterance(msg):
    """/voice/stt/utterance: журнал реплик; «говори» снимает тишину (сцены Silence) в снимке сессии."""
    with open(_UTTERANCES_FILE, "a", encoding="utf-8") as fh:
        fh.write(json.dumps({"text": msg.text, "source": msg.source, "provider": msg.provider},
                            ensure_ascii=False) + "\n")
    if getattr(msg, "provider", "") == "e2e_harness":
        _reaction_to_injection()
    session = _read_state(_SESSION_FILE)
    if session is None or "говори" not in msg.text.lower() or os.environ.get("FAKE_UNSILENCE_STUCK") == "1":
        return
    data = json.loads(session)
    data["scenes"] = [s for s in data.get("scenes", []) if s.get("kind") != "Silence"]
    with open(_SESSION_FILE, "w", encoding="utf-8") as fh:
        json.dump(data, fh)


def _reaction_to_injection():
    """#4951: ход робота после инъекции харнесса. Шаблон ``inject_reaction`` (строки лога с метками ``{NOW-x}``)
    дописывается в ``reaction_log``; fake_robot_ssh.sh отдаёт его в ``docker logs`` после строки приёма.
    Шаблона нет -- робот на инъекцию не реагирует (это и проверяет честный FAIL)."""
    try:
        with open(_REACTION_FILE, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        return
    with open(_REACTION_LOG, "a", encoding="utf-8") as fh:
        fh.write(text if text.endswith("\n") else text + "\n")


def _set_voice(params):
    """Тул ``set_voice``: исход как у ``rob_box_mcp_tools.voice_request.outcome_data``, выбор -- в файл tts_node."""
    voice, provider = str(params.get("voice") or ""), str(params.get("provider") or "")
    if voice == "default":  # «обычный голос»: провайдера и голос подставляет тул (robot_default_voice)
        provider, voice = "minimax", "male-qn-qingse"
    if os.environ.get("FAKE_VOICE_REJECT") == "1":
        return {"success": False, "message": "Голос %s недоступен." % voice,
                "data": {"status": "fallback", "voice_requested": voice, "voice_applied": "", "provider": provider,
                         "reason": "voice_unavailable"}}
    with open(_VOICE_FILE, "w", encoding="utf-8") as fh:
        json.dump({"provider": provider, "requested": voice, "applied": voice}, fh, ensure_ascii=False)
    return {"success": True, "data": {"status": "applied", "voice_requested": voice, "voice_applied": voice,
                                      "provider": provider}}


def _write_idle():
    with open(_STATE_FILE, "w", encoding="utf-8") as fh:
        json.dump({"state": "idle", "track_id": None, "form_ends_at": None, "stops_at": None,
                   "dj": {"enabled": False}, "finished_track_id": None, "ts": time.time()}, fh)


class _Publisher:
    def __init__(self, topic):
        self.topic = topic

    def get_subscription_count(self):
        return 1

    def publish(self, msg):
        if self.topic == "/voice/stt/utterance":
            _on_utterance(msg)
            return
        request = json.loads(msg.data)
        signed = bool(request.get("signature")) and request.get("sender") == "harness"
        with open(_CALLS_FILE, "a", encoding="utf-8") as fh:
            fh.write(json.dumps({"tool": request.get("tool_name"), "parameters": request.get("parameters"),
                                 "signed": signed}, ensure_ascii=False) + "\n")
        now = time.time()
        if not signed:
            result = {"success": False, "error": "unsigned_request"}
        else:
            result = {"success": True, "data": {}}
            tool, params = request.get("tool_name"), request.get("parameters") or {}
            if tool == "set_voice":
                result = _set_voice(params)
            if tool == "stop_music" or (tool == "dj_set" and params.get("action") == "stop"):
                if os.environ.get("FAKE_MUSIC_STUCK") != "1":
                    _pending_stops.append((now + float(os.environ.get("FAKE_MUSIC_STOP_DELAY", "0")), tool))
        _queued_results.append((now, json.dumps({"tool_name": request.get("tool_name"),
                                                 "request_id": request.get("request_id"), "result": result})))


class _Node:
    def __init__(self, name):
        self.name = name
        self.subs = []
        self._last_state = None
        self._last_session = None

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subs.append((topic, callback))

    def create_publisher(self, msg_type, topic, qos):
        return _Publisher(topic)

    def destroy_node(self):
        pass


def init(*args, **kwargs):
    pass


def shutdown(*args, **kwargs):
    pass


def create_node(name):
    node = _Node(name)
    _nodes.append(node)
    return node


def spin_once(node, timeout_sec=0.0):
    from std_msgs.msg import String

    time.sleep(min(float(timeout_sec or 0), 0.05))
    now = time.time()
    for due, tool in list(_pending_stops):
        if now >= due:
            _pending_stops.remove((due, tool))
            _write_idle()
    for item in list(_queued_results):
        if now >= item[0]:
            _queued_results.remove(item)
            for topic, callback in node.subs:
                if topic == "/mcp/result":
                    callback(String(item[1]))
    state = _read_state()
    if state is not None and state != node._last_state:  # latched: подписчик получает последний снимок
        node._last_state = state
        for topic, callback in node.subs:
            if topic == "/voice/music/state":
                callback(String(state))
    _deliver_session(node)


def _deliver_session(node):
    session = _read_state(_SESSION_FILE)
    if session is None or session == node._last_session:
        return
    node._last_session = session
    for topic, callback in node.subs:
        if topic == "/dialog/session":
            from rob_box_dialog_msgs.msg import SessionState

            callback(SessionState.from_dict(json.loads(session)))
