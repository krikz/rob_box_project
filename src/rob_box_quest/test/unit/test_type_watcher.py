"""Сверка типов тем узла консоли с графом ROS (``type_watcher.py``, #6302) на подставном узле.

Подставной узел повторяет ту часть rclpy, которой пользуется сверка: списки своих подписок и издателей, запросы графа
``get_publishers_info_by_topic`` / ``get_subscriptions_info_by_topic``, таймер и журнал.
"""

from types import SimpleNamespace

from rob_box_quest.type_watcher import PERIOD_S, TypeWatcher, endpoint_of, hash_text

EVENT = "rob_box_dialog_msgs/msg/SpeechEvent"
HEARTBEAT = "rob_box_supervisor_msgs/msg/TeleopHeartbeat"
OURS, THEIRS = b"\xaa" * 32, b"\xbb" * 32


def _info(node, type_name, type_hash=OURS, namespace="/"):
    info = SimpleNamespace(node_name=node, node_namespace=namespace, topic_type=type_name)
    if type_hash is not None:
        info.topic_type_hash = SimpleNamespace(version=1, value=type_hash)
    return info


class _Logger:
    def __init__(self):
        self.warnings, self.infos = [], []

    def warning(self, text):
        self.warnings.append(text)

    def info(self, text):
        self.infos.append(text)


class _Node:
    def __init__(self, subscriptions=(), publishers=()):
        self.subscriptions = [SimpleNamespace(topic_name=name) for name in subscriptions]
        self.publishers = [SimpleNamespace(topic_name=name) for name in publishers]
        self.publishers_of: dict[str, list] = {}
        self.subscribers_of: dict[str, list] = {}
        self.timers = []
        self.logger = _Logger()
        self.graph_error = None

    def get_name(self):
        return "quest_node"

    def get_namespace(self):
        return "/"

    def get_logger(self):
        return self.logger

    def create_timer(self, period, callback):
        self.timers.append((period, callback))
        return object()

    def get_publishers_info_by_topic(self, topic):
        if self.graph_error is not None:
            raise self.graph_error
        return list(self.publishers_of.get(topic, []))

    def get_subscriptions_info_by_topic(self, topic):
        return list(self.subscribers_of.get(topic, []))


def _watcher(node):
    reported = []
    watcher = TypeWatcher(node, reported.append)
    return watcher, reported


def test_the_watcher_runs_on_its_own_timer():
    node = _Node()
    watcher, _ = _watcher(node)
    assert node.timers == [(PERIOD_S, watcher.tick)]


def test_matching_types_are_silent():
    node = _Node(subscriptions=["/voice/speech/event"], publishers=["/teleop_heartbeat"])
    node.subscribers_of["/voice/speech/event"] = [_info("quest_node", EVENT)]
    node.publishers_of["/voice/speech/event"] = [_info("tts_node", EVENT)]
    node.publishers_of["/teleop_heartbeat"] = [_info("quest_node", HEARTBEAT)]
    node.subscribers_of["/teleop_heartbeat"] = [_info("teleop_gate", HEARTBEAT)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == [] and node.logger.warnings == [] and node.logger.infos == []


def test_a_robot_publisher_with_another_message_version_is_named_once_and_cleared_once():
    node = _Node(subscriptions=["/voice/speech/event"])
    node.subscribers_of["/voice/speech/event"] = [_info("quest_node", EVENT)]
    node.publishers_of["/voice/speech/event"] = [_info("tts_node", EVENT, THEIRS)]
    watcher, reported = _watcher(node)

    watcher.tick()
    watcher.tick()
    assert reported == [("/voice/speech/event",)]
    assert len(node.logger.warnings) == 1, "строка на перемену, а не на каждую сверку"
    line = node.logger.warnings[0]
    assert "/voice/speech/event (консоль не слышит робота" in line
    assert "хеш у консоли aaaaaaaaaaaa, у узла /tts_node — bbbbbbbbbbbb" in line
    assert "соберите образ консоли с коммита робота" in line

    node.publishers_of["/voice/speech/event"] = [_info("tts_node", EVENT)]
    watcher.tick()
    assert reported == [("/voice/speech/event",), ()]
    assert node.logger.infos == ["quest: версии сообщений снова совпадают: /voice/speech/event"]


def test_a_robot_subscriber_with_another_version_means_the_robot_does_not_hear_the_console():
    node = _Node(publishers=["/teleop_heartbeat"])
    node.publishers_of["/teleop_heartbeat"] = [_info("quest_node", HEARTBEAT)]
    node.subscribers_of["/teleop_heartbeat"] = [_info("teleop_gate", HEARTBEAT, THEIRS)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == [("/teleop_heartbeat",)]
    assert "/teleop_heartbeat (робот не слышит консоль" in node.logger.warnings[0]


def test_a_topic_nobody_else_is_on_is_not_a_mismatch():
    node = _Node(subscriptions=["/voice/speech/event"])
    node.subscribers_of["/voice/speech/event"] = [_info("quest_node", EVENT)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == [] and node.logger.warnings == []


def test_one_compatible_publisher_among_several_is_enough():
    node = _Node(subscriptions=["/voice/speech/event"])
    node.subscribers_of["/voice/speech/event"] = [_info("quest_node", EVENT)]
    node.publishers_of["/voice/speech/event"] = [_info("old_node", EVENT, THEIRS), _info("tts_node", EVENT)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == []


def test_without_hashes_in_the_graph_only_type_names_are_compared():
    """Humble: ``TopicEndpointInfo`` хеша не несёт. Одно имя типа — совпадение, разные — расхождение."""
    node = _Node(subscriptions=["/voice/speech/event", "/odom"])
    node.subscribers_of["/voice/speech/event"] = [_info("quest_node", EVENT, None)]
    node.publishers_of["/voice/speech/event"] = [_info("tts_node", EVENT, None)]
    node.subscribers_of["/odom"] = [_info("quest_node", "nav_msgs/msg/Odometry", None)]
    node.publishers_of["/odom"] = [_info("odom_node", "std_msgs/msg/String", None)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == [("/odom",)]
    assert "у консоли nav_msgs/msg/Odometry, у узла /odom_node — std_msgs/msg/String" in node.logger.warnings[0]


def test_ros_service_topics_are_skipped():
    node = _Node(subscriptions=["/parameter_events"], publishers=["/rosout"])
    node.subscribers_of["/parameter_events"] = [_info("quest_node", "rcl_interfaces/msg/ParameterEvent")]
    node.publishers_of["/parameter_events"] = [_info("other", "rcl_interfaces/msg/ParameterEvent", THEIRS)]
    node.publishers_of["/rosout"] = [_info("quest_node", "rcl_interfaces/msg/Log")]
    node.subscribers_of["/rosout"] = [_info("other", "rcl_interfaces/msg/Log", THEIRS)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == []


def test_a_failing_graph_query_is_logged_once_and_does_not_stop_the_node():
    node = _Node(subscriptions=["/voice/speech/event"])
    node.subscribers_of["/voice/speech/event"] = [_info("quest_node", EVENT)]
    node.graph_error = RuntimeError("граф недоступен")
    watcher, reported = _watcher(node)
    watcher.tick()
    watcher.tick()
    assert len(node.logger.warnings) == 1 and "сверка типов тем не удалась: RuntimeError" in node.logger.warnings[0]
    assert reported == []

    node.graph_error = None
    node.publishers_of["/voice/speech/event"] = [_info("tts_node", EVENT, THEIRS)]
    watcher.tick()
    assert reported == [("/voice/speech/event",)], "после сбоя сверка продолжает работать"


def test_endpoint_carries_the_node_with_its_namespace_and_the_hash_as_hex():
    endpoint = endpoint_of(_info("tts_node", EVENT, THEIRS, namespace="/sound"))
    assert (endpoint.node, endpoint.type_name, endpoint.type_hash) == ("/sound/tts_node", EVENT, "bb" * 32)
    unknown = SimpleNamespace(node_name="n", node_namespace="/", topic_type=EVENT)
    unknown.topic_type_hash = SimpleNamespace(version=0, value=b"\x00" * 32)
    assert endpoint_of(unknown).type_hash == "", "версия хеша 0 — хеш не задан"


class _LyricalNode(_Node):
    """Узел с запросами графа о службах: они появились в rclpy после Humble."""

    def __init__(self, clients=(), **kwargs):
        super().__init__(**kwargs)
        self.clients = [SimpleNamespace(srv_name=name) for name in clients]
        self.servers_of: dict[str, list] = {}
        self.clients_of: dict[str, list] = {}

    def get_servers_info_by_service(self, name):
        return list(self.servers_of.get(name, []))

    def get_clients_info_by_service(self, name):
        return list(self.clients_of.get(name, []))


def _service_info(node, type_name, type_hash):
    return SimpleNamespace(node_name=node, node_namespace="/", service_type=type_name, service_type_hash=type_hash)


EXECUTE = "rob_box_supervisor_msgs/srv/ExecuteCommand"


def test_a_service_whose_server_has_another_version_is_named():
    """Клиент такую службу не видит («служба руля не видна»); сверка говорит почему."""
    node = _LyricalNode(clients=["/supervisor/execute", "/perception/people"])
    node.clients_of["/supervisor/execute"] = [_service_info("quest_node", EXECUTE, "RIHS01_" + "aa" * 32)]
    node.servers_of["/supervisor/execute"] = [_service_info("avatar_supervisor", EXECUTE, "RIHS01_" + "bb" * 32)]
    node.clients_of["/perception/people"] = [_service_info("quest_node", "rob_box_perception_msgs/srv/People", "RIHS01_cc")]
    node.servers_of["/perception/people"] = [_service_info("vision_face", "rob_box_perception_msgs/srv/People", "RIHS01_cc")]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == [("/supervisor/execute",)]
    line = node.logger.warnings[0]
    assert "/supervisor/execute (консоль не может вызвать службу" in line
    assert "хеш у консоли aaaaaaaaaaaa, у узла /avatar_supervisor — bbbbbbbbbbbb" in line


def test_a_service_nobody_serves_is_not_a_mismatch():
    node = _LyricalNode(clients=["/supervisor/execute"])
    node.clients_of["/supervisor/execute"] = [_service_info("quest_node", EXECUTE, "RIHS01_" + "aa" * 32)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == [] and node.logger.warnings == []


def test_services_are_not_checked_where_the_graph_cannot_tell():
    """Humble: у узла нет ``get_servers_info_by_service`` — службы сверка пропускает, темы сверяет как обычно."""
    node = _Node(subscriptions=["/odom"])
    node.clients = [SimpleNamespace(srv_name="/supervisor/execute")]
    node.subscribers_of["/odom"] = [_info("quest_node", "nav_msgs/msg/Odometry", None)]
    node.publishers_of["/odom"] = [_info("odom_node", "std_msgs/msg/String", None)]
    watcher, reported = _watcher(node)
    watcher.tick()
    assert reported == [("/odom",)]


def test_hash_text_reads_both_forms_the_graph_uses():
    assert hash_text(SimpleNamespace(version=1, value=b"\xab" * 32)) == "ab" * 32
    assert hash_text(SimpleNamespace(version=0, value=b"\x00" * 32)) == ""
    assert hash_text("RIHS01_" + "cd" * 32) == "cd" * 32
    assert hash_text(None) == ""
