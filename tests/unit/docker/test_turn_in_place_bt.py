"""Дерево NavigateToPose вставляет разворот до свободного курса перед FollowPath (#4475).

Угол считает ``turn_in_place.turn_before_follow`` (pytest рядом). Узел ``WouldSpinOnStall``
только вызывает его и пишет угол в доску, ``TurnSpin`` шлёт разворот на этот угол.
Нет угла — доска получает 0: Spin behavior_server на 0 рад сразу успешен и колёс не
трогает. Фиксированные 1.57 рад в эту ветку не ставятся.

HIL 08.12 нашёл, что ветка не работала с рождения, по трём причинам сразу: подписку узла
на ``/scan`` никто не крутил; штатный ``Spin`` дерева читал угол до того, как он появлялся
на доске; путь переводился в корпус на штамп планирования, и после разворота он снова
оказывался «позади». Тесты ниже держат устройство всех трёх починок; что разворот
действительно едет, проверяет прогон HIL (``docs/runbooks/hil-turns.md``), а не эти
проверки текста.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
TREE = REPO / "docker" / "main" / "config" / "nav2" / "behavior_trees" / "navigate_to_pose_w_replanning.xml"
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
DOCKERFILE = REPO / "docker" / "main" / "nav2" / "Dockerfile"
SIM_DOCKERFILE = REPO / "docker" / "sim" / "Dockerfile"
PLUGIN = REPO / "docker" / "main" / "nav2" / "would_spin_on_stall.cpp"
BRIDGE = REPO / "docker" / "main" / "nav2" / "turn_in_place_py.hpp"
#: Клиент действия Spin для узла TurnSpin: без этих библиотек .so не слинкуется.
TURN_SPIN_LIBRARIES = (
    "-lrclcpp_action",
    "-lnav2_msgs__rosidl_typesupport_cpp",
    "-laction_msgs__rosidl_typesupport_cpp",
)


def _root() -> ET.Element:
    return ET.parse(TREE).getroot()


def test_follow_path_is_preceded_by_a_computed_spin():
    recovery = _root().find("BehaviorTree/RecoveryNode")
    follow = recovery.find(".//PipelineSequence/RecoveryNode[@name='FollowPath']")
    sequence = follow.find("Sequence[@name='TurnThenFollow']")
    assert [child.tag for child in sequence] == ["Fallback", "TurnSpin", "FollowPath"]
    stall = sequence.find("Fallback/WouldSpinOnStall")
    assert stall.get("path") == "{path}"
    assert stall.get("turn_spin_dist") == "{turn_spin_dist}"
    turn_spin = sequence.find("TurnSpin")
    assert turn_spin.get("spin_dist") == "{turn_spin_dist}"
    # Штатный Spin Humble читает spin_dist в конструкторе: угол с доски до него не
    # доходит, в ветке его быть не должно ни напрямую, ни глубже.
    assert sequence.find(".//Spin") is None
    # Нет угла — 0, а не фиксированные 1.57 рад recovery.
    blackboard = sequence.find("Fallback/SetBlackboard")
    assert blackboard.get("output_key") == "turn_spin_dist"
    assert blackboard.get("value") == "0.0"
    assert turn_spin.get("spin_dist") != "1.57"


def test_turn_spin_reads_the_angle_on_every_start():
    """TurnSpin берёт угол с доски в on_tick, а не в конструкторе, и шлёт действие ``spin``."""
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    turn_spin = code[code.index("class TurnSpin"):code.index("}  // namespace rob_box")]
    assert "nav2_behavior_tree::BtActionNode<nav2_msgs::action::Spin>" in turn_spin
    tick_start = turn_spin.index("void on_tick() override")
    on_tick = turn_spin[tick_start : turn_spin.index("static BT::PortsList providedPorts()")]
    assert 'getInput("spin_dist", dist);' in on_tick
    assert "goal_.target_yaw = dist;" in on_tick
    constructor = turn_spin[:tick_start]
    assert "getInput" not in constructor
    assert "increment_recovery_count" not in turn_spin
    registration = code[code.index("BT_REGISTER_NODES(factory)"):]
    assert 'std::make_unique<rob_box::TurnSpin>(name, "spin", config)' in registration
    assert 'factory.registerBuilder<rob_box::TurnSpin>("TurnSpin", builder)' in registration
    # Клиент действия Spin линкуется в обоих образах, где грузится дерево.
    for dockerfile in (DOCKERFILE, SIM_DOCKERFILE):
        text = dockerfile.read_text(encoding="utf-8")
        for library in TURN_SPIN_LIBRARIES:
            assert library in text, f"{dockerfile.parent.name}/Dockerfile: нет {library}"


def test_recovery_spin_stays_a_fixed_recovery():
    """Отказ FollowPath по-прежнему крутит recovery 1.57, это не разворот до курса.

    #4797 убрал Script и условие corner_escape: Humble BT.CPP v3 узел Script
    не знает. Spin — действие второй ступени лестницы восстановлений
    (#5570, с 13.12.2026), без атрибута if.
    """
    recovery = _root().find("BehaviorTree/RecoveryNode")
    spin = recovery.find("./RecoveryNode[@name='NavigateElseSpin']/ReactiveFallback[@name='SpinFallback']/Spin")
    assert spin is not None
    assert spin.get("spin_dist") == "1.57"
    # Recovery Spin остаётся recovery (default true); false только у разворота.
    assert spin.get("is_recovery") in (None, "true")
    assert spin.get("if") is None
    assert recovery.find(".//Script") is None


def test_plugin_is_loaded_and_calls_turn_before_follow():
    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    libs = params["bt_navigator"]["ros__parameters"]["plugin_lib_names"]
    assert "rob_box_would_spin_on_stall_bt_node" in libs
    text = PLUGIN.read_text(encoding="utf-8")
    assert "free_heading_spin_rad" in text
    assert 'registerNodeType<rob_box::WouldSpinOnStall>("WouldSpinOnStall")' in text
    bridge = BRIDGE.read_text(encoding="utf-8")
    assert "from rob_box_teleop.turn_in_place import turn_before_follow" in bridge
    assert "body_from_nav2_params" in bridge
    dockerfile = DOCKERFILE.read_text(encoding="utf-8")
    assert "librob_box_would_spin_on_stall_bt_node.so" in dockerfile
    assert "nav_msgs__rosidl_typesupport_cpp" in dockerfile
    assert "-lpython3.14" in dockerfile  # Lyrical: Ubuntu 26.04, Python 3.14 (#6302)
    # Сим крутит тот же bt_navigator + plugin_lib_names — .so обязан быть в образе.
    sim_df = SIM_DOCKERFILE.read_text(encoding="utf-8")
    assert "librob_box_would_spin_on_stall_bt_node.so" in sim_df
    assert "would_spin_on_stall.cpp" in sim_df
    # Без специализации Humble .so грузится с undefined tf2::getTimestamp.
    assert "tf2_geometry_msgs/tf2_geometry_msgs.hpp" in text
    assert "-lorocos-kdl" in dockerfile
    # Скан и путь уже в base_footprint: map-yaw прячет стену за спину.
    assert "free_heading_spin_rad(points, way, clearance, has_goal_yaw, goal_yaw, spin, backward)" in text
    assert "yaw_of(pose.pose.orientation)" not in text
    assert "turn_before_follow(body, (0.0, 0.0, 0.0), points, path, float(clearance_m), goal_yaw)" in bridge
    # Ветка «нос в стене» на роботе выключена: узел её не зовёт (заголовок turn_in_place).
    assert "free_spin" not in bridge
    # Humble ConditionNode::halt() final — сброс start_ в tick, иначе вторая
    # цель видит сдвиг от первой. Угол по-прежнему в base_footprint, не map-yaw.
    assert "void halt() override" not in text
    assert "void onHalted" not in text
    assert "start_valid_ = false" in text
    assert "status() == BT::NodeStatus::IDLE" in text
    assert "new_path" in text


def _code(text: str) -> str:
    """Исходник без строк-комментариев: проверяется код, а не рассказ о нём."""
    return "\n".join(line for line in text.splitlines() if not line.strip().startswith("//"))


def test_plugin_services_its_own_scan_subscription():
    """Узел дерева на доске в Humble никто не крутит: подписке нужны своя группа и свой исполнитель.

    HIL 08.12 (#4475): подписка в группе по умолчанию не получила ни одного скана, узел отвечал
    FAILURE на каждом из 298 тиков, предповорот не сработал ни разу. Тест держит устройство
    подписки; что скан доходит и узел отвечает SUCCESS, проверяется прогоном HIL, не этим тестом.
    """
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    assert "create_callback_group(" in code
    assert "rclcpp::CallbackGroupType::MutuallyExclusive, false" in code
    assert "callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface())" in code
    assert "sub_option.callback_group = callback_group_" in code
    # Единственная подписка узла создаётся с этой группой.
    assert code.count("create_subscription<") == 1
    subscription = code[code.index("create_subscription<"):]
    assert "sub_option);" in subscription[: subscription.index("}\n")]
    # tick() прокручивает исполнитель до первой проверки scan_.
    tick = code[code.index("BT::NodeStatus tick() override"):]
    assert "callback_group_executor_.spin_some();" in tick
    assert tick.index("callback_group_executor_.spin_some();") < tick.index("!scan_")


def test_plugin_drops_the_oldest_queued_scan_and_takes_the_next():
    """Первый скан очереди отбрасывается, берётся следующий; очередь пуста — узел ждёт скан.

    Задумано было «слить очередь и взять скан, пришедший во время тика». В Humble ``spin_some()``
    исполняет одно сообщение на подписку за вызов (ros2/rclcpp #2655), поэтому в ``scan_`` попадает
    второй по старшинству скан очереди глубиной 5 — ему 0.3–0.4 с (HIL 09.12, #5315: пауза
    одометрии за 0.15 с до цели развороту не мешала, за 0.55 с — срывала). Тест держит порядок
    вызовов; возраст скана он не проверяет.
    """
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    tick = code[code.index("BT::NodeStatus tick() override"):]
    drain = tick.index("callback_group_executor_.spin_some();")
    reset = tick.index("scan_.reset();")
    wait = tick.index("callback_group_executor_.spin_once(kScanWaitSlice)")
    assert drain < reset < wait < tick.index("!getInput(\"path\", path)")
    assert "constexpr int kScanWaitSlices = 4;" in code
    assert "constexpr std::chrono::milliseconds kScanWaitSlice{50};" in code


def test_plugin_passes_goal_yaw_only_when_the_planner_gave_one():
    """Курс цели — последняя поза пути в base_footprint; нулевой кватернион — курса нет, в Python уходит None."""
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    assert "if (i + 1 == path.poses.size() && oriented)" in code
    assert "goal_yaw = yaw_of(in.pose.orientation);" in code
    bridge = _code(BRIDGE.read_text(encoding="utf-8"))
    assert "bool has_goal_yaw, double goal_yaw, double & spin_rad, bool & backward" in bridge
    assert 'PyDict_SetItemString(globals, "goal_yaw", Py_None);' in bridge
    assert "if (has_goal_yaw && std::isfinite(goal_yaw))" in bridge


def test_plugin_transforms_the_path_at_scan_time():
    """Путь преобразуется в base_footprint на время скана, а не на время планирования.

    HIL 08.12, прогон door_turn_3: со штампом планирования tf2 брал позу корпуса до разворота, путь
    снова «оказывался позади», и узел заказывал второй разворот на тот же угол.
    """
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    path_in_base = code[code.index("bool path_in_base("):]
    restamp = path_in_base.index("in.header.stamp = scan_->header.stamp;")
    assert restamp < path_in_base.index("tf_->transform(in, base_frame_")


def test_plugin_waits_for_the_odometry_to_catch_up_with_the_scan():
    """TF на штамп скана ждут дольше, чем одометрия ICP отстаёт на старте цели (#5315).

    Звено ``icp_odom → odom`` на штамп скана появляется, когда ``icp_odometry`` обработает скан
    с этим штампом. HIL 09.12, этаж, 48 стартов целей: отставание одометрии у старта 0.07–0.64 с,
    и один раз (0.58 с) TF не успел за прежние 0.1 с — узел ответил FAILURE, разворота не было,
    робот выехал из кабинета задом и встал в проёме (две цели ABORTED). Тест держит запас и то,
    что ждут именно позу корпуса на штамп скана; что разворот при отставании состоялся,
    показывает прогон HIL с паузой одометрии.
    """
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    assert "constexpr double kPoseTfWaitS = 1.0;" in code
    current_pose = code[code.index("bool current_pose("):code.index("bool points_in_base(")]
    assert "base.header.stamp = scan_->header.stamp;" in current_pose
    assert "tf_->transform(base, global_frame_, tf2::durationFromSec(kPoseTfWaitS))" in current_pose
    # Прежних 0.1 с для позы корпуса в узле не осталось.
    assert "tf_->transform(base, global_frame_, tf2::durationFromSec(0.1))" not in code


def test_plugin_says_why_there_is_no_turn():
    """Отказ не по геометрии оставляет строку в логе: нет скана, нет TF, скан или путь не перевёлся.

    До #5315 узел молчал: «Turning 0.00» при сорванном TF выглядел так же, как законный отказ от
    разворота, и причину пришлось восстанавливать по времени ответа узла.
    """
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    tick = code[code.index("BT::NodeStatus tick() override"):code.index("private:")]
    for reason in (
        'no_turn("no scan on /scan during the tick");',
        'no_turn("the scan is not transformed to the base frame");',
        'no_turn("the path is not transformed to the base frame");',
    ):
        assert reason in tick
        # Сразу за строкой в лог узел отвечает FAILURE: разворот не шлётся.
        after = tick[tick.index(reason) + len(reason):].lstrip()
        assert after.startswith("return BT::NodeStatus::FAILURE;")
    current_pose = code[code.index("bool current_pose("):code.index("bool points_in_base(")]
    refused = current_pose[current_pose.index("catch (const tf2::TransformException & ex)"):]
    assert "RCLCPP_WARN(" in refused[: refused.index("return false;")]
    assert "ex.what()" in refused[: refused.index("return false;")]
    # Ждали дольше прежнего — это тоже видно: по строке считают, как часто запас нужен.
    assert "constexpr double kPoseTfUsualWaitS = 0.1;" in code
    assert "if (waited_s > kPoseTfUsualWaitS)" in current_pose
    assert "RCLCPP_INFO(" in current_pose[current_pose.index("if (waited_s > kPoseTfUsualWaitS)"):]


# --- #5444: кто ведёт FollowPath — путь позади без разворота уходит контроллеру без PreferForward ----------


def test_tree_hands_follow_path_to_the_controller_the_node_chose():
    """Имя контроллера пишет WouldSpinOnStall, FollowPath читает его с доски; оба имени сервер знает."""
    sequence = _root().find(".//PipelineSequence[@name='NavigateWithReplanning']/RecoveryNode[@name='FollowPath']/Sequence")
    stall = sequence.find("Fallback/WouldSpinOnStall")
    follow = sequence.find("FollowPath")
    key = stall.get("controller_id")
    assert key and key.startswith("{") and key.endswith("}")
    assert follow.get("controller_id") == key
    forward, back_up = stall.get("forward_controller"), stall.get("back_up_controller")
    assert forward == "FollowPath"  # его параметры читают подъезд, защита и проверки стенда
    assert back_up and back_up != forward
    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    controller = params["controller_server"]["ros__parameters"]
    assert controller["controller_plugins"] == [forward, back_up]
    assert controller[back_up]["plugin"] == controller[forward]["plugin"]
    # Узел, который пишет имя, стоит в дереве раньше FollowPath и раньше разворота.
    order = [child.tag for child in sequence]
    assert order.index("Fallback") < order.index("TurnSpin") < order.index("FollowPath")


def test_plugin_names_the_controller_before_it_can_fail():
    """Имя контроллера лежит на доске до любого выхода из tick(): пустое имя при двух контроллерах сервер отклоняет.

    Контроллер хода назад узел ставит только после расчёта и только когда разворота нет. Что он действительно
    выбран на пути позади, показывает строка журнала на стенде, а не этот тест.
    """
    code = _code(PLUGIN.read_text(encoding="utf-8"))
    ports = code[code.index("static BT::PortsList providedPorts()"):code.index("BT::NodeStatus tick() override")]
    assert 'BT::InputPort<std::string>(\n        "forward_controller", "FollowPath"' in ports
    assert 'BT::InputPort<std::string>(\n        "back_up_controller", ""' in ports
    assert 'BT::OutputPort<std::string>("controller_id"' in ports
    tick = code[code.index("BT::NodeStatus tick() override"):code.index("private:")]
    default = 'setOutput("controller_id", getInput<std::string>("forward_controller").value_or("FollowPath"));'
    assert tick.count(default) == 1
    assert tick.index(default) < tick.index("return BT::NodeStatus::")
    # Ход назад — после расчёта, в ветке «разворота нет».
    refused = tick[tick.index("if (!free_heading_spin_rad("):]
    refused = refused[: refused.index('setOutput("turn_spin_dist", spin);')]
    assert "if (backward) {\n        back_up();" in refused
    assert tick.count("back_up();") == 1
    chosen = code[code.index("void back_up()"):code.index("bool current_pose(")]
    assert 'getInput<std::string>("back_up_controller").value_or("")' in chosen
    assert "if (controller.empty()) {\n      return;" in chosen
    assert 'setOutput("controller_id", controller);' in chosen
    assert "RCLCPP_INFO(" in chosen


def test_bridge_asks_for_the_path_behind_only_when_there_is_no_turn():
    """Ход назад — когда разворота нет, а путь позади. Старый пакет на томе разворот не ломает; отказ функции виден."""
    bridge = _code(BRIDGE.read_text(encoding="utf-8"))
    assert "from rob_box_teleop.turn_in_place import path_behind" in bridge
    assert "backward = spin is None and bool(path_behind(body, (0.0, 0.0, 0.0), path))" in bridge
    # Импорт path_behind — отдельно от расчёта угла: пакет без неё оставляет разворот как был.
    snippet = bridge[bridge.index("const char * code ="):bridge.index("auto as_list")]
    assert snippet.index("turn_before_follow(body") < snippet.index("import path_behind")
    assert "except ImportError" in snippet
    assert "backward = false;" in bridge
    assert 'backward = !ok && reverse != nullptr && PyObject_IsTrue(reverse) == 1;' in bridge
    assert "PyErr_Print();" in bridge
    # Ошибку выполнения больше не глотают молча.
    run = bridge[bridge.index("PyRun_String("):]
    assert "PyErr_Clear();" not in run
