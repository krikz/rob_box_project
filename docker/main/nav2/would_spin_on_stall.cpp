// #4475: узел дерева «нужен разворот на месте перед FollowPath».
// Угол считает rob_box_teleop.turn_in_place.turn_before_follow (pytest). Здесь
// только чтение пути, скана в base_footprint, курса цели и нулевого сдвига и вызов
// той же функции. Сейчас в ней один случай: цель позади и смотрит назад — разворот
// лицом к пути. Ветка «нос в стене» (free_spin) не вызывается, см. заголовок модуля.
//
// SUCCESS — путь не пуст, с начала цели сдвига нет, функция вернула угол: он
// записан в {turn_spin_dist}, следом дерево шлёт TurnSpin, затем FollowPath.
// FAILURE — разворот не слать. Дерево ставит 0, Spin на 0 рад сразу успешен.
//
// Сдвиг — не новый порог. Первый тик запоминает позу. Пока база не ушла дальше
// клетки costmap (0.05 м, resolution в nav2_params), прогресс нулевой. Поехал —
// FAILURE, FollowPath не перебивается. Дерево одно на configure: без сброса
// вторая цель видит сдвиг от первой. Humble ConditionNode::halt() final и
// пустой, onHalted() только у StatefulActionNode — start_ сбрасывается в tick
// при IDLE (parent resetStatus) или новом пути.
// Точки скана и путь — в base_footprint (лидар не в базе, lslidar_n10 x≈−0.17).
// Функция поэтому зовётся с позой (0,0,0): map-yaw разворачивает стену за спину.
//
// Подписка на /scan живёт в своей группе обратных вызовов со своим исполнителем,
// и tick() сам его прокручивает. Узел дерева на доске ("node") в Humble никто не
// крутит (rclcpp::spin_some(client_node_) убран, navigation2 #2251): подписка в
// группе по умолчанию не получала ни одного скана, scan_ оставался пустым, и узел
// отвечал FAILURE на каждом тике. HIL 08.12: 298 тиков из 298, предповорота не было
// ни разу с тех пор, как узел появился. Так же устроены штатные IsBatteryLow и
// GoalUpdater.
//
// Курс цели — ориентация последней позы пути: NavFn кладёт туда цель как есть
// (use_final_approach_orientation не задан). В base_footprint это курс цели
// относительно носа. По нему функция отличает «цель позади и смотрит назад —
// сначала развернись к пути» (HIL 08.12: DWB ехал к такой цели задом) от
// «сдай назад», где разворот не нужен. Кватернион нулевой — курса нет.
//
// #5444: узел ещё и выбирает, кому дерево отдаст FollowPath. Путь уходит назад, а
// разворота нет («сдай назад», тупик) — DWB поедет задом, и его критик PreferForward
// штрафует этот ход так же, как ничью у двери: стенд разворотов 11.12.2026, 0.8 м назад —
// 8.6–15.5 с и 7–17 смен знака скорости вместо 6.5–7.0 с без единой. Такой путь уходит
// второму экземпляру DWB, без этого критика (back_up_controller); любой другой и любой
// отказ узла — прежнему (forward_controller). Имя лежит в {controller_id} до любого
// выхода из tick(): FollowPath с пустым именем при двух контроллерах сервер отклоняет.
// Решение — раз на попытку FollowPath, как и угол: цель, пришедшая поверх едущей,
// узел не тикает, она идёт с контроллером прежней и без предповорота.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// lyrical ships BehaviorTree.CPP 4 (behaviortree_cpp), not v3.
// NodeConfig is a typedef of the old NodeConfiguration; status()/PortsList
// and BT_REGISTER_NODES keep the v3 names.
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
// Humble: Buffer::transform<PoseStamped> берёт tf2::getTimestamp / getFrameId /
// doTransform. Без этой специализации g++ оставляет их undefined, и bt_navigator
// не грузит .so (Could not load library … undefined symbol getTimestamp).
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

#include "turn_in_place_py.hpp"

namespace rob_box
{

namespace
{
// Клетка global/local costmap. Дальше неё с начала цели — уже прогресс, не ноль.
constexpr double kNoProgressM = 0.05;
// Ожидание скана, если очередь подписки пуста: 4 × 50 мс = два периода лидара 10 Гц (lslidar N10).
constexpr int kScanWaitSlices = 4;
constexpr std::chrono::milliseconds kScanWaitSlice{50};
// Ожидание TF global → base на штамп скана. Звено icp_odom → odom на этот штамп публикует
// одометрия ICP, когда обработает скан с тем же штампом. Скан узел берёт из очереди, ему
// 0.3–0.4 с (см. tick()), поэтому обычно TF уже есть. HIL 09.12 (#5315), этаж: одометрия
// отстала на 0.58 с (обновление ICP 0.18 с вместо 0.03 с), прежних 0.1 с ожидания не
// хватило. Узел ответил FAILURE, разворота не было, DWB выехал из кабинета задом и встал
// в проёме: две цели подряд ABORTED, 27 и 32 восстановления. В тот день одометрия
// отставала на старте каждой из 48 целей, на 0.07–0.64 с. Опыт с паузой одометрии: пауза
// за 0.15 с до цели развороту не мешает, за 0.55 с — срывает его каждый раз (4 из 4).
// 1 с — десять периодов лидара; с возрастом скана узел терпит отставание одометрии
// около 1.3 с. Узел тикается один раз на попытку FollowPath, корпус в это время стоит:
// секунда ожидания дешевле потерянного разворота.
constexpr double kPoseTfWaitS = 1.0;
// Прежнее ожидание. Ждали дольше — строка в лог: по ней видно, как часто запас нужен.
constexpr double kPoseTfUsualWaitS = 0.1;
// Время на разворот — умолчание штатного Spin дерева (spin_action.hpp, time_allowance).
constexpr double kTurnSpinTimeAllowanceS = 10.0;

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

class WouldSpinOnStall : public BT::ConditionNode
{
public:
  WouldSpinOnStall(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config)
  {
    // Nav2 1.5 (Lyrical, #6302): на доске bt_navigator — nav2::LifecycleNode, не rclcpp::Node
    // (иначе «Any::convert: no known safe conversion» при сборке дерева).
    node_ = config.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    tf_ = config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    node_->get_parameter_or("global_frame", global_frame_, std::string("map"));
    node_->get_parameter_or("robot_base_frame", base_frame_, std::string("base_footprint"));
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions sub_option;
    sub_option.callback_group = callback_group_;
    // Подписка базового rclcpp_lifecycle: у nav2::LifecycleNode своя create_subscription с другим порядком
    // аргументов, и она скрывает базовую.
    scan_sub_ = node_->rclcpp_lifecycle::LifecycleNode::create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {scan_ = msg;}, sub_option);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<double>("clearance_m", 0.10, "зазор «нос в стене», м — spin_stop_m защиты"),
      BT::InputPort<std::string>(
        "forward_controller", "FollowPath", "контроллер FollowPath для любого пути, кроме хода назад"),
      BT::InputPort<std::string>(
        "back_up_controller", "", "контроллер для пути позади без разворота; пусто — тот же, что вперёд"),
      BT::OutputPort<double>("turn_spin_dist", "угол Spin, рад; тот же ключ доски, что spin_dist"),
      BT::OutputPort<std::string>("controller_id", "кому дерево отдаёт FollowPath этой попытки"),
    };
  }

  BT::NodeStatus tick() override
  {
    // Скан без часов (в HIL время симовое). Узел тикают редко, между тиками подписку
    // никто не крутит, и в её очереди лежат последние сканы: SensorDataQoS, глубина 5,
    // полсекунды при 10 Гц. spin_some() в Humble исполняет по одному сообщению на
    // подписку за вызов (ros2/rclcpp #2655), следующий spin_once() берёт ещё одно. В
    // scan_ поэтому попадает второй по старшинству скан очереди: ему 0.3–0.4 с, а не
    // «пришедший во время тика», как было задумано. Для выбора угла он годится: корпус
    // стоит, поза и путь берутся на тот же штамп. Заодно узел не зависит от паузы в
    // потоке сканов и от того, успела ли одометрия обработать последний скан.
    // Очередь пуста — ждём не дольше двух периодов лидара 10 Гц; не пришёл — угол не
    // считается. Возраст скана узел не проверяет: у замолчавшего лидара в очереди
    // остаются старые сканы (стоящего робота в этом случае держит защита).
    // #5444: до решения — контроллер хода вперёд; он же остаётся при любом отказе ниже.
    setOutput("controller_id", getInput<std::string>("forward_controller").value_or("FollowPath"));
    callback_group_executor_.spin_some();
    scan_.reset();
    for (int i = 0; i < kScanWaitSlices && !scan_; ++i) {
      callback_group_executor_.spin_once(kScanWaitSlice);
    }
    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.empty() || tf_ == nullptr) {
      return BT::NodeStatus::FAILURE;
    }
    if (!scan_) {
      no_turn("no scan on /scan during the tick");
      return BT::NodeStatus::FAILURE;
    }
    const auto & goal = path.poses.back().pose.position;
    const bool new_path = !goal_valid_ ||
      std::hypot(goal.x - goal_x_, goal.y - goal_y_) > kNoProgressM;
    // executeTick в 3.8 не ставит RUNNING до tick(); halt() сюда не зовут
    // (ConditionNode не RUNNING). IDLE = новая попытка после resetStatus.
    if (status() == BT::NodeStatus::IDLE || new_path) {
      start_valid_ = false;
    }
    goal_x_ = goal.x;
    goal_y_ = goal.y;
    goal_valid_ = true;
    geometry_msgs::msg::PoseStamped pose;
    if (!current_pose(pose)) {
      return BT::NodeStatus::FAILURE;
    }
    if (!start_valid_) {
      start_ = pose;
      start_valid_ = true;
    }
    const double dx = pose.pose.position.x - start_.pose.position.x;
    const double dy = pose.pose.position.y - start_.pose.position.y;
    if (std::hypot(dx, dy) > kNoProgressM) {
      return BT::NodeStatus::FAILURE;
    }
    std::vector<std::pair<double, double>> points;
    if (!points_in_base(points)) {
      no_turn("the scan is not transformed to the base frame");
      return BT::NodeStatus::FAILURE;
    }
    std::vector<std::pair<double, double>> way;
    double goal_yaw = 0.0;
    bool has_goal_yaw = false;
    if (!path_in_base(path, way, has_goal_yaw, goal_yaw)) {
      no_turn("the path is not transformed to the base frame");
      return BT::NodeStatus::FAILURE;
    }
    const double clearance = getInput<double>("clearance_m").value_or(0.10);
    double spin = 0.0;
    bool backward = false;
    if (!free_heading_spin_rad(points, way, clearance, has_goal_yaw, goal_yaw, spin, backward)) {
      if (backward) {
        back_up();
      }
      return BT::NodeStatus::FAILURE;
    }
    setOutput("turn_spin_dist", spin);
    return BT::NodeStatus::SUCCESS;
  }

private:
  // Узел ответил FAILURE не по геометрии: разворота не будет, и в логе должно быть почему.
  // До #5315 узел молчал, и причину отказа пришлось восстанавливать по времени ответа.
  void no_turn(const char * why) const
  {
    RCLCPP_WARN(node_->get_logger(), "WouldSpinOnStall: %s, no turn before FollowPath", why);
  }

  // Путь позади, разворота нет: FollowPath этой попытки — контроллеру без штрафа за ход назад.
  // Строка в лог — по ней на стенде считают, сколько раз дерево так решило.
  void back_up()
  {
    const std::string controller = getInput<std::string>("back_up_controller").value_or("");
    if (controller.empty()) {
      return;
    }
    setOutput("controller_id", controller);
    RCLCPP_INFO(
      node_->get_logger(),
      "WouldSpinOnStall: the path is behind and no turn is due, FollowPath goes to %s", controller.c_str());
  }

  bool current_pose(geometry_msgs::msg::PoseStamped & pose) const
  {
    geometry_msgs::msg::PoseStamped base;
    base.header.frame_id = base_frame_;
    base.header.stamp = scan_->header.stamp;
    base.pose.orientation.w = 1.0;
    const auto asked = std::chrono::steady_clock::now();
    try {
      pose = tf_->transform(base, global_frame_, tf2::durationFromSec(kPoseTfWaitS));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(
        node_->get_logger(),
        "WouldSpinOnStall: no TF %s -> %s at the scan stamp within %.1f s, no turn before FollowPath: %s",
        base_frame_.c_str(), global_frame_.c_str(), kPoseTfWaitS, ex.what());
      return false;
    }
    const double waited_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - asked).count();
    if (waited_s > kPoseTfUsualWaitS) {
      RCLCPP_INFO(
        node_->get_logger(), "WouldSpinOnStall: waited %.2f s for TF %s -> %s at the scan stamp",
        waited_s, base_frame_.c_str(), global_frame_.c_str());
    }
    return true;
  }

  bool points_in_base(std::vector<std::pair<double, double>> & points) const
  {
    double mx = 0.0;
    double my = 0.0;
    double myaw = 0.0;
    if (scan_->header.frame_id != base_frame_) {
      geometry_msgs::msg::PoseStamped laser;
      laser.header = scan_->header;
      laser.pose.orientation.w = 1.0;
      geometry_msgs::msg::PoseStamped in_base;
      try {
        in_base = tf_->transform(laser, base_frame_, tf2::durationFromSec(0.1));
      } catch (const tf2::TransformException &) {
        return false;
      }
      mx = in_base.pose.position.x;
      my = in_base.pose.position.y;
      myaw = yaw_of(in_base.pose.orientation);
    }
    const double c = std::cos(myaw);
    const double s = std::sin(myaw);
    points.reserve(scan_->ranges.size());
    double angle = scan_->angle_min;
    for (float range : scan_->ranges) {
      if (std::isfinite(range) && range >= scan_->range_min && range <= scan_->range_max) {
        const double lx = range * std::cos(angle);
        const double ly = range * std::sin(angle);
        points.emplace_back(mx + c * lx - s * ly, my + s * lx + c * ly);
      }
      angle += scan_->angle_increment;
    }
    return true;
  }

  bool path_in_base(
    const nav_msgs::msg::Path & path, std::vector<std::pair<double, double>> & way,
    bool & has_goal_yaw, double & goal_yaw) const
  {
    has_goal_yaw = false;
    way.reserve(path.poses.size());
    for (size_t i = 0; i < path.poses.size(); ++i) {
      geometry_msgs::msg::PoseStamped in = path.poses[i];
      // Курс есть, только если планировщик положил в позу настоящий кватернион:
      // норму смотрим до преобразования, после него нулевой уже не отличить.
      const auto & source = path.poses[i].pose.orientation;
      const bool oriented = source.x * source.x + source.y * source.y +
        source.z * source.z + source.w * source.w > 0.5;
      if (in.header.frame_id.empty()) {
        in.header.frame_id = path.header.frame_id;
      }
      // Путь лежит в неподвижной системе, его место от времени не зависит. Штамп позы
      // пути — время планирования: с ним tf2 берёт позу корпуса на тот момент, и после
      // разворота путь снова «оказывался позади» (HIL 08.12, door_turn_3: FollowPath
      // отказал через 2 с после разворота, узел заказал второй разворот на тот же угол,
      // а через 10 с, за краем буфера TF, преобразование падало). Время — как у скана
      // и позы корпуса.
      in.header.stamp = scan_->header.stamp;
      if (in.header.frame_id != base_frame_) {
        try {
          in = tf_->transform(in, base_frame_, tf2::durationFromSec(0.1));
        } catch (const tf2::TransformException &) {
          return false;
        }
      }
      way.emplace_back(in.pose.position.x, in.pose.position.y);
      if (i + 1 == path.poses.size() && oriented) {
        goal_yaw = yaw_of(in.pose.orientation);
        has_goal_yaw = true;
      }
    }
    return !way.empty();
  }

  nav2::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  geometry_msgs::msg::PoseStamped start_;
  bool start_valid_{false};
  double goal_x_{0.0};
  double goal_y_{0.0};
  bool goal_valid_{false};
  std::string global_frame_{"map"};
  std::string base_frame_{"base_footprint"};
};

// Разворот на угол с доски. Штатный Spin дерева в Humble читает spin_dist один раз,
// в конструкторе (nav2_behavior_tree/plugins/action/spin_action.cpp): дерево строится,
// ключа на доске ещё нет, и узел навсегда остаётся с углом 0. HIL 08.12: WouldSpinOnStall
// ответил SUCCESS и записал угол, а behavior_server получил «Turning 0.00».
// Этот узел читает порт на каждом старте (on_tick) — так сделан Spin в Jazzy. Счётчик
// восстановлений не трогает: разворот до курса — не recovery.
class TurnSpin : public nav2_behavior_tree::BtActionNode<nav2_msgs::action::Spin>
{
public:
  TurnSpin(
    const std::string & xml_tag_name, const std::string & action_name,
    const BT::NodeConfiguration & conf)
  : nav2_behavior_tree::BtActionNode<nav2_msgs::action::Spin>(xml_tag_name, action_name, conf)
  {
  }

  void on_tick() override
  {
    double dist = 0.0;
    getInput("spin_dist", dist);
    double time_allowance = kTurnSpinTimeAllowanceS;
    getInput("time_allowance", time_allowance);
    goal_.target_yaw = dist;
    goal_.time_allowance = rclcpp::Duration::from_seconds(time_allowance);
  }

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<double>("spin_dist", 0.0, "угол разворота, рад; читается на каждом старте узла"),
        BT::InputPort<double>(
          "time_allowance", kTurnSpinTimeAllowanceS, "время на разворот, с — как у штатного Spin"),
      });
  }
};

}  // namespace rob_box

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rob_box::WouldSpinOnStall>("WouldSpinOnStall");
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config)
    {
      return std::make_unique<rob_box::TurnSpin>(name, "spin", config);
    };
  factory.registerBuilder<rob_box::TurnSpin>("TurnSpin", builder);
}
