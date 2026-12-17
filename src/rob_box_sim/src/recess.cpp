// Fortress world system. All motion and pauses use physics time, never wall time.
#include "recess.hpp"
#include "resident.hpp"

#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/World.hh>
#include <ignition/plugin/Register.hh>
#include <array>
#include <optional>
#include <sstream>

namespace rob_box {
namespace sim = ignition::gazebo;
using Pose = ignition::math::Pose3d;
using ECM = sim::EntityComponentManager;

struct Body {
  std::string name;
  std::array<sim::Model, 7> parts;
  double stride = 0;

  explicit Body(std::string id) : name(std::move(id)) {}

  bool bind(sim::World &world, ECM &ecm) {
    int i = 0;
    for (auto part : {"", "_arm_l", "_thigh_l", "_shin_l", "_arm_r", "_thigh_r", "_shin_r"}) {
      auto entity = world.ModelByName(ecm, name + part);
      if (!entity) return false;
      parts[i++] = sim::Model(entity);
    }
    return true;
  }

  // OBJ vertices are expressed in the same frame at rest. Rotate about actual
  // joints. The shin inherits the hip transform and then bends about the knee.
  void render(ECM &ecm, const Student &s, bool moving) {
    stride = std::clamp(stride + (moving ? .15 : -.15), 0., 1.);
    const double k = s.scale, phase = s.walked * 2*M_PI / (1.12*k);
    const double swing = stride * std::cos(phase);
    Pose base(s.pos.x, s.pos.y, 0, 0, 0, s.yaw);
    auto pivot = [k](double x, double z, double pitch) {
      Pose origin(x*k, 0, z*k, 0, 0, 0);
      return origin * Pose(0, 0, 0, 0, pitch, 0) * origin.Inverse();
    };
    parts[0].SetWorldPoseCmd(ecm, base);
    for (int side : {1, -1}) {
      int i = side == 1 ? 1 : 4;
      double lift = stride * std::max(0., -side*std::sin(phase));
      double knee = .68 * lift;
      auto hip = pivot(-.006, .886, -.30*side*swing - knee*.55);
      parts[i].SetWorldPoseCmd(ecm, base * pivot(-.006, 1.39, .32*side*swing));
      parts[i+1].SetWorldPoseCmd(ecm, base * hip);
      parts[i+2].SetWorldPoseCmd(ecm, base * hip * pivot(-.012, .492, knee));
    }
  }
};

class Recess : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate {
  sim::World world;
  std::optional<Grid> floor;
  std::vector<Student> students;
  std::vector<Body> bodies;
  std::vector<Resident> residents;
  unsigned tick = 0;
  Robot bot{};
  bool bound = false;
  double last = -1, elapsed = 0;

 public:
  void Configure(const sim::Entity &id, const std::shared_ptr<const sdf::Element> &sdf,
                 ECM &, sim::EventManager &) override try {
    world = sim::World(id);
    auto config = sdf->Clone();
    std::istringstream grid(config->Get<std::string>("grid"));
    floor.emplace(grid);
    std::istringstream robot(config->Get<std::string>("robot"));
    if (!(robot >> bot.hx >> bot.hy)) throw std::invalid_argument("missing robot footprint");
    for (auto e = config->GetElement("student"); e; e = e->GetNextElement("student")) {
      std::istringstream params(e->Get<std::string>());
      students.emplace_back(params);
      bodies.emplace_back(e->Get<std::string>("name"));
    }
    for (auto e = config->FindElement("resident"); e; e = e->GetNextElement("resident")) {
      residents.emplace_back(e->Get<std::string>("name"),e->Get<std::string>("activity"),e->Get<std::string>());
    }
    if (students.empty()) throw std::invalid_argument("no students");
    ignmsg << "[recess] " << students.size() << " students, waiting for rob_box\n";
  } catch (const std::exception &error) {
    floor.reset();
    ignerr << "[recess] invalid configuration: " << error.what() << "\n";
  }

  void PreUpdate(const sim::UpdateInfo &info, ECM &ecm) override {
    if (info.paused || !floor) return;
    double now = std::chrono::duration<double>(info.simTime).count();
    if (last >= 0 && now >= last && now - last < .02499) return;
    auto robot = world.ModelByName(ecm, "rob_box");
    if (!robot) { last = -1; return; }
    // Fortress loads world systems before it creates the models.
    if (!bound) {
      for (auto &body : bodies) {
        if (!body.bind(world, ecm)) {
          ignerr << "[recess] incomplete model " << body.name << "\n";
          floor.reset();
          return;
        }
      }
      bound = true;
    }
    auto pose = sim::worldPose(robot, ecm);
    Point pos{pose.Pos().X(), pose.Pos().Y()};
    double dt = now - last;
    if (last < 0 || dt <= 0 || dt > .1) {
      last = now;
      bot.pos = pos;
      return;
    }
    last = now;
    elapsed += dt;
    ++tick;
    for (auto &resident : residents) {
      if (!resident.render(world,ecm,elapsed,tick)) {
        floor.reset();
        return;
      }
    }
    bot.velocity = (pos-bot.pos)*(1./dt);
    if (distance(pos, bot.pos) > 2*dt) bot.velocity = {};  // spawn or teleport
    bot.pos = pos;
    bot.yaw = pose.Rot().Yaw();
    std::vector<double> walked;
    for (const auto &s : students) walked.push_back(s.walked);
    advance(*floor, students, bot, elapsed, dt);
    for (size_t i = 0; i < students.size(); ++i) {
      auto &b = bodies[i];
      auto &s = students[i];
      bool moving = s.walked > walked[i];
      if (!moving && !b.stride) continue;
      b.render(ecm, s, moving);
      if (!moving && !b.stride) {
        auto actual = sim::worldPose(b.parts[0].Entity(), ecm);
        ignmsg << "[recess] t=" << elapsed << " " << b.name << " stopped at "
               << actual.Pos() << " target " << s.pos.x << " " << s.pos.y << "\n";
      }
    }
  }
};
}  // namespace rob_box

IGNITION_ADD_PLUGIN(rob_box::Recess, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPreUpdate)
