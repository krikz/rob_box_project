// People doing squats in front of the robot: the coach scene. Everything runs on physics time, never on wall time.
//
// One squat amount q (0 standing, 1 at the bottom) bends the ankle, the knee and the hip. The feet stay on the floor.
// How deep a person goes and how far the chest leans is their form. It changes only between two squats, on a word from
// the coach:
//   gz topic -t /rob_box/trainees -m gz.msgs.StringMsg -p 'data: "deeper trainee_2"'
// Words: "start", "rest", "deeper", "upright", "cheer" (arms up). Without a name the word is for everyone.

#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rob_box {
namespace sim = gz::sim;
using ECM = sim::EntityComponentManager;

constexpr char kTopic[] = "/rob_box/trainees";

// Angles from the vertical at the bottom of a squat, radians: the shin leans forward, the thigh goes back, the chest
// forward.
struct Form { double shin, thigh, lean; };
constexpr Form kGood{.50, 1.72, .52};

inline double ease(double t) {
  t = std::clamp(t, 0., 1.);
  return t*t*(3-2*t);
}

class Trainee {
  using V = gz::math::Vector3d;
  using Q = gz::math::Quaterniond;
  using P = gz::math::Pose3d;
  std::map<std::string, sim::Model> models;
  P base;
  double scale, period, phase;
  Form form, wanted;
  bool wants = false;    // the coach said "start" and has not said "rest"
  double began = -1;     // when this squat began; -1 — standing
  double cheers = -1;    // when the arms went up; -1 — they did not
  int done = 0;

  static P pivot(V joint, double pitch) {
    Q turn(0, pitch, 0);
    return P(joint-turn*joint, turn);
  }

 public:
  std::string name;

  Trainee(std::string id, const std::string &config) : name(std::move(id)) {
    double x, y, yaw;
    std::istringstream in(config);
    if (!(in >> x >> y >> yaw >> scale >> period >> phase >> form.shin >> form.thigh >> form.lean) ||
        !(scale > 0) || !(period > 1))
      throw std::invalid_argument("invalid trainee " + name);
    base = P(x, y, 0, 0, 0, yaw);
    wanted = form;
  }

  bool obey(const std::string &word, double now) {
    if (word == "start") {
      // A squat begun before "rest" is finished first: nobody jumps up between two frames.
      if (!wants && began < 0) began = now + phase;
      wants = true;
      cheers = -1;
    }
    else if (word == "rest") wants = false;
    else if (word == "deeper") { wanted.shin = kGood.shin; wanted.thigh = kGood.thigh; }
    else if (word == "upright") wanted.lean = kGood.lean;
    else if (word == "cheer") cheers = now + .4*phase;
    else return false;
    return true;
  }

  // Down in 38 % of the period, a short stay at the bottom, up in 32 %, the rest is standing.
  double amount(double now) {
    if (began < 0 || now < began) return 0;
    double part = (now-began)/period;
    if (part >= 1) {
      ++done;
      form = wanted;
      began = wants ? began+period : -1;
      if (began < 0) return 0;
      part = (now-began)/period;
    }
    return ease(part/.38) * ease((.80-part)/.32);
  }

  bool render(sim::World &world, ECM &ecm, double now) {
    double q = amount(now);
    double breath = .012*std::sin(1.7*now+3*phase), same = 1+.035*std::sin(2.4*done+phase);
    double shin = form.shin*q, thigh = form.thigh*q*same, lean = form.lean*q + breath + .02;
    double joy = cheers < 0 ? 0 : ease((now-cheers)/.7);
    // The arms go forward for balance, and up when the coach cheers.
    double reach = 1.45*ease(q*1.5)*(1-joy) + (2.85+.16*std::sin(8.5*now+phase))*joy;
    std::map<std::string, P> parts;
    P ankle = pivot(V(-.012, 0, .10), shin);
    P knee = ankle*pivot(V(-.003, 0, .492), -shin-thigh);
    P hips = knee*pivot(V(-.008, 0, .886), thigh);
    P torso = hips*pivot(V(-.008, 0, .886), lean);
    for (const char *side : {"_l", "_r"}) {
      parts[std::string("shin")+side] = ankle;
      parts[std::string("thigh")+side] = knee;
      parts[std::string("arm")+side] = torso*pivot(V(-.006, 0, 1.39), -reach-lean);
    }
    parts["torso"] = torso;
    parts["head"] = torso*pivot(V(-.01, 0, 1.454), -.72*lean + .03*std::sin(.9*now+phase));
    for (auto &[key, local] : parts) {
      auto [it, inserted] = models.try_emplace(key);
      if (inserted) {
        auto id = world.ModelByName(ecm, name+"_"+key);
        if (!id) {
          gzerr << "[trainer] missing " << name << "_" << key << "\n";
          return false;
        }
        it->second = sim::Model(id);
      }
      local.Pos() *= scale;
      it->second.SetWorldPoseCmd(ecm, base*local);
    }
    return true;
  }
};

class Trainer : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate {
  sim::World world;
  std::vector<Trainee> trainees;
  gz::transport::Node node;
  std::mutex mutex;
  std::vector<std::string> words;
  double last = -1;

  void OnWord(const gz::msgs::StringMsg &message) {
    std::lock_guard<std::mutex> lock(mutex);
    words.push_back(message.data());
  }

 public:
  void Configure(const sim::Entity &id, const std::shared_ptr<const sdf::Element> &sdf, ECM &,
                 sim::EventManager &) override try {
    world = sim::World(id);
    auto config = sdf->Clone();
    for (auto e = config->FindElement("trainee"); e; e = e->GetNextElement("trainee"))
      trainees.emplace_back(e->Get<std::string>("name"), e->Get<std::string>());
    if (trainees.empty()) throw std::invalid_argument("no trainees");
    if (!node.Subscribe(kTopic, &Trainer::OnWord, this))
      throw std::runtime_error(std::string("cannot subscribe to ") + kTopic);
    gzmsg << "[trainer] " << trainees.size() << " trainees, waiting for " << kTopic << "\n";
  } catch (const std::exception &error) {
    trainees.clear();
    gzerr << "[trainer] invalid configuration: " << error.what() << "\n";
  }

  void PreUpdate(const sim::UpdateInfo &info, ECM &ecm) override {
    if (info.paused || trainees.empty()) return;
    double now = std::chrono::duration<double>(info.simTime).count();
    if (last >= 0 && now >= last && now-last < .01999) return;
    last = now;
    std::vector<std::string> fresh;
    {
      std::lock_guard<std::mutex> lock(mutex);
      fresh.swap(words);
    }
    for (const auto &line : fresh) {
      std::istringstream in(line);
      std::string word, who;
      in >> word >> who;
      int heard = 0;
      for (auto &one : trainees)
        if (who.empty() || one.name == who) heard += one.obey(word, now);
      if (heard) gzmsg << "[trainer] t=" << now << " " << line << "\n";
      else gzerr << "[trainer] nobody understood '" << line << "'\n";
    }
    for (auto &one : trainees)
      if (!one.render(world, ecm, now)) {
        trainees.clear();
        return;
      }
  }
};
}  // namespace rob_box

GZ_ADD_PLUGIN(rob_box::Trainer, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
