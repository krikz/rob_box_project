// People made of parts: what the coach scene (trainer.cpp) and the dance scene (dancers.cpp) have in common.
#pragma once

#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <algorithm>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace rob_box {
namespace sim = gz::sim;
using ECM = sim::EntityComponentManager;
using V = gz::math::Vector3d;
using Q = gz::math::Quaterniond;
using P = gz::math::Pose3d;

// From 0 to 1 without a jerk at either end.
inline double ease(double t) {
  t = std::clamp(t, 0., 1.);
  return t*t*(3-2*t);
}

// A turn about a joint, not about the origin.
inline P pivot(const V &joint, const Q &turn) { return P(joint-turn*joint, turn); }

// Words for the people come over a Gazebo topic, in another thread.
class Words {
  gz::transport::Node node;
  std::mutex mutex;
  std::vector<std::string> lines;

  void OnWord(const gz::msgs::StringMsg &message) {
    std::lock_guard<std::mutex> lock(mutex);
    lines.push_back(message.data());
  }

 public:
  void listen(const std::string &topic) {
    if (!node.Subscribe(topic, &Words::OnWord, this)) throw std::runtime_error("cannot subscribe to " + topic);
  }

  std::vector<std::string> take() {
    std::vector<std::string> fresh;
    std::lock_guard<std::mutex> lock(mutex);
    fresh.swap(lines);
    return fresh;
  }
};

// The parts of one person are models "<name>_<part>"; a part is modelled where it is when the person stands still.
class Parts {
  std::map<std::string, sim::Model> models;

 public:
  // false: there is no such part in the world.
  bool place(sim::World &world, ECM &ecm, const std::string &name, const P &base, double scale,
             std::map<std::string, P> &parts) {
    for (auto &[key, local] : parts) {
      auto [it, inserted] = models.try_emplace(key);
      if (inserted) {
        auto id = world.ModelByName(ecm, name+"_"+key);
        if (!id) {
          gzerr << "[people] missing " << name << "_" << key << "\n";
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
}  // namespace rob_box
