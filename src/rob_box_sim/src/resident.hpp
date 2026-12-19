// Local joint transforms in metres for stage_activity.py, +X forward, +Z up.
// The base model keeps the feet, chair and collision. Only visual parts move.
#pragma once

#include "activity.hpp"
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/World.hh>
#include <map>
#include <sstream>

namespace rob_box {
class Resident {
  using V = ignition::math::Vector3d;
  using Q = ignition::math::Quaterniond;
  using P = ignition::math::Pose3d;
  using Parts = std::map<std::string, P>;
  std::map<std::string, ignition::gazebo::Model> models;
  std::string name, action;
  P base;
  double scale, drop;
  int portrait;

  static V apply(const P &frame, V v) { return frame.Pos() + frame.Rot()*v; }

  static P pivot(V joint, Q rotation) {
    return P(joint-rotation*joint, rotation);
  }

  static P segment(V from, V to, V start, V end) {
    Q rotation;
    rotation.From2Axes(to-from, end-start);
    return P(start-rotation*from, rotation);
  }

  // Solve the triangle shoulder / elbow / wrist, bending down and out.
  // Limit reach before solving so the two sleeves stay connected.
  void reach(Parts &parts, int side, V target, Q hand) const {
    bool plumber = action == "plumber";
    V shoulder(-.006, side*.18, 1.39-drop);
    V elbow(-.01, side*.207, 1.114-drop);
    V wrist = plumber ? V(.036,-.214,.854) : V(.219, side*.136, .615);
    double a = (shoulder-elbow).Length(), b = (wrist-elbow).Length();
    V start = apply(parts.at("torso"), shoulder);
    V axis = target-start;
    double d = std::clamp(axis.Length(), std::abs(a-b)+.002, a+b-.001);
    axis.Normalize();
    V outward(0,side*.6,-1);
    V bend = outward-axis*axis.Dot(outward);
    bend.Normalize();
    double along = (a*a-b*b+d*d)/(2*d);
    V joint = start + axis*along + bend*std::sqrt(std::max(0.,a*a-along*along));
    V end = start + axis*d;
    std::string suffix = side==1 ? "_l" : "_r";
    parts["upper"+suffix] = segment(shoulder, elbow, start, joint);
    parts["lower"+suffix] = segment(elbow, wrist, joint, end);
    parts["hand"+suffix] = P(end-hand*V(.219,side*.136,.615),hand);
  }

  void table(Parts &parts, const Rhythm &r) const {
    for (int side : {-1,1}) {
      double lateral = side*.11 + .045*std::sin(r.clock*1.6+side);
      double z = .883 + r.tap(side);
      reach(parts, side, V(.573+.016*std::cos(r.clock*2+side),lateral,z)/scale, Q(0,.01,0));
    }
    if (action != "eat") return;
    double q = r.bite;
    V mouth = apply(parts.at("head"), V(.115,0,1.181));
    V soup = V(.75+.022*std::sin(r.clock*3),0,.87)/scale;
    V tip = soup*(1-q) + mouth*q + V(0,0,.065*std::sin(M_PI*q));
    Q angle(0,.25-.41*q,2.38*q);
    V grip = tip-angle*V(.158,0,0);
    Q hand(0,-.17*q,.90*q);
    reach(parts,-1,grip-hand*V(.085,.01,-.025),hand);
    V actual = apply(parts.at("hand_r"),V(.304,-.126,.59));
    parts["spoon"] = P(actual,angle);
  }

  void repair(Parts &parts, const Rhythm &r, double t) const {
    const P &body = parts.at("torso");
    // The wrench and closed hand share the same sleeve and shoulder.
    parts["wrench"] = body * pivot(V(-.006,.183,1.39),
        Q(.13*r.work, -.56*r.work-.24*r.inspect, -.48*r.inspect+.29*r.work));
    double q = r.puff;
    V mouth = apply(parts.at("head"),V(.115,-.026,1.551));
    V rest = apply(body,V(.19,-.25,.95));
    Q hand(0,-.36*q,1.96*q);
    V fingers = rest*(1-q) + mouth*q;
    reach(parts,-1,fingers-hand*V(.13,.01,-.035),hand);
    V held = apply(parts.at("hand_r"),V(.349,-.126,.58));
    P hidden(0,0,-2,0,0,0);
    parts["cigarette"] = r.smoke > 0 ? P(held,Q(0,.25,-.68)) : hidden;
    double age = std::fmod(t,1.35);
    V plume = held + V(.08+.043*std::sin(t*3),-.06,.02+.19*age);
    parts["smoke"] = r.smoke > 0 && age < 1.17 ? P(plume,Q::Identity) : hidden;
  }

  Parts pose(double t) const {
    Rhythm r(t,portrait);
    Parts parts;
    double lean = .022*std::sin(r.clock);
    if (action=="desk" || action=="eat") lean += .24;
    P hips;
    if (action=="plumber") {
      // Feet stay at the floor. The knee inherits ankle pitch and the hips
      // inherit knee pitch. Counter-rotate the chest to keep it upright.
      parts["shin"] = pivot(V(-.012,0,.10), Q(0,.69*r.squat,0));
      parts["thigh"] = parts["shin"] * pivot(V(-.003,0,.50),Q(0,-2.16*r.squat,0));
      hips = parts["thigh"] * pivot(V(-.008,0,.886),Q(0,1.47*r.squat,0));
      lean += .35*r.squat+.32*r.work;
      r.nod += .26*r.work-.13*r.squat;
      r.turn += .38*r.inspect;
    }
    parts["torso"] = hips * pivot(V(-.008,0,.886-drop),Q(r.sway,lean,.22*r.turn));
    parts["head"] = parts["torso"] * pivot(V(-.01,0,1.454-drop),Q(-.45*r.sway,r.nod-.5*lean,r.turn));
    if (action=="desk" || action=="eat") table(parts,r);
    if (action=="plumber") repair(parts,r,t);
    return parts;
  }

 public:
  Resident(std::string id, std::string kind, const std::string &config)
      : name(std::move(id)), action(std::move(kind)) {
    double x,y,yaw;
    std::istringstream input(config);
    if (!(input>>x>>y>>yaw>>scale>>drop>>portrait) || !(scale>0))
      throw std::invalid_argument("invalid resident " + name);
    base = P(x,y,0,0,0,yaw);
  }

  bool render(ignition::gazebo::World &world, ignition::gazebo::EntityComponentManager &ecm,
              double t, unsigned tick) {
    // Update quiet bystanders at 10 Hz, staggered across physics frames.
    if (!models.empty() && (action=="stand" || action=="sit") && (tick+portrait)%4) return true;
    for (auto &[key, local] : pose(t)) {
      auto [it, inserted] = models.try_emplace(key);
      if (inserted) {
        auto id = world.ModelByName(ecm, name+"_"+key);
        if (!id) {
          ignerr << "[recess] missing " << name << "_" << key << "\n";
          return false;
        }
        it->second = ignition::gazebo::Model(id);
      }
      local.Pos() *= scale;
      it->second.SetWorldPoseCmd(ecm, base*local);
    }
    return true;
  }
};
}  // namespace rob_box
