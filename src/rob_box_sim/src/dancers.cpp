// A group dance in front of the robot: the choreographer scene (rob_box_sim.dancers). Physics time, never wall time.
//
// The dance is a table in the world file, one pose per beat, the same for everyone. A pose is reached on the beat, held
// and left in time for the next one. Each dancer has their own trouble: behind the beat, the other arm, arms too low.
// They put it right from the next bar, on a word from the choreographer:
//   gz topic -t /rob_box/dancers -m gz.msgs.StringMsg -p 'data: "other dancer_3"'
// Words: "music 12.5" - beat zero is at 12.5 s; "dance all 24 72" - from beat 24 to beat 72; "sooner", "other", "higher" -
// your trouble is over; "cheer" - arms up. The second word is a name or "all".

#include <gz/plugin/Register.hh>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include "people_parts.hpp"

namespace rob_box {
constexpr char kTopic[] = "/rob_box/dancers";
constexpr double kDegree = GZ_PI/180;

// One pose. Arms, degrees away from the body, seen from the front: 0 hangs down, 90 to the side, 180 straight up, below
// zero across the body. Feet and hips, metres to the dancer's left. The chest leans and turns to the left, degrees.
// The last two are not in the table: how high the feet are on their way.
enum { LeftUpper, LeftFore, RightUpper, RightFore, LeftFoot, RightFoot, Sway, Down, Lean, Turn, LeftLift, RightLift, kAll };
constexpr int kInTable = LeftLift;
using Step = std::array<double, kAll>;
constexpr Step kStand{8, 4, 8, 4};
constexpr Step kCheer{152, 168, 152, 168, .05, -.05};
// How much of a beat the pose is held.
constexpr double kHold = .38;

inline Step mix(const Step &a, const Step &b, double part) {
  Step out;
  for (int i = 0; i < kAll; ++i) out[i] = a[i]+(b[i]-a[i])*part;
  return out;
}

// The turn of a limb from the way it was modelled to the way it should point. Its front stays in front.
inline Q point(const V &was, const V &now) {
  auto frame = [](V down) {
    V z = -down.Normalized(), x = V::UnitX-z*z.X();
    x.Normalize();
    V y = z.Cross(x);
    return Q(gz::math::Matrix3d(x.X(), y.X(), z.X(), x.Y(), y.Y(), z.Y(), x.Z(), y.Z(), z.Z()));
  };
  return frame(now)*frame(was).Inverse();
}

inline V carry(const P &pose, const V &spot) { return pose.Rot()*spot+pose.Pos(); }

// The limb hangs on this joint and points there.
inline P limb(const V &joint, const V &was, const V &place, const V &now) {
  Q turn = point(was, now);
  return P(place-turn*joint, turn);
}

class Dancer {
  Parts body;
  P base;
  double scale, shoulder, phase;
  double late, other, reach;      // the trouble: beats behind, 1 - the other arm, how far the arms go, 1 - all the way
  std::map<std::string, double> right;  // from which beat the trouble is over
  double from = 0, to = 0, cheers = -1;

  static constexpr double kNever = 1e9;

  double over(const std::string &trouble, double beat) const {
    auto it = right.find(trouble);
    return it == right.end() ? 0 : ease(beat-it->second);
  }

  Step step(const std::vector<Step> &dance, long number) const {
    return number < 0 || number >= std::lround(to-from) ? kStand : dance[number%dance.size()];
  }

  Step pose(const std::vector<Step> &dance, double beat) const {
    double mine = beat - from - late*(1-over("sooner", beat));
    long number = std::lround(std::floor(mine));
    Step here = step(dance, number), next = step(dance, number+1);
    double part = ease((mine-number-kHold)/(1-kHold));
    Step now = mix(here, next, part);
    for (int side : {0, 1})
      now[LeftLift+side] = 4*part*(1-part)*std::min(.06, .3*std::abs(next[LeftFoot+side]-here[LeftFoot+side]));
    double wrong = other*(1-over("other", beat)), far = reach+(1-reach)*over("higher", beat);
    for (int joint : {0, 1}) {
      double left = now[LeftUpper+joint], opposite = now[RightUpper+joint];
      now[LeftUpper+joint] = far*(left+(opposite-left)*wrong);
      now[RightUpper+joint] = far*(opposite+(left-opposite)*wrong);
    }
    return now;
  }

 public:
  std::string name;

  Dancer(std::string id, const std::string &config) : name(std::move(id)) {
    double x, y, yaw;
    std::istringstream in(config);
    if (!(in >> x >> y >> yaw >> scale >> shoulder >> phase >> late >> other >> reach) || !(scale > 0))
      throw std::invalid_argument("invalid dancer " + name);
    base = P(x, y, 0, 0, 0, yaw);
  }

  bool obey(const std::string &word, const std::vector<double> &numbers, double beat) {
    if (word == "dance") {
      if (numbers.size() != 2 || numbers[1] < numbers[0]) return false;
      from = numbers[0];
      to = numbers[1];
    }
    else if (word == "sooner" || word == "other" || word == "higher") right[word] = 4*std::ceil(beat/4);
    else if (word == "cheer") cheers = beat;
    else return false;
    return true;
  }

  // beat: below zero - there is no music yet.
  bool render(sim::World &world, ECM &ecm, const std::vector<Step> &dance, double now, double beat) {
    Step s = pose(dance, beat);
    double joy = cheers < 0 ? 0 : ease(beat-cheers);
    s = mix(s, kCheer, joy);
    bool busy = beat >= from-1 && beat < to+1;
    double groove = beat < 0 ? 0 : busy || joy > 0 ? 1 : .4, pulse = std::cos(2*GZ_PI*(beat-late*(1-over("sooner", beat))));
    for (int arm : {LeftUpper, RightUpper}) s[arm] += joy*9*std::sin(GZ_PI*beat+phase+arm) + 1.2*std::sin(1.3*now+phase+arm);

    // Straight legs carry the hips as high as both feet allow; a bent knee and the pulse of the music take the rest.
    const V hip(-.008, .093, .886), knee(-.003, .093, .492), ankle(-.012, .093, .10), neck(-.01, 0, 1.454);
    const double thigh = (knee-hip).Length(), shin = (ankle-knee).Length(), leg = thigh+shin-.003;
    double height = hip.Z();
    for (int side : {0, 1}) {
      double away = s[LeftFoot+side]-s[Sway];
      height = std::min(height, ankle.Z()+s[LeftLift+side]+std::sqrt(leg*leg-away*away));
    }
    height -= std::max(0., s[Down]+groove*.012*(1+pulse));
    P shift(0, s[Sway], height-hip.Z(), 0, 0, 0);
    V spine(hip.X(), 0, hip.Z());
    P chest = shift*pivot(spine, Q(-s[Lean]*kDegree, .02+.008*std::sin(1.7*now+3*phase), s[Turn]*kDegree));
    P hips = shift*pivot(spine, Q(0, 0, .4*s[Turn]*kDegree));

    std::map<std::string, P> parts;
    parts["torso"] = chest;
    parts["head"] = chest*pivot(neck, Q(.5*s[Lean]*kDegree, groove*.06*pulse, -.5*s[Turn]*kDegree+.05*std::sin(.6*now+phase)));
    parts["shade"] = P(0, .6*s[Sway]+.2*(s[LeftFoot]+s[RightFoot]), 0, 0, 0, 0);
    for (int side : {0, 1}) {
      const double sign = side ? -1 : 1;
      const std::string end = side ? "_r" : "_l";
      auto flip = [sign](V v) { return V(v.X(), sign*v.Y(), v.Z()); };

      V foot(0, s[LeftFoot+side], s[LeftLift+side]);
      V top = carry(hips, flip(hip)), low = flip(ankle)+foot, way = low-top;
      double far = std::min(way.Length(), thigh+shin-.0005);
      way.Normalize();
      V front = V::UnitX-way*way.X();
      front.Normalize();
      double along = (thigh*thigh-shin*shin+far*far)/(2*far);
      V bent = top+way*along+front*std::sqrt(std::max(0., thigh*thigh-along*along));
      parts["thigh"+end] = limb(flip(hip), flip(knee-hip), top, bent-top);
      parts["shin"+end] = limb(flip(knee), flip(ankle-knee), bent, low-bent);
      parts["foot"+end] = P(foot, Q::Identity);

      V root = flip(V(-.006, shoulder, 1.39)), elbow = flip(V(-.010, shoulder+.026, 1.10)), wrist(.054+.018*sign, .214*sign, .857);
      auto there = [sign](double degrees, double ahead) {
        return V(std::sin(ahead), sign*std::sin(degrees*kDegree)*std::cos(ahead), -std::cos(degrees*kDegree)*std::cos(ahead));
      };
      P upper = limb(root, elbow-root, root, there(s[LeftUpper+2*side], .14));
      parts["upper"+end] = chest*upper;
      parts["fore"+end] = chest*limb(elbow, wrist-elbow, carry(upper, elbow), there(s[LeftFore+2*side], .36));
    }
    return body.place(world, ecm, name, base, scale, parts);
  }
};

class Dancers : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate {
  sim::World world;
  std::vector<Dancer> dancers;
  std::vector<Step> dance;
  Words words;
  double beat = 0, music = -1, last = -1;

  void Hear(const std::string &line, double now) {
    std::istringstream in(line);
    std::string word, who;
    in >> word;
    if (word != "music") in >> who;
    std::vector<double> numbers;
    for (double number; in >> number;) numbers.push_back(number);
    int heard = 0;
    if (word == "music" && numbers.size() == 1) {
      music = numbers[0];
      heard = 1;
    }
    for (auto &one : dancers)
      if (who == "all" || who == one.name) heard += one.obey(word, numbers, Beats(now));
    if (heard) gzmsg << "[dancers] t=" << now << " " << line << "\n";
    else gzerr << "[dancers] nobody understood '" << line << "'\n";
  }

  double Beats(double now) const { return music < 0 ? -1e6 : (now-music)/beat; }

 public:
  void Configure(const sim::Entity &id, const std::shared_ptr<const sdf::Element> &sdf, ECM &,
                 sim::EventManager &) override try {
    world = sim::World(id);
    auto config = sdf->Clone();
    beat = config->Get<double>("beat");
    for (auto e = config->FindElement("step"); e; e = e->GetNextElement("step")) {
      std::istringstream in(e->Get<std::string>());
      Step one{};
      for (int i = 0; i < kInTable; ++i)
        if (!(in >> one[i])) throw std::invalid_argument("a step has fewer numbers than it should");
      dance.push_back(one);
    }
    for (auto e = config->FindElement("dancer"); e; e = e->GetNextElement("dancer"))
      dancers.emplace_back(e->Get<std::string>("name"), e->Get<std::string>());
    if (dancers.empty() || dance.empty() || !(beat > 0)) throw std::invalid_argument("no dancers, no dance or no beat");
    words.listen(kTopic);
    gzmsg << "[dancers] " << dancers.size() << " dancers, " << dance.size() << " beats, waiting for " << kTopic << "\n";
  } catch (const std::exception &error) {
    dancers.clear();
    gzerr << "[dancers] invalid configuration: " << error.what() << "\n";
  }

  void PreUpdate(const sim::UpdateInfo &info, ECM &ecm) override {
    if (info.paused || dancers.empty()) return;
    double now = std::chrono::duration<double>(info.simTime).count();
    if (last >= 0 && now >= last && now-last < .01999) return;
    last = now;
    for (const auto &line : words.take()) Hear(line, now);
    for (auto &one : dancers)
      if (!one.render(world, ecm, dance, now, Beats(now))) {
        dancers.clear();
        return;
      }
  }
};
}  // namespace rob_box

GZ_ADD_PLUGIN(rob_box::Dancers, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
