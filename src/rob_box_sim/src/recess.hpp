// Grid and pedestrian motion for the building world. No ROS or Gazebo dependency.
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <istream>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace rob_box {
struct Point {
  double x, y;
  Point operator+(Point b) const { return {x + b.x, y + b.y}; }
  Point operator-(Point b) const { return {x - b.x, y - b.y}; }
  Point operator*(double k) const { return {x * k, y * k}; }
};

inline double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

// The robot's own track, 10 cm between points, oldest first. Guests walk along
// it, so they pass doors and corners the way the robot did.
struct Trail {
  std::vector<Point> points;
  // Metres of track recorded so far, including points already dropped.
  double length = 0;

  void add(Point p) {
    if (!points.empty() && distance(points.back(), p) < .1) return;
    if (!points.empty()) length += distance(points.back(), p);
    points.push_back(p);
    if (points.size() > 4000) points.erase(points.begin(), points.begin() + 2000);
  }

  // Metres driven from the moment the track was `mark` metres long to `head`.
  double since(double mark, Point head) const {
    return points.empty() ? 0 : length - mark + distance(points.back(), head);
  }

  // The point `back` metres of travel behind `head`, the robot's current position.
  Point behind(Point head, double back) const {
    Point at = head;
    for (auto it = points.rbegin(); it != points.rend(); ++it) {
      double step = distance(at, *it);
      if (step >= back) return at + (*it - at) * (back / step);
      back -= step;
      at = *it;
    }
    return at;
  }
};

namespace guide {
constexpr double engage = 4.0;    // the robot came this close to a waiting guest
constexpr double leave = .4;      // and then drove this much farther away
constexpr double moving = .05;    // m/s, slower is standing or turning in place
constexpr double release = 180;   // s parked near the guests: the tour is over
constexpr double lane = .7;       // the robot passes a person this far from its axis
constexpr double ahead = 2.5;     // a guest closer than this in the lane steps aside
constexpr double patience = 4;    // s a stopped robot still wants to pass the way it drove
constexpr double parked = 3;      // s without driving: the robot stopped at a place, not for a turn
constexpr double personal = 1.6;  // a gathering guest stands no nearer: the camera sees the face
constexpr double view = .44;      // rad, half the camera field minus a margin: gather in view
constexpr double apart = .25;     // rad, two people this far apart as seen from the robot: the lidar sees both
}  // namespace guide

struct Robot {
  Point pos;
  double yaw;
  Point velocity;
  double hx = .3064, hy = .3025;
  Trail trail;
  // Where it last drove and how long ago. A robot that stopped in front of a
  // person blocking it still wants to pass.
  Point heading{1, 0};
  double idle = 1e9;

  double clearance(Point p, double seconds = 0) const {
    Point d = p - pos - velocity * seconds;
    double c = std::cos(yaw), s = std::sin(yaw);
    return std::hypot(std::max(0., std::abs(d.x*c + d.y*s) - hx),
                      std::max(0., std::abs(d.y*c - d.x*s) - hy));
  }

  double speed() const { return std::hypot(velocity.x, velocity.y); }

  // Driving, not turning in place: the model origin is ahead of the wheel axle and slides sideways in a turn
  // (stand №93: a 180° turn carried it 0.29 m, and the guests took the turn for the robot driving off).
  bool driving() const {
    double v = speed();
    return v > guide::moving && std::abs(velocity.x*std::cos(yaw) + velocity.y*std::sin(yaw)) > .7*v;
  }

  void track(double dt) {
    if (driving()) {
      heading = velocity * (1. / speed());
      idle = 0;
    } else {
      idle += dt;
    }
  }
};

// A guest comes in from the street, waits in the hall, follows the robot once
// it has come up to them and leaves, and stays where it parks for long.
enum class Visit { none, outside, entering, waiting, following, settled };

inline const char *visit_name(Visit v) {
  switch (v) {
    case Visit::outside: return "outside";
    case Visit::entering: return "entering";
    case Visit::waiting: return "waiting";
    case Visit::following: return "following";
    case Visit::settled: return "settled";
    default: return "none";
  }
}

struct Student {
  Point pos, goal, home;
  double start, speed, scale, yaw = -1.5707963, walked = 0, replan = 0;
  bool returning = false;
  std::vector<Point> route;
  // Guests only: the waiting place is `goal`, the street is `home`.
  Visit visit = Visit::none;
  double delay = 0, gap = 0, closest = 1e9, still = 0;
  // Track length when the robot came closest: a guest follows its way from the meeting on, not the way it came
  // (after a turn next to the guests that way leads ahead of the robot again).
  double met = 0;
  std::string name;
  // Where the guest stands while the robot is parked and its own place is in a door's way.
  Point spot{0, 0};
  bool gathered = false, in_view = false;

  explicit Student(std::istream &in) {
    if (!(in >> pos.x >> pos.y >> goal.x >> goal.y >> start >> speed >> scale))
      throw std::invalid_argument("invalid student");
    home = pos;
  }

  // Street start, waiting place, delay, walking speed, height scale and the
  // distance kept behind the robot, measured along its track.
  static Student guest(std::istream &in) {
    Student s(in);
    if (!(in >> s.gap) || s.gap < .9 || !(s.speed > 0)) throw std::invalid_argument("invalid guest");
    s.visit = Visit::outside;
    s.delay = s.start;
    s.yaw = 0;
    return s;
  }
};

// Someone nearer to the robot stands in front of `c`, as seen from the robot: the lidar sees only the nearer one.
// Guests that followed single file and stopped behind a parked robot hid each other (stand 19.12.2026 11:06Z:
// face_group counted one of two at the auditorium and in the hall).
inline bool hidden(Point c, Point robot, const std::vector<Point> &others) {
  Point rel = c - robot;
  double away = std::hypot(rel.x, rel.y);
  if (away < 1e-6) return false;
  return std::any_of(others.begin(), others.end(), [&](Point o) {
    Point to = o - robot;
    double near = std::hypot(to.x, to.y);
    return near > 1e-6 && near < away && (rel.x*to.x + rel.y*to.y) / (away*near) > std::cos(guide::apart);
  });
}

class Grid {
  Point origin;
  int width, height;
  std::string cells;
  // Doorways (narrow) and their mouths: cells within 0.8 m of a doorway. Computed once.
  std::vector<char> tight, mouths;

  int index(Point p) const {
    int x = std::lround((p.x-origin.x)*10), y = std::lround((p.y-origin.y)*10);
    return x < 0 || y < 0 || x >= width || y >= height ? -1 : y*width+x;
  }
  Point point(int id) const {
    return origin + Point{(id % width)*.1, (id / width)*.1};
  }

 public:
  explicit Grid(std::istream &in) {
    if (!(in >> origin.x >> origin.y >> width >> height) || width < 1 || height < 1)
      throw std::invalid_argument("invalid recess grid");
    for (int j = 0; j < height; ++j) {
      std::string row;
      if (!(in >> row) || int(row.size()) != width) throw std::invalid_argument("invalid recess row");
      cells += row;
    }
    tight.assign(cells.size(), 0);
    mouths.assign(cells.size(), 0);
    for (int i = 0; i < int(cells.size()); ++i) tight[i] = cells[i] == '.' && across(i) < 8;
    for (int i = 0; i < int(cells.size()); ++i) {
      if (!tight[i]) continue;
      for (int y = -8; y <= 8; ++y) {
        for (int x = -8; x <= 8; ++x) {
          int cx = i % width + x, cy = i / width + y;
          if (cx >= 0 && cy >= 0 && cx < width && cy < height && x*x + y*y <= 64) mouths[cy*width + cx] = 1;
        }
      }
    }
  }

 private:
  // Free cells across cell `i` along the narrower axis, counting up to 7 on each side.
  int across(int i) const {
    auto run = [&](int dx, int dy) {
      int count = 1;
      for (int sign : {-1, 1}) {
        for (int k = 1; k < 8; ++k) {
          int x = i % width + sign*k*dx, y = i / width + sign*k*dy;
          if (x < 0 || y < 0 || x >= width || y >= height || cells[y*width + x] != '.') break;
          ++count;
        }
      }
      return count;
    };
    return std::min(run(1, 0), run(0, 1));
  }

 public:

  bool free(Point p) const {
    int i = index(p);
    return i >= 0 && cells[i] == '.';
  }

  // Every point of the segment rounds to a free cell.
  bool clear_line(Point a, Point b) const {
    int steps = std::max(1, int(std::ceil(distance(a, b) / .05)));
    for (int k = 0; k <= steps; ++k) {
      if (!free(a + (b - a) * (double(k) / steps))) return false;
    }
    return true;
  }

  // A doorway: across it, along one of the axes, a person has less than 0.8 m.
  // The corridor and a spot by a wall are wider than that along both axes.
  bool narrow(Point p) const {
    int i = index(p);
    return i >= 0 && tight[i];
  }

  // A doorway or within 0.8 m of one: whoever stands here is in the way of the door.
  bool mouth(Point p) const {
    int i = index(p);
    return i >= 0 && mouths[i];
  }

  // Where a guest stands while the robot is parked, instead of in a doorway or its
  // mouth on the robot's track: the nearest spot off the doors it can walk to past the others, towards where
  // the group came from (in the robot's camera field), far enough for the camera
  // to see the face. A guest in the door would cut the robot off from its next
  // goal: Nav2 does not plan through a person. Nowhere better: stay put.
  struct Spot {
    Point at;
    bool found, seen;
  };

  Spot gather(Point from, Point target, Point robot, const std::vector<Point> &others) const {
    int src = index(from);
    Point front = target - robot;
    double reach = std::hypot(front.x, front.y);
    if (src < 0 || reach < 1e-6) return {from, false, false};
    front = front * (1. / reach);
    double farthest = std::max(reach, guide::personal) + 1;
    auto near = [&](Point c, double gap) {
      return std::any_of(others.begin(), others.end(), [&](Point o) { return distance(o, c) < gap; });
    };
    std::unordered_map<int, double> cost{{src, 0}};
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    queue.emplace(0, src);
    int best = -1;
    bool view = false;
    double score = 1e9;
    while (!queue.empty()) {
      auto [d, i] = queue.top();
      queue.pop();
      if (d > cost[i] || d > 2.5) continue;
      Point c = point(i), rel = c - robot;
      double away = std::hypot(rel.x, rel.y);
      if (away >= guide::personal && away <= farthest && !near(c, .75) && !mouth(c) && !hidden(c, robot, others)) {
        bool seen = (rel.x*front.x + rel.y*front.y) / away > std::cos(guide::view);
        double s = d + (seen ? 0 : 2);
        if (s < score) {
          score = s;
          best = i;
          view = seen;
        }
      }
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          int x = i%width + dx, j = i + dx + dy*width;
          if ((!dx && !dy) || x < 0 || x >= width || j < 0 || j >= int(cells.size()) || cells[j] != '.') continue;
          if (dx && dy && (cells[i+dx] != '.' || cells[i+dy*width] != '.')) continue;
          if (near(point(j), .7)) continue;
          double next = d + (dx && dy ? .1*std::sqrt(2.) : .1);
          auto it = cost.find(j);
          if (it != cost.end() && it->second <= next) continue;
          cost[j] = next;
          queue.emplace(next, j);
        }
      }
    }
    if (best < 0) return {from, false, false};
    return {point(best), true, view};
  }

  // The robot may pass closer to a wall than a person stands. Walk to the
  // nearest free cell instead of standing still in front of it.
  Point nearest_free(Point p) const {
    if (free(p)) return p;
    for (int r = 1; r <= 8; ++r) {
      Point best = p;
      double gap = 1e9;
      for (int y = -r; y <= r; ++y) {
        for (int x = -r; x <= r; ++x) {
          if (std::max(std::abs(x), std::abs(y)) != r) continue;
          Point q = p + Point{x*.1, y*.1};
          if (free(q) && distance(q, p) < gap) {
            gap = distance(q, p);
            best = q;
          }
        }
      }
      if (gap < 1e9) return best;
    }
    return p;
  }

  // The nearest place a guest can walk to that leaves the robot's lane, on the
  // robot's right when both sides are free, so two guests clear the same side.
  Point aside(Point from, const Robot &bot, Point heading) const {
    int src = index(from);
    if (src < 0) return from;
    auto clear = [&](int i) {
      Point rel = point(i) - bot.pos;
      double along = heading.x*rel.x + heading.y*rel.y;
      double side = heading.x*rel.y - heading.y*rel.x;
      return std::abs(side) >= guide::lane || along < -bot.hx - guide::lane;
    };
    auto right = [&](int i) {
      Point rel = point(i) - bot.pos;
      return heading.x*rel.y - heading.y*rel.x < 0;
    };
    std::unordered_map<int, double> cost{{src, 0}};
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    queue.emplace(0, src);
    int best = -1;
    double score = 1e9;
    while (!queue.empty()) {
      auto [d, i] = queue.top();
      queue.pop();
      if (d > cost[i] || d > 2.5) continue;
      if (clear(i)) {
        double s = d + (right(i) ? 0 : .5);
        if (s < score) {
          score = s;
          best = i;
        }
        continue;
      }
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          int x = i%width + dx, j = i + dx + dy*width;
          if ((!dx && !dy) || x < 0 || x >= width || j < 0 || j >= int(cells.size()) || cells[j] != '.') continue;
          if (dx && dy && (cells[i+dx] != '.' || cells[i+dy*width] != '.')) continue;
          double next = d + (dx && dy ? .1*std::sqrt(2.) : .1);
          auto it = cost.find(j);
          if (it != cost.end() && it->second <= next) continue;
          cost[j] = next;
          queue.emplace(next, j);
        }
      }
    }
    return best < 0 ? from : point(best);
  }

  std::vector<Point> plan(const Student &who, const std::vector<Student> &all, const Robot &bot) const {
    return plan(who, who.returning ? who.home : who.goal, all, bot);
  }

  // A* over the static map plus the other students and the robot's swept footprint.
  // Route is reversed so taking the next step costs O(1).
  std::vector<Point> plan(const Student &who, Point target, const std::vector<Student> &all, const Robot &bot) const {
    int src = index(who.pos), dst = index(target);
    auto open = cells;
    auto mask = [&](Point center, auto blocked) {
      for (int y = -10; y <= 10; ++y) {
        for (int x = -10; x <= 10; ++x) {
          int i = index(center + Point{x*.1,y*.1});
          if (i >= 0 && blocked(point(i))) open[i] = '#';
        }
      }
    };
    for (const auto &other : all) {
      if (&other != &who) mask(other.pos, [&](Point p) { return distance(p, other.pos) < .699; });
    }
    for (double t : {0., .35, .7, 1.05})
      mask(bot.pos + bot.velocity*t, [&](Point p) { return bot.clearance(p, t) < .37; });
    if (src < 0 || dst < 0 || cells[dst] != '.') return {};
    // Rounding to a grid cell may leave its diagonal corner outside
    // the arrival tolerance. Walk the last few centimetres as well.
    if (src == dst && open[dst] == '.') return {point(dst)};
    int closest = src;

    std::vector<int> parent(cells.size(), -1);
    std::vector<double> cost(cells.size(), 1e9);
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    cost[src] = 0;
    queue.emplace(0, src);
    while (!queue.empty()) {
      int i = queue.top().second;
      queue.pop();
      if (distance(point(i), point(dst)) < distance(point(closest), point(dst))) closest = i;
      if (i == dst) break;
      if (open[i] == 'v') continue;
      open[i] = 'v';
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          int x = i%width + dx, j = i + dx + dy*width;
          if (x < 0 || x >= width || j < 0 || j >= int(cells.size()) || open[j] != '.') continue;
          if (dx && dy && (open[i+dx] == '#' || open[i+dy*width] == '#')) continue;
          double next = cost[i] + (dx && dy ? std::sqrt(2.) : 1.);
          // Equal detours pass to the right, so two approaching students
          // choose different sides even on the exact centre line.
          const auto ahead = point(dst) - who.pos;
          const auto delta = point(j) - who.pos;
          if (ahead.x*delta.y > ahead.y*delta.x) next += .001;
          if (next >= cost[j]) continue;
          cost[j] = next;
          parent[j] = i;
          queue.emplace(next + 10*distance(point(j), point(dst)), j);
        }
      }
    }
    // If a doorway or destination is occupied, approach it and wait off
    // the obstacle. Two students swapping places can still start moving.
    std::vector<Point> route;
    for (int i = closest; i != src; i = parent[i]) route.push_back(point(i));
    return route;
  }
};

inline void face(Student &s, Point direction, double dt) {
  if (std::hypot(direction.x, direction.y) < 1e-6) return;
  double angle = std::atan2(direction.y, direction.x) - s.yaw;
  s.yaw += std::clamp(std::atan2(std::sin(angle), std::cos(angle)), -5*dt, 5*dt);
}

// One step along the planned route at `pace` metres per second.
inline void walk(Student &s, const std::vector<Student> &people, const Robot &bot, double dt, double pace) {
  if (s.route.empty()) return;
  Point target = s.route.back();
  double length = distance(target, s.pos);
  double step = std::min(length, dt*pace);
  Point p = s.pos + (target-s.pos)*(step/std::max(length, 1e-8));
  // Reserve each accepted step immediately, including while waiting for a narrow door.
  if (bot.clearance(p) < .35 || std::any_of(people.begin(), people.end(), [&](const Student &other) {
        return &other != &s && distance(p, other.pos) < .69;
      })) return;
  // Look a few cells ahead to avoid a head twitch at every diagonal.
  face(s, s.route[s.route.size() - std::min<size_t>(4, s.route.size())] - s.pos, dt);
  s.walked += step;
  s.pos = p;
  if (step >= length) s.route.pop_back();
}

// Guests: street -> waiting place in the hall -> behind the robot along its
// track -> stay where it parked. They step out of the robot's lane when it
// drives at them, and wait while it comes back past them.
inline void visit(const Grid &floor, Student &s, std::vector<Student> &people, const Robot &bot, double now,
                  double dt) {
  const double away = distance(s.pos, bot.pos);
  const bool driving = bot.driving();
  switch (s.visit) {
    case Visit::outside:
      if (now < s.start) return;
      s.visit = Visit::entering;
      s.replan = now;
      break;
    case Visit::entering:
      if (distance(s.pos, s.goal) < .045) {
        s.visit = Visit::waiting;
        s.closest = 1e9;
        s.route.clear();
      }
      break;
    case Visit::waiting:
      if (away < guide::engage && away < s.closest) {
        s.closest = away;
        s.met = bot.trail.length;
      }
      if (driving && away > s.closest + guide::leave) {
        s.visit = Visit::following;
        s.still = 0;
        s.replan = now;
      }
      break;
    case Visit::following:
      s.still = driving ? 0 : s.still + dt;
      // Near the robot, or at a gathering spot up to a metre farther off a door's way.
      if (s.still >= guide::release && away < s.gap + 1.5) {
        s.visit = Visit::settled;
        s.route.clear();
      }
      break;
    default:
      break;
  }
  Point target = s.pos;
  double pace = s.speed;
  bool go = false;
  const bool pushing = bot.idle < guide::patience;
  const Point heading = bot.heading;
  const Point rel = s.pos - bot.pos;
  const double along = heading.x*rel.x + heading.y*rel.y;
  const bool in_lane = pushing && along > 0 && along < guide::ahead &&
                       std::abs(heading.x*rel.y - heading.y*rel.x) < guide::lane;
  if (s.visit == Visit::entering) {
    target = s.goal;
    go = true;
  } else if ((s.visit == Visit::following || s.visit == Visit::settled) && in_lane) {
    target = floor.aside(s.pos, bot, heading);
    // All the way to the cell: stopping short leaves the guest in the robot's lane.
    go = distance(target, s.pos) > 1e-3;
  } else if (s.visit == Visit::following && bot.trail.since(s.met, bot.pos) < s.gap) {
    // Its place is `gap` metres of track behind the robot, counted from the meeting: until the robot has driven
    // that far the guest stays put, facing it, and does not walk up to where the robot stood.
  } else if (s.visit == Visit::following) {
    target = floor.nearest_free(bot.trail.behind(bot.pos, s.gap));
    std::vector<Point> others;
    for (const auto &o : people) {
      if (&o != &s) others.push_back(o.pos);
    }
    // Only near the place: a lagging guest first walks up along the track. The place is no good in a door's way
    // or behind another person as seen from the robot (single file behind a parked robot).
    const bool off_place = floor.mouth(target) || hidden(target, bot.pos, others);
    if (bot.idle > guide::parked && off_place && distance(s.pos, target) < 2) {
      // Keep the chosen spot while it stays free: a new choice every tick sends the guest in circles.
      // A spot out of the camera field is reconsidered at each replan: someone may have made way.
      bool kept = s.gathered && !floor.mouth(s.spot) && !hidden(s.spot, bot.pos, others) &&
                  std::none_of(others.begin(), others.end(), [&](Point o) { return distance(o, s.spot) < .75; });
      if (!kept || (!s.in_view && now >= s.replan)) {
        auto spot = floor.gather(s.pos, target, bot.pos, others);
        if (spot.found && (!kept || spot.seen)) {
          s.spot = spot.at;
          s.in_view = spot.seen;
          s.gathered = true;
        } else if (!kept) {
          s.gathered = false;
        }
      }
      // Nowhere to go yet: stand where you are rather than walk into the doorway.
      target = s.gathered ? s.spot : s.pos;
    } else {
      s.gathered = false;
    }
    Point back = target - bot.pos;
    // The robot turned back and drives past the guest: let it through first.
    bool passing = pushing && heading.x*back.x + heading.y*back.y > 0;
    // Keep the robot's pace near the place behind it, catch up when lagging.
    pace = std::min(s.speed, bot.speed() + distance(target, s.pos));
    // A gathering spot is walked to the end: stopping short may leave the guest in the door's way.
    go = !passing && (driving || distance(target, s.pos) > (s.gathered ? .02 : .1));
  }
  if (!go) {
    s.route.clear();
    if (away < 6) face(s, bot.pos - s.pos, dt);
    return;
  }
  if (now >= s.replan) {
    s.route = floor.plan(s, target, people, bot);
    s.replan = now + .25;
  }
  // The place behind the robot moves every tick. Walk to the point itself, not
  // to the centre of its cell, or the guest stops and starts at every cell.
  bool track = s.visit == Visit::following && floor.free(target);
  if (track && !s.route.empty() && distance(s.route.front(), target) < .15 &&
      floor.clear_line(s.route.size() > 1 ? s.route[1] : s.pos, target))
    s.route.front() = target;
  walk(s, people, bot, dt, pace);
  // Reaching that point is not the end of the walk: it keeps moving with the robot.
  if (track && s.route.empty() && floor.clear_line(s.pos, target)) s.route.push_back(target);
}

// Operator commands: "follow" for all guests, "stay person_guest_2" for one of them (a straggler).
// Returns the number of guests addressed, -1 for an unknown word.
inline int command(std::vector<Student> &people, const std::string &line, double now) {
  std::istringstream input(line);
  std::string word, who;
  input >> word >> who;
  if (word != "enter" && word != "wait" && word != "follow" && word != "stay" && word != "reset") return -1;
  int count = 0;
  for (auto &s : people) {
    if (s.visit == Visit::none || (!who.empty() && s.name != who)) continue;
    ++count;
    s.route.clear();
    s.replan = now;
    if (word == "reset") {
      s.pos = s.home;
      s.yaw = 0;
      s.visit = Visit::outside;
      s.start = now + s.delay;
      s.closest = 1e9;
      s.met = 0;
    } else if (word == "enter") {
      if (s.visit == Visit::outside) s.start = now;
    } else if (word == "wait") {
      if (s.visit != Visit::outside && s.visit != Visit::entering) s.visit = Visit::waiting;
      s.closest = 1e9;
    } else if (word == "follow") {
      s.visit = Visit::following;
      s.still = 0;
      s.met = 0;  // by the operator's word: along the whole track
    } else {
      s.visit = Visit::settled;
    }
  }
  return count;
}

inline void advance(const Grid &floor, std::vector<Student> &people, const Robot &bot, double now, double dt) {
  for (auto &s : people) {
    if (s.visit != Visit::none) {
      visit(floor, s, people, bot, now, dt);
      continue;
    }
    if (now < s.start) continue;
    if (distance(s.pos, s.returning ? s.home : s.goal) < .045) {
      s.start = now + (s.returning ? 20 : 40);
      s.returning = !s.returning;
      s.route.clear();
      s.replan = now;
      continue;
    }
    if (now >= s.replan) {
      s.route = floor.plan(s, people, bot);
      s.replan = now + .25;
    }
    walk(s, people, bot, dt, s.speed);
  }
}
}  // namespace rob_box
