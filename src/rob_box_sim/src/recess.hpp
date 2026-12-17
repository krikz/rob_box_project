// Grid and pedestrian motion for the building world. No ROS or Gazebo dependency.
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <istream>
#include <queue>
#include <stdexcept>
#include <string>
#include <vector>

namespace rob_box {
struct Point {
  double x, y;
  Point operator+(Point b) const { return {x + b.x, y + b.y}; }
  Point operator-(Point b) const { return {x - b.x, y - b.y}; }
  Point operator*(double k) const { return {x * k, y * k}; }
};

inline double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

struct Robot {
  Point pos;
  double yaw;
  Point velocity;
  double hx = .3064, hy = .3025;

  double clearance(Point p, double seconds = 0) const {
    Point d = p - pos - velocity * seconds;
    double c = std::cos(yaw), s = std::sin(yaw);
    return std::hypot(std::max(0., std::abs(d.x*c + d.y*s) - hx),
                      std::max(0., std::abs(d.y*c - d.x*s) - hy));
  }
};

struct Student {
  Point pos, goal, home;
  double start, speed, scale, yaw = -1.5707963, walked = 0, replan = 0;
  bool returning = false;
  std::vector<Point> route;

  explicit Student(std::istream &in) {
    if (!(in >> pos.x >> pos.y >> goal.x >> goal.y >> start >> speed >> scale))
      throw std::invalid_argument("invalid student");
    home = pos;
  }
};

class Grid {
  Point origin;
  int width, height;
  std::string cells;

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
  }

  bool free(Point p) const {
    int i = index(p);
    return i >= 0 && cells[i] == '.';
  }

  // A* over the static map plus the other students and the robot's swept footprint.
  // Route is reversed so taking the next step costs O(1).
  std::vector<Point> plan(const Student &who, const std::vector<Student> &all, const Robot &bot) const {
    int src = index(who.pos), dst = index(who.returning ? who.home : who.goal);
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

inline void advance(const Grid &floor, std::vector<Student> &people, const Robot &bot, double now, double dt) {
  for (auto &s : people) {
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
    if (s.route.empty()) continue;
    Point target = s.route.back();
    double length = distance(target, s.pos);
    double step = std::min(length, dt*s.speed);
    Point p = s.pos + (target-s.pos)*(step/std::max(length, 1e-8));
    // Reserve each accepted step immediately, including while waiting for a narrow door.
    if (bot.clearance(p) < .35 || std::any_of(people.begin(), people.end(), [&](const Student &other) {
          return &other != &s && distance(p, other.pos) < .69;
        })) continue;
    // Look a few cells ahead to avoid a head twitch at every diagonal.
    Point facing = s.route[s.route.size() - std::min<size_t>(4, s.route.size())] - s.pos;
    double angle = std::atan2(facing.y, facing.x) - s.yaw;
    s.yaw += std::clamp(std::atan2(std::sin(angle), std::cos(angle)), -5*dt, 5*dt);
    s.walked += step;
    s.pos = p;
    if (step >= length) s.route.pop_back();
  }
}
}  // namespace rob_box
