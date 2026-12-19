// Guests from recess.GUESTS on the floor grid emitted by stage_people --guests.
// The scripted robot is polite like Nav2: it waits instead of driving into a person.
#include "recess.hpp"
#include <cassert>
#include <iostream>
#include <sstream>
#include <vector>

using namespace rob_box;

struct Tour {
  const Grid &floor;
  std::vector<Student> people;
  Robot bot{};
  double t = 0, pair = 100, gap = 100, lag = 0, close = 100;
  int stalls = 0, paced = 0, stops = 0;
  std::vector<double> since;
  std::vector<bool> walking;
  static constexpr double dt = .025;
  // rob_box turns about its wheel axle, this far behind the model origin the plugin reads: a 180° turn in place
  // carries the origin 0.29 m (stand №93, Gazebo truth), and the guests see a robot that drives while it turns.
  static constexpr double axle = .1435;

  Tour(const Grid &grid, std::vector<Student> guests)
      : floor(grid), people(std::move(guests)), since(people.size(), -1), walking(people.size(), false) {}

  void tick() {
    bot.track(dt);
    bot.trail.add(bot.pos);
    auto before = people;
    advance(floor, people, bot, t, dt);
    for (size_t i = 0; i < people.size(); ++i) {
      auto p = people[i].pos;
      assert(floor.free(p));
      assert(distance(p, before[i].pos) < .034);
      gap = std::min(gap, bot.clearance(p));
      for (size_t j = 0; j < i; ++j) pair = std::min(pair, distance(p, people[j].pos));
      // A following guest never walks up to a driving robot: its place is behind, `gap` along the track.
      if (people[i].visit == Visit::following && bot.driving())
        close = std::min(close, distance(p, bot.pos));
      // How far a following guest falls behind once it has caught up after starting.
      if (people[i].visit != Visit::following) since[i] = -1;
      else if (since[i] < 0) since[i] = t;
      else if (t - since[i] > 8) {
        lag = std::max(lag, distance(p, bot.pos));
        // Walking behind a driving robot is smooth: no stop and go at every grid cell. A pause where the robot
        // turns into a door is one stop; a stutter is many.
        if (bot.driving()) {
          ++paced;
          bool moved = distance(p, before[i].pos) >= 1e-6;
          if (!moved) ++stalls;
          if (walking[i] && !moved) ++stops;
          walking[i] = moved;
        }
      }
    }
    t += dt;
  }

  void wait(double seconds) {
    bot.velocity = {0, 0};
    for (double end = t + seconds; t < end;) tick();
  }

  bool turn(double yaw, double end) {
    while (std::abs(std::remainder(yaw - bot.yaw, 2*M_PI)) > 1e-3) {
      double error = std::remainder(yaw - bot.yaw, 2*M_PI);
      Point pivot = bot.pos - Point{std::cos(bot.yaw), std::sin(bot.yaw)}*axle;
      bot.yaw += std::clamp(error, -1.5*dt, 1.5*dt);
      Point next = pivot + Point{std::cos(bot.yaw), std::sin(bot.yaw)}*axle;
      bot.velocity = (next - bot.pos)*(1/dt);
      bot.pos = next;
      tick();
      if (t > end) return false;
    }
    bot.velocity = {0, 0};
    return true;
  }

  // Turn in place, then drive straight at 0.35 m/s. False if not there in `limit` seconds.
  bool drive(Point to, double limit) {
    double end = t + limit;
    if (!turn(std::atan2(to.y - bot.pos.y, to.x - bot.pos.x), end)) return false;
    while (distance(bot.pos, to) > 1e-9) {
      double length = distance(bot.pos, to);
      Robot probe = bot;
      probe.pos = bot.pos + (to - bot.pos)*(std::min(length, .35*dt)/length);
      bool blocked = std::any_of(people.begin(), people.end(), [&](const Student &s) {
        return probe.clearance(s.pos) < .36;
      });
      bot.velocity = blocked ? Point{0, 0} : (probe.pos - bot.pos)*(1/dt);
      if (!blocked) bot.pos = probe.pos;
      tick();
      if (t > end) return false;
    }
    bot.velocity = {0, 0};
    return true;
  }

  bool all(Visit v) const {
    return std::all_of(people.begin(), people.end(), [&](const Student &s) { return s.visit == v; });
  }

  void report(const char *stage) const {
    std::cout << stage << " t=" << t << " robot " << bot.pos.x << " " << bot.pos.y;
    for (const auto &s : people)
      std::cout << " | " << visit_name(s.visit) << " " << s.pos.x << " " << s.pos.y << " d=" << distance(s.pos, bot.pos);
    std::cout << " | min_pair " << pair << " min_robot " << gap << std::endl;
  }
};

int main() {
  Grid floor(std::cin);
  std::vector<Student> guests;
  for (int i = 0; i < 2; ++i) {
    std::string line;
    while (line.empty() && std::getline(std::cin, line)) {}
    std::istringstream params(line);
    guests.push_back(Student::guest(params));
  }
  Point room{}, meet{};
  std::cin >> room.x >> room.y >> meet.x >> meet.y;
  assert(std::cin);
  for (const auto &s : guests) assert(floor.free(s.home) && floor.free(s.goal));
  guests[0].name = "person_guest_1";
  guests[1].name = "person_guest_2";

  Tour tour(floor, guests);
  // Nobody enters before the delay, "enter" lets them in at once.
  tour.wait(1);
  assert(tour.all(Visit::outside));
  assert(command(tour.people, "enter", tour.t) == 2);
  assert(command(tour.people, "dance", tour.t) == -1);
  tour.wait(15);
  tour.report("waiting");
  assert(tour.all(Visit::waiting));
  for (const auto &s : tour.people) {
    assert(distance(s.pos, s.goal) < .05);
    // They look at the robot: its camera sees faces once it turns to them.
    Point look = tour.bot.pos - s.pos;
    assert(std::abs(std::remainder(std::atan2(look.y, look.x) - s.yaw, 2*M_PI)) < .2);
  }

  // The robot comes up to the guests and greets them. They keep waiting.
  assert(tour.drive(meet, 60));
  assert(tour.turn(std::atan2(guests[0].goal.y - meet.y, guests[0].goal.x - meet.x), tour.t + 10));
  tour.wait(10);
  tour.report("met");
  assert(tour.all(Visit::waiting));
  for (const auto &s : tour.people) assert(distance(s.pos, s.goal) < .05);

  // Back from the meeting, along the corridor and into the room. Guests follow single file and keep up.
  // Turning away from them, the robot leaves them behind: nobody walks up to where it stood (stand №93: a guest
  // took the way the robot had come for its place behind and came within 0.74 m of it).
  tour.close = 100;
  bool ok = tour.drive({-1, 0}, 60);
  std::cout << "nearest while leaving the meeting " << tour.close << std::endl;
  assert(ok && tour.close > 1.4);
  ok = tour.drive({room.x, 0}, 60);
  assert(ok && tour.all(Visit::following));
  ok = tour.drive(room, 30);
  assert(ok);
  std::cout << "farthest while following " << tour.lag << ", stalled " << tour.stalls << " of " << tour.paced
            << " ticks in " << tour.stops << " stops" << std::endl;
  assert(tour.lag < 3.5);
  assert(tour.paced > 1000 && tour.stalls * 25 < tour.paced && tour.stops <= 8);
  assert(tour.turn(M_PI/2, tour.t + 10));
  tour.wait(30);
  tour.report("room");
  assert(tour.all(Visit::following));
  std::vector<double> bearings;
  for (const auto &s : tour.people) {
    assert(distance(s.pos, tour.bot.pos) < s.gap + 1);
    // Nobody waits in the doorway or its mouth: Nav2 would find no way out of the room.
    assert(!floor.mouth(s.pos));
    assert(s.gathered || !floor.mouth(s.spot));
    // The robot turned to the group sees every face: in the camera field and far enough.
    Point rel = s.pos - tour.bot.pos;
    double bearing = std::remainder(std::atan2(rel.y, rel.x) - tour.bot.yaw, 2*M_PI);
    std::cout << "  guest at " << s.pos.x << " " << s.pos.y << " bearing " << bearing << std::endl;
    assert(std::abs(bearing) < .57 && distance(s.pos, tour.bot.pos) > 1.5);
    bearings.push_back(bearing);
  }
  // Side by side, not one behind the other: neither face hides the other. Which side each takes depends on the
  // last ulp of libm (glibc 2.31 and 2.39 swap them), so only the gap between them is checked.
  assert(std::abs(bearings[0] - bearings[1]) > .2);

  // Back out through the door the guests stand in: they clear the lane.
  ok = tour.drive({room.x, 0}, 90) && tour.drive({room.x + 6, 0}, 90);
  tour.report("left the room");
  assert(ok);
  tour.wait(20);
  tour.report("corridor");
  assert(tour.all(Visit::following));
  for (const auto &s : tour.people) {
    assert(s.pos.x < tour.bot.pos.x);
    assert(distance(s.pos, tour.bot.pos) < s.gap + 1.5);
  }
  // Parked in the corridor, the guests do not stay single file behind it: the second one steps out from behind
  // the first, and the robot's lidar sees both (stand 19.12.2026 11:06Z: face_group counted one of two).
  {
    Point a = tour.people[0].pos - tour.bot.pos, b = tour.people[1].pos - tour.bot.pos;
    double apart = std::abs(std::remainder(std::atan2(a.y, a.x) - std::atan2(b.y, b.x), 2*M_PI));
    std::cout << "guests apart as seen from the robot " << apart << " rad" << std::endl;
    // The guest takes the nearest spot past guide::apart; 0.2 rad is already two separate people for the lidar.
    assert(apart > .2);
  }

  // A straggler: the second guest stops, the first one keeps following; then it catches up.
  assert(command(tour.people, "stay person_guest_2", tour.t) == 1);
  ok = tour.drive({room.x + 10, 0}, 60);
  tour.wait(10);
  tour.report("straggler");
  assert(ok && tour.people[0].visit == Visit::following && tour.people[1].visit == Visit::settled);
  assert(distance(tour.people[0].pos, tour.bot.pos) < tour.people[0].gap + 1);
  assert(distance(tour.people[1].pos, tour.bot.pos) > 3);
  assert(command(tour.people, "follow person_guest_2", tour.t) == 1);
  tour.wait(15);
  tour.report("caught up");
  assert(tour.all(Visit::following));
  // Its place on the track is in front of a door: it stands a little farther, off the door's way.
  assert(distance(tour.people[1].pos, tour.bot.pos) < tour.people[1].gap + 1.2);

  // Parked for long: the tour is over, they stay and let the robot pass.
  tour.wait(guide::release + 5);
  assert(tour.all(Visit::settled));
  ok = tour.drive({0, 0}, 150);
  tour.report("back to the hall");
  assert(ok && tour.all(Visit::settled));
  for (const auto &s : tour.people) assert(distance(s.pos, tour.bot.pos) > 8);
  assert(tour.pair >= .68 && tour.gap >= .34);

  // Reset puts them back outside, they come in again after their delay.
  assert(command(tour.people, "reset", tour.t) == 2);
  tour.wait(guests[0].delay - 1);
  assert(tour.all(Visit::outside));
  for (const auto &s : tour.people) assert(distance(s.pos, s.home) < 1e-9);
  tour.wait(guests[1].delay - guests[0].delay + 2);
  for (const auto &s : tour.people) assert(s.visit == Visit::entering || s.visit == Visit::waiting);
  std::cout << "guests ok" << std::endl;
}
