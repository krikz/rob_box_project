// Run the same controller as Fortress against the grid emitted by stage_people.
#include "recess.hpp"
#include "activity.hpp"
#include <cassert>
#include <iostream>
#include <sstream>

using namespace rob_box;

int main() {
  // Sample an entire cycle and check the visible actions, not the clock constants.
  int down = 0, smoking = 0, bites = 0;
  double turn = 0, nod = 0, tap = 0, sway = 0;
  for (int i = 0; i < 600; ++i) {
    auto t = .1*i;
    Rhythm a(t, 11), b(t, 41);
    down += a.squat > .95;
    if (a.puff > .8) {
      assert(a.squat > .95);
      ++smoking;
    }
    bites += a.bite > .9;
    turn = std::max(turn, std::abs(a.turn-b.turn));
    nod = std::max(nod, std::abs(a.nod));
    tap = std::max(tap, std::abs(a.tap(1)-a.tap(-1)));
    sway = std::max(sway, std::abs(a.sway));
  }
  assert(smoking > 4 && down > smoking && down < 240);
  assert(bites > 15 && bites < 300 && turn > .15 && nod > .035 && tap > .01 && sway > .025);
  Grid floor(std::cin);
  std::vector<Student> cast;
  for (int i = 0; i < 5; ++i) cast.emplace_back(std::cin);
  // A true head-on encounter. At least one person must change lanes.
  std::istringstream pairConfig("14 0 18 0 0 1 1  18 0 14 0 0 1 1");
  std::vector<Student> crossing;
  crossing.emplace_back(pairConfig);
  crossing.emplace_back(pairConfig);
  for (int i = 0; i < 400; ++i) {
    advance(floor, crossing, Robot{}, .025*i, .025);

    assert(distance(crossing[0].pos, crossing[1].pos) >= .68);
  }
  for (auto &s : crossing) {
    std::cout << "head-on remaining " << distance(s.pos, s.goal) << " returning " << s.returning << std::endl;
    assert(distance(s.pos, s.goal) < .045 && s.returning);
  }
  std::istringstream one("14 0 19 0 0 1 1");
  std::vector<Student> passing;
  passing.emplace_back(one);
  double gapToRobot = 10;
  for (int i = 0; i < 400; ++i) {
    Robot robot{{18.5 - i*.015, 0}, 0, {-.60, 0}};
    advance(floor, passing, robot, .025*i, .025);
    gapToRobot = std::min(gapToRobot, robot.clearance(passing.front().pos));
  }
  std::cout << "head-on clearance to robot body " << gapToRobot << std::endl;
  assert(gapToRobot >= .34 && passing[0].returning);

  for (int run = 0; run < 6; ++run) {
    auto people = cast;
    double gap = 100, lateral = 0, pair = 100;
    for (int tick = 0; tick < 1600; ++tick) {
      double t = tick * 0.025;
      Point bot{0, 0};
      if (run == 1) bot = {16, 0};  // pass on one side of a parked robot
      if (run == 2) bot = {22 - 0.60 * t, 0};
      if (run == 3 && t < 16) bot = {20.15, -1.15};  // only library door
      if (run == 4) bot = {5.6, 1.15};  // alternative exit from 101
      if (run == 5) bot = {5 + 0.55*t, -.25};
      auto before = people;
      advance(floor, people, Robot{bot, 0, {run == 2 ? -0.6 : run == 5 ? .55 : 0, 0}}, t, 0.025);
      for (size_t i = 0; i < people.size(); ++i) {
        auto p = people[i].pos;
        assert(distance(p, before[i].pos) < 0.034);
        assert(floor.free(p));
        if (run == 3 && t < 16 && people[i].goal.x > 19) assert(p.y > -1.15);
        if (std::abs(p.x - 16) < 0.12 && std::abs(p.y) < 1) lateral = std::max(lateral, std::abs(p.y));
        gap = std::min(gap, distance(p, bot));
        for (size_t j = 0; j < i; ++j) pair = std::min(pair, distance(p, people[j].pos));
      }
    }
    std::cout << "case " << run << " min_pair " << pair << " min_robot " << gap << " lateral " << lateral << std::endl;
    for (const auto &s : people) {
      std::cout << s.pos.x << " " << s.pos.y << " remaining " << distance(s.pos, s.goal) << std::endl;
      assert(distance(s.pos, s.goal) < 0.045 && s.returning);
    }
    assert(pair >= 0.68 && gap >= 0.64);
    if (run == 1) assert(lateral > 0.64);
    if (run == 0) {
      std::vector<bool> back(people.size(), false);
      for (int i = 1600; i < 4000; ++i) {
        advance(floor, people, Robot{}, .025*i, .025);
        for (size_t j = 0; j < people.size(); ++j) {
          if (distance(people[j].pos, people[j].home) < .08) back[j] = true;
        }
      }
      for (auto arrived : back) assert(arrived);
    }
  }
}
