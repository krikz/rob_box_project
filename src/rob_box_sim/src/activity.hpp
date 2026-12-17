// Continuous activity envelopes driven only by simulation time and portrait ID.
#pragma once

#include <algorithm>
#include <cmath>

namespace rob_box {
inline double ease(double t) {
  t = std::clamp(t, 0., 1.);
  return t*t*(3-2*t);
}
inline double pulse(double t, double begin, double end, double ramp) {
  return ease((t-begin)/ramp)*ease((end-t)/ramp);
}

struct Rhythm {
  double clock, sway, nod, turn, squat, puff, bite, work, inspect, smoke;

  Rhythm(double t, int portrait) {
    clock = t*(.93+.015*(portrait%11)) + 2.37*portrait;
    sway = .042*std::sin(1.09*clock) + .018*std::sin(.43*clock);
    nod = .052*std::sin(1.29*clock) + .028*std::sin(2.07*clock);
    turn = .19*std::sin(.79*clock) + .10*std::sin(1.42*clock);
    bite = pulse(std::fmod(clock, 6.8), 1.6, 4.9, 1.35);
    const double cycle = std::fmod(t, 42.);
    squat = pulse(cycle, 8., 19., 1.6);
    puff = pulse(cycle, 10., 13., 1.1) + pulse(cycle, 14., 17., 1.1);
    smoke = pulse(cycle, 9.6, 17.4, .4);
    inspect = pulse(cycle, 4., 7.8, 1.1) + pulse(cycle, 27., 34., 1.8);
    work = (1-squat)*(1-inspect)*(.5+.5*std::sin(t*M_PI));
  }

  double tap(int side) const {
    return .011 * std::sin(clock*(side == 1 ? 12. : 17.) + side)
           * (1-pulse(std::fmod(clock, 8.), 5., 7., .45));
  }
};
}  // namespace rob_box
