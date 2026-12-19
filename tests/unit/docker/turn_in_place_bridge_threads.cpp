// Мост turn_in_place_py.hpp под Nav2 1.5 (#6302): три «цели» подряд, каждая в своей нити —
// так SimpleActionServer исполняет цели (handle_accepted -> std::async). Без GIL на вызов
// вторая нить падает в PyDict_New (Python 3.12+: состояние нити thread-local).
// Собирает и запускает test_turn_in_place_bridge_threads.py; код возврата 0 — все вызовы вернулись.

#include <cstdio>
#include <thread>
#include <utility>
#include <vector>

#include "turn_in_place_py.hpp"

int main()
{
  const std::vector<std::pair<double, double>> points{{1.0, 0.0}, {1.0, 0.1}, {1.0, -0.1}};
  const std::vector<std::pair<double, double>> path{{0.0, 0.0}, {-0.5, 0.0}, {-1.0, 0.0}};
  for (int goal = 1; goal <= 3; ++goal) {
    bool answered = false;
    std::thread worker(
      [&points, &path, &answered] {
        double spin = 0.0;
        bool backward = false;
        // Ответ моста здесь не важен (файла параметров робота в тесте нет): важно, что вызов
        // из новой нити вернулся, а не уронил процесс.
        rob_box::free_heading_spin_rad(points, path, 0.05, true, 3.0, spin, backward);
        answered = true;
      });
    worker.join();
    if (!answered) {
      return 1;
    }
    std::printf("goal %d answered\n", goal);
    std::fflush(stdout);
  }
  return 0;
}
