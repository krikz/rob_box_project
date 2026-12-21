// Мост к rob_box_teleop.turn_in_place.turn_before_follow. Решение о развороте живёт
// в Python и проверяется pytest; здесь только вызов. false — модуля нет или функция
// отказала: разворот не слать, дерево идёт в FollowPath.
//
// points и path уже в base_footprint — поза (0,0,0), не map-yaw. Импорт
// пробуется снова, пока пакет не появился на PYTHONPATH (том образа nav2).
// После первого успеха модуль не перечитывается.
//
// goal_yaw — курс цели в base_footprint, то есть относительно носа; has_goal_yaw
// false — курса нет, в Python уходит None, и разворота нет.
//
// backward (#5444) — разворота нет, а путь уходит назад (turn_in_place.path_behind):
// ехать по нему задом. Узел дерева отдаёт такой FollowPath контроллеру без штрафа за
// ход назад. Пакет на томе старше образа (path_behind в нём нет) — false, как при пути
// вперёд, со строкой в stderr узла; разворот при этом считается как раньше. Отказ самой
// функции тоже печатается в stderr, а не глотается.
//
// Нити (#6302). Nav2 1.5 исполняет каждую цель в своей нити: SimpleActionServer::handle_accepted
// запускает work() через std::async, и tick() второй цели приходит уже не из той нити, что
// первой. C-API Python без состояния нити звать нельзя: с Python 3.12 оно thread-local, и
// PyDict_New из новой нити падает (сим 19.12.2026, Lyrical, Python 3.14: первая цель взята,
// на второй bt_navigator — Segmentation fault, адрес 0x10, кадр PyDict_New). В Python 3.10
// состояние было общим на процесс, и вызов сходил с рук. Поэтому Py_Initialize сразу
// отпускает GIL (PyEval_SaveThread), а каждый вызов берёт его через PyGILState_Ensure —
// из какой бы нити ни пришёл. Проверка — tests/unit/docker/test_turn_in_place_bridge_threads.py.

#pragma once

#include <Python.h>

#include <cmath>
#include <mutex>
#include <utility>
#include <vector>

namespace rob_box
{

// GIL на время одного вызова моста. Первый объект поднимает интерпретатор и отпускает GIL,
// который Py_Initialize оставляет за позвавшей нитью: иначе вторая нить ждала бы его вечно.
// Интерпретатор, поднятый кем-то ещё, не трогаем — его GIL держит хозяин.
class PythonCall
{
public:
  PythonCall()
  {
    static std::once_flag interpreter_started;
    std::call_once(
      interpreter_started, [] {
        if (Py_IsInitialized() == 0) {
          Py_Initialize();
          PyEval_SaveThread();
        }
      });
    state_ = PyGILState_Ensure();
  }
  ~PythonCall() {PyGILState_Release(state_);}
  PythonCall(const PythonCall &) = delete;
  PythonCall & operator=(const PythonCall &) = delete;

private:
  PyGILState_STATE state_;
};

inline bool free_heading_spin_rad(
  const std::vector<std::pair<double, double>> & points,
  const std::vector<std::pair<double, double>> & path,
  double clearance_m, bool has_goal_yaw, double goal_yaw, double & spin_rad, bool & backward)
{
  backward = false;
  // До первого обращения к C-API и до конца функции: все выходы ниже отпускают GIL сами.
  const PythonCall python_call;
  static bool ready = false;
  if (!ready) {
    PyObject * module = PyImport_ImportModule("rob_box_teleop.turn_in_place");
    if (module == nullptr) {
      PyErr_Clear();
      return false;
    }
    Py_DECREF(module);
    ready = true;
  }

  const char * code =
    "from rob_box_teleop.proximity import Body, body_from_nav2_params\n"
    "from rob_box_teleop.turn_in_place import turn_before_follow\n"
    "import yaml\n"
    "with open('/config/nav2/nav2_params.yaml', encoding='utf-8') as fh:\n"
    "    body = body_from_nav2_params(yaml.safe_load(fh))\n"
    "choice = turn_before_follow(body, (0.0, 0.0, 0.0), points, path, float(clearance_m), goal_yaw)\n"
    "spin = None if choice is None else float(choice)\n"
    "try:\n"
    "    from rob_box_teleop.turn_in_place import path_behind\n"
    "except ImportError:\n"
    "    import sys\n"
    "    print('turn_in_place on the volume has no path_behind: FollowPath never goes to the back-up controller',\n"
    "          file=sys.stderr, flush=True)\n"
    "    backward = False\n"
    "else:\n"
    "    backward = spin is None and bool(path_behind(body, (0.0, 0.0, 0.0), path))\n";

  auto as_list = [](const std::vector<std::pair<double, double>> & src) {
      PyObject * rows = PyList_New(static_cast<Py_ssize_t>(src.size()));
      for (Py_ssize_t i = 0; i < static_cast<Py_ssize_t>(src.size()); ++i) {
        PyObject * row = PyTuple_Pack(
          2, PyFloat_FromDouble(src[static_cast<size_t>(i)].first),
          PyFloat_FromDouble(src[static_cast<size_t>(i)].second));
        PyList_SET_ITEM(rows, i, row);
      }
      return rows;
    };

  PyObject * globals = PyDict_New();
  PyObject * point_list = as_list(points);
  PyObject * path_list = as_list(path);
  PyDict_SetItemString(globals, "points", point_list);
  PyDict_SetItemString(globals, "path", path_list);
  PyObject * clearance_value = PyFloat_FromDouble(clearance_m);
  PyDict_SetItemString(globals, "clearance_m", clearance_value);
  Py_DECREF(clearance_value);
  if (has_goal_yaw && std::isfinite(goal_yaw)) {
    PyObject * yaw_value = PyFloat_FromDouble(goal_yaw);
    PyDict_SetItemString(globals, "goal_yaw", yaw_value);
    Py_DECREF(yaw_value);
  } else {
    PyDict_SetItemString(globals, "goal_yaw", Py_None);
  }
  Py_DECREF(point_list);
  Py_DECREF(path_list);

  PyObject * locals = PyDict_New();
  PyObject * ran = PyRun_String(code, Py_file_input, globals, locals);
  bool ok = false;
  if (ran != nullptr) {
    PyObject * value = PyDict_GetItemString(locals, "spin");
    if (value != nullptr && value != Py_None && PyFloat_Check(value)) {
      spin_rad = PyFloat_AsDouble(value);
      ok = std::isfinite(spin_rad) && spin_rad != 0.0;
    }
    PyObject * reverse = PyDict_GetItemString(locals, "backward");
    backward = !ok && reverse != nullptr && PyObject_IsTrue(reverse) == 1;
    Py_DECREF(ran);
  } else {
    // Раньше ошибку глотали: отказ функции выглядел как «разворот не нужен».
    PyErr_Print();
  }
  Py_DECREF(locals);
  Py_DECREF(globals);
  return ok;
}

}  // namespace rob_box
