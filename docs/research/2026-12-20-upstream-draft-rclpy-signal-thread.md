# Черновик сообщения авторам rclpy: поток сигналов читает освобождённый список guard condition'ов — 20.12.2026

Находка пробы хода диалога на Lyrical (#6302), карточка #6503, исполнитель — Баюн (`vector3`).

**Статус: черновик. Наружу не отправлен — отправка только по слову владельца.** Текст ниже — на английском, в виде,
готовом к отправке (issue в `ros2/rclpy`).

**Проверено перед написанием (20.12.2026):**

| что | у авторов | итог |
|---|---|---|
| порядок в потоке сигналов | `ros2/rclpy` #1764 (влит; 10.0.12 от 07.12.2026 и 11.1.0 от 11.12.2026): сначала `shutdown_contexts()`, потом `trigger_guard_conditions()` | в тегах 3.3.22 (Humble), 7.1.13 (Jazzy), 9.1.8 (Kilted), 10.0.11 порядок обратный; в ветке `humble` перенос уже лежит (#1767), в выпуск не вошёл |
| защита списка | `rclpy/src/rclpy/signal_handler.cpp` в `lyrical` и `rolling` — один и тот же файл (sha256 `0006cfe8a9ecd318…`) | защиты нет; в файле стоит `TODO(bmartin427)` о том, что список с отдельного потока обрабатывается сложнее, чем нужно |
| похожие сообщения | #253 (падение по Ctrl-C), #288, #308 — старые, по заголовкам про время жизни guard condition'ов в исполнителях | про гонку потока сигналов с `Executor.shutdown()` после #1764 сообщений не нашёл (поиск 20.12.2026) |

Версии в тексте: rclpy **10.0.12** (`ros-lyrical-rclpy 10.0.12-1resolute.20261215`), rcl 10.4.6, rmw_zenoh_cpp 0.10.9,
Python 3.14, Ubuntu 26.04, amd64 в Docker. Наш обход — `rob_box_supervisor.ros_exit.quiet_signals` (#6503).

**Чего в черновике нет.** Короткого самостоятельного примера: узел из 40 и из 300 издателей и подписок с
`MultiThreadedExecutor` на одном процессоре не упал ни разу за 50 остановок. Падает наш `supervisor_node` после первой
команды оператора (8 остановок из 22): у него к этому времени 40 сущностей и около 50 потоков; до первой команды (34
сущности, 16 потоков) он не упал ни разу за 30 остановок. Авторам это сказано прямо; если пример понадобится — его
надо искать отдельно.

---

## rclpy — issue

**Title:** Signal handling thread dereferences a freed guard-condition list when the application shuts its executor down after SIGINT (SIGSEGV in `rcl_trigger_guard_condition`, reachable since #1764)

**Version.** rclpy 10.0.12 (Lyrical, `ros-lyrical-rclpy 10.0.12-1resolute.20261215`), rcl 10.4.6, rmw_zenoh_cpp 0.10.9, Python 3.14, Ubuntu 26.04, amd64 (Docker). `signal_handler.cpp` is identical on `rolling` (11.1.0).

**Symptom.** A Python node that owns its executor and shuts it down in `finally` sometimes dies with SIGSEGV when stopped with a single SIGINT:

```python
executor = rclpy.executors.MultiThreadedExecutor()
executor.add_node(node)
try:
    executor.spin()
except KeyboardInterrupt:
    pass
finally:
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
```

Sometimes the crash is preceded by

```
[ERROR] [rclpy.signals]: rcl_trigger_guard_condition() failed: guard_condition implementation '(null)'((nil)) does not match rmw implementation 'rmw_zenoh_cpp', at ./src/rmw_zenoh.cpp:2008, at ./src/rcl/guard_condition.c:155
```

`faulthandler` output, identical in four crashes:

```
Fatal Python error: Segmentation fault

Thread 0x... [supervisor_node] (most recent call first):
  File ".../rclpy/signals.py", line 49 in uninstall_signal_handlers
  File ".../rclpy/__init__.py", line 211 in try_shutdown
  ...

Current thread's C stack trace (most recent call first):
  Binary file ".../librcl.so", at rcl_trigger_guard_condition+0x1e
  Binary file ".../rclpy/_rclpy_pybind11.cpython-314-x86_64-linux-gnu.so", at +0xf7966
  Binary file ".../rclpy/_rclpy_pybind11.cpython-314-x86_64-linux-gnu.so", at +0xf8189
  Binary file ".../libstdc++.so.6", at +0xf5ef9
  ...
```

So the crashing thread is the deferred signal handling thread inside `trigger_guard_conditions()`, while the main thread has already torn the executor down and is waiting for that very thread in `teardown_deferred_signal_handler()` (`join`).

**How often.** Our node (40 entities, one `MultiThreadedExecutor`, about 50 threads in the process: an asyncio loop and HTTP client pools besides the executor), container pinned to one CPU, a zenoh router next to it: 8 SIGSEGV in 22 stops with one SIGINT, 1 in 12 with `docker stop` delivering SIGINT to the process group. The same node before its first request (34 entities, 16 threads): 0 in 30 on one CPU. With all CPUs available and an idle machine: 0 in 36. It first showed up on a busy multi-core machine (1 stop in 6). We do not have a reduced stand-alone reproducer: a node with 300 publishers and subscriptions and the same `finally` did not crash in 50 stops on one CPU.

**Analysis.** `trigger_guard_conditions()` loads `g_guard_conditions` and walks the array with no synchronization against `unregister_sigint_guard_condition()`, which swaps the list and deallocates the old array; right after that `SignalHandlerGuardCondition.destroy()` destroys the guard condition itself:

```cpp
static bool
trigger_guard_conditions()
{
  rcl_guard_condition_t ** guard_conditions = g_guard_conditions.load();
  ...
  rcl_guard_condition_t ** pgc = guard_conditions;
  while (NULL != *pgc) {
    rcl_ret_t ret = rcl_trigger_guard_condition(*pgc);   // wakes the executor thread
    ...
    ++pgc;                                               // reads the array again
  }
```

The lock-free list was designed for a real signal handler, which could not run concurrently with the code it interrupted. Since the handler became a separate thread (the `TODO(bmartin427)` in the same file says as much), the list is shared between two threads, and nothing orders "the signal thread is done with the list" before "the application destroys what is in it":

1. the signal thread triggers the first guard condition, which wakes the executor in the main thread;
2. the main thread leaves `spin()`, runs the user's `finally`: `Executor.shutdown()` → `SignalHandlerGuardCondition.destroy()` → `unregister_sigint_guard_condition()` (array freed) → guard condition destroyed; then `rclpy.try_shutdown()` → `uninstall_signal_handlers()` → `join()`;
3. the signal thread continues the loop on freed memory.

`rclpy.shutdown()` / `try_shutdown()` have the same order built in: the context's `on_shutdown` callbacks destroy the global executor (and its SIGINT guard condition) before `uninstall_signal_handlers()` joins the thread.

Before #1764 the signal thread triggered the guard conditions immediately after `sem_wait()` returned and the window was practically unreachable. Since #1764 it first runs `shutdown_contexts()`, which with rmw_zenoh_cpp closes the session (12–76 ms in our traces between `close session` and the crash), so the application is far more likely to be scheduled right when it is woken — or to be awake already.

**Workaround** (0 crashes in 36 stops under the same conditions): join the signal thread before touching the executor.

```python
finally:
    rclpy.signals.uninstall_signal_handlers()
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # a second SIGINT must not interrupt the teardown
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
```

**Possible fixes.**

- Guard `g_guard_conditions` with a mutex held for the whole trigger loop and in register/unregister. The list is no longer touched from a signal handler, so a mutex is safe here; `g_callbacks` in the same file is already protected this way.
- In `rclpy.shutdown()` / `try_shutdown()`, uninstall the signal handlers (join the thread) before the context cleanup that destroys executors.

Happy to test a patch on our setup.
