# Черновики сообщений авторам: Nav2 (NavFn, controller_server) и rtabmap_ros — 20.12.2026

Задача C4 эпика #6302 (раздача Штурмана, доска KEK 20.12 00:33Z), исполнитель — Сокол (`vector7`).

**Статус: черновики. Наружу не отправлены — отправка только по слову владельца.** Тексты ниже — на английском,
в виде, готовом к отправке (issue; у первого — с предложением PR).

**Проверено перед написанием (20.12.2026):**

| что | у авторов | итог |
|---|---|---|
| 1. NavFn: отрицательное смещение внутри клетки | `ros-navigation/navigation2` #4655 (закрыт без правки кода), #6308 (настраиваемый лимит циклов — извлечение пути не меняет), #2016 (другая причина `path too long`) | правки нет; код тот же в теге 1.5.4 и в `main` (`098196f8`) |
| 2. controller_server: отказ теряется при ожидающей цели | #1795, #1520, #849, #2261 — про очередь целей вообще; про `terminate_current` + автопринятие ожидающей цели в `work()` после отказа — нет | правки нет; в `main` в ветках отказа по-прежнему `terminate_current` |
| 3. rtabmap_ros: штамп поправки `guess_frame_id` | #1417 — про устройство дерева TF, не про штамп | параметра нет; ветка `ros2` = `0a9e48f5e` (наш закреплённый) |

Версии в текстах: Nav2 **1.5.4** (тег `c98a7dbad3e9b5f196cdc8b6384b3355d311150d`, ROS 2 Lyrical), rtabmap_ros ветка
`ros2` **`0a9e48f5e55768d47437721cf4779309c3cb50bb`**. Наши правки: `docker/main/nav2/navfn_gradient_origin.patch`
(#4750, на роботе с 20.11.2026), `docker/main/nav2/controller_progress_abort.patch` (#4770, на роботе с 17.11.2026),
узел `docker/main/scripts/rtabmap/odom_tf_ahead.py` (#6440, ветка Lyrical).

---

## 1. Nav2 — issue (с предложением PR)

**Title:** NavFn: gradient path extraction gets trapped when the sub-cell offset becomes negative ("Failed to create a plan from potential when a legal potential was found")

**Version.** Nav2 1.5.4 (`c98a7dba`, ROS 2 Lyrical). The same code is on `main` (`098196f8`, checked 2026-12-20) and in 1.1.20 (Humble), where we first hit it.

**Symptom.** `NavfnPlanner` intermittently fails with `Failed to create a plan from potential when a legal potential was found. This shouldn't happen.` for goals that are clearly reachable. Potential propagation does reach the robot cell (finite potential), but `NavFn::calcPath()` exhausts its cycle budget (`[PathCalc] Path extraction exhausted`). On our robot (1000×1000 cells, 0.05 m) this was one of the causes of TIMEOUTs on a 10-goal route. Raising `max_cycles_factor` does not help: the extraction is stuck, not long.

**Root cause.** `calcPath()` states that `st` "is always upper left corner for 4-point bilinear interpolation" ([navfn.cpp#L773](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_navfn_planner/src/navfn.cpp#L773)), and the "good gradient" branch interpolates from `stc`, `stc + 1`, `stc + nx`, `stc + nx + 1` with weights `dx`, `dy` ([L869-L882](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_navfn_planner/src/navfn.cpp#L869-L882)), i.e. it assumes `0 <= dx, dy < 1`. But after a gradient step the offsets are re-normalised only when they leave `(-1, 1)` ([L906-L909](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_navfn_planner/src/navfn.cpp#L906-L909)). So `dx` or `dy` can become negative while `stc` stays where it was: the physical point is already left of / above `stc`, yet the gradient is extrapolated from the wrong 2×2 block. Next to a potential "valley" this extrapolated gradient pushes the point back across the same cell boundary again and again. All neighbour potentials are finite and positions never repeat exactly, so neither the `POT_HIGH` fallback nor the period-2 oscillation check fires, and the loop runs until the cycle budget is spent ([L917-L922](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_navfn_planner/src/navfn.cpp#L917-L922)).

**Evidence.** We captured the exact NavFn state at the first failure on the robot (Nav2 1.1.20 — the extraction code is identical in 1.5.4): `costarr`, `potarr`, start/goal, `stc`, `dx`, `dy`.
- Failure: `stc=(457,530) dx=0.288 dy=-0.138`; the 4000 extraction steps after step ~500 stay in two cells `(457,529)`/`(457,530)`, the potential alternates between 2598.9 and 2683.5, the goal is still ~50 cells away. A plain greedy descent on the same `potarr` from either trap cell reaches the goal in 41 steps.
- Replaying the snapshot through unmodified `calcPath()`: `result=0, npath=4000`.
- With the change below: `result=232`, the path reaches the goal (also with `-O3`).

**Proposed fix** (two lines, before the interpolation):

```cpp
    } else {  // have a good gradient here
      if (dx < 0.0F) {stc--; dx += 1.0F;}
      if (dy < 0.0F) {stc -= nx; dy += 1.0F;}
      // get grad at four positions near cell
      gradCell(stc);
```

This moves a negative offset into the neighbouring origin cell; the physical position `stc + (dx, dy)` does not change, and the documented invariant `0 <= dx, dy < 1` holds again for the interpolation. Propagation, costs and the cycle budget are untouched. The moves are the same ones the existing overflow branches already make; the row bounds check at the top of the next iteration ([L796](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_navfn_planner/src/navfn.cpp#L796)) still applies.

**Caveat.** We have run this patch on our robot since 2026-11-20 (Humble). Afterwards we saw one more exhaustion with a different shape that we could not capture for replay — so this fixes the trap we captured, not necessarily every `path too long`.

**Offer.** We can share the snapshot (binary, ~5 MB uncompressed, gzipped fixture) and a small replay harness (loads the arrays into `NavFn` and calls `calcPath()`), and open a PR with the fix plus a gtest — either on the snapshot or on a small synthetic potential field that reproduces a negative-offset trap, whichever you prefer.

Related: #4655, #6308, #2016.

---

## 2. Nav2 — issue

**Title:** controller_server: a controller failure is swallowed when a new FollowPath goal is pending (`terminate_current` + `SimpleActionServer::work()` runs the pending goal and resets the progress checker)

**Version.** Nav2 1.5.4 (`c98a7dba`); same on `main` (`098196f8`) and in 1.1.20.

**Symptom.** With a replanning tree (ComputePathToPose in a `RateController`, FollowPath below it — e.g. `navigate_to_pose_w_replanning_and_recovery.xml`), `controller_server` logs `Failed to make progress` (or another `ControllerException`), but FollowPath never returns FAILURE to the tree: no recovery runs and `NavigateToPose` stays ACTIVE. On our robot (Humble 1.1.20, a stuck episode in a narrow passage) the controller aborted about every 30 s (our `movement_time_allowance`), `bt_navigator` never logged a failure, the recovery count stayed 0, and the goal was only ended by our client's 200 s timeout.

**Mechanism.**
1. When `{path}` changes, the FollowPath BT node sends a new goal; while the controller executes the current one, the new goal becomes the pending goal (preemption).
2. Normally `computeControl()` picks the pending goal up inside its loop in `updateGlobalPath()` ([controller_server.cpp#L526](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/src/controller_server.cpp#L526), [L819-L856](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/src/controller_server.cpp#L819-L856)) and does not reset the progress checker — fine.
3. If the new goal arrives after that iteration's `updateGlobalPath()` and the same iteration throws (e.g. the progress check, [L708-L709](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/src/controller_server.cpp#L708-L709)), every catch block calls `terminate_current(result)` and returns ([L550-L620](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/src/controller_server.cpp#L550-L620)).
4. `SimpleActionServer::work()` then finds an active pending handle and executes it on the same thread ([simple_action_server.hpp#L256-L296](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_ros_common/include/nav2_ros_common/simple_action_server.hpp#L256-L296), pending branch at L287-L289). `computeControl()` starts over and resets the progress checker ([L496-L499](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/src/controller_server.cpp#L496-L499)).
5. The BT node already tracks the newer goal, so the ABORTED result of the old handle is ignored. The failure never reaches the tree, and the progress checker has restarted.

The race window is the time from the preemption check to the throw, for every new path. At the nominal 20 Hz with 1 Hz replanning it looks small (~5 % per failure), but on our Raspberry Pi the control iteration is often much longer than nominal (costmap waits, TF waits, DWB), and in the stuck episode above every abort was swallowed. We have not established why *every* abort of that episode was swallowed rather than a fraction of them. On our hardware the time between the preemption check and the progress check can be long — `getRobotPose()` waits for TF, and our odometry correction lags 70–640 ms (see the rtabmap_ros note) — which widens the window to a sizeable part of the 1 s replanning period. A simple timing model of the loop with such waits gives roughly 30–40 % swallowed aborts; it does not support a phase lock between the restarted progress checker and the replanning period (the checker's baseline is taken at the first check after the restart, and the next aligned path is picked up by the in-loop preemption check before the deadline).

**What we run.** All failure branches of `computeControl()` call `terminate_all(result)` instead of `terminate_current(result)`, so the pending goal is aborted together with the current one and the BT receives FAILURE for the goal it tracks. Success (`succeeded_current`) and in-loop preemption are unchanged. We have run this on our robot since 2026-11-17 (Humble); a unit model of `work()` with a pending goal at the moment of the throw shows that the BT now gets FAILURE for the goal it tracks. We have not yet re-run the exact stuck episode on hardware. Side effect: a path sent in the very last iteration before a failure is dropped as well — which is what the tree wants anyway, since it is about to run recovery.

**Alternatives** if `terminate_all` is too blunt: let `work()` skip the automatic acceptance of the pending goal when the execute callback ended with an abort (e.g. a flag set by `terminate_current`), or have the BT action node also react to an abort of the goal it just preempted.

Happy to open a PR with either variant and a test that models `work()` with a pending goal at the time of the throw.

---

## 3. rtabmap_ros — feature request

**Title:** OdometryROS: option to publish the `guess_frame_id` correction with a forward stamp (like `tf_delay`/`tf_tolerance` of the rtabmap node)

**Version.** rtabmap_ros `ros2` branch, `0a9e48f5e` (ROS 2 Lyrical), `icp_odometry` with `guess_frame_id`.

**Setup.** Wheel odometry publishes `odom → base_footprint` at 50 Hz. `icp_odometry` runs with `odom_frame_id: icp_odom`, `guess_frame_id: odom` and publishes the correction `icp_odom → odom`. `rtabmap` publishes `map → icp_odom` from a timer with stamp `now() + tf_tolerance` ([CoreWrapper.cpp#L742-L758](https://github.com/introlab/rtabmap_ros/blob/0a9e48f5e55768d47437721cf4779309c3cb50bb/rtabmap_slam/src/CoreWrapper.cpp#L742-L758)).

**Problem.** The correction is stamped with the sensor stamp ([OdometryROS.cpp#L1191-L1200](https://github.com/introlab/rtabmap_ros/blob/0a9e48f5e55768d47437721cf4779309c3cb50bb/rtabmap_odom/src/OdometryROS.cpp#L1191-L1200), [L1412-L1420](https://github.com/introlab/rtabmap_ros/blob/0a9e48f5e55768d47437721cf4779309c3cb50bb/rtabmap_odom/src/OdometryROS.cpp#L1412-L1420)), so it lags behind `odom → base_footprint` by scan latency plus ICP time — 70–640 ms on our robot (Raspberry Pi). Anything that looks up `map → base_footprint` at the latest wheel-odometry stamp needs `icp_odom → odom` at a time the correction has not reached yet. Nav2 1.5 does exactly that: `controller_server` transforms the goal and the plan into the costmap frame at the robot pose stamp and waits up to `transform_tolerance` ([controller_server.cpp#L672-L686](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/src/controller_server.cpp#L672-L686), [feasible_path_handler.cpp#L216-L223](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/plugins/feasible_path_handler.cpp#L216-L223), [L256-L271](https://github.com/ros-navigation/navigation2/blob/c98a7dbad3e9b5f196cdc8b6384b3355d311150d/nav2_controller/plugins/feasible_path_handler.cpp#L256-L271)). Measured in simulation: the control loop dropped from 20 Hz to 4.7 Hz, each lookup waited 60–121 ms (median 81 ms). Nav2 1.1 (Humble) did not wait there, so we only noticed it after moving to Lyrical. `odom_frame_policy` does not help: it selects which frames are processed, not the TF stamp.

**Request.** An optional parameter for the odometry nodes, off by default, e.g. `guess_tf_tolerance` (seconds): publish the `odom_frame_id → guess_frame_id` correction with stamp `now() + guess_tf_tolerance`, ideally also re-published from a timer (`guess_tf_rate`), the same way `rtabmap` handles `map → odom`. The correction is the slowly changing drift between ICP and wheel odometry, so forward-dating it by a fraction of a second is the same trade-off `rtabmap` already makes. When odometry is lost the forward-stamped correction must stop, so that consumers still see the failure.

**What we do now.** `publish_tf: false` on the odometry node and a small node that rebuilds the correction from the odometry topic and the wheel TF at the same stamp, and re-publishes it at 20 Hz with `now() + 0.1 s`; it stops when the odometry message is older than 1 s or is a null pose. A lookup "like Nav2 1.5" (latest wheel stamp, odometry lagging 0.15 s) is answered immediately in 990 of 990 cases instead of 0 of 930. A native option would avoid duplicating the correction math in a separate node.

Happy to send a PR if you agree with the parameter name and semantics.
