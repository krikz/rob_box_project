#!/usr/bin/env python3
"""Patch rtabmap.launch.py: the ONE source of RTAB-Map parameters on Main Pi (#4495).

Parameters of the ``rtabmap`` and ``icp_odometry`` nodes live here, in
:data:`RTABMAP_PARAMS` and :data:`ICP_ODOMETRY_PARAMS`, and nowhere else. They are written into
the ``Node(parameters=[{...}])`` dicts of rtabmap.launch.py as explicit ROS 2 parameters, so
``ros2 param get /rtabmap/rtabmap <name>`` and ``ros2 param get /rtabmap/icp_odometry <name>``
show exactly what runs.

Why not ``cfg:=rtabmap.ini`` (removed in #4495, it was never applied):
  * rtabmap reads only the ``[Core]`` section of the ini, keys like ``Icp\\PointToPlane``
    (rtabmap 0.25.2 corelib/src/Parameters.cpp, ``readINIImpl()``). Our file had ``[Icp]``,
    ``[Odom]``, ... sections, and both nodes logged
    ``readINIImpl() Section "Core" in /config/rtabmap/rtabmap.ini doesn't exist``
    (Main Pi, ``docker logs rtabmap``, 06.11). ``ros2 param get`` and the HIL rtabmap.db
    showed rtabmap defaults instead of the ini values.
  * Even a working ini is invisible to ``ros2 param get`` on the rtabmap node: CoreWrapper
    declares ROS parameters with rtabmap DEFAULTS and only explicit overrides change them
    (rtabmap_ros 0.23.13 rtabmap_slam/src/CoreWrapper.cpp, ``onInit``; та же 0.23.13 и в образе Lyrical — замер 21.12).
  * CoreWrapper rewrites ``config_path`` with ALL its parameters on shutdown
    (``CoreWrapper::saveParameters``): the ini is a file rtabmap itself owns, not a config.
  Priority, when both exist: explicit ROS parameter > ini ``[Core]`` > rtabmap default.

Patch 1 — :data:`RTABMAP_PARAMS` into the rtabmap Node dict (before ``Mem/IncrementalMemory``,
  which the launch file sets itself from ``localization:=``). Grid/Sensor must be explicit:
  the rtabmap node forces Grid/Sensor=0 with subscribe_scan=true unless it is already set.

Patch 2 — migrate the AprilTag input remap from the deprecated internal topic name
  "tag_detections" to the current "apriltag/detections". rtabmap_ros CoreWrapper subscribes
  to both; the launch file remaps only the legacy one, and rtabmap warns
  ``"tag_detections" input topic name for apriltag_msgs is deprecated``. Remapping the
  current name leaves the legacy subscription unmapped (no data, no warning).

Patch 3 — :data:`ICP_ODOMETRY_PARAMS` into the icp_odometry Node dict, plus :data:`ICP_CORRIDOR_PARAMS` when the
  core of the image carries patch 0001 (docker/base/rtabmap/patches, #6302).

Usage:
  Called from start_rtabmap.sh before 'exec \"$@\"'.
"""

import glob
import sys

LAUNCH_FILE = "/opt/ros/lyrical/share/rtabmap_launch/launch/rtabmap.launch.py"
SENTINEL = '"Mem/IncrementalMemory"'

# ── Parameters (the only place; decisions per parameter — docs/research/2026-11-05-nav2-hil-tuning.md §9.6) ──
# Everything not listed runs with the rtabmap default (rtabmap 0.25.2, Parameters.h) on a NEW database.
# Versions (#6302): the base images (Humble and Lyrical, introlab index of 05.12.2026, #5255) carry rtabmap 0.25.2 -
# introlab master, there is no 0.25.2 tag; checked against 239e846 (01.12.2026, the last master commit before the
# index) - and rtabmap_ros 0.23.13 of the ros2 branch, checked against 0a9e48f (05.12.2026). Earlier comments read
# the 0.24.2 tag and 0.23.13-humble: what they say about readINIImpl() and CoreWrapper holds in both.
# On an EXISTING database the node restores every parameter not listed here from the database itself
# (``Update RTAB-Map parameter "..."="..." from database`` in the node log, CoreWrapper ``onInit``): the map
# carries the parameters it was recorded with. An explicit entry here always wins. So a parameter whose
# value must not depend on which map is loaded has to be listed, even when the value is the default (#5307).
RTABMAP_PARAMS = {
    "Grid/Sensor": "0",  # LiDAR only for the occupancy grid
    "Grid/MaxObstacleHeight": "1.5",  # obstacles above 1.5 m ignored
    "Grid/MinGroundHeight": "-0.1",  # floor points below -0.1 m filtered
    "Grid/RangeMin": "0.2",
    "Grid/RangeMax": "10.0",
    "Grid/CellSize": "0.05",
    "Reg/Force3DoF": "true",  # ground robot: x, y, yaw
    "Reg/Strategy": "1",  # ICP registration for loop closure and proximity
    "Icp/VoxelSize": "0.05",
    "Icp/MaxCorrespondenceDistance": "0.1",
    "Icp/CorrespondenceRatio": "0.05",
    "RGBD/OptimizeMaxError": "5.0",  # reject loop closures with a large graph error
    "Optimizer/Strategy": "1",  # g2o: GTSAM failed on ill-posed graphs in localization
    "Optimizer/GravitySigma": "0",  # no IMU gravity constraints
    # Node step (#5307). The values are the rtabmap defaults and are listed so that they do not come from
    # the database: HIL 10.12.2026, production launch on a map recorded with 0.3 —
    # ``ros2 param get /rtabmap/rtabmap RGBD/LinearUpdate`` answered 0.3; with the entry below, 0.1.
    "RGBD/LinearUpdate": "0.1",  # m between nodes (mapping) and between localization attempts
    "RGBD/AngularUpdate": "0.1",  # rad, same
    # Proximity paths per update (#5307): rtabmap default 3. Each nearby path segment that registers adds a
    # link, and in mapping the whole graph is re-optimized every update. Driving in mapping over an area already
    # mapped (HIL Depot 16.12.2026, two passes of 13 goals, second pass 512 -> 1019 nodes): update median
    # 172 ms instead of 1067 ms (max 366 ms instead of 3321 ms), optimization 82 ms instead of 915 ms, rtabmap
    # 22 % of a core instead of 63 %, missed controller cycles 6.9 % instead of 19.6 %; pose error against ground
    # truth unchanged (1.4 cm median, 3.2 cm p95), 26 of 26 goals. Single-pass floor survey (offline replay,
    # 2102 nodes): half the cost (646 -> 305 ms at the end), map error against truth 5.1 cm instead of 3.6 cm
    # (global rotation 0.075 deg instead of 0.028 deg). Localization on the mapped Depot (13 goals): update 71 ms
    # instead of 125 ms, same share of updates registered to the map (84 %), same pose error.
    # docs/research/2026-12-09-nav-operating-envelope.md §3.2. Listed so the value does not come from the map.
    "RGBD/ProximityMaxPaths": "1",
    # Frames the node drops are not written to the database (#5462). In mapping, a frame taken before the robot
    # moved by the step above never enters the graph, but with the rtabmap default (true) ``Memory::moveToTrash``
    # still saved it as a ``Node`` row of weight -9 without links, scan and grid included: live robot 11.12.2026,
    # 380 s standing still — 347 such rows next to 2 graph nodes, 0.93 MB per minute; 43% of the rows of the
    # floor map from the stand. The graph, the working memory and localization never read those rows.
    "Mem/NotLinkedNodesKept": "false",
}

# icp_odometry: Odom/* exist only here (CoreWrapper erases Odom/* from the rtabmap node).
#   Odom/ResetCountdown=1 (#4495, HIL Depot 06.11): without it, after one failed registration
#   (fast in-place turn, far walls) ICP odometry stayed `lost` for the rest of the run (8309 of
#   8946 frames). With 1 it resets after one lost frame and resumes from the last good pose.
#   deskewing (#4617): ROS parameter of the node, default false (rtabmap_odom 0.23.13 icp_odometry.cpp,
#   constructor deskewing_(false); the Lyrical image carries the same 0.23.13 - checked 21.12). Not Odom/Deskewing:
#   that core flag is already true and only deskews a cloud that already has per-point
#   times. With deskewing true and guess_frame_id set (compose odom_guess_frame_id:=odom),
#   callbackScan projects the LaserScan through TF over scan.time_increment. slerp and
#   IMU deskew stay off: no new algorithm, and RTABMAP_IMU_TOPIC is empty on the robot.
#   The flag is only right with the patched lidar driver (docker/main/lslidar/scan_rays.patch, #7044): the
#   vendor one published time_increment with the opposite sign, so a turn was not removed but doubled.
ICP_ODOMETRY_PARAMS = {
    "Odom/ResetCountdown": "1",
    "deskewing": True,
}

# Corridor (#6302, sim 21.12.2026, board KEK 03:44Z): in a smooth corridor the lidar noise spreads the normals, the scan
# complexity is ~0.10 (rooms 0.45-0.78), the default Icp/PointToPlaneMinComplexity 0.02 never fires, and point-to-plane
# solves the corridor axis from noise: libpointmatcher odometry saw 0.44 m of 14.1 m. With 0.20 the registration takes
# that axis from the wheel guess (20 m: 1.3 cm). The same threshold gates the first F2M key frame, and rtabmap_ros
# passes no guess before it, so the odometry could not start or restart in such a corridor: OdomF2M/ScanInitMinComplexity
# (core patch docker/base/rtabmap/patches/0001-odomf2m-scan-init-min-complexity.patch) keeps that gate at 0.02.
# Injected only when the core of the image carries the patch (its key is in librtabmap_core): 0.20 without it would
# lock the odometry in a corridor.
ICP_CORRIDOR_PARAMS = {
    "Icp/PointToPlaneMinComplexity": "0.20",
    "OdomF2M/ScanInitMinComplexity": "0.02",
}
# Where rtabmap installs its core: /usr/local (introlab base of the robot), /opt/ros/<distro> (apt, sim).
CORE_LIBRARY_GLOBS = (
    "/usr/local/lib/librtabmap_core.so.*",
    "/opt/ros/*/lib/librtabmap_core.so.*",
    "/opt/ros/*/lib/*/librtabmap_core.so.*",
)
CORE_SCAN_INIT_KEY = b"OdomF2M/ScanInitMinComplexity"


def core_has_scan_init_gate(globs=CORE_LIBRARY_GLOBS) -> bool:
    """The installed librtabmap_core knows OdomF2M/ScanInitMinComplexity (core patch 0001)."""
    for pattern in globs:
        for path in sorted(glob.glob(pattern)):
            try:
                with open(path, "rb") as library:
                    if CORE_SCAN_INIT_KEY in library.read():
                        return True
            except OSError:
                continue
    return False


def icp_odometry_params(core_has_gate: bool) -> dict:
    """Parameters of the icp_odometry Node: the base set, plus the corridor thresholds with the patched core."""
    params = dict(ICP_ODOMETRY_PARAMS)
    if core_has_gate:
        params.update(ICP_CORRIDOR_PARAMS)
    return params

# Patch 2: legacy remap -> current remap (AprilTag detections)
LEGACY_REMAP = "(\"tag_detections\", LaunchConfiguration('tag_topic')),"
CURRENT_REMAP = "(\"apriltag/detections\", LaunchConfiguration('tag_topic')),"

ICP_NODE_MARKER = "executable='icp_odometry'"
ICP_PARAMS_OPEN = "parameters=[{"
ICP_SENTINEL = f'"{next(iter(ICP_ODOMETRY_PARAMS))}"'


def render_param_value(value) -> str:
    """Launch-dict literal. Bool stays a bool: ``icp_odometry`` declares ``deskewing`` as bool.

    A quoted ``"true"`` is a string and ROS 2 refuses the override (type mismatch), so the
    node would keep its default ``false``. RTAB-Map ``Odom/*`` keys are strings and stay quoted.
    """
    if isinstance(value, bool):
        return "True" if value else "False"
    if not isinstance(value, str):
        raise TypeError(f"launch param must be str or bool, got {type(value).__name__}")
    return f'"{value}"'


def render_params(params: dict) -> str:
    """``{"A/B": "1"}`` → lines ``"A/B": "1",`` indented as the launch file dicts."""
    return "".join(f'\n                "{key}": {render_param_value(value)},' for key, value in params.items())


INJECTED_PARAMS = render_params(RTABMAP_PARAMS).lstrip("\n") + "\n"
ICP_INJECTED_PARAMS = render_params(ICP_ODOMETRY_PARAMS)


def patch_icp_odometry(content: str, params: dict = None):
    """Patch 3: explicit parameters into the icp_odometry Node dict. Returns ``(content, patched)``.

    ``params`` — what to inject (default :data:`ICP_ODOMETRY_PARAMS`; :func:`patch` passes
    :func:`icp_odometry_params`). Idempotent: looks for the sentinel only inside the icp_odometry Node block.
    No icp_odometry Node — warning, nothing changed.
    """
    start = content.find(ICP_NODE_MARKER)
    if start < 0:
        print("[patch_rtabmap_launch] WARN: icp_odometry Node not found — skipping icp patch.", file=sys.stderr)
        return content, False
    end = content.find("Node(", start)
    block = content[start:] if end < 0 else content[start:end]
    if ICP_SENTINEL in block:
        print("[patch_rtabmap_launch] icp_odometry parameters already injected.")
        return content, False
    opening = block.find(ICP_PARAMS_OPEN)
    if opening < 0:
        print("[patch_rtabmap_launch] WARN: icp_odometry parameters dict not found — skipping.", file=sys.stderr)
        return content, False
    at = start + opening + len(ICP_PARAMS_OPEN)
    injected = ICP_INJECTED_PARAMS if params is None else render_params(params)
    print("[patch_rtabmap_launch] icp_odometry parameters injected (#4495).")
    return content[:at] + injected + content[at:], True


def patch(core_has_gate: bool = None) -> bool:
    """``core_has_gate`` — the core carries patch 0001 (default: look into librtabmap_core, :func:`core_has_scan_init_gate`)."""
    try:
        content = open(LAUNCH_FILE).read()
    except OSError as e:
        print(f"[patch_rtabmap_launch] ERROR reading {LAUNCH_FILE}: {e}", file=sys.stderr)
        return False

    patched_remap = False
    patched_params = False

    # ---- Patch 2: AprilTag remap (idempotent) ----
    if CURRENT_REMAP in content:
        print("[patch_rtabmap_launch] Remap already migrated to apriltag/detections.")
    elif LEGACY_REMAP in content:
        content = content.replace(LEGACY_REMAP, CURRENT_REMAP, 1)
        patched_remap = True
        print("[patch_rtabmap_launch] Remap migrated: tag_detections -> apriltag/detections.")
    else:
        print(
            "[patch_rtabmap_launch] WARN: neither legacy nor current apriltag remap " "found — skipping remap patch.",
            file=sys.stderr,
        )

    # ---- Patch 1: inject parameters (idempotent) ----
    if "Grid/Sensor" in content:
        print("[patch_rtabmap_launch] Parameters already injected (Grid/Sensor present).")
    elif SENTINEL in content:
        content = content.replace(SENTINEL, INJECTED_PARAMS + SENTINEL, 1)
        patched_params = True
        print("[patch_rtabmap_launch] Parameters injected into Node parameters dict.")
    else:
        print(
            f"[patch_rtabmap_launch] ERROR: sentinel {SENTINEL!r} not found in {LAUNCH_FILE}.",
            file=sys.stderr,
        )
        return False

    # ---- Patch 3: icp_odometry parameters (idempotent, #4495; corridor thresholds — #6302) ----
    if core_has_gate is None:
        core_has_gate = core_has_scan_init_gate()
    if core_has_gate:
        print("[patch_rtabmap_launch] core has OdomF2M/ScanInitMinComplexity: corridor thresholds "
              f"{ICP_CORRIDOR_PARAMS} for icp_odometry.")
    else:
        print("[patch_rtabmap_launch] core without OdomF2M/ScanInitMinComplexity (patch 0001): corridor thresholds "
              "are not set, icp_odometry keeps Icp/PointToPlaneMinComplexity of rtabmap.")
    content, patched_icp = patch_icp_odometry(content, icp_odometry_params(core_has_gate))
    patched_params = patched_params or patched_icp

    if not (patched_remap or patched_params):
        print(f"[patch_rtabmap_launch] Already fully patched: {LAUNCH_FILE}")
        return True

    try:
        open(LAUNCH_FILE, "w").write(content)
    except OSError as e:
        print(f"[patch_rtabmap_launch] ERROR writing {LAUNCH_FILE}: {e}", file=sys.stderr)
        return False

    print(f"[patch_rtabmap_launch] ✅ Patched {LAUNCH_FILE}: remap={patched_remap}, params={patched_params}")
    return True


if __name__ == "__main__":
    success = patch()
    sys.exit(0 if success else 1)
