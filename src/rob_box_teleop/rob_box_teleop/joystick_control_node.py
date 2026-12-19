#!/usr/bin/env python3
"""
Joystick Control Node for Rob Box.

Provides direct joystick control with voice feedback:
- Reads ExpressLRS SBUS receiver via serial port
- ARM channel activates motors with voice confirmation (the phrase goes out as a
  SpeechRequest through rob_box_core.speech_client, author "system" - ADR-0150
  section 6.1; the JSON /voice/tts/request is no longer written, PR-15 part 15-0d)
- Publishes cmd_vel_joy for robot control
- Publishes /joystick_lock (twist_mux lock): while ARMED the lock is active,
  which blocks lower-priority velocity sources (web/voice/nav2) so the robot
  can never be taken over by autonomous inputs while the operator holds the
  transmitter (issue #1344 — "поворот приходит сам").
- While the receiver port is not open (receiver unplugged, or not found yet)
  neither /joy nor /joystick_lock is published: the lock goes silent instead of
  saying "free" for a receiver that is not there. A navigation tool that has not
  seen the lock yet answers "lock unknown" and refuses to drive; a consumer that
  has seen it keeps the last value (twist_mux, TwistMuxLocks in
  rob_box_mcp_tools). Before every attempt to open the port the receiver adapter is
  looked up again by its USB id, so a receiver plugged in after the start, or
  re-plugged under another ttyACM number, is picked up without restarting the
  container (issue #5720).
"""

import importlib.util
import os
import subprocess
import sys
import threading
import time
from typing import Callable, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from rob_box_core import speech_client
from rob_box_core.utterance import Utterance

from rob_box_teleop.ros_exit import publish_on_exit, shutdown_rclpy
from rob_box_teleop.joystick_logic import (
    ARM_ANNOUNCE_HOLD_S,
    ARM_ANNOUNCE_MIN_INTERVAL_S,
    ArmAnnouncer,
    apply_deadzone,
    compute_axes,
    compute_buttons,
    compute_twist,
    is_armed,
)

from rob_box_teleop.sbus import (
    SBUS_CHANNEL_CENTER,
    SBUS_FLAG_REJECT,
    SBUS_FRAME_SIZE,
    SBUS_STALE_TIMEOUT,
    decode_channels,
    read_frame,
)

try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

#: Pause between attempts to open the receiver port.
SBUS_RETRY_S = 5.0
#: Helper that finds a serial port by the USB id of its adapter (#5677); start_teleop.sh
#: calls the same file. /ros_scripts is mounted into the container from the checkout.
DEFAULT_USB_SERIAL_PORT_TOOL = "/ros_scripts/usb_serial_port.py"
#: A path that does not exist: the node gets it instead of a foreign port
#: (same default as SBUS_ABSENT_PORT in start_teleop.sh).
DEFAULT_SBUS_ABSENT_PORT = "/dev/rc_receiver_absent"
#: The helper only reads sysfs; run as a separate process it answers in a fraction of a second.
PORT_SEARCH_TIMEOUT_S = 10.0


class JoystickControlNode(Node):
    """Node for SBUS joystick control with voice feedback."""

    def __init__(self):
        super().__init__("joystick_control_node")

        # Parameters
        self.declare_parameter("use_sbus", True)  # True for SBUS serial, False for /dev/input/js0
        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("serial_baudrate", 100000)
        self.declare_parameter("device_path", "/dev/input/js0")
        self.declare_parameter("device_name", "ExpressLRS SBUS")
        self.declare_parameter("channel_roll", 0)  # SBUS channel for roll (0-15)
        self.declare_parameter("channel_pitch", 1)  # SBUS channel for pitch
        self.declare_parameter("channel_throttle", 2)  # SBUS channel for throttle
        self.declare_parameter("channel_yaw", 3)  # SBUS channel for yaw
        self.declare_parameter("channel_arm", 4)  # SBUS channel for ARM switch
        self.declare_parameter("axis_linear_x", 1)  # For non-SBUS mode
        self.declare_parameter("axis_angular_z", 4)
        self.declare_parameter("enable_button", 0)
        self.declare_parameter("max_linear_speed", 1.0)
        self.declare_parameter("max_angular_speed", 15.0)
        self.declare_parameter("deadzone", 0.1)
        self.declare_parameter("enable_voice_feedback", True)
        # ARM announcement debounce (issue #4003): voice only, driving stays instant.
        self.declare_parameter("arm_announce_hold_s", ARM_ANNOUNCE_HOLD_S)
        self.declare_parameter("arm_announce_min_interval_s", ARM_ANNOUNCE_MIN_INTERVAL_S)

        self.use_sbus = self.get_parameter("use_sbus").value
        self.serial_port = self.get_parameter("serial_port").value
        self.serial_baudrate = self.get_parameter("serial_baudrate").value
        self.device_path = self.get_parameter("device_path").value
        self.device_name = self.get_parameter("device_name").value
        self.ch_roll = self.get_parameter("channel_roll").value
        self.ch_pitch = self.get_parameter("channel_pitch").value
        self.ch_throttle = self.get_parameter("channel_throttle").value
        self.ch_yaw = self.get_parameter("channel_yaw").value
        self.ch_arm = self.get_parameter("channel_arm").value
        self.axis_linear = self.get_parameter("axis_linear_x").value
        self.axis_angular = self.get_parameter("axis_angular_z").value
        self.enable_button = self.get_parameter("enable_button").value
        self.max_linear = self.get_parameter("max_linear_speed").value
        self.max_angular = self.get_parameter("max_angular_speed").value
        self.deadzone = self.get_parameter("deadzone").value
        self.enable_voice = self.get_parameter("enable_voice_feedback").value
        self.arm_announcer = ArmAnnouncer(
            hold_s=self.get_parameter("arm_announce_hold_s").value,
            min_interval_s=self.get_parameter("arm_announce_min_interval_s").value,
        )

        # State
        self.device_connected = False
        self.last_joy_msg: Optional[Joy] = None
        self.was_enabled = False
        self._monotonic = time.monotonic  # injectable clock (tests)
        self.serial_conn: Optional[serial.Serial] = None
        self.sbus_channels = [SBUS_CHANNEL_CENTER] * 16  # SBUS center value (172-1811 range)
        self.sbus_packet_count = 0
        self.last_valid_packet_time = 0.0  # monotonic time of last valid (non-failsafe) frame
        self.sbus_link_ok = True
        # The 20 Hz timer (executor thread) and the SBUS reader thread meet on this lock:
        # a tick never publishes the lock or a velocity for a receiver that was dropped
        # a moment ago (issue #5720).
        self._sbus_lock = threading.Lock()
        self._port_search_note = ""  # last logged result of the port search (logged on change only)
        self._port_helper_tool: Optional[str] = None  # helper path whose pick() was looked up
        self._port_helper_pick: Optional[Callable] = None  # its pick(), or None: run the helper as a process

        # Diagnostics: last published cmd_vel (for heartbeat logging)
        self._last_linear_x = 0.0
        self._last_angular_z = 0.0
        self._last_cmd_log_time = 0.0

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel_joy", 10)
        # Speech goes through the single speech client (SpeechRequest on
        # /voice/speech/request). The publisher is created up front: the first
        # phrase ("joystick connected") must not be lost while Zenoh is still
        # matching a writer created at the moment of publishing.
        speech_client.prepare(self, "request")
        self.joy_pub = self.create_publisher(Joy, "joy", 10)
        # twist_mux lock (std_msgs/Bool): True while armed blocks lower-priority
        # sources (web/voice/nav2). twist_mux is configured with timeout=0.0
        # (sticky), so the last value persists if this node dies — keeping
        # autonomous sources blocked while the operator expects joystick control.
        self.lock_pub = self.create_publisher(Bool, "/joystick_lock", 10)

        # Subscriber (only if not using SBUS)
        if not self.use_sbus:
            self.joy_sub = self.create_subscription(Joy, "joy", self.joy_callback, 10)

        # Timer for publishing joy messages from SBUS data
        if self.use_sbus:
            self.joy_timer = self.create_timer(0.05, self.publish_joy_from_sbus)  # 20Hz

        self.get_logger().info(
            f"🎮 Joystick Control Node started\n"
            f"   Mode: {'SBUS Serial' if self.use_sbus else 'HID via joy_node'}\n"
            f"   Device: {self.serial_port if self.use_sbus else self.device_path}\n"
            f"   ARM channel: {self.ch_arm} (switch to enable)\n"
            f"   Max speeds: linear={self.max_linear} m/s, angular={self.max_angular} rad/s"
        )

        # Start SBUS reader if enabled
        if self.use_sbus:
            if not SERIAL_AVAILABLE:
                self.get_logger().error("❌ pyserial library not available! Install python3-serial")
                raise RuntimeError("pyserial not available")
            # Start SBUS reader in separate thread
            self.sbus_thread = threading.Thread(target=self._run_sbus_reader, daemon=True)
            self.sbus_thread.start()

    def _run_sbus_reader(self):
        """Run SBUS reader in separate thread with auto-reconnect."""
        while True:
            self._sbus_session()
            time.sleep(SBUS_RETRY_S)

    def _sbus_session(self) -> None:
        """One attempt: find the receiver port, open it, read until it is lost.

        Returns when the port could not be opened or was lost; the caller
        waits and tries again. A read error is a lost port, not a bad frame
        (issue #5720): before that fix the error was swallowed in
        :meth:`_read_sbus_packet`, the loop kept spinning on a dead port and
        the 20 Hz timer kept publishing ``/joystick_lock`` = False ("free")
        for a receiver that was no longer there.
        """
        port = self._resolve_sbus_port()
        try:
            self.get_logger().info(f"🔌 Opening SBUS serial port: {port}")
            # SBUS: 100000 baud, 8E2 (8 data bits, Even parity, 2 stop bits)
            self.serial_conn = serial.Serial(
                port=port,
                baudrate=self.serial_baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_EVEN,
                stopbits=serial.STOPBITS_TWO,
                timeout=1.0
            )
            self.device_connected = True
            self.get_logger().info(f"✅ SBUS connected on {port}")
            if self.enable_voice:
                self.speak("Джойстик подключен по СБАС")

            # Read SBUS packets continuously
            while self.serial_conn and self.serial_conn.is_open:
                packet = self._read_sbus_packet()
                if packet:
                    self._parse_sbus_packet(packet)
            # The port was closed without a read error (node shutdown): same as lost.
            self._drop_sbus_connection()

        except OSError as e:  # serial.SerialException is an OSError
            if self._drop_sbus_connection():
                self.get_logger().warning(
                    f"⚠️  SBUS port {port} lost: {e}. "
                    "/joystick_lock is not published until the receiver is back"
                )
            else:
                self.get_logger().warning(f"⚠️  Serial connection failed: {e}")
            self.get_logger().info(f"🔄 Retrying in {SBUS_RETRY_S:.0f} seconds...")
        except Exception as e:
            self._drop_sbus_connection()
            self.get_logger().error(f"❌ SBUS reader error: {e}")

    def _drop_sbus_connection(self) -> bool:
        """Forget the receiver port: close it and stop speaking for the receiver.

        While the port is not open the node publishes neither ``/joy`` nor
        ``/joystick_lock`` (:meth:`publish_joy_from_sbus` returns early): the
        lock goes silent instead of saying "free". What a consumer makes of a
        silent lock is its own rule - twist_mux and the navigation tools keep
        the last value they saw. If the operator was armed, one stop message
        goes out at once instead of waiting for the twist_mux timeout. Returns
        True if a working connection was dropped.
        """
        with self._sbus_lock:
            was_connected = self.device_connected
            self.device_connected = False
            conn, self.serial_conn = self.serial_conn, None
            self.sbus_channels = [SBUS_CHANNEL_CENTER] * 16
            self.last_valid_packet_time = 0.0
            if self.was_enabled:
                self.was_enabled = False
                self.get_logger().warning("🛑 Receiver port lost while ARMED - stop sent")
                self.publish_stop()
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass
        return was_connected

    def _resolve_sbus_port(self) -> str:
        """Port to open on this attempt (issue #5720).

        On the robot the receiver adapter is found by its USB id - the same
        environment (``SBUS_USB_ID``, ``SBUS_USB_SERIAL``) and the same helper
        ``start_teleop.sh`` uses at container start (#5677), asked again before
        every attempt. The helper never names a foreign port (lidar, sensor
        board): without the adapter it answers with a path that does not exist.
        The ``serial_port`` parameter is the fallback it is given. Without
        ``SBUS_USB_ID``, or with an explicit ``SBUS_SERIAL_PORT``, the parameter
        is used as is; so it is when the helper cannot be run.

        The helper is asked inside this process (its ``pick()`` function) and
        only when that is not possible as a separate process: on Main Pi a new
        interpreter costs 0.14 s of CPU per attempt, the function 5 ms, and a
        robot may stand without the receiver for days (measured 14.12.2026).
        """
        usb_id = os.environ.get("SBUS_USB_ID", "").strip()
        if not usb_id or os.environ.get("SBUS_SERIAL_PORT", "").strip():
            return self.serial_port

        tool = os.environ.get("USB_SERIAL_PORT_TOOL", "").strip() or DEFAULT_USB_SERIAL_PORT_TOOL
        absent = os.environ.get("SBUS_ABSENT_PORT", "").strip() or DEFAULT_SBUS_ABSENT_PORT
        usb_serial = os.environ.get("SBUS_USB_SERIAL", "").strip()

        answer = self._pick_in_process(tool, usb_id, usb_serial, absent)
        if answer is None:
            answer = self._pick_as_process(tool, usb_id, usb_serial, absent)
        if answer is None:
            return self.serial_port
        port, said = answer
        self._note_port_search(f"🔎 SBUS port by USB adapter {usb_id}: {port} ({said})")
        return port

    def _pick_in_process(self, tool: str, usb_id: str, usb_serial: str, absent: str) -> Optional[tuple]:
        """Ask the helper's ``pick()`` in this process: ``(port, explanation)``, or None if that cannot be done.

        The helper file is loaded as a module once per path. A helper without
        ``pick()`` (an older checkout next to a newer image), a file that does
        not load, or a ``pick()`` that raises leave the separate process as the
        way to ask - for the rest of the node's life. Which way is in use is
        logged once, when the helper is first needed.
        """
        if self._port_helper_tool != tool:
            self._port_helper_tool = tool
            self._port_helper_pick = None
            as_process = "the receiver port is searched by running it as a process"
            try:
                spec = importlib.util.spec_from_file_location("rob_box_usb_serial_port", tool)
                helper = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(helper)
                pick = getattr(helper, "pick", None)
                if callable(pick):
                    self._port_helper_pick = pick
                    self.get_logger().info(f"🔎 Receiver port is searched inside the node: pick() of {tool}")
                else:
                    self.get_logger().warning(f"⚠️  {tool} has no pick(): {as_process}")
            except Exception as error:
                self.get_logger().warning(f"⚠️  {tool} did not load as a module ({error!r}): {as_process}")
        if self._port_helper_pick is None:
            return None
        try:
            port, said = self._port_helper_pick(usb_id, serial=usb_serial, fallback=self.serial_port, absent=absent)
        except Exception as error:
            self._port_helper_pick = None
            self.get_logger().warning(
                f"⚠️  Port search inside the node failed ({error!r}): from now on the helper runs as a process"
            )
            return None
        if not port:
            return None
        return str(port), str(said)

    def _pick_as_process(self, tool: str, usb_id: str, usb_serial: str, absent: str) -> Optional[tuple]:
        """Ask the helper as a separate process (``pick`` command): ``(port, explanation)``, or None on failure."""
        command = [
            sys.executable or "python3", tool, "pick", usb_id,
            "--serial", usb_serial,
            "--fallback", self.serial_port,
            "--absent", absent,
        ]
        try:
            done = subprocess.run(
                command, capture_output=True, encoding="utf-8", errors="replace", timeout=PORT_SEARCH_TIMEOUT_S
            )
        except (OSError, subprocess.SubprocessError) as error:
            self._note_port_search(
                f"⚠️  Port search by USB adapter {usb_id} did not run ({error!r}): "
                f"using the serial_port parameter {self.serial_port}",
                warn=True,
            )
            return None

        port = done.stdout.strip()
        said = (done.stderr.strip().splitlines() or [""])[-1]
        if done.returncode != 0 or not port:
            self._note_port_search(
                f"⚠️  Port search by USB adapter {usb_id} failed (exit {done.returncode}: {said}): "
                f"using the serial_port parameter {self.serial_port}",
                warn=True,
            )
            return None
        return port, said

    def _note_port_search(self, note: str, warn: bool = False) -> None:
        """Log the result of the port search when it changes, not on every attempt."""
        if note == self._port_search_note:
            return
        self._port_search_note = note
        if warn:
            self.get_logger().warning(note)
        else:
            self.get_logger().info(note)

    def _read_sbus_packet(self) -> Optional[bytes]:
        """Read and validate one SBUS packet (25 bytes).

        Delegates to :func:`rob_box_teleop.sbus.read_frame`, which validates
        header/footer/channel range and resyncs with a sliding window, so a
        0x0F byte inside channel data cannot permanently desync the reader
        (issue #1345: throttle pulsing 0.999/0.0).
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            return None

        try:
            return read_frame(self.serial_conn.read)
        except OSError:
            # The port is gone (serial.SerialException is an OSError): this is not a bad
            # frame. The reader loop closes the port and looks for the receiver again (#5720).
            raise
        except Exception as e:
            self.get_logger().debug(f"SBUS read error: {e}")
            return None

    def _parse_sbus_packet(self, packet: bytes):
        """Parse and store a 25-byte SBUS packet.

        Frames flagged frame-lost/failsafe carry unreliable channel data: on
        a link-loss transition channels are reset to neutral so the robot
        stops instead of driving with stale values.
        """
        if len(packet) != SBUS_FRAME_SIZE:
            return

        flags = packet[23]
        if flags & SBUS_FLAG_REJECT:
            self.sbus_channels = [SBUS_CHANNEL_CENTER] * 16
            if self.sbus_link_ok:
                self.sbus_link_ok = False
                self.get_logger().warning(
                    f"⚠️ SBUS link loss (flags=0x{flags:02x}) — channels reset to neutral"
                )
            return

        try:
            channels = decode_channels(packet)
        except ValueError as e:
            self.get_logger().debug(f"SBUS parse error: {e}")
            return

        self.sbus_channels = channels
        self.sbus_packet_count += 1
        self.last_valid_packet_time = time.monotonic()
        if not self.sbus_link_ok:
            self.sbus_link_ok = True
            self.get_logger().info("✅ SBUS link recovered")

        # Log first few packets for debugging
        if self.sbus_packet_count <= 5 or self.sbus_packet_count % 100 == 0:
            self.get_logger().info(
                f"📨 SBUS packet #{self.sbus_packet_count}: "
                f"Ch1={channels[0]} Ch2={channels[1]} Ch3={channels[2]} Ch4={channels[3]} "
                f"ARM(Ch{self.ch_arm + 1})={channels[self.ch_arm]}"
            )

    def publish_joy_from_sbus(self):
        """Publish Joy message from SBUS data and process it."""
        with self._sbus_lock:
            self._publish_joy_from_sbus()

    def _publish_joy_from_sbus(self):
        """Body of :meth:`publish_joy_from_sbus`; runs under ``_sbus_lock``."""
        # No open receiver port - no /joy and no /joystick_lock (issue #5720).
        if not self.device_connected:
            return

        # If no valid (non-failsafe) frame arrived recently, treat the link
        # as dead and publish neutral instead of holding the last commanded
        # throttle. VESC's own 0.5s timeout would eventually relax the
        # motors, but we react faster and keep /joy honest.
        if time.monotonic() - self.last_valid_packet_time > SBUS_STALE_TIMEOUT:
            channels = [SBUS_CHANNEL_CENTER] * 16
        else:
            channels = self.sbus_channels

        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()

        # Convert SBUS channels (172-1811) to Joy axes (-1.0 to 1.0)
        joy_msg.axes = compute_axes(channels)

        # Convert digital channels to buttons (threshold at 1500)
        joy_msg.buttons = compute_buttons(channels)

        # Publish to /joy topic
        self.joy_pub.publish(joy_msg)

        # Publish twist_mux lock: True while armed, False while disarmed.
        # twist_mux uses a sticky lock (timeout=0), so the last value persists
        # if this node stalls — blocking web/voice/nav2 while the operator
        # expects joystick control (issue #1344).
        lock_msg = Bool()
        lock_msg.data = is_armed(joy_msg.buttons, self.ch_arm)
        self.lock_pub.publish(lock_msg)

        # Heartbeat diagnostic: log the commanded velocity every ~2 s while
        # armed. If the publish path stalls (transport issue), the SBUS logs
        # keep flowing but this line stops — making the fault visible in
        # seconds instead of after a 47-minute dead window (issue #1344).
        if lock_msg.data:
            now_mono = time.monotonic()
            if now_mono - self._last_cmd_log_time >= 2.0:
                self._last_cmd_log_time = now_mono
                self.get_logger().info(
                    f"🕹️ cmd_vel_joy: linear.x={self._last_linear_x:+.3f} "
                    f"angular.z={self._last_angular_z:+.3f} (armed)"
                )

        # Process for cmd_vel (use ARM channel as enable)
        self.joy_callback_sbus(joy_msg)

    def joy_callback_sbus(self, msg: Joy):
        """Process SBUS joystick messages.

        When disarmed, we do NOT publish to cmd_vel_joy so that twist_mux
        times out the joystick source and falls through to lower-priority
        inputs (web, nav2, voice). The /joystick_lock is still published
        (False), releasing the twist_mux lock so lower sources can operate.
        A single stop message is sent on the armed→disarmed transition for
        immediate braking.
        """
        self.last_joy_msg = msg

        # ARM channel is used as enable (>1500 = armed)
        button_pressed = is_armed(msg.buttons, self.ch_arm)

        self._track_arm(button_pressed, "🚀 ARM channel HIGH - Ready to drive!", "🛑 ARM channel LOW")

        # Publish cmd_vel only if armed; when disarmed, don't publish
        # so twist_mux times out cmd_vel_joy and uses lower-priority sources
        if button_pressed:
            self.publish_cmd_vel_sbus(msg)

    def _track_arm(self, armed: bool, log_high: str, log_low: str):
        """Shared ARM / enable handling of ``joy_callback_sbus`` and ``joy_callback``.

        Driving follows the raw value with no delay (issue #4003): the brake
        message goes out on the very sample that turns LOW, before any speech.
        Voice goes through :class:`ArmAnnouncer`, which swallows chatter of the
        ARM channel and announces only a settled, changed state.
        """
        if armed and not self.was_enabled:
            self.get_logger().info(log_high)
            self.was_enabled = True
        elif not armed and self.was_enabled:
            self.get_logger().info(log_low)
            self.was_enabled = False
            # Send ONE stop message for immediate braking, then let twist_mux timeout
            self.publish_stop()

        announce = self.arm_announcer.update(armed, self._monotonic())
        if announce is not None and self.enable_voice:
            self.speak("Моторы активированы, готов к езде" if announce else "Моторы отключены")

    def publish_cmd_vel_sbus(self, joy_msg: Joy):
        """Convert SBUS joystick to velocity commands."""
        twist = Twist()

        # Use configured channels for control
        # Typical mapping: Ch1=Roll, Ch2=Pitch, Ch3=Throttle, Ch4=Yaw
        twist.linear.x, twist.angular.z = compute_twist(
            joy_msg.axes,
            self.ch_pitch,
            self.ch_yaw,
            self.max_linear,
            self.max_angular,
            self.deadzone,
        )

        # Remember for the heartbeat diagnostic
        self._last_linear_x = twist.linear.x
        self._last_angular_z = twist.angular.z

        self.cmd_vel_pub.publish(twist)


    def joy_callback(self, msg: Joy):
        """Process joystick messages (for non-SBUS mode).

        Same logic as SBUS mode: only publish when enabled, let twist_mux
        timeout handle the fallthrough when disabled. The /joystick_lock
        follows the enable button so lower-priority sources are blocked while
        the operator holds the enable button.
        """
        self.last_joy_msg = msg

        # Check enable button (must be held down)
        button_pressed = is_armed(msg.buttons, self.enable_button)

        # Publish twist_mux lock (non-SBUS mode: enable button = armed)
        lock_msg = Bool()
        lock_msg.data = button_pressed
        self.lock_pub.publish(lock_msg)

        self._track_arm(button_pressed, "🚀 Enable button pressed - Ready to drive!", "🛑 Enable button released")

        # Publish cmd_vel only if button is held; when released, don't publish
        # so twist_mux times out cmd_vel_joy and uses lower-priority sources
        if button_pressed:
            self.publish_cmd_vel(msg)

    def publish_cmd_vel(self, joy_msg: Joy):
        """Convert joystick to velocity commands."""
        twist = Twist()

        # Get axis values with deadzone
        # Note: HID axes are inverted for natural control
        if len(joy_msg.axes) > self.axis_linear:
            linear_raw = -joy_msg.axes[self.axis_linear]  # Invert Y axis
            twist.linear.x = self.apply_deadzone(linear_raw) * self.max_linear

        if len(joy_msg.axes) > self.axis_angular:
            angular_raw = -joy_msg.axes[self.axis_angular]  # Invert for natural control
            twist.angular.z = self.apply_deadzone(angular_raw) * self.max_angular

        # Remember for the heartbeat diagnostic
        self._last_linear_x = twist.linear.x
        self._last_angular_z = twist.angular.z

        self.cmd_vel_pub.publish(twist)

    def apply_deadzone(self, value: float) -> float:
        """Apply deadzone to axis value."""
        if abs(value) < self.deadzone:
            return 0.0
        # Scale to full range after deadzone
        sign = 1.0 if value > 0 else -1.0
        scaled = (abs(value) - self.deadzone) / (1.0 - self.deadzone)
        return sign * scaled

    def publish_stop(self):
        """Publish zero velocity."""
        twist = Twist()
        self.cmd_vel_pub.publish(twist)

    def speak(self, text: str):
        """Say ``text`` through the robot's speakers (SpeechRequest, author "system").

        ``Utterance`` builds the request (plain text, ADR-0160 §2.3); sink, priority
        and emotion are its defaults (speakers, normal, neutral) - the same values
        the old JSON payload carried. The joystick does not lead a dialog
        session, hence the "system" author and epoch 0.

        The phrase is feedback, not control: a failure to send it is logged as an
        error and never propagates. Callers sit next to driving code (the brake
        message on disarm follows ``speak``; the SBUS reader thread speaks right
        after opening the port), and the old ``String`` publish could not raise.
        """
        try:
            speech_client.say(self, Utterance(text=text), agent=speech_client.SYSTEM_AGENT)
        except Exception as exc:
            self.get_logger().error(f"❌ TTS not sent ({text!r}): {exc!r}")
            return
        self.get_logger().info(f"🗣️  TTS: {text}")


def main(args=None):
    rclpy.init(args=args)
    node = JoystickControlNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        publish_on_exit(node.publish_stop)  # контекст мог закрыть обработчик SIGINT (ros_exit)
        if node.serial_conn and node.serial_conn.is_open:
            node.serial_conn.close()
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == "__main__":
    main()
