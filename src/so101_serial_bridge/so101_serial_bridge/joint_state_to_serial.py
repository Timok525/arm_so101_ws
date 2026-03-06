from __future__ import annotations

import math
import threading
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

try:
    import serial  # type: ignore
except Exception as exc:  # pragma: no cover
    serial = None  # type: ignore
    _SERIAL_IMPORT_ERROR = exc
else:
    _SERIAL_IMPORT_ERROR = None


def _checksum(packet: List[int]) -> int:
    # Matches the checksum logic used in your test_code scripts.
    return (~sum(packet[2:]) & 0xFF)


def _clamp_int(value: int, min_value: int, max_value: int) -> int:
    return max(min_value, min(max_value, value))


class JointStateToSerial(Node):
    def __init__(self) -> None:
        super().__init__("joint_state_to_serial")

        if serial is None:
            raise RuntimeError(
                "pyserial is not available. Install python3-serial. Original error: "
                + repr(_SERIAL_IMPORT_ERROR)
            )

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 1000000)
        self.declare_parameter("topic", "/joint_states")
        self.declare_parameter("update_hz", 30.0)
        self.declare_parameter("write_timeout_sec", 0.05)
        self.declare_parameter("home_on_start", True)
        self.declare_parameter("home_sleep_sec", 1.0)
        self.declare_parameter("zero_from_first_joint_state", True)
        self.declare_parameter("wait_for_initial_joint_state", True)

        # Shutdown behavior
        self.declare_parameter("return_on_shutdown", True)
        # 'mid' (zero_offsets) or 'initial' (captured servo ticks at startup)
        self.declare_parameter("return_target", "mid")
        self.declare_parameter("return_sleep_sec", 2.0)
        # Capture initial servo ticks on start (like test_code/hold_zero_pos.py)
        self.declare_parameter("capture_initial_positions_on_start", False)

        # Mapping config
        self.declare_parameter(
            "joint_names",
            ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
        )
        self.declare_parameter("servo_ids", [1, 2, 3, 4, 5, 6])
        self.declare_parameter(
            "zero_offsets",
            # Defaults taken from test_code/hold_zero_pos.py
            [
                2077,
                2025,
                2079,
                2038,
                2051,
                2208,
            ],
        )
        self.declare_parameter("directions", [1, 1, 1, 1, 1, 1])

        # 4096 ticks per 2*pi rad is a common 12-bit servo convention.
        self.declare_parameter("ticks_per_rad", float(4096.0 / (2.0 * math.pi)))
        self.declare_parameter("min_tick", 0)
        self.declare_parameter("max_tick", 4095)

        # Protocol addresses (based on your scripts)
        self.declare_parameter("addr_goal_position", 0x2A)
        self.declare_parameter("addr_torque_enable", 0x28)
        self.declare_parameter("torque_enable_on_start", True)
        self.declare_parameter("torque_enable_value", 1)
        self.declare_parameter("torque_disable_on_shutdown", True)

        port = str(self.get_parameter("port").value)
        baud = int(self.get_parameter("baud").value)
        write_timeout_sec = float(self.get_parameter("write_timeout_sec").value)

        self._ser = serial.Serial(port, baud, timeout=0.1, write_timeout=write_timeout_sec)

        self.get_logger().info(f"Opened serial port {port} @ {baud}")

        self._initial_servo_ticks: Dict[int, int] = {}

        if bool(self.get_parameter("capture_initial_positions_on_start").value):
            self._capture_initial_servo_ticks()

        if bool(self.get_parameter("torque_enable_on_start").value):
            self._set_torque_all(int(self.get_parameter("torque_enable_value").value))

        if bool(self.get_parameter("home_on_start").value):
            self._home_to_mid()
            home_sleep_sec = float(self.get_parameter("home_sleep_sec").value)
            if home_sleep_sec > 0.0:
                time.sleep(home_sleep_sec)

        self._lock = threading.Lock()
        self._latest_positions: Dict[str, float] = {}
        self._initial_positions: Dict[str, float] = {}
        
        # Cache for last sent ticks to avoid spamming serial with same values
        self._last_sent_ticks: Dict[int, int] = {}
        self.declare_parameter("tick_deadband", 1)  # Only send if change > 1 tick

        topic = str(self.get_parameter("topic").value)
        self._sub = self.create_subscription(JointState, topic, self._on_joint_state, 10)

        update_hz = float(self.get_parameter("update_hz").value)
        update_hz = max(1e-3, update_hz)
        self._timer = self.create_timer(1.0 / update_hz, self._on_timer)

        self.get_logger().info(
            "Bridge running: /joint_states -> serial. Use RViz/joint_state_publisher_gui sliders to move."
        )

    def destroy_node(self) -> bool:
        try:
            if bool(self.get_parameter("return_on_shutdown").value):
                self._return_to_target_on_shutdown()

            if bool(self.get_parameter("torque_disable_on_shutdown").value):
                self._set_torque_all(0)
        except Exception:
            pass

        try:
            if hasattr(self, "_ser") and self._ser and self._ser.is_open:
                self._ser.close()
        except Exception:
            pass

        return super().destroy_node()

    def _read_position_tick(self, servo_id: int) -> Optional[int]:
        # Read position based on test_code/mid_ang_read.py
        packet = [0xFF, 0xFF, int(servo_id), 0x04, 0x02, 0x38, 0x02]
        packet.append(_checksum(packet))
        try:
            self._ser.reset_input_buffer()
            self._ser.write(bytearray(packet))
            time.sleep(0.005)
            if getattr(self._ser, "in_waiting", 0) >= 8:
                resp = self._ser.read(8)
                if len(resp) >= 8 and resp[0] == 0xFF and resp[1] == 0xFF:
                    return (int(resp[6]) << 8) | int(resp[5])
        except Exception:
            return None
        return None

    def _capture_initial_servo_ticks(self) -> None:
        servo_ids = [int(x) for x in self.get_parameter("servo_ids").value]
        zero_offsets = [int(x) for x in self.get_parameter("zero_offsets").value]

        if len(servo_ids) != len(zero_offsets):
            self.get_logger().warn(
                "capture_initial_positions_on_start: servo_ids/zero_offsets length mismatch; skip"
            )
            return

        self.get_logger().info("Capturing initial servo ticks on start...")
        captured: Dict[int, int] = {}
        for servo_id, fallback in zip(servo_ids, zero_offsets):
            tick = self._read_position_tick(servo_id)
            if tick is None:
                tick = int(fallback)
            captured[int(servo_id)] = int(tick)
        self._initial_servo_ticks = captured
        self.get_logger().info(f"Initial servo ticks: {captured}")

    def _return_to_target_on_shutdown(self) -> None:
        target = str(self.get_parameter("return_target").value).strip().lower()
        addr_goal_position = int(self.get_parameter("addr_goal_position").value)
        servo_ids = [int(x) for x in self.get_parameter("servo_ids").value]
        zero_offsets = [int(x) for x in self.get_parameter("zero_offsets").value]

        if target == "initial" and self._initial_servo_ticks:
            self.get_logger().info("Shutdown: returning to initial captured pose...")
            for servo_id in servo_ids:
                tick = self._initial_servo_ticks.get(int(servo_id))
                if tick is None:
                    continue
                self._write_goal_position(int(servo_id), addr_goal_position, int(tick))
        else:
            # Default safe behavior: return to mid (zero_offsets)
            self.get_logger().info("Shutdown: returning to mid (zero_offsets)...")
            if len(servo_ids) != len(zero_offsets):
                return
            for servo_id, zero in zip(servo_ids, zero_offsets):
                self._write_goal_position(int(servo_id), addr_goal_position, int(zero))

        sleep_sec = float(self.get_parameter("return_sleep_sec").value)
        if sleep_sec > 0.0:
            time.sleep(sleep_sec)

    def _on_joint_state(self, msg: JointState) -> None:
        if not msg.name or not msg.position:
            return

        zero_from_first = bool(self.get_parameter("zero_from_first_joint_state").value)
        joint_names = [str(x) for x in self.get_parameter("joint_names").value]
        wanted = set(joint_names)

        with self._lock:
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    pos = float(msg.position[i])
                    self._latest_positions[name] = pos
                    if zero_from_first and name in wanted and name not in self._initial_positions:
                        self._initial_positions[name] = pos

    def _on_timer(self) -> None:
        joint_names = [str(x) for x in self.get_parameter("joint_names").value]
        servo_ids = [int(x) for x in self.get_parameter("servo_ids").value]
        zero_offsets = [int(x) for x in self.get_parameter("zero_offsets").value]
        directions = [int(x) for x in self.get_parameter("directions").value]

        if not (len(joint_names) == len(servo_ids) == len(zero_offsets) == len(directions)):
            self.get_logger().error(
                "Config length mismatch: joint_names/servo_ids/zero_offsets/directions must be same length"
            )
            return

        ticks_per_rad = float(self.get_parameter("ticks_per_rad").value)
        min_tick = int(self.get_parameter("min_tick").value)
        max_tick = int(self.get_parameter("max_tick").value)
        addr_goal_position = int(self.get_parameter("addr_goal_position").value)
        tick_deadband = int(self.get_parameter("tick_deadband").value)

        wait_initial = bool(self.get_parameter("wait_for_initial_joint_state").value)
        zero_from_first = bool(self.get_parameter("zero_from_first_joint_state").value)

        with self._lock:
            snapshot = dict(self._latest_positions)
            initial = dict(self._initial_positions)

        if wait_initial and zero_from_first:
            missing = [jn for jn in joint_names if jn not in initial]
            if missing:
                # Avoid spamming logs at 30Hz.
                self.get_logger().debug(
                    f"Waiting for initial /joint_states for: {missing}"
                )
                return

        for joint_name, servo_id, zero, direction in zip(
            joint_names, servo_ids, zero_offsets, directions
        ):
            current = snapshot.get(joint_name)
            if current is None:
                continue

            if zero_from_first:
                ref = initial.get(joint_name)
                if ref is None:
                    continue
                angle_rad = current - ref
            else:
                angle_rad = current

            goal_tick = int(round(zero + direction * angle_rad * ticks_per_rad))
            goal_tick = _clamp_int(goal_tick, min_tick, max_tick)

            # --- Anti-Jitter / Deadband Check ---
            last_tick = self._last_sent_ticks.get(servo_id)
            if last_tick is not None and tick_deadband > 0:
                if abs(goal_tick - last_tick) <= tick_deadband:
                    # Change is too small, ignore to prevent jitter
                    continue
            
            # Update cache and send
            self._last_sent_ticks[servo_id] = goal_tick
            self._write_goal_position(servo_id, addr_goal_position, goal_tick)

    def _write_goal_position(self, servo_id: int, addr: int, position: int) -> None:
        # Packet layout based on test_code/hold_zero_pos.py:
        # [0xFF, 0xFF, ID, LEN(0x05), INST(0x03), ADDR(0x2A), pos_low, pos_high, checksum]
        position = _clamp_int(position, 0, 4095)
        pos_low = position & 0xFF
        pos_high = (position >> 8) & 0xFF
        packet = [0xFF, 0xFF, int(servo_id), 0x05, 0x03, int(addr), pos_low, pos_high]
        packet.append(_checksum(packet))
        try:
            self._ser.write(bytearray(packet))
        except Exception as exc:
            self.get_logger().error(f"Serial write failed (servo {servo_id}): {exc}")

    def _set_torque_all(self, enable_value: int) -> None:
        addr = int(self.get_parameter("addr_torque_enable").value)
        joint_names = [str(x) for x in self.get_parameter("joint_names").value]
        servo_ids = [int(x) for x in self.get_parameter("servo_ids").value]

        if len(joint_names) != len(servo_ids):
            return

        enable_value = _clamp_int(int(enable_value), 0, 1)
        for servo_id in servo_ids:
            packet = [0xFF, 0xFF, int(servo_id), 0x04, 0x03, addr, enable_value]
            packet.append(_checksum(packet))
            try:
                self._ser.write(bytearray(packet))
            except Exception as exc:
                self.get_logger().error(f"Serial write failed (torque servo {servo_id}): {exc}")

    def _home_to_mid(self) -> None:
        joint_names = [str(x) for x in self.get_parameter("joint_names").value]
        servo_ids = [int(x) for x in self.get_parameter("servo_ids").value]
        zero_offsets = [int(x) for x in self.get_parameter("zero_offsets").value]
        addr_goal_position = int(self.get_parameter("addr_goal_position").value)

        if not (len(joint_names) == len(servo_ids) == len(zero_offsets)):
            self.get_logger().error(
                "Cannot home: joint_names/servo_ids/zero_offsets length mismatch"
            )
            return

        self.get_logger().info("Homing to mid (zero_offsets) on start...")
        for servo_id, zero in zip(servo_ids, zero_offsets):
            self._write_goal_position(servo_id, addr_goal_position, int(zero))


def main(argv: Optional[List[str]] = None) -> None:
    rclpy.init(args=argv)
    node = JointStateToSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
