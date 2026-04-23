"""ROS 2 node: subscribes to robot pose + battery, uplinks via RAK3172."""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import String

from lora_transponder import payload_codec
from lora_transponder.payload_codec import (
    STATUS_CHARGING,
    STATUS_ERROR,
    STATUS_MOVING,
)
from lora_transponder.rak3172_at import Band, Rak3172, Rak3172Config, Rak3172Error


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


class LoraTransponderBridge(Node):
    def __init__(self) -> None:
        super().__init__('lora_transponder_bridge')

        # --- parameters ---
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('dev_eui', '')
        self.declare_parameter('join_eui', '')
        self.declare_parameter('app_key', '')
        self.declare_parameter('band', 'KR920')
        self.declare_parameter('tx_datarate', 3)
        self.declare_parameter('tx_interval_s', 60.0)
        self.declare_parameter('fport', 2)
        self.declare_parameter('confirmed', False)
        self.declare_parameter('pose_topic', '/amcl_pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('gps_topic', '/fix')
        self.declare_parameter('battery_topic', '/battery_state')
        self.declare_parameter('use_gps', False)
        self.declare_parameter('mode', 0)  # user-defined robot mode (0..15)
        self.declare_parameter('rx_window_s', 6.0)
        self.declare_parameter('downlink_topic', '/robot/lora_downlink_rx')

        self._tx_interval = float(self.get_parameter('tx_interval_s').value)
        self._fport = int(self.get_parameter('fport').value)
        self._confirmed = bool(self.get_parameter('confirmed').value)
        self._use_gps = bool(self.get_parameter('use_gps').value)
        self._mode = int(self.get_parameter('mode').value) & 0xF
        self._rx_window_s = float(self.get_parameter('rx_window_s').value)

        # --- latest state (protected by lock) ---
        self._state_lock = threading.Lock()
        self._latest_lat: Optional[float] = None
        self._latest_lon: Optional[float] = None
        self._latest_alt: float = 0.0
        self._latest_yaw: float = 0.0
        self._latest_batt: int = 0
        self._latest_charging: bool = False
        self._latest_moving: bool = False
        self._latest_error: bool = False

        # --- duty-cycle guard (KR920 1 % fair use) ---
        self._tx_history: deque[float] = deque()

        # --- subscriptions ---
        sensor_qos = QoSPresetProfiles.SENSOR_DATA.value
        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter('pose_topic').value),
            self._on_amcl_pose,
            10,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odom_topic').value),
            self._on_odom,
            sensor_qos,
        )
        self.create_subscription(
            BatteryState,
            str(self.get_parameter('battery_topic').value),
            self._on_battery,
            10,
        )
        if self._use_gps:
            self.create_subscription(
                NavSatFix,
                str(self.get_parameter('gps_topic').value),
                self._on_gps,
                sensor_qos,
            )

        # --- downlink publisher ---
        self._downlink_pub = self.create_publisher(
            String, str(self.get_parameter('downlink_topic').value), 10
        )

        # --- radio ---
        self._radio = Rak3172(
            port=str(self.get_parameter('serial_port').value),
            baud=int(self.get_parameter('baud').value),
        )
        self._radio_ready = False
        self._join_backoff = 5.0
        self._last_motion_stamp = 0.0

        # Run bring-up off the executor thread so subscriptions start flowing first.
        self.create_timer(0.5, self._bring_up_once)
        self.create_timer(self._tx_interval, self._tx_tick)
        self.create_timer(1.0, self._status_tick)

        self.get_logger().info(
            f'lora_transponder_bridge started, tx every {self._tx_interval}s on fport {self._fport}'
        )

    # --- subscription callbacks ---

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        if self._use_gps:
            return
        p = msg.pose.pose
        with self._state_lock:
            # AMCL frame is typically "map" in meters — not lat/lon. Treat the x/y
            # as local offsets that the operator maps to a known anchor off-board.
            # For now we ship the raw meters as deg*1e7 scaled units, downstream
            # decodes them as "relative meters" by convention when use_gps=False.
            self._latest_lat = p.position.y
            self._latest_lon = p.position.x
            self._latest_alt = p.position.z
            self._latest_yaw = _yaw_from_quaternion(
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
            )

    def _on_odom(self, msg: Odometry) -> None:
        # Motion detection from twist magnitude.
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        speed_sq = v.x * v.x + v.y * v.y + v.z * v.z
        spin_sq = w.z * w.z
        is_moving = speed_sq > 0.01 or spin_sq > 0.01
        with self._state_lock:
            self._latest_moving = is_moving
            if is_moving:
                self._last_motion_stamp = time.monotonic()

    def _on_gps(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:
            return
        with self._state_lock:
            self._latest_lat = msg.latitude
            self._latest_lon = msg.longitude
            self._latest_alt = msg.altitude if not math.isnan(msg.altitude) else 0.0

    def _on_battery(self, msg: BatteryState) -> None:
        pct: Optional[float] = None
        if not math.isnan(msg.percentage):
            pct = msg.percentage
            if pct <= 1.0:
                pct *= 100.0
        with self._state_lock:
            if pct is not None:
                self._latest_batt = int(max(0.0, min(100.0, pct)))
            self._latest_charging = msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING

    # --- radio bring-up ---

    def _bring_up_once(self) -> None:
        if self._radio_ready:
            return
        dev_eui = str(self.get_parameter('dev_eui').value)
        join_eui = str(self.get_parameter('join_eui').value)
        app_key = str(self.get_parameter('app_key').value)
        if not dev_eui or not join_eui or not app_key:
            self.get_logger().error('dev_eui/join_eui/app_key must be set; halting radio bring-up')
            return
        band = Band[str(self.get_parameter('band').value)]
        try:
            self._radio.connect()
            self._radio.configure(Rak3172Config(
                dev_eui=dev_eui,
                join_eui=join_eui,
                app_key=app_key,
                band=band,
                tx_datarate=int(self.get_parameter('tx_datarate').value),
                confirmed=self._confirmed,
            ))
        except Rak3172Error as exc:
            self.get_logger().error(f'RAK3172 configure failed: {exc}')
            return
        self.get_logger().info('RAK3172 configured, attempting OTAA join')
        if self._radio.join(timeout=90.0):
            self.get_logger().info('OTAA join OK')
            self._radio_ready = True
            self._join_backoff = 5.0
        else:
            self.get_logger().warning(f'OTAA join failed, retrying in {self._join_backoff:.0f}s')
            time.sleep(self._join_backoff)
            self._join_backoff = min(self._join_backoff * 2.0, 300.0)

    # --- periodic uplink ---

    def _tx_tick(self) -> None:
        if not self._radio_ready:
            return
        with self._state_lock:
            lat = self._latest_lat
            lon = self._latest_lon
            alt = self._latest_alt
            yaw = self._latest_yaw
            batt = self._latest_batt
            moving = self._latest_moving
            charging = self._latest_charging
            error = self._latest_error
        if lat is None or lon is None:
            self.get_logger().info('no pose yet; skipping uplink')
            return
        if not self._duty_cycle_ok():
            self.get_logger().warning('duty-cycle guard tripped; dropping uplink')
            return
        status = (
            (STATUS_MOVING if moving else 0)
            | (STATUS_CHARGING if charging else 0)
            | (STATUS_ERROR if error else 0)
            | ((self._mode & 0xF) << 4)
        )
        buf = payload_codec.encode(lat, lon, yaw, alt, batt, status)
        ok = self._radio.send(self._fport, buf, confirmed=self._confirmed)
        if ok:
            self._tx_history.append(time.monotonic())
            self.get_logger().info(
                f'uplink sent: {buf.hex().upper()} (batt={batt}% moving={moving})'
            )
            self._listen_for_downlinks()
        else:
            self.get_logger().warning('uplink send failed; will retry next tick')

    def _listen_for_downlinks(self) -> None:
        try:
            downlinks = self._radio.read_downlinks(timeout=self._rx_window_s)
        except Rak3172Error as exc:
            self.get_logger().warning(f'downlink read failed: {exc}')
            return
        for dl in downlinks:
            msg = String()
            msg.data = json.dumps({
                'fport': dl.fport,
                'hex': dl.hex(),
                'rssi': dl.rssi,
                'snr': dl.snr,
                'rx_window': dl.rx_window,
                'rx_time': self.get_clock().now().nanoseconds,
            })
            self._downlink_pub.publish(msg)
            self.get_logger().info(
                f'downlink RX (port={dl.fport} rssi={dl.rssi} snr={dl.snr}): {dl.hex()}'
            )

    def _status_tick(self) -> None:
        # Clear motion flag after 3 s of no odom updates.
        with self._state_lock:
            if self._latest_moving and (time.monotonic() - self._last_motion_stamp) > 3.0:
                self._latest_moving = False

    def _duty_cycle_ok(self) -> bool:
        now = time.monotonic()
        while self._tx_history and now - self._tx_history[0] > 3600.0:
            self._tx_history.popleft()
        return len(self._tx_history) < 100  # hard cap: 100 uplinks/hour

    # --- shutdown ---

    def destroy_node(self) -> bool:
        try:
            self._radio.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LoraTransponderBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
