"""ROS 2 node: subscribes to ChirpStack MQTT uplinks, republishes as topics."""

from __future__ import annotations

import base64
import json
import math
import threading
from typing import Optional

import paho.mqtt.client as mqtt
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Int8

from lora_transponder import payload_codec


class LoraReceiverNode(Node):
    def __init__(self) -> None:
        super().__init__('lora_receiver_node')

        self.declare_parameter('mqtt_host', 'localhost')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_username', '')
        self.declare_parameter('mqtt_password', '')
        self.declare_parameter('topic_filter', 'application/+/device/+/event/up')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('topic_prefix', '/robot')

        self._frame_id = str(self.get_parameter('frame_id').value)
        self._topic_prefix = str(self.get_parameter('topic_prefix').value).rstrip('/')

        self._publishers_lock = threading.Lock()
        self._pose_pubs: dict[str, any] = {}
        self._batt_pubs: dict[str, any] = {}
        self._rssi_pubs: dict[str, any] = {}

        self._client = mqtt.Client()
        user = str(self.get_parameter('mqtt_username').value)
        pw = str(self.get_parameter('mqtt_password').value)
        if user:
            self._client.username_pw_set(user, pw or None)
        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message
        host = str(self.get_parameter('mqtt_host').value)
        port = int(self.get_parameter('mqtt_port').value)
        self._client.connect_async(host, port, keepalive=30)
        self._client.loop_start()
        self.get_logger().info(f'connecting to MQTT {host}:{port}')

    # --- MQTT callbacks ---

    def _on_connect(self, client: mqtt.Client, _userdata, _flags, rc: int) -> None:
        if rc != 0:
            self.get_logger().error(f'MQTT connect failed rc={rc}')
            return
        topic = str(self.get_parameter('topic_filter').value)
        client.subscribe(topic)
        self.get_logger().info(f'subscribed to {topic}')

    def _on_message(self, _client, _userdata, msg: mqtt.MQTTMessage) -> None:
        try:
            envelope = json.loads(msg.payload.decode('utf-8'))
        except (ValueError, UnicodeDecodeError) as exc:
            self.get_logger().warning(f'malformed MQTT payload: {exc}')
            return

        data_b64: Optional[str] = envelope.get('data')
        dev_info = envelope.get('deviceInfo', {}) or {}
        dev_eui: str = dev_info.get('devEui') or envelope.get('devEUI') or 'unknown'

        if not data_b64:
            return
        try:
            raw = base64.b64decode(data_b64)
            decoded = payload_codec.decode(raw)
        except Exception as exc:
            self.get_logger().warning(f'payload decode failed dev={dev_eui}: {exc}')
            return

        self._publish(dev_eui, decoded, envelope)

    # --- publishing ---

    def _publish(
        self,
        dev_eui: str,
        p: payload_codec.TransponderPayload,
        envelope: dict,
    ) -> None:
        pose_pub, batt_pub, rssi_pub = self._get_publishers(dev_eui)

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self._frame_id
        pose.pose.position.x = p.lon_deg
        pose.pose.position.y = p.lat_deg
        pose.pose.position.z = p.alt_m
        yaw_rad = math.radians(p.yaw_deg)
        pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
        pose_pub.publish(pose)

        batt = BatteryState()
        batt.header = pose.header
        batt.percentage = float(p.battery_pct) / 100.0
        batt.power_supply_status = (
            BatteryState.POWER_SUPPLY_STATUS_CHARGING
            if p.charging
            else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        )
        batt.present = True
        batt_pub.publish(batt)

        rx_info = envelope.get('rxInfo') or []
        if rx_info:
            rssi_vals = [int(r.get('rssi', 0)) for r in rx_info if 'rssi' in r]
            if rssi_vals:
                msg = Int8()
                msg.data = max(-128, min(127, max(rssi_vals)))
                rssi_pub.publish(msg)

    def _get_publishers(self, dev_eui: str):
        with self._publishers_lock:
            if dev_eui not in self._pose_pubs:
                base = f'{self._topic_prefix}/{dev_eui}'
                self._pose_pubs[dev_eui] = self.create_publisher(PoseStamped, f'{base}/lora_pose', 10)
                self._batt_pubs[dev_eui] = self.create_publisher(BatteryState, f'{base}/lora_battery', 10)
                self._rssi_pubs[dev_eui] = self.create_publisher(Int8, f'{base}/lora_rssi', 10)
                self.get_logger().info(f'first uplink from {dev_eui}, publishers created under {base}')
            return self._pose_pubs[dev_eui], self._batt_pubs[dev_eui], self._rssi_pubs[dev_eui]

    # --- shutdown ---

    def destroy_node(self) -> bool:
        try:
            self._client.loop_stop()
            self._client.disconnect()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LoraReceiverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
