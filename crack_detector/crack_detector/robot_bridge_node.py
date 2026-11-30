"""ROS 2 bridge for the Raspberry Pi <-> ESP32 UART protocol."""

import json
import os
import struct
import tempfile
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String, UInt8

try:
    import serial
except ImportError:  # The detector can still run while the UART dependency is installed.
    serial = None

from crack_detector.session_store import SessionStore
from crack_detector.uart_protocol import (
    MAX_PAYLOAD,
    PI_CMD_DEL_SESS_REQ,
    PI_CMD_GET_SESS_REQ,
    PI_CMD_NEW_SESS_REQ,
    PI_CMD_POSE_UPDATE,
    PI_CMD_SNAP_REQ,
    PI_TYPE_AI_RESULT,
    PI_TYPE_HEARTBEAT,
    PI_TYPE_LED_SET,
    PI_TYPE_SESS_DEL_OK,
    PI_TYPE_SESS_INFO,
    PI_TYPE_SESS_LIST,
    FrameParser,
    encode_frame,
)


class RobotBridgeNode(Node):
    """Persist robot sessions, service ESP32 requests, and forward AI results."""

    def __init__(self):
        super().__init__("robot_bridge")
        self.declare_parameter("serial_port", "/dev/serial0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("data_dir", "~/robot_data")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("detections_topic", "/crack_detector/detections")
        self.declare_parameter("heartbeat_sec", 1.0)
        self.declare_parameter("reconnect_sec", 2.0)

        self.serial_port = str(self.get_parameter("serial_port").value)
        self.baud_rate = int(self.get_parameter("baud_rate").value)
        self.heartbeat_sec = max(0.2, float(self.get_parameter("heartbeat_sec").value))
        self.reconnect_sec = max(0.5, float(self.get_parameter("reconnect_sec").value))
        data_dir = Path(str(self.get_parameter("data_dir").value)).expanduser()
        self.store = SessionStore(data_dir)

        self._serial = None
        self._parser = FrameParser(MAX_PAYLOAD)
        self._last_open_attempt = 0.0
        self._last_open_error = 0.0
        self._latest_image = None
        self._bridge = CvBridge()
        self._pose = {"x": 0, "y": 0, "z": 0, "speed": 0, "stamp": None}

        self.status_pub = self.create_publisher(String, "/robot/uart_status", 10)
        self.session_pub = self.create_publisher(String, "/robot/session", 10)
        self.pose_pub = self.create_publisher(String, "/robot/pose", 10)
        self.image_sub = self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self._image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.detection_sub = self.create_subscription(
            String,
            str(self.get_parameter("detections_topic").value),
            self._detections_callback,
            10,
        )
        self.led_sub = self.create_subscription(
            UInt8, "/robot/led_brightness", self._led_callback, 10
        )

        self.create_timer(0.01, self._io_tick)
        self.create_timer(self.heartbeat_sec, self._heartbeat_tick)
        self._publish_session_state()
        self.get_logger().info(
            f"UART bridge configured for {self.serial_port} @ {self.baud_rate}; "
            f"session data: {data_dir}"
        )

    def _publish_status(self, connected: bool, detail: str = "") -> None:
        self.status_pub.publish(
            String(
                data=json.dumps(
                    {
                        "connected": connected,
                        "port": self.serial_port,
                        "baud": self.baud_rate,
                        "detail": detail,
                    }
                )
            )
        )

    def _publish_session_state(self) -> None:
        self.session_pub.publish(
            String(
                data=json.dumps(
                    {
                        "current": self.store.current_session(),
                        "sessions": self.store.sessions,
                    }
                )
            )
        )

    def _ensure_current_session(self) -> dict:
        session = self.store.current_session()
        if session is not None:
            return session
        session = self.store.create_session()
        self._publish_session_state()
        # This can happen after the last session was deleted. Tell the ESP32
        # about the new current session before sending its first AI_RESULT.
        self._send_session_info(session)
        self._send_session_list()
        return session

    def _image_callback(self, msg: Image) -> None:
        self._latest_image = msg

    def _try_open_serial(self) -> None:
        now = time.monotonic()
        if self._serial is not None or now - self._last_open_attempt < self.reconnect_sec:
            return
        self._last_open_attempt = now
        if serial is None:
            if now - self._last_open_error >= 10.0:
                self.get_logger().error("pyserial is missing; install Debian package python3-serial")
                self._last_open_error = now
            return

        try:
            self._serial = serial.Serial(
                self.serial_port,
                self.baud_rate,
                timeout=0,
                write_timeout=0.25,
            )
            self._parser = FrameParser(MAX_PAYLOAD)
            self.get_logger().info(f"UART connected: {self.serial_port} @ {self.baud_rate}")
            self._publish_status(True, "connected")
            self._send_session_list()
            self._send_heartbeat()
        except (OSError, serial.SerialException) as exc:
            self._serial = None
            if now - self._last_open_error >= 5.0:
                self.get_logger().warning(
                    f"UART unavailable on {self.serial_port}: {exc}; retrying"
                )
                self._last_open_error = now
            self._publish_status(False, str(exc))

    def _drop_serial(self, reason: str) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        self._serial = None
        self.get_logger().warning(f"UART disconnected: {reason}")
        self._publish_status(False, reason)

    def _io_tick(self) -> None:
        self._try_open_serial()
        if self._serial is None:
            return
        try:
            waiting = self._serial.in_waiting
            data = self._serial.read(waiting if waiting > 0 else 1)
            for frame in self._parser.feed(data):
                self._handle_frame(frame.packet_type, frame.payload)
        except (OSError, serial.SerialException) as exc:
            self._drop_serial(str(exc))
        except Exception as exc:
            self.get_logger().error(f"UART frame processing failed: {exc}")

    def _send_frame(self, packet_type: int, payload: bytes = b"") -> bool:
        if self._serial is None:
            return False
        try:
            self._serial.write(encode_frame(packet_type, payload))
            return True
        except (OSError, serial.SerialException, ValueError) as exc:
            self._drop_serial(str(exc))
            return False

    def _heartbeat_tick(self) -> None:
        self._send_heartbeat()

    def _send_heartbeat(self) -> None:
        self._send_frame(PI_TYPE_HEARTBEAT)

    def _send_ai_result(
        self, session_id: int, crack_id: int, confidence: int, x: int, y: int, z: int
    ) -> None:
        payload = struct.pack(
            "<BHBhhh",
            session_id & 0xFF,
            crack_id & 0xFFFF,
            max(0, min(100, confidence)),
            max(-32768, min(32767, x)),
            max(-32768, min(32767, y)),
            max(-32768, min(32767, z)),
        )
        if self._send_frame(PI_TYPE_AI_RESULT, payload):
            self.get_logger().info(
                f"AI_RESULT session={session_id} crack={crack_id} "
                f"conf={confidence}% xyz=({x},{y},{z})"
            )

    def _send_session_info(self, session: dict) -> None:
        code = session["code"].encode("ascii")
        payload = struct.pack("<B7sB", session["id"], code, session["flags"] & 0xFF)
        self._send_frame(PI_TYPE_SESS_INFO, payload)

    def _send_session_list(self) -> None:
        sessions = self.store.sessions[-8:]
        payload = bytearray([len(sessions)])
        for session in sessions:
            code = session["code"].encode("ascii")
            payload.extend(
                struct.pack(
                    "<B7sHB",
                    session["id"],
                    code,
                    min(0xFFFF, session["recCount"]),
                    session["flags"] & 0xFF,
                )
            )
        self._send_frame(PI_TYPE_SESS_LIST, bytes(payload))

    def _handle_frame(self, packet_type: int, payload: bytes) -> None:
        if packet_type == PI_CMD_POSE_UPDATE:
            if len(payload) != 7:
                self.get_logger().warning(f"Bad POSE_UPDATE length: {len(payload)}")
                return
            x, y, z = struct.unpack_from("<hhh", payload)
            self._pose = {
                "x": x,
                "y": y,
                "z": z,
                "speed": payload[6],
                "stamp": self.get_clock().now().to_msg().sec,
            }
            self.pose_pub.publish(String(data=json.dumps(self._pose)))
            return

        if packet_type == PI_CMD_GET_SESS_REQ:
            self._send_session_list()
        elif packet_type == PI_CMD_NEW_SESS_REQ:
            session = self.store.create_session()
            self._publish_session_state()
            self._send_session_info(session)
            # SESS_INFO updates the active session; the list also removes an
            # evicted session when the ESP32's eight-entry cache is full.
            self._send_session_list()
        elif packet_type == PI_CMD_DEL_SESS_REQ:
            if len(payload) != 1:
                self.get_logger().warning(f"Bad DEL_SESS_REQ length: {len(payload)}")
                return
            session_id = payload[0]
            try:
                self.store.delete_session(session_id)
            except OSError as exc:
                self.get_logger().error(f"Could not delete session {session_id}: {exc}")
                return
            self._publish_session_state()
            self._send_frame(PI_TYPE_SESS_DEL_OK, bytes([session_id]))
            self._send_session_list()
        elif packet_type == PI_CMD_SNAP_REQ:
            self._handle_manual_snapshot(payload)
        else:
            self.get_logger().warning(f"Unknown ESP32 packet 0x{packet_type:02X}")

    def _handle_manual_snapshot(self, payload: bytes) -> None:
        if len(payload) != 7:
            self.get_logger().warning(f"Bad SNAP_REQ length: {len(payload)}")
            return
        if self._latest_image is None:
            self.get_logger().warning("SNAP_REQ ignored: no camera frame has arrived yet")
            return

        count = max(1, min(5, payload[0]))
        x, y, z = struct.unpack_from("<hhh", payload, 1)
        try:
            frame = self._bridge.imgmsg_to_cv2(self._latest_image, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().error(f"Could not decode current camera frame: {exc}")
            return

        self._ensure_current_session()
        self.store.root.mkdir(parents=True, exist_ok=True)
        fd, image_name = tempfile.mkstemp(prefix=".manual_capture_", suffix=".jpg", dir=self.store.root)
        os.close(fd)
        temp_image = Path(image_name)
        try:
            if not cv2.imwrite(str(temp_image), frame, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                self.get_logger().error("Could not save manual snapshot frame")
                return
            session = self.store.current_session()
            if session is None:
                return
            for _ in range(count):
                record = self.store.add_record(
                    session["id"],
                    temp_image,
                    "manual",
                    {
                        "confidence": 100,
                        "pose": {"x": x, "y": y, "z": z, "speed": self._pose["speed"]},
                        "camera_stamp": {
                            "sec": self._latest_image.header.stamp.sec,
                            "nanosec": self._latest_image.header.stamp.nanosec,
                        },
                    },
                )
                if record:
                    self._send_ai_result(session["id"], record["id"], 100, x, y, z)
            self._publish_session_state()
        finally:
            temp_image.unlink(missing_ok=True)

    def _detections_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except (TypeError, json.JSONDecodeError):
            self.get_logger().warning("Ignoring malformed detector JSON")
            return

        for detection in data.get("detections", []):
            crop_path = detection.get("saved_crop")
            if not crop_path:
                continue
            session = self._ensure_current_session()
            confidence = max(0, min(100, round(float(detection.get("confidence", 0.0)) * 100)))
            pose = dict(self._pose)
            record = self.store.add_record(
                session["id"],
                crop_path,
                "crack",
                {
                    "confidence": confidence,
                    "bbox_xyxy": detection.get("bbox_xyxy"),
                    "pose": pose,
                    "camera_stamp": data.get("stamp"),
                },
            )
            if record is None:
                self.get_logger().error(f"Could not persist detector crop: {crop_path}")
                continue
            self._send_ai_result(
                session["id"],
                record["id"],
                confidence,
                pose["x"],
                pose["y"],
                pose["z"],
            )
            self._publish_session_state()

    def _led_callback(self, msg: UInt8) -> None:
        brightness = max(0, min(100, int(msg.data)))
        if self._send_frame(PI_TYPE_LED_SET, bytes([brightness])):
            self.get_logger().info(f"LED_SET {brightness}%")

    def destroy_node(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
