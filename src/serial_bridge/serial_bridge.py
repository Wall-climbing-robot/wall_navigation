#!/usr/bin/env python3
"""
serial_bridge — Nav2 cmd_vel → 串口 → Arduino

发送和回传分别使用独立线程，回传仅作调试，不参与速度控制。
通信协议（文本行）：
  格式：L<left_mms> R<right_mms>\n
  示例：L500 R500\n    → 两轮全速前进
        L-500 R-500\n  → 两轮全速后退
        L0 R0\n        → 停车

硬件连接：
  上位机 USB (/dev/ttyACM0 等) → Arduino Serial2 (Pin16/17)

运行方式：
  python3 serial_bridge.py
  # 或通过 ROS2 参数覆盖：
  python3 serial_bridge.py --ros-args -p serial_port:=/dev/ttyUSB0 -p wheel_base:=0.25
"""

import glob
import subprocess
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial


def _auto_detect_port() -> str:
    """按优先级自动查找串口设备。"""
    candidates = glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
    return candidates[0] if candidates else "/dev/ttyUSB0"


class SerialBridge(Node):
    def __init__(self):
        super().__init__("serial_bridge")

        # ── ROS2 参数（可通过 --ros-args -p 覆盖） ──
        self.declare_parameter("serial_port",  "auto")    # "auto" 自动检测
        self.declare_parameter("baudrate",     115200)    # 与 Arduino JETSON_BAUD 一致
        self.declare_parameter("wheel_base",   0.30)      # 左右轮距（米）
        self.declare_parameter("max_speed",    500)       # 最大速度（mm/s）
        self.declare_parameter("namespace",    "")        # 空字符串 → 订阅 /cmd_vel

        self.port_param = self.get_parameter("serial_port").value
        self.baudrate   = self.get_parameter("baudrate").value
        self.wheel_base = self.get_parameter("wheel_base").value
        self.max_mms    = self.get_parameter("max_speed").value
        ns              = self.get_parameter("namespace").value

        self._stop = threading.Event()
        self._wake = threading.Condition()
        self._connected = False
        self._pending: bytes | None = None

        cmd_vel_topic = f"/{ns}/cmd_vel" if ns else "/cmd_vel"
        self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 1)
        self.get_logger().info(f"订阅话题：{cmd_vel_topic}")

        self._worker = threading.Thread(target=self._run_serial, name="serial-tx")
        self._worker.start()

    def _on_cmd_vel(self, msg: Twist):
        vx = msg.linear.x    # 前进速度 m/s
        wz = msg.angular.z   # 转向角速度 rad/s

        # 差速轮换算：m/s → mm/s，钳位到 ±max_mms
        left_mms  = int(max(-self.max_mms,
                            min(self.max_mms, (vx - wz * self.wheel_base / 2.0) * 1000)))
        right_mms = int(max(-self.max_mms,
                            min(self.max_mms, (vx + wz * self.wheel_base / 2.0) * 1000)))

        # 死区补偿：绝对值小于 20 mm/s 的非零值直接置 0（电机启不动）
        DEAD_ZONE = 20
        if 0 < abs(left_mms) < DEAD_ZONE:
            left_mms = 0
        if 0 < abs(right_mms) < DEAD_ZONE:
            right_mms = 0

        line = f"L{left_mms} R{right_mms}\n"

        # 仅保留最新待发指令，不在 ROS 回调中等待串口或回传。
        with self._wake:
            if self._connected:
                self._pending = line.encode("ascii")
                self._wake.notify()

    def _disconnect(self):
        with self._wake:
            self._connected = False
            self._pending = None
            self._wake.notify_all()

    def _run_serial(self):
        while not self._stop.is_set():
            port = _auto_detect_port() if self.port_param == "auto" else self.port_param
            try:
                self._connect(port)
            except (OSError, serial.SerialException) as exc:
                self.get_logger().error(f"串口 {port} 异常：{exc}")
            self._stop.wait(2.0)

    def _connect(self, port):
        try:
            # 先用 stty 重置 tty 流控状态（防止 Arduino 复位后 Linux 流控锁死）
            subprocess.run(
                ['stty', '-F', port, 'raw', '-echo', '-crtscts', '-ixon', '-ixoff',
                 'cs8', str(self.baudrate)],
                capture_output=True, timeout=2
            )
        except (OSError, subprocess.TimeoutExpired):
            pass
        if self._stop.is_set():
            return

        with serial.Serial(
            port, self.baudrate, timeout=0.05, write_timeout=0.05,
            rtscts=False, dsrdtr=False, xonxoff=False,
        ) as ser:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            self.get_logger().info(f"串口已连接：{port} @ {self.baudrate} baud")
            with self._wake:
                if self._stop.is_set():
                    return
                self._connected = True

            reader = threading.Thread(target=self._read_echo, args=(ser,), name="serial-rx")
            reader.start()
            try:
                while True:
                    with self._wake:
                        self._wake.wait_for(lambda: not self._connected or self._pending is not None)
                        if not self._connected:
                            return
                        frame, self._pending = self._pending, None

                    # 写入期间释放锁，允许新指令覆盖尚未发送的旧指令。
                    if ser.write(frame) != len(frame):
                        raise serial.SerialException("串口写入不完整")
            finally:
                self._disconnect()
                reader.join()  # 等本次连接的读线程退出后再关闭串口

    def _read_echo(self, ser):
        pending = bytearray()
        try:
            while True:
                with self._wake:
                    if not self._connected:
                        return
                # 读取有超时；按换行分帧，限制无换行时的缓存大小。
                for byte in ser.read(64):
                    if byte == 10:
                        self.get_logger().debug(f"RX ← {pending.decode(errors='replace').strip()}")
                        pending.clear()
                    elif len(pending) < 512:
                        pending.append(byte)
        except (OSError, serial.SerialException) as exc:
            self._disconnect()
            self.get_logger().error(f"串口读取失败：{exc}")

    def close(self):
        self._stop.set()
        self._disconnect()
        self._worker.join()


def main():
    rclpy.init()
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
