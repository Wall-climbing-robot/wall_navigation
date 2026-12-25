"""Isolated bridge checks with the real pySerial loopback, no device access."""
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from unittest.mock import patch

import rclpy
import serial
from geometry_msgs.msg import Twist

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'serial_bridge'))
from serial_bridge import SerialBridge, encode_wheels


def wait_for(check, limit=1.0):
    start = time.monotonic()
    while not check():
        if time.monotonic() - start > limit:
            raise TimeoutError("serial test deadline")
        time.sleep(.001)


def check_firmware_format():
    """Compile the repository's decoder against an in-memory Arduino serial stub."""
    source = (Path(__file__).resolve().parents[1] /
              'arduino/robot_control/robot_control.ino').read_text()
    parser = source[source.index("void readJetson() {"):source.index("void readRC() {")]
    crc = source[source.index("uint8_t crc8("):]
    stub = r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <iostream>
#define MAX_SPEED_MMS 500
#define constrain(x, a, b) std::clamp<int>((x), (a), (b))
int16_t autoLeft, autoRight;
unsigned long lastCmdMs = 0;
unsigned long millis() { return 100; }
struct Input {
  bool available() { return std::cin.peek() != EOF; }
  uint8_t read() { return std::cin.get(); }
  void println(const char *) {}
} Serial;
'''
    with tempfile.TemporaryDirectory() as temp:
        exe = str(Path(temp) / "decoder")
        cpp = stub + crc + parser + """
int main() {
  readJetson();
  std::cout << autoLeft << " " << autoRight << " " << lastCmdMs;
}
"""
        subprocess.run(['g++', '-std=c++17', '-x', 'c++', '-', '-o', exe],
                       input=cpp.encode(), check=True)
        for l, r in [(0, 0), (300, 300), (-150, 150), (150, -150), (-500, -500)]:
            data = encode_wheels(l, r, "binary")
            assert subprocess.check_output([exe], input=data) == f"{l} {r} 100".encode()
            bad = data[:-1] + bytes([data[-1] ^ 1])
            assert subprocess.check_output([exe], input=bad) == b"0 0 0"
    print("Firmware parser verified with five valid frames and five bad checksums")


def check_bridge():
    writes = []
    opened = []
    pause = threading.Event()
    started = threading.Event()

    def fake_port(port, baud, **kw):
        dev = serial.serial_for_url("loop://", baudrate=baud, **kw)
        original_write = dev.write

        def capture(data):
            started.set()
            if pause.is_set():
                wait_for(lambda: not pause.is_set())
            writes.append((time.monotonic(), data))
            return original_write(data)

        dev.write = capture
        # First connection never replies. Second uses pySerial loopback.
        if not opened:
            def no_reply(_):
                time.sleep(.04)
                return b''
            dev.read = no_reply
        opened.append(dev)
        return dev

    def send(x, z=0.0):
        m = Twist()
        m.linear.x, m.angular.z = float(x), float(z)
        node._on_cmd_vel(m)

    zero = b'L0 R0\n'
    with patch('serial_bridge.subprocess.run'), patch('serial_bridge._auto_detect_port',
                                                       return_value='mock'), \
            patch('serial.Serial', side_effect=fake_port):
        node = SerialBridge()
        try:
            wait_for(lambda: node._connected)
            start = time.monotonic()
            for i in range(5):
                time.sleep(max(0, start + .05 * i - time.monotonic()))
                send(.3 if i < 4 else 0)
            wait_for(lambda: len(writes) >= 5)
            assert [w[1] for w in writes] == [b'L300 R300\n'] * 4 + [zero], writes
            assert writes[4][0] - start < .30
            print(f'Stop frame at {(writes[4][0] - start)*1000:.1f} ms with no echo')
            for v, w, expected in [(0, 1, b'L-150 R150\n'), (0, -1, b'L150 R-150\n'),
                                   (0, 0, zero), (.10, .6, zero), (float("nan"), 0, zero),
                                   (.01, 0, zero), (-1, 0, b'L-500 R-500\n')]:
                count = len(writes)
                send(v, w)
                wait_for(lambda: len(writes) > count)
                assert writes[-1][1] == expected
            wait_for(lambda: writes[-1][1] == zero)
            assert .16 < writes[-1][0] - writes[-2][0] < .4
            started.clear()
            pause.set()
            send(.2)
            assert started.wait(.5)
            send(.1)
            send(.05)
            send(0)
            pause.clear()
            wait_for(lambda: writes[-2][1] == b'L200 R200\n' and writes[-1][1] == zero)
            # Force a read failure and ensure offline commands aren't replayed.
            def unplug(_):
                raise serial.SerialException("simulated disconnect")
            opened[0].read = unplug
            wait_for(lambda: not node._connected)
            send(.45)
            wait_for(lambda: node._connected, 4)
            send(.15)
            wait_for(lambda: writes[-1][1] == b'L150 R150\n')
            assert b'L450 R450\n' not in [w[1] for w in writes]
        finally:
            pause.clear()
            node.close()
            node.destroy_node()
        assert writes[-1][1] == zero
        assert not any(dev.is_open for dev in opened)
        assert len(opened) == 2


if __name__ == '__main__':
    check_firmware_format()
    assert encode_wheels(0, 0, 'binary') == bytes.fromhex('aa55 0000 0000 00')
    rclpy.init()
    try:
        check_bridge()
    finally:
        rclpy.shutdown()
    print("Serial mapping, no echo, timeout, disconnect and shutdown passed")
