"""Serial BNO080 receiver for ROS 2 Humble. Run with --help for port selection."""
import argparse
import math
import struct
import time
import zlib

FRAME = struct.Struct("<4sIQ10f3B4I")
MAGIC = b"BNO1"


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buffer.extend(data)
        while len(self.buffer) >= FRAME.size:
            start = self.buffer.find(MAGIC)
            if start < 0:
                del self.buffer[:-3]
                break
            del self.buffer[:start]
            if len(self.buffer) < FRAME.size:
                break
            packet = FRAME.unpack_from(self.buffer)
            if zlib.crc32(self.buffer[:FRAME.size-4]) != packet[-1]:
                self.errors += 1
                del self.buffer[:1]
                continue
            del self.buffer[:FRAME.size]
            values = packet[3:13]
            if (not all(map(math.isfinite, values))
                    or abs(sum(v*v for v in values[:4])-1) > 0.001
                    or max(packet[13:16]) > 3):
                self.errors += 1
                continue
            yield packet


def angles(x, y, z, w):
    return tuple(map(math.degrees, (
        math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
        math.asin(max(-1, min(1, 2*(w*y-z*x)))),
        math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))))


def main():
    import serial
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Jetson USB-UART path, preferably /dev/serial/by-id/...")
    parser.add_argument("--frame", default="imu_link")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("bno080_bridge")
    publisher = node.create_publisher(Imu, "imu/data", qos_profile_sensor_data)
    try:
        while rclpy.ok():
            try:
                with serial.Serial(args.port, 460800, timeout=0.05) as port:
                    decoder = Decoder()
                    start = last_rx = time.monotonic()
                    previous = None
                    count = gaps = 0
                    while rclpy.ok():
                        for p in decoder.feed(port.read(port.in_waiting or 1)):
                            seq, tick = p[1:3]
                            if previous is not None:
                                prev_seq, prev_tick = previous
                                if tick <= prev_tick and seq >= prev_seq and seq != 0:
                                    continue
                                if tick > prev_tick:
                                    delta = (seq-prev_seq) & 0xffffffff
                                    if delta == 0:
                                        continue
                                    gaps += delta-1
                            previous = seq, tick
                            msg = Imu()
                            msg.header.stamp = node.get_clock().now().to_msg()
                            msg.header.frame_id = args.frame
                            q = msg.orientation
                            q.x, q.y, q.z, q.w = p[3:7]
                            g, a = msg.angular_velocity, msg.linear_acceleration
                            g.x, g.y, g.z = p[7:10]
                            a.x, a.y, a.z = p[10:13]
                            publisher.publish(msg)
                            last_rx = time.monotonic()
                            count += 1
                            if last_rx-start >= 1:
                                rpy = tuple(round(v, 2) for v in angles(*p[3:7]))
                                node.get_logger().info(
                                    f"{count/(last_rx-start):.1f} Hz seq={seq} us={tick} "
                                    f"rpy_deg={rpy} accuracy(q,g,a)={p[13:16]} "
                                    f"missing,invalid,dropped={p[16:19]} "
                                    f"serial_gaps={gaps} bad_frames={decoder.errors}")
                                start, count = last_rx, 0
                        if time.monotonic()-last_rx > 2:
                            node.get_logger().warning("No valid IMU frames for 2 seconds")
                            last_rx = time.monotonic()
            except serial.SerialException as exc:
                node.get_logger().warning(str(exc))
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
