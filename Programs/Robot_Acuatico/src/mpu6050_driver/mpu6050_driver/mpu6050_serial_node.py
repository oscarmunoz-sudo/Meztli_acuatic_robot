import math
import serial

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


def euler_to_quaternion(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return qx, qy, qz, qw


class Mpu6050SerialNode(Node):
    def __init__(self):
        super().__init__("mpu6050_serial_node")

        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("topic", "/imu/data")

        port = self.get_parameter("port").value
        baud = int(self.get_parameter("baud").value)
        self.frame_id = self.get_parameter("frame_id").value
        topic = self.get_parameter("topic").value

        self.pub = self.create_publisher(Imu, topic, 10)

        self.ser = serial.Serial(
            port,
            baud,
            timeout=0.2,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        self.ser.reset_input_buffer()

        self.timer = self.create_timer(0.01, self.tick)  # 100 Hz polling
        self.get_logger().info(f"Leyendo CSV IMU desde {port} @ {baud} -> {topic}")

    def tick(self):
        while self.ser.in_waiting:
            line = self.ser.readline().decode("utf-8", errors="ignore").strip()
            if not line or not line.startswith("IMU,"):
                continue

            parts = line.split(",")
            # IMU,ms,roll,pitch,yaw,ax,ay,az,gx,gy,gz  => 11 campos
            if len(parts) != 11:
                continue

            try:
                roll = float(parts[2])
                pitch = float(parts[3])
                yaw = float(parts[4])
                ax = float(parts[5])
                ay = float(parts[6])
                az = float(parts[7])
                gx = float(parts[8])
                gy = float(parts[9])
                gz = float(parts[10])
            except ValueError:
                continue

            qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)

            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id

            msg.orientation.x = qx
            msg.orientation.y = qy
            msg.orientation.z = qz
            msg.orientation.w = qw

            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz

            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az

            # Covarianzas desconocidas
            msg.orientation_covariance[0] = -1.0
            msg.angular_velocity_covariance[0] = -1.0
            msg.linear_acceleration_covariance[0] = -1.0

            self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Mpu6050SerialNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
