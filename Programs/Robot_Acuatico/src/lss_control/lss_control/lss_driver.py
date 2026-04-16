import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Bool

from . import lss
from . import lss_const as lssc


class LSSRobotDriver(Node):

    def __init__(self):
        super().__init__('lss_robot_driver')

        # ===== PARAMS =====
        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baud', int(lssc.LSS_DefaultBaud))
        self.declare_parameter('max_rpm', 61)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.max_rpm = self.get_parameter('max_rpm').value

        # ===== LSS INIT =====
        lss.initBus(self.port, self.baud)

        # ===== SERVOS =====
        self.left = lss.LSS(1)
        self.right = lss.LSS(2)
        self.conveyor = lss.LSS(3)
        self.dump = lss.LSS(4)

        # Activar torque
        self.left.hold()
        self.right.hold()
        self.conveyor.hold()
        self.dump.hold()

        # Posición inicial compuerta
        self.dump.move(0)

        # ===== SUBSCRIBERS =====
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.create_subscription(Float32, '/conveyor_cmd', self.conveyor_cb, 10)
        self.create_subscription(Bool, '/dump_cmd', self.dump_cb, 10)

        self.get_logger().info("Robot acuático listo 🚀")

    # ===== UTIL =====
    def clamp(self, val, vmin, vmax):
        return max(vmin, min(vmax, val))

    # ===== MOVIMIENTO =====
    def cmd_vel_cb(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z

        left = v - w
        right = v + w

        left = self.clamp(left, -1.0, 1.0)
        right = self.clamp(right, -1.0, 1.0)

        left_rpm = -int(left * self.max_rpm)
        right_rpm = int(right * self.max_rpm)

        # Ajusta signo si gira al revés
        self.left.wheelRPM(left_rpm)
        self.right.wheelRPM(right_rpm)

        self.get_logger().info(f"Drive L:{left_rpm} R:{right_rpm}")

    # ===== BANDA =====
    def conveyor_cb(self, msg: Float32):
        speed = self.clamp(msg.data, -1.0, 1.0)
        rpm = int(speed * self.max_rpm)

        self.conveyor.wheelRPM(rpm)

        self.get_logger().info(f"Conveyor: {rpm}")

    # ===== COMPUERTA =====
    def dump_cb(self, msg: Bool):
        if msg.data:
            # abrir
            self.dump.move(1100)  # 110°
            self.get_logger().info("Dump: OPEN")
        else:
            # cerrar
            self.dump.move(0)
            self.get_logger().info("Dump: CLOSE")


def main():
    rclpy.init()
    node = LSSRobotDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
