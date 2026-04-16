import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Bool


class PS4TeleopBridge(Node):
    """
    Sub:  /joy (sensor_msgs/Joy)  <-- joy_node
    Pub:  /cmd_vel (geometry_msgs/Twist)      --> lss_driver.py
          /conveyor_cmd (std_msgs/Float32)   --> lss_driver.py
          /dump_cmd (std_msgs/Bool)          --> lss_driver.py

    Convenciones:
      - linear.x y angular.z quedan normalizados por escalas (max_v, max_w).
      - conveyor_cmd se publica en [-1, 1]
      - dump_cmd es bool (True abrir, False cerrar)
    """

    def __init__(self):
        super().__init__("ps4_teleop_bridge")

        # ===== Parámetros de ejes/botones (ajustables) =====
        # Movimiento
        self.declare_parameter("axis_linear", 1)     # LS vertical (típico: 1)
        self.declare_parameter("axis_angular", 3)    # RS horizontal (típico: 3)
        self.declare_parameter("invert_linear", True)   # en muchos mandos "arriba" da -1
        self.declare_parameter("invert_angular", False)

        self.declare_parameter("max_v", 1.0)   # escala para Twist.linear.x (tu driver clamp a [-1,1])
        self.declare_parameter("max_w", 1.0)   # escala para Twist.angular.z

        self.declare_parameter("deadzone", 0.05)

        # Banda (conveyor)
        self.declare_parameter("btn_conveyor_fwd", 5)   # R1 (típico: 5)
        self.declare_parameter("btn_conveyor_rev", 4)   # L1 (típico: 4)
        self.declare_parameter("conveyor_speed", 1.0)   # valor a publicar cuando se presiona (0..1)

        # Compuerta (dump)
        self.declare_parameter("btn_dump_open", 0)      # X (típico: 0)
        self.declare_parameter("btn_dump_close", 1)     # O (típico: 1)

        # “Enable” (hombre muerto) opcional
        self.declare_parameter("require_enable", False)
        self.declare_parameter("btn_enable", 7)         # Options (típico: 7)

        # ===== Cache parámetros =====
        self.axis_linear = int(self.get_parameter("axis_linear").value)
        self.axis_angular = int(self.get_parameter("axis_angular").value)
        self.invert_linear = bool(self.get_parameter("invert_linear").value)
        self.invert_angular = bool(self.get_parameter("invert_angular").value)
        self.max_v = float(self.get_parameter("max_v").value)
        self.max_w = float(self.get_parameter("max_w").value)
        self.deadzone = float(self.get_parameter("deadzone").value)

        self.btn_conveyor_fwd = int(self.get_parameter("btn_conveyor_fwd").value)
        self.btn_conveyor_rev = int(self.get_parameter("btn_conveyor_rev").value)
        self.conveyor_speed = float(self.get_parameter("conveyor_speed").value)

        self.btn_dump_open = int(self.get_parameter("btn_dump_open").value)
        self.btn_dump_close = int(self.get_parameter("btn_dump_close").value)

        self.require_enable = bool(self.get_parameter("require_enable").value)
        self.btn_enable = int(self.get_parameter("btn_enable").value)

        # ===== Publishers =====
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_conveyor = self.create_publisher(Float32, "/conveyor_cmd", 10)
        self.pub_dump = self.create_publisher(Bool, "/dump_cmd", 10)

        # ===== Subscriber =====
        self.sub_joy = self.create_subscription(Joy, "/joy", self.joy_cb, 10)

        # Estado de compuerta (para evitar spamear si quieres)
        self.dump_is_open = False

        self.get_logger().info("PS4 teleop bridge listo: /joy -> /cmd_vel, /conveyor_cmd, /dump_cmd")

    def _deadzone(self, x: float) -> float:
        return 0.0 if abs(x) < self.deadzone else x

    def _get_axis(self, axes, idx, default=0.0) -> float:
        if axes is None or idx < 0 or idx >= len(axes):
            return default
        return float(axes[idx])

    def _get_btn(self, buttons, idx) -> int:
        if buttons is None or idx < 0 or idx >= len(buttons):
            return 0
        return int(buttons[idx])

    def joy_cb(self, msg: Joy):
        # Enable (opcional)
        if self.require_enable and self._get_btn(msg.buttons, self.btn_enable) == 0:
            # si no está habilitado, publica stop
            self.pub_cmd_vel.publish(Twist())
            self.pub_conveyor.publish(Float32(data=0.0))
            return

        # ===== cmd_vel =====
        lin = self._get_axis(msg.axes, self.axis_linear, 0.0)
        ang = self._get_axis(msg.axes, self.axis_angular, 0.0)

        if self.invert_linear:
            lin *= -1.0
        if self.invert_angular:
            ang *= -1.0

        lin = self._deadzone(lin) * self.max_v
        ang = self._deadzone(ang) * self.max_w

        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub_cmd_vel.publish(t)

        # ===== conveyor_cmd =====
        fwd = self._get_btn(msg.buttons, self.btn_conveyor_fwd)
        rev = self._get_btn(msg.buttons, self.btn_conveyor_rev)

        conv = 0.0
        if fwd and not rev:
            conv = abs(self.conveyor_speed)
        elif rev and not fwd:
            conv = -abs(self.conveyor_speed)

        self.pub_conveyor.publish(Float32(data=float(conv)))

        # ===== dump_cmd =====
        open_pressed = self._get_btn(msg.buttons, self.btn_dump_open) == 1
        close_pressed = self._get_btn(msg.buttons, self.btn_dump_close) == 1

        # Prioridad: close si ambos
        if close_pressed:
            if self.dump_is_open:
                self.pub_dump.publish(Bool(data=False))
                self.dump_is_open = False
        elif open_pressed:
            if not self.dump_is_open:
                self.pub_dump.publish(Bool(data=True))
                self.dump_is_open = True


def main():
    rclpy.init()
    node = PS4TeleopBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
