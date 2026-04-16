import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
import lgpio


class PSControlNode(Node):

    def __init__(self):
        super().__init__('ps_control_node')

        # -------------------------
        # GPIO SETUP
        # -------------------------
        self.h = lgpio.gpiochip_open(0)

        # Motor A
        self.IN1 = 17
        self.IN2 = 27
        self.ENA = 18

        # Motor B
        self.IN3 = 20
        self.IN4 = 21
        self.ENB = 12

        for pin in [self.IN1, self.IN2, self.ENA,
                    self.IN3, self.IN4, self.ENB]:
            lgpio.gpio_claim_output(self.h, pin)

        # Suscripción al joystick
        self.subscription = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10)

        self.get_logger().info("🎮 Control PlayStation listo")

    # ---------------------------------------------------
    # CALLBACK DEL JOYSTICK
    # ---------------------------------------------------
    def joy_callback(self, msg):

        # ---------------------------------
        # BOTÓN X = PARO DE EMERGENCIA
        # ---------------------------------
        if msg.buttons[0] == 1:  # Botón X
            self.stop()
            self.get_logger().info("🛑 STOP")
            return

        # ---------------------------------
        # LECTURA DE EJES
        # ---------------------------------
        forward = msg.axes[1]    # Stick vertical
        turn = msg.axes[0]       # Stick horizontal
        r2 = msg.axes[5]         # Gatillo R2

        # ---------------------------------
        # DEADZONE
        # ---------------------------------
        if abs(forward) < 0.1:
            forward = 0.0

        if abs(turn) < 0.1:
            turn = 0.0

        # ---------------------------------
        # CONVERTIR R2 A RANGO 0-1
        # (normalmente R2 va de 1 a -1)
        # ---------------------------------
        power = (1 - r2) / 2

        max_pwm = 100 * power

        # ---------------------------------
        # CINEMÁTICA DIFERENCIAL
        # ---------------------------------
        left = forward - turn
        right = forward + turn

        # Normalizar si excede 1
        max_val = max(abs(left), abs(right))
        if max_val > 1:
            left /= max_val
            right /= max_val

        left_pwm = left * max_pwm
        right_pwm = right * max_pwm

        # ---------------------------------
        # ENVIAR A MOTORES
        # ---------------------------------
        self.motorA(int(left_pwm))
        self.motorB(int(right_pwm))

    # ---------------------------------------------------
    # MOTOR A
    # ---------------------------------------------------
    def motorA(self, speed):

        if speed > 0:
            lgpio.gpio_write(self.h, self.IN1, 1)
            lgpio.gpio_write(self.h, self.IN2, 0)
        elif speed < 0:
            lgpio.gpio_write(self.h, self.IN1, 0)
            lgpio.gpio_write(self.h, self.IN2, 1)
        else:
            lgpio.gpio_write(self.h, self.IN1, 0)
            lgpio.gpio_write(self.h, self.IN2, 0)

        lgpio.tx_pwm(self.h, self.ENA, 1000, abs(speed))

    # ---------------------------------------------------
    # MOTOR B
    # ---------------------------------------------------
    def motorB(self, speed):

        if speed > 0:
            lgpio.gpio_write(self.h, self.IN3, 1)
            lgpio.gpio_write(self.h, self.IN4, 0)
        elif speed < 0:
            lgpio.gpio_write(self.h, self.IN3, 0)
            lgpio.gpio_write(self.h, self.IN4, 1)
        else:
            lgpio.gpio_write(self.h, self.IN3, 0)
            lgpio.gpio_write(self.h, self.IN4, 0)

        lgpio.tx_pwm(self.h, self.ENB, 1000, abs(speed))

    # ---------------------------------------------------
    # STOP
    # ---------------------------------------------------
    def stop(self):
        self.motorA(0)
        self.motorB(0)


def main(args=None):
    rclpy.init(args=args)
    node = PSControlNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Cerrando nodo")

    node.stop()
    lgpio.gpiochip_close(node.h)
    node.destroy_node()
    rclpy.shutdown()
