import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import lgpio

class MotorNode(Node):

    def __init__(self):
        super().__init__('motor_node')

        # --- GPIO setup ---
        self.h = lgpio.gpiochip_open(0)

        self.IN1 = 17
        self.IN2 = 27
        self.ENA = 18

        self.IN3 = 20
        self.IN4 = 21
        self.ENB = 12

        for pin in [self.IN1, self.IN2, self.ENA,
                    self.IN3, self.IN4, self.ENB]:
            lgpio.gpio_claim_output(self.h, pin)

        # Suscripción a cmd_vel
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10)

        self.get_logger().info("Nodo Motor Acuatico Iniciado")

    def cmd_callback(self, msg):

        v = msg.linear.x
        w = msg.angular.z

        # Parámetros del robot
        L = 0.4  # distancia entre motores (ajustar)

        # Cinemática diferencial
        v_left = v - (L/2.0) * w
        v_right = v + (L/2.0) * w

        # Escalar a PWM
        max_pwm = 100
        v_left = max(min(v_left * 100, max_pwm), -max_pwm)
        v_right = max(min(v_right * 100, max_pwm), -max_pwm)

        self.motorA(int(v_left))
        self.motorB(int(v_right))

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


def main(args=None):
    rclpy.init(args=args)
    node = MotorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
