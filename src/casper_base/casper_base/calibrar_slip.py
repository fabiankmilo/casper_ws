#!/usr/bin/env python3
"""
CASPER - Calibración del slip_factor (skid-steer).

Compara la velocidad de giro que calcula la odometría de ruedas (/odom) con la
que mide el giroscopio (/imu/data) mientras el robot gira sobre su eje.

    slip_factor_nuevo = slip_factor_actual * (w_odom / w_imu)

Uso:
  1. Lanza el driver, la IMU y el teleop.
  2. python3 calibrar_slip.py --ros-args -p slip_actual:=1.0
  3. Gira con 'j' (o 'l') a velocidad estable. Solo se usan muestras con
     |w_imu| > min_w, así que arranques y frenadas se descartan solos.
  4. Ctrl+C para ver el resultado final.
"""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class CalibrarSlip(Node):
    def __init__(self):
        super().__init__('calibrar_slip')
        self.declare_parameter('slip_actual', 1.0)
        self.declare_parameter('min_w', 0.2)   # rad/s
        self.slip_actual = float(self.get_parameter('slip_actual').value)
        self.min_w = float(self.get_parameter('min_w').value)

        self.w_imu = None
        self.sum = {+1: [0.0, 0.0, 0], -1: [0.0, 0.0, 0]}  # por sentido: [sum_odom, sum_imu, n]
        self.create_subscription(Imu, 'imu/data', self.imu_cb, 50)
        self.create_subscription(Odometry, 'odom', self.odom_cb, 10)
        self.create_timer(2.0, self.reportar)
        self.get_logger().info(
            f'slip_factor actual = {self.slip_actual}. Gira con j / l a velocidad estable.')

    def imu_cb(self, msg):
        # Filtro simple: suaviza el ruido del giroscopio a ~20 Hz
        w = msg.angular_velocity.z
        self.w_imu = w if self.w_imu is None else 0.9 * self.w_imu + 0.1 * w

    def odom_cb(self, msg):
        if self.w_imu is None or abs(self.w_imu) < self.min_w:
            return
        w_odom = msg.twist.twist.angular.z
        if w_odom * self.w_imu <= 0:   # signos opuestos: muestra inválida
            return
        s = self.sum[1 if self.w_imu > 0 else -1]
        s[0] += abs(w_odom)
        s[1] += abs(self.w_imu)
        s[2] += 1

    def factor(self, sentido=None):
        keys = [sentido] if sentido else [1, -1]
        so = sum(self.sum[k][0] for k in keys)
        si = sum(self.sum[k][1] for k in keys)
        n = sum(self.sum[k][2] for k in keys)
        if n < 20 or si == 0:
            return None, n
        return self.slip_actual * so / si, n

    def reportar(self, final=False):
        texto = self._texto(final)
        if final:
            print(f'[calibrar_slip] {texto}')   # tras Ctrl+C el logger de ROS ya está cerrado
        else:
            self.get_logger().info(texto)

    def _texto(self, final):
        partes = []
        for sentido, nombre in ((1, 'izq (j)'), (-1, 'der (l)')):
            f, n = self.factor(sentido)
            partes.append(f'{nombre}: ' + (f'{f:.3f} ({n} muestras)' if f else f'{n} muestras'))
        f, n = self.factor()
        total = f'{f:.3f}' if f else 'faltan muestras'
        return ('RESULTADO FINAL | ' if final else '') + ' | '.join(partes) + f' | slip_factor = {total}'


def main():
    rclpy.init()
    node = CalibrarSlip()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.reportar(final=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
