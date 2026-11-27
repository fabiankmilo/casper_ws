#!/usr/bin/env python3
"""
CASPER - Diagnóstico del lidar: qué partes del robot ve el RPLIDAR S2.

Lee el escaneo SIN filtrar (/scan), junta los puntos cercanos al lidar (que en un
espacio despejado solo pueden ser la propia estructura del robot) y propone los
límites del LaserScanBoxFilter en base_link.

Uso:
  1. Pon el robot en un espacio despejado: nada a menos de 'radius' (0.7 m) del lidar.
  2. Lanza solo el driver del lidar (no hace falta lo demás).
  3. python3 diagnostico_scan.py --ros-args -p lidar_x:=0.0 -p lidar_y:=0.0
     (lidar_x / lidar_y / lidar_yaw = los mismos valores de la TF base_link -> laser)
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class DiagnosticoScan(Node):
    def __init__(self):
        super().__init__('diagnostico_scan')
        defaults = {'topic': '/scan', 'radius': 0.7, 'scans': 30, 'margin': 0.03,
                    'lidar_x': 0.0, 'lidar_y': 0.0, 'lidar_yaw': 0.0}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.radius = float(g('radius'))
        self.scans = int(g('scans'))
        self.margin = float(g('margin'))
        self.lx, self.ly, self.lyaw = float(g('lidar_x')), float(g('lidar_y')), float(g('lidar_yaw'))

        self.n = 0
        self.t0 = None
        self.info = None
        self.sectores = {}   # sector de 5 grados -> (rango mínimo, ángulo)
        self.puntos = []     # puntos cercanos en base_link
        self.create_subscription(LaserScan, g('topic'), self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'Leyendo {self.scans} escaneos de {g("topic")}...')

    def cb(self, msg):
        if self.n >= self.scans:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        self.info = msg
        validos = 0
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min:
                continue
            validos += 1
            if r > self.radius:
                continue
            a = msg.angle_min + i * msg.angle_increment
            sector = int(math.floor(math.degrees(a) / 5.0))
            if sector not in self.sectores or r < self.sectores[sector][0]:
                self.sectores[sector] = (r, a)
            ab = a + self.lyaw
            self.puntos.append((self.lx + r * math.cos(ab), self.ly + r * math.sin(ab)))
        self.validos = validos
        self.n += 1
        self.t_fin = now

    def reporte(self):
        m = self.info
        if m is None:
            print('No llegaron escaneos. ¿Está corriendo el driver del lidar? ¿Tópico correcto?')
            return
        hz = (self.n - 1) / (self.t_fin - self.t0) if self.n > 1 and self.t_fin > self.t0 else 0.0
        print('\n=== ESCANEO ===')
        print(f'frame: {m.header.frame_id} | puntos/vuelta: {len(m.ranges)} | válidos: {self.validos} '
              f'| ~{hz:.1f} Hz')
        print(f'ángulos: {math.degrees(m.angle_min):.1f} a {math.degrees(m.angle_max):.1f} grados '
              f'| rango del sensor: {m.range_min:.2f} - {m.range_max:.1f} m')

        if not self.puntos:
            print(f'\nNo hay puntos a menos de {self.radius} m: el lidar no ve partes del robot.')
            print('El filtro de caja no es necesario (o el robot no está en el área de visión).')
            return

        print(f'\n=== OBJETOS A MENOS DE {self.radius} m (sectores de 5 grados, marco del lidar) ===')
        print(' ángulo      dist.    x_base   y_base')
        for s in sorted(self.sectores):
            r, a = self.sectores[s]
            ab = a + self.lyaw
            xb, yb = self.lx + r * math.cos(ab), self.ly + r * math.sin(ab)
            print(f'{5 * s:+5d}°..{5 * s + 5:+4d}°  {r:5.3f} m  {xb:+6.3f}  {yb:+6.3f}')

        xs = [p[0] for p in self.puntos]
        ys = [p[1] for p in self.puntos]
        mg = self.margin
        print(f'\n=== CAJA PROPUESTA para filter_v2.yaml (margen {mg * 100:.0f} cm) ===')
        print(f'        max_x: {max(xs) + mg:.2f}')
        print(f'        min_x: {min(xs) - mg:.2f}')
        print(f'        max_y: {max(ys) + mg:.2f}')
        print(f'        min_y: {min(ys) - mg:.2f}')
        print('\nRevisa la tabla: si algún sector corresponde a un objeto ajeno al robot '
              '(pared, mueble), aléjalo y repite, o la caja saldrá demasiado grande.')


def main():
    rclpy.init()
    node = DiagnosticoScan()
    try:
        while rclpy.ok() and node.n < node.scans:
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass
    node.reporte()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
