#!/usr/bin/env python3
"""
CASPER - Nodo IMU para OAK-D Pro (solo IMU, sin flujos de cámara).

Publica sensor_msgs/Imu en /imu/data con:
  - velocidad angular (rad/s) con el bias del giroscopio restado,
  - aceleración lineal (m/s^2, incluye gravedad),
  - SIN orientación (orientation_covariance[0] = -1).

La OAK-D Pro puede traer una BMI270 o una BNO086. Con sensor_mode='auto' se usan
los sensores calibrados de la BNO086 (GYROSCOPE_CALIBRATED + ACCELEROMETER) y los
raw de la BMI270, que no ofrece calibrados.

Al arrancar calibra el bias del giroscopio: EL ROBOT DEBE ESTAR QUIETO unos segundos.

Ejes: el parámetro 'axes' reordena los ejes del sensor para que el mensaje salga
alineado con base_link (x adelante, y izquierda, z arriba). Ejemplo: si el eje +z de
base_link corresponde al eje -y del sensor: axes:="['+x','+z','-y']".
Con el robot quieto y plano, el log de calibración debe mostrar ~+9.8 en z.

Requisitos (en la Raspberry):
  python3 -m pip install "depthai>=2.24,<3"     # API 2.x (la 3.x cambió la API)
  echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | \
      sudo tee /etc/udev/rules.d/80-movidius.rules
  sudo udevadm control --reload-rules && sudo udevadm trigger
"""
import math
import sys
import threading
import time

import depthai as dai
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Time as TimeMsg

AXIS_INDEX = {'x': 0, 'y': 1, 'z': 2}


def parse_axes(spec):
    """['+x','-z','+y'] -> [(1,0), (-1,2), (1,1)]"""
    if len(spec) != 3:
        raise ValueError('axes debe tener 3 elementos, p. ej. ["+x","+y","+z"]')
    out = []
    for s in spec:
        s = s.strip().lower()
        sign = -1.0 if s.startswith('-') else 1.0
        axis = s.lstrip('+-')
        if axis not in AXIS_INDEX:
            raise ValueError(f'Eje inválido en axes: {s}')
        out.append((sign, AXIS_INDEX[axis]))
    if sorted(i for _, i in out) != [0, 1, 2]:
        raise ValueError('axes debe usar x, y y z exactamente una vez cada uno')
    # Debe ser una rotación (determinante +1), no una reflexión.
    perm = [i for _, i in out]
    inversiones = sum(1 for i in range(3) for j in range(i + 1, 3) if perm[i] > perm[j])
    det = (-1.0) ** inversiones * out[0][0] * out[1][0] * out[2][0]
    if det < 0:
        raise ValueError(f'axes={spec} es un sistema reflejado (mano izquierda). '
                         'Invierte el signo de uno de los otros dos ejes.')
    return out


def remap(vec, axes):
    return [sign * vec[idx] for sign, idx in axes]


class CasperImuNode(Node):

    def __init__(self):
        super().__init__('casper_imu')
        defaults = {
            'frame_id': 'imu_link',
            'topic': 'imu/data',
            'rate_hz': 200,                 # la BMI270 redondea a su frecuencia soportada más cercana
            'axes': ['+x', '+y', '+z'],
            'calib_seconds': 3.0,
            'calib_max_gyro_std': 0.02,     # rad/s; por encima, el robot se estaba moviendo
            'calib_attempts': 3,
            'gyro_var_min': 1e-4,           # (rad/s)^2, piso de covarianza
            'accel_var_min': 1e-2,          # (m/s^2)^2
            'device_id': '',                # MXID opcional si hay más de una OAK
            'sensor_mode': 'auto',          # auto | raw | calibrated (calibrated solo en BNO086)
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.frame_id = g('frame_id')
        self.rate_hz = int(g('rate_hz'))
        self.axes = parse_axes(list(g('axes')))
        self.calib_seconds = float(g('calib_seconds'))
        self.calib_max_std = float(g('calib_max_gyro_std'))
        self.calib_attempts = int(g('calib_attempts'))
        self.gyro_var_min = float(g('gyro_var_min'))
        self.accel_var_min = float(g('accel_var_min'))
        self.device_id = g('device_id')
        self.sensor_mode = str(g('sensor_mode')).lower()
        if self.sensor_mode not in ('auto', 'raw', 'calibrated'):
            raise ValueError('sensor_mode debe ser auto, raw o calibrated')

        self.pub = self.create_publisher(Imu, g('topic'), 50)

        self.gyro_bias = [0.0, 0.0, 0.0]
        self.gyro_var = [self.gyro_var_min] * 3
        self.accel_var = [self.accel_var_min] * 3
        self.calibrated = False
        self._calib = []
        self._calib_start = None
        self._calib_try = 0
        self.last_stamp_ns = 0
        self.fatal_error = None
        self._stop = threading.Event()

        # Offset entre el reloj del host usado por depthai (steady clock) y el reloj ROS.
        self.clock_offset_ns = (self.get_clock().now().nanoseconds
                                - int(dai.Clock.now().total_seconds() * 1e9))

        self.device = None
        self._thread = threading.Thread(target=self._run_device, daemon=True)
        self._thread.start()

    # ---------------- DepthAI ----------------
    def _crear_pipeline(self, calibrados):
        if calibrados:
            sensores = [dai.IMUSensor.ACCELEROMETER, dai.IMUSensor.GYROSCOPE_CALIBRATED]
        else:
            sensores = [dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW]
        pipeline = dai.Pipeline()
        imu = pipeline.create(dai.node.IMU)
        xout = pipeline.create(dai.node.XLinkOut)
        xout.setStreamName('imu')
        imu.enableIMUSensor(sensores, self.rate_hz)
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)
        imu.out.link(xout.input)
        return pipeline

    def _run_device(self):
        try:
            # Se abre el dispositivo primero para saber qué IMU trae y elegir los sensores.
            if self.device_id:
                self.device = dai.Device(dai.DeviceInfo(self.device_id))
            else:
                self.device = dai.Device()
            try:
                imu_model = str(self.device.getConnectedIMU())
            except Exception:
                imu_model = 'desconocida'
            es_bno = 'BNO' in imu_model.upper()
            if self.sensor_mode == 'calibrated' and not es_bno:
                self.get_logger().warning(
                    f'La IMU {imu_model} no ofrece sensores calibrados; uso raw.')
            calibrados = es_bno and self.sensor_mode in ('auto', 'calibrated')
            self.device.startPipeline(self._crear_pipeline(calibrados))
            self.get_logger().info(
                f'OAK conectada | IMU: {imu_model} | '
                f'sensores: {"calibrados" if calibrados else "raw"} | '
                f'USB: {self.device.getUsbSpeed().name} | {self.rate_hz} Hz solicitados')
            self.get_logger().info(
                f'Calibrando bias del giroscopio {self.calib_seconds:.1f} s: NO MOVER EL ROBOT.')

            q = self.device.getOutputQueue('imu', maxSize=50, blocking=False)
            while not self._stop.is_set():
                msgs = q.tryGetAll()
                if not msgs:
                    time.sleep(0.002)
                    continue
                for imu_data in msgs:
                    for pkt in imu_data.packets:
                        gy, ac = pkt.gyroscope, pkt.acceleroMeter
                        ts_ns = int(gy.getTimestamp().total_seconds() * 1e9)
                        self.procesar_muestra((gy.x, gy.y, gy.z), (ac.x, ac.y, ac.z), ts_ns)
                if self.fatal_error:
                    break
        except Exception as e:  # desconexión USB, falta de permisos, etc.
            self.fatal_error = f'Fallo en la OAK-D: {e}'
        finally:
            if self.device is not None:
                self.device.close()
            if self.fatal_error and not self._stop.is_set():
                self.get_logger().error(self.fatal_error)
                try:
                    rclpy.shutdown()
                except Exception:
                    pass

    # ---------------- Procesamiento ----------------
    def procesar_muestra(self, gyro_raw, accel_raw, ts_host_ns):
        gyro = remap(gyro_raw, self.axes)
        accel = remap(accel_raw, self.axes)
        if not self.calibrated:
            self._acumular_calibracion(gyro, accel, ts_host_ns)
            return
        self._publicar(gyro, accel, ts_host_ns)

    def _acumular_calibracion(self, gyro, accel, ts_ns):
        if self._calib_start is None:
            self._calib_start = ts_ns
        self._calib.append((gyro, accel))
        if (ts_ns - self._calib_start) * 1e-9 < self.calib_seconds:
            return

        n = len(self._calib)
        mean_g = [sum(s[0][i] for s in self._calib) / n for i in range(3)]
        mean_a = [sum(s[1][i] for s in self._calib) / n for i in range(3)]
        var_g = [sum((s[0][i] - mean_g[i]) ** 2 for s in self._calib) / max(n - 1, 1) for i in range(3)]
        var_a = [sum((s[1][i] - mean_a[i]) ** 2 for s in self._calib) / max(n - 1, 1) for i in range(3)]
        max_std = math.sqrt(max(var_g))
        self._calib_try += 1

        if max_std > self.calib_max_std and self._calib_try < self.calib_attempts:
            self.get_logger().warning(
                f'Calibración {self._calib_try}: el robot parece moverse '
                f'(std giro {max_std:.4f} rad/s). Reintentando...')
            self._calib, self._calib_start = [], None
            return
        if max_std > self.calib_max_std:
            self.get_logger().warning('Calibrando con el robot en movimiento: el bias puede ser malo.')

        self.gyro_bias = mean_g
        self.gyro_var = [max(v, self.gyro_var_min) for v in var_g]
        self.accel_var = [max(v, self.accel_var_min) for v in var_a]
        self.calibrated = True

        g_norm = math.sqrt(sum(a * a for a in mean_a))
        eje = max(range(3), key=lambda i: abs(mean_a[i]))
        signo = '+' if mean_a[eje] > 0 else '-'
        self.get_logger().info(
            f'Calibrado con {n} muestras ({n / self.calib_seconds:.0f} Hz efectivos) | '
            f'bias giro [rad/s]=({mean_g[0]:+.5f}, {mean_g[1]:+.5f}, {mean_g[2]:+.5f}) | '
            f'accel media=({mean_a[0]:+.2f}, {mean_a[1]:+.2f}, {mean_a[2]:+.2f}) |g|={g_norm:.2f}')
        if not (eje == 2 and signo == '+'):
            self.get_logger().warning(
                f'La gravedad aparece en {signo}{"xyz"[eje]}, no en +z. Ajusta el parámetro '
                f'"axes" para que el mensaje quede alineado con base_link.')
        self.get_logger().info(f'Publicando IMU en {self.pub.topic_name} (frame {self.frame_id}).')

    def _publicar(self, gyro, accel, ts_host_ns):
        stamp_ns = self.clock_offset_ns + ts_host_ns
        if stamp_ns <= self.last_stamp_ns:   # nunca publicar tiempos repetidos o hacia atrás
            return
        self.last_stamp_ns = stamp_ns

        msg = Imu()
        msg.header.stamp = TimeMsg(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
        msg.header.frame_id = self.frame_id
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = gyro[0] - self.gyro_bias[0]
        msg.angular_velocity.y = gyro[1] - self.gyro_bias[1]
        msg.angular_velocity.z = gyro[2] - self.gyro_bias[2]
        msg.linear_acceleration.x = accel[0]
        msg.linear_acceleration.y = accel[1]
        msg.linear_acceleration.z = accel[2]
        for i in range(3):
            msg.angular_velocity_covariance[4 * i] = self.gyro_var[i]
            msg.linear_acceleration_covariance[4 * i] = self.accel_var[i]
        self.pub.publish(msg)

    def detener(self):
        self._stop.set()
        self._thread.join(timeout=2.0)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = CasperImuNode()
    except ValueError as e:
        print(f'[casper_imu] ERROR de parámetros: {e}', file=sys.stderr)
        rclpy.shutdown()
        sys.exit(1)

    exit_code = 0
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node.fatal_error:
            exit_code = 1
        node.detener()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
