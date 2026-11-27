#!/usr/bin/env python3
"""
CASPER - Controlador skid-steer 4WD con 2x ZLAC8015D V4 (Modbus RTU / RS-485).

v8 (basada en v7). Cambios principales:
  - Parámetros ROS (puerto, geometría, encoder, límites, publish_tf) en vez de constantes.
  - Watchdog del propio driver (0x2000): si la Raspberry o el nodo se cuelgan, los motores paran.
  - Limpieza de fallas antes de habilitar y verificación de cada escritura (eco Modbus + CRC).
  - Si la inicialización falla, el proceso termina con error (el script de lanzamiento lo detecta).
  - Una sola lectura por driver (0x20A5..0x20AC): errores + posiciones + velocidades.
  - Redondeo de rpm (no truncado) y saturación que conserva la curvatura del giro.
  - Odometría con timestamp tomado después de leer encoders y dt entre lecturas válidas.
  - Medición del tiempo de ciclo con aviso si el bus no alcanza la frecuencia pedida.

Mapeo físico (validado en CASPER con teleop, /odom e IMU):
  ZLAC ID 2 (lado derecho):   consigna invertida, encoder invertido
  ZLAC ID 1 (lado izquierdo): consigna y encoder sin invertir
  inv_*     -> signo de la consigna de velocidad de cada rueda
  enc_inv_* -> signo del encoder de cada rueda (independiente de inv_*).
               Verificar con el log 'forward-sign': al avanzar las cuatro
               ruedas deben dar distancia positiva.
  Los nombres delantera/trasera (canal 1 / canal 2) de cada lado no afectan al
  control ni a la odometría (ambas ruedas reciben la misma consigna y se promedian).

Calibración confirmada: 16384 cuentas/vuelta (4096 líneas x4), diámetro efectivo 0.1847 m.

Ejemplo:
  python3 driver_controller_v8.py --ros-args -p slip_factor:=1.8 -p publish_tf:=false
(Los parámetros float deben pasarse con punto decimal: 2.0, no 2.)
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import serial

# ---------------- Registros (manual ZLAC8015D V4, RS485 V1.00) ----------------
REG_OFFLINE_TIME = 0x2000   # ms; 0 = deshabilitado (valor de fábrica)
REG_CONTROL_MODE = 0x200D
REG_CONTROL_WORD = 0x200E
REG_ENC_LINES_CH1 = 0x2030
REG_ENC_LINES_CH2 = 0x2060
REG_RAMPS = (0x2080, 0x2081, 0x2082, 0x2083)  # acel ch1, acel ch2, decel ch1, decel ch2
REG_TARGET_VEL = 0x2088     # 0x2088 ch1, 0x2089 ch2 (I16, rpm)
REG_BUS_VOLTAGE = 0x20A1    # 0.01 V
REG_STATUS_BLOCK = 0x20A5   # 0x20A5..0x20AC: err1, err2, pos1 H/L, pos2 H/L, vel1, vel2

CW_CLEAR_FAULT = 0x06
CW_STOP = 0x07
CW_ENABLE = 0x08
MODE_VELOCITY = 3

ERROR_BITS = {
    0x0001: 'sobretension', 0x0002: 'subtension', 0x0004: 'sobrecorriente',
    0x0008: 'sobrecarga', 0x0010: 'corriente fuera de tolerancia',
    0x0020: 'encoder fuera de tolerancia', 0x0040: 'velocidad fuera de tolerancia',
    0x0080: 'error tension de referencia', 0x0100: 'error EEPROM',
    0x0200: 'error hall', 0x0400: 'sobretemperatura motor',
    0x0800: 'error encoder', 0x2000: 'error de consigna de velocidad',
}


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc.to_bytes(2, 'little')


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def s32(hi, lo):
    v = (hi << 16) | lo
    return v - 0x100000000 if v & 0x80000000 else v


def decodificar_error(code):
    if code == 0:
        return 'sin error'
    nombres = [n for bit, n in ERROR_BITS.items() if code & bit]
    return f'0x{code:04X} (' + ', '.join(nombres or ['desconocido']) + ')'


def diferencia_encoder(actual, anterior):
    delta = actual - anterior
    if delta > 2147483647:
        delta -= 4294967296
    elif delta < -2147483648:
        delta += 4294967296
    return delta


class SkidSteer4WController(Node):

    def __init__(self):
        super().__init__('skid_steer_4w_controller')

        defaults = {
            'port': '/dev/ttyUSB0',
            'baudrate': 115200,
            'id_der': 2,
            'id_izq': 1,
            'serial_timeout': 0.03,          # s; respuesta típica < 5 ms
            'inter_frame_delay': 0.001,      # s; silencio Modbus (3.5 caracteres = 0.3 ms)
            'wheel_diameter': 0.2112,        # m; efectivo calibrado con la prueba de 5 m (error < 2 %)
            'track_width': 0.245,            # m; distancia lateral entre centros de rueda izq-der
            'slip_factor': 4.27,             # calibrado con IMU (j: 4.23, l: 4.30); recalibrar en el invernadero
            'encoder_counts_per_rev': 16384.0,
            'max_wheel_rpm': 60.0,           # 60 rpm ~ 0.64 m/s con rueda de 8"
            'ramp_ms': 500,
            'comm_offline_ms': 500,          # watchdog del driver; 0 = deshabilitado
            'cmd_vel_timeout': 0.5,
            'loop_rate': 20.0,
            'publish_tf': True,              # False cuando robot_localization publique odom->base_link
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'inv_fl': False,
            'inv_rl': False,
            'inv_fr': True,
            'inv_rr': True,
            'enc_inv_fl': False,
            'enc_inv_rl': False,
            'enc_inv_fr': True,
            'enc_inv_rr': True,
            'encoder_log_period': 0.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.port = g('port')
        self.baudrate = int(g('baudrate'))
        self.id_der = int(g('id_der'))
        self.id_izq = int(g('id_izq'))
        self.serial_timeout = float(g('serial_timeout'))
        self.inter_frame_delay = float(g('inter_frame_delay'))
        self.circ = math.pi * float(g('wheel_diameter'))
        self.track_eff = float(g('track_width')) * float(g('slip_factor'))
        self.counts_per_rev = float(g('encoder_counts_per_rev'))
        self.max_rpm = float(g('max_wheel_rpm'))
        self.ramp_ms = int(g('ramp_ms'))
        self.offline_ms = int(g('comm_offline_ms'))
        self.cmd_timeout = float(g('cmd_vel_timeout'))
        self.period = 1.0 / float(g('loop_rate'))
        self.publish_tf = bool(g('publish_tf'))
        self.odom_frame = g('odom_frame')
        self.base_frame = g('base_frame')
        self.sign = {w: (-1.0 if g(f'inv_{w.lower()}') else 1.0)
                     for w in ('FL', 'RL', 'FR', 'RR')}
        self.enc_sign = {w: (-1.0 if g(f'enc_inv_{w.lower()}') else 1.0)
                         for w in ('FL', 'RL', 'FR', 'RR')}
        self.encoder_log_period = float(g('encoder_log_period'))

        # Estado
        self.x = self.y = self.th = 0.0
        self.measured_v = self.measured_w = 0.0
        self.target_v = self.target_w = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.prev_counts = None
        self.last_odom_time = None
        self.last_encoder_log = 0.0
        self.fallos_consecutivos = 0
        self.loop_times = []
        self.last_stats_log = time.monotonic()
        self.ser = None

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)

        # Cualquier fallo aquí lanza RuntimeError: el proceso termina y el
        # script de lanzamiento apaga el resto en vez de quedar un nodo "zombi".
        try:
            # exclusive=True: si otra instancia del driver ya tiene el puerto abierto,
            # esta falla en vez de compartir el bus RS-485 (tramas mezcladas y dos
            # nodos mandando consignas a los motores).
            self.ser = serial.Serial(
                port=self.port, baudrate=self.baudrate,
                timeout=self.serial_timeout, write_timeout=self.serial_timeout,
                exclusive=True)
        except serial.SerialException as e:
            raise RuntimeError(
                f'No pude abrir {self.port}: {e}. ¿Hay otro driver corriendo? '
                'Revisa con: ps aux | grep driver_controller') from e
        self.get_logger().info(f'RS485 abierto: {self.port} @ {self.baudrate}')

        self.inicializar_drivers()
        if not self.inicializar_encoders():
            self.detener()
            raise RuntimeError('No se pudieron leer los encoders al iniciar.')

        self.get_logger().info(
            f'Controlador listo: ID{self.id_der}=DERECHA, ID{self.id_izq}=IZQUIERDA | '
            f'ancho efectivo={self.track_eff:.3f} m, cuentas/vuelta={self.counts_per_rev:.0f}, '
            f'max={self.max_rpm:.0f} rpm, publish_tf={self.publish_tf}')

        self.timer = self.create_timer(self.period, self.control_loop)

    # ---------------- Modbus de bajo nivel ----------------
    def _transaccion(self, frame, expected_len):
        """Envía frame (sin CRC) y devuelve la respuesta validada, o None."""
        frame = bytes(frame)
        tx = frame + crc16(frame)
        try:
            self.ser.reset_input_buffer()
            self.ser.write(tx)
            self.ser.flush()
            resp = self.ser.read(expected_len)
        except serial.SerialException as e:
            self.get_logger().error(f'Error serie: {e}', throttle_duration_sec=2.0)
            return None
        finally:
            if self.inter_frame_delay > 0:
                time.sleep(self.inter_frame_delay)

        sid, fc = frame[0], frame[1]
        # Respuesta de excepción Modbus: id, fc|0x80, código, CRC (5 bytes)
        if len(resp) >= 5 and resp[0] == sid and resp[1] == (fc | 0x80) \
                and crc16(resp[:3]) == resp[3:5]:
            self.get_logger().warning(
                f'Excepción Modbus ID={sid} fc=0x{fc:02X} código=0x{resp[2]:02X}',
                throttle_duration_sec=2.0)
            return None
        if len(resp) != expected_len or crc16(resp[:-2]) != resp[-2:] \
                or resp[0] != sid or resp[1] != fc:
            return None
        return resp

    def escribir_registro(self, sid, reg, value):
        frame = bytes([sid, 0x06, reg >> 8, reg & 0xFF, (value >> 8) & 0xFF, value & 0xFF])
        resp = self._transaccion(frame, 8)
        return resp is not None and resp[:6] == frame  # 0x06 responde con eco

    def escribir_registros(self, sid, reg, values):
        frame = bytearray([sid, 0x10, reg >> 8, reg & 0xFF, 0x00, len(values), 2 * len(values)])
        for v in values:
            frame += (v & 0xFFFF).to_bytes(2, 'big')
        resp = self._transaccion(frame, 8)
        return resp is not None and resp[2:6] == frame[2:6]

    def leer_registros(self, sid, reg, qty):
        frame = bytes([sid, 0x03, reg >> 8, reg & 0xFF, 0x00, qty])
        resp = self._transaccion(frame, 5 + 2 * qty)
        if resp is None or resp[2] != 2 * qty:
            return None
        return [(resp[3 + 2 * i] << 8) | resp[4 + 2 * i] for i in range(qty)]

    # ---------------- Inicialización ----------------
    def _escribir_o_fallar(self, sid, reg, value, desc):
        for _ in range(3):
            if self.escribir_registro(sid, reg, value):
                return
            time.sleep(0.02)
        raise RuntimeError(f'ID{sid}: falló "{desc}" (reg 0x{reg:04X}={value}). '
                           f'Revisa cableado RS-485, ID y baudrate.')

    def inicializar_drivers(self):
        for sid in (self.id_der, self.id_izq):
            lado = 'DER' if sid == self.id_der else 'IZQ'
            estado = self.leer_registros(sid, REG_STATUS_BLOCK, 2)
            if estado is None:
                raise RuntimeError(f'ID{sid} ({lado}) no responde en {self.port}.')
            for ch, err in enumerate(estado, start=1):
                if err:
                    self.get_logger().warning(
                        f'ID{sid} canal {ch} con falla previa: {decodificar_error(err)}. Limpiando.')

            self._escribir_o_fallar(sid, REG_CONTROL_WORD, CW_CLEAR_FAULT, 'limpiar fallas')
            self._escribir_o_fallar(sid, REG_OFFLINE_TIME, self.offline_ms, 'watchdog de comunicación')
            self._escribir_o_fallar(sid, REG_CONTROL_MODE, MODE_VELOCITY, 'modo velocidad')
            for reg in REG_RAMPS:
                self._escribir_o_fallar(sid, reg, self.ramp_ms, 'rampa')
            if not self.escribir_registros(sid, REG_TARGET_VEL, [0, 0]):
                raise RuntimeError(f'ID{sid}: no pude poner la consigna a 0.')
            self._escribir_o_fallar(sid, REG_CONTROL_WORD, CW_ENABLE, 'habilitar')

            # Información de diagnóstico (no bloqueante si falla)
            lineas = [self.leer_registros(sid, r, 1) for r in (REG_ENC_LINES_CH1, REG_ENC_LINES_CH2)]
            volt = self.leer_registros(sid, REG_BUS_VOLTAGE, 1)
            info = f'ID{sid} ({lado}) habilitado'
            if volt:
                info += f' | bus={volt[0] / 100.0:.2f} V'
            if all(lineas):
                l1, l2 = lineas[0][0], lineas[1][0]
                info += f' | líneas encoder={l1}/{l2} (x4 = {4 * l1}/{4 * l2} cuentas/vuelta)'
                if 4 * l1 != int(self.counts_per_rev):
                    self.get_logger().warning(
                        f'ID{sid}: el driver reporta {l1} líneas (x4 = {4 * l1}) y el parámetro '
                        f'encoder_counts_per_rev es {self.counts_per_rev:.0f}. '
                        f'Verifica con la prueba de una vuelta.')
            self.get_logger().info(info)

    def leer_estado_drive(self, sid):
        """Una transacción: errores, posiciones y velocidades de ambos canales."""
        r = self.leer_registros(sid, REG_STATUS_BLOCK, 8)
        if r is None:
            return None
        return {
            'err': (r[0], r[1]),
            'pos': (s32(r[2], r[3]), s32(r[4], r[5])),
            'vel_rpm': (s16(r[6]) / 10.0, s16(r[7]) / 10.0),
        }

    def _leer_ruedas(self):
        der = self.leer_estado_drive(self.id_der)
        if der is None:
            return None
        izq = self.leer_estado_drive(self.id_izq)
        if izq is None:
            return None
        for sid, est, nombres in ((self.id_der, der, ('FR', 'RR')), (self.id_izq, izq, ('FL', 'RL'))):
            for nombre, err in zip(nombres, est['err']):
                if err:
                    self.get_logger().error(
                        f'Falla rueda {nombre} (ID{sid}): {decodificar_error(err)}',
                        throttle_duration_sec=2.0)
        return {'FR': der['pos'][0], 'RR': der['pos'][1],
                'FL': izq['pos'][0], 'RL': izq['pos'][1]}

    def inicializar_encoders(self):
        for _ in range(3):
            counts = self._leer_ruedas()
            if counts is not None:
                self.prev_counts = counts
                self.last_odom_time = self.get_clock().now()
                self.get_logger().info(f'Encoder inicial: {counts}')
                return True
            time.sleep(0.05)
        return False

    # ---------------- Movimiento ----------------
    def escribir_velocidades(self, sid, rpm_ch1, rpm_ch2):
        v1 = int(round(rpm_ch1))
        v2 = int(round(rpm_ch2))
        return self.escribir_registros(sid, REG_TARGET_VEL, [v1, v2])

    def detener(self):
        if self.ser is None or not self.ser.is_open:
            return
        for sid in (self.id_izq, self.id_der):
            self.escribir_registros(sid, REG_TARGET_VEL, [0, 0])
        for sid in (self.id_izq, self.id_der):
            self.escribir_registro(sid, REG_CONTROL_WORD, CW_STOP)

    # ---------------- ROS ----------------
    def cmd_vel_callback(self, msg):
        self.target_v = msg.linear.x
        self.target_w = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def control_loop(self):
        t0 = time.monotonic()

        if (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            v, w = 0.0, 0.0
        else:
            v, w = self.target_v, self.target_w

        rpm_l = (v - w * self.track_eff / 2.0) * 60.0 / self.circ
        rpm_r = (v + w * self.track_eff / 2.0) * 60.0 / self.circ

        # Saturar escalando ambos lados: conserva la curvatura que pidió Nav2
        pico = max(abs(rpm_l), abs(rpm_r))
        if pico > self.max_rpm:
            k = self.max_rpm / pico
            rpm_l *= k
            rpm_r *= k

        ok = self.escribir_velocidades(self.id_izq, self.sign['FL'] * rpm_l, self.sign['RL'] * rpm_l)
        ok &= self.escribir_velocidades(self.id_der, self.sign['FR'] * rpm_r, self.sign['RR'] * rpm_r)

        counts = self._leer_ruedas()
        stamp = self.get_clock().now()  # instante de la medición, no del inicio del ciclo

        if counts is not None:
            self._integrar_odometria(counts, stamp)
        if ok and counts is not None:
            self.fallos_consecutivos = 0
        else:
            self.fallos_consecutivos += 1
            if self.fallos_consecutivos in (5, 20, 100):
                self.get_logger().error(
                    f'{self.fallos_consecutivos} ciclos seguidos con fallas de comunicación RS-485.')

        self.publicar_odometria(stamp)
        self._registrar_tiempo_ciclo(time.monotonic() - t0)

    def _integrar_odometria(self, counts, stamp):
        dt = (stamp - self.last_odom_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        m_per_count = self.circ / self.counts_per_rev
        d = {w: self.enc_sign[w] * diferencia_encoder(counts[w], self.prev_counts[w]) * m_per_count
             for w in counts}
        raw = {w: diferencia_encoder(counts[w], self.prev_counts[w]) for w in counts}
        self.prev_counts = counts
        self.last_odom_time = stamp

        d_left = (d['FL'] + d['RL']) / 2.0
        d_right = (d['FR'] + d['RR']) / 2.0
        delta_s = (d_left + d_right) / 2.0
        delta_th = (d_right - d_left) / self.track_eff

        th_mid = self.th + delta_th / 2.0
        self.x += delta_s * math.cos(th_mid)
        self.y += delta_s * math.sin(th_mid)
        self.th = math.atan2(math.sin(self.th + delta_th), math.cos(self.th + delta_th))
        self.measured_v = delta_s / dt
        self.measured_w = delta_th / dt

        now_m = time.monotonic()
        if now_m - self.last_encoder_log >= self.encoder_log_period:
            self.last_encoder_log = now_m
            self.get_logger().info(
                'ODOM ENCODERS | '
                f'raw FL={raw["FL"]:+d} RL={raw["RL"]:+d} FR={raw["FR"]:+d} RR={raw["RR"]:+d} | '
                f'forward-sign FL={d["FL"]:+.4f}m RL={d["RL"]:+.4f}m '
                f'FR={d["FR"]:+.4f}m RR={d["RR"]:+.4f}m')

    def _registrar_tiempo_ciclo(self, dur):
        self.loop_times.append(dur)
        if dur > self.period:
            self.get_logger().warning(
                f'Ciclo de control tardó {dur * 1000:.1f} ms (> {self.period * 1000:.0f} ms). '
                'Revisa latency_timer del adaptador USB-RS485.', throttle_duration_sec=5.0)
        now_m = time.monotonic()
        if now_m - self.last_stats_log > 10.0 and self.loop_times:
            self.get_logger().info(
                f'Ciclo RS-485: medio={1000 * sum(self.loop_times) / len(self.loop_times):.1f} ms, '
                f'máx={1000 * max(self.loop_times):.1f} ms')
            self.loop_times.clear()
            self.last_stats_log = now_m

    def publicar_odometria(self, stamp):
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.th / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.th / 2.0)
        odom.pose.covariance = [
            0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.01, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.1,
        ]
        odom.twist.twist.linear.x = self.measured_v
        odom.twist.twist.angular.z = self.measured_w
        odom.twist.covariance = [
            0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 1e-9, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.1,
        ]
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = odom.header.stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = SkidSteer4WController()
    except RuntimeError as e:
        print(f'[skid_steer_4w_controller] ERROR: {e}', file=sys.stderr)
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(1)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.detener()
        finally:
            if node.ser is not None and node.ser.is_open:
                node.ser.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
