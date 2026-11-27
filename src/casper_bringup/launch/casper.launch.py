"""
CASPER - launch principal (reemplaza a lanzar_casper_v4.sh).

Mapeo (slam_toolbox):
    ros2 launch casper_bringup casper.launch.py
Navegación (map_server + AMCL + Nav2):
    ros2 launch casper_bringup casper.launch.py modo:=navegacion mapa:=/home/pi/mapas/oficina.yaml

El robot debe estar QUIETO los primeros segundos (calibración del giroscopio).
Ctrl+C detiene todos los nodos de forma ordenada (lo gestiona ros2 launch).
Las variables de ROS (RMW, ROS_DOMAIN_ID, ROS_DISCOVERY_SERVER) se toman del ~/.bashrc.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.conditions import LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def verificar(context):
    """Comprobaciones previas: si algo falla, el launch se detiene con un mensaje claro."""
    modo = LaunchConfiguration('modo').perform(context)
    if modo not in ('mapeo', 'navegacion'):
        raise RuntimeError(f'modo desconocido "{modo}". Usa modo:=mapeo o modo:=navegacion')
    for arg, que in (('motor_port', 'adaptador RS-485 de los motores'),
                     ('lidar_port', 'RPLIDAR S2')):
        puerto = LaunchConfiguration(arg).perform(context)
        if not os.path.exists(puerto):
            raise RuntimeError(f'No existe {puerto} ({que}). Revisa el USB o el argumento {arg}:=')
    if modo == 'navegacion':
        mapa = LaunchConfiguration('mapa').perform(context)
        if not os.path.isfile(mapa):
            raise RuntimeError(f'No encuentro el mapa {mapa}. Usa mapa:=/ruta/al/mapa.yaml')
    return [LogInfo(msg=f'CASPER: modo {modo}. NO mover el robot mientras se calibra la IMU.')]


def apagar_si_termina(nodo, nombre):
    """Si un nodo crítico termina, se apaga todo CASPER."""
    return RegisterEventHandler(OnProcessExit(
        target_action=nodo,
        on_exit=[LogInfo(msg=f'CASPER: {nombre} terminó; apagando el sistema.'),
                 EmitEvent(event=Shutdown(reason=f'{nombre} terminó'))]))


def generate_launch_description():
    bringup = get_package_share_directory('casper_bringup')
    cfg = lambda f: os.path.join(bringup, 'config', f)  # noqa: E731
    L = LaunchConfiguration

    args = [
        DeclareLaunchArgument('modo', default_value='mapeo', description='mapeo | navegacion'),
        DeclareLaunchArgument('mapa', default_value=os.path.expanduser('~/mapas/oficina.yaml'),
                              description='Mapa para el modo navegación'),
        DeclareLaunchArgument('motor_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB1'),
        # Posición del lidar respecto a base_link (validada con diagnostico_scan)
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.50'),
        DeclareLaunchArgument('lidar_yaw', default_value='3.1416'),
        # Posición de la IMU (para vyaw solo importa la orientación, que va en 'axes')
        DeclareLaunchArgument('imu_x', default_value='0.0'),
        DeclareLaunchArgument('imu_y', default_value='0.0'),
        DeclareLaunchArgument('imu_z', default_value='0.0'),
    ]

    # ---------- Base: driver de motores e IMU ----------
    driver = Node(
        package='casper_base', executable='casper_driver', name='skid_steer_4w_controller',
        parameters=[cfg('casper_base.yaml'), {'port': L('motor_port')}],
        output='screen', emulate_tty=True)

    imu = Node(
        package='casper_base', executable='casper_imu', name='casper_imu',
        parameters=[cfg('casper_base.yaml')],
        output='screen', emulate_tty=True)

    tf_imu = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_base_imu',
        arguments=['--x', L('imu_x'), '--y', L('imu_y'), '--z', L('imu_z'),
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'])

    # EKF: espera a que la IMU termine de calibrar (3 s + arranque del dispositivo)
    ekf = TimerAction(period=6.0, actions=[Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        parameters=[cfg('ekf.yaml')], output='screen')])

    # ---------- Lidar ----------
    lidar = TimerAction(period=1.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sllidar_ros2'), 'launch', 'sllidar_s2_launch.py')),
        launch_arguments={'serial_port': L('lidar_port'), 'frame_id': 'laser'}.items())])

    tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_base_laser',
        arguments=['--x', L('lidar_x'), '--y', L('lidar_y'), '--z', L('lidar_z'),
                   '--roll', '0', '--pitch', '0', '--yaw', L('lidar_yaw'),
                   '--frame-id', 'base_link', '--child-frame-id', 'laser'])

    filtro = TimerAction(period=4.0, actions=[Node(
        package='laser_filters', executable='scan_to_scan_filter_chain',
        name='scan_to_scan_filter_chain', parameters=[cfg('laser_filter.yaml')])])

    # ---------- Modo mapeo: slam_toolbox ----------
    slam = TimerAction(period=6.0, actions=[Node(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        parameters=[cfg('slam_mapper.yaml'), {'use_sim_time': False}],
        output='screen')],
        condition=LaunchConfigurationEquals('modo', 'mapeo'))

    # ---------- Modo navegación: Nav2 ----------
    nav2 = TimerAction(period=8.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': L('mapa'),
            'params_file': cfg('nav2_params.yaml'),
            'use_sim_time': 'False',
            'autostart': 'True',
            'use_composition': 'True',
        }.items())],
        condition=LaunchConfigurationEquals('modo', 'navegacion'))

    return LaunchDescription(args + [
        OpaqueFunction(function=verificar),
        driver, apagar_si_termina(driver, 'el driver de motores'),
        imu, apagar_si_termina(imu, 'la IMU'),
        tf_imu, ekf,
        lidar, tf_laser, filtro,
        slam, nav2,
    ])
