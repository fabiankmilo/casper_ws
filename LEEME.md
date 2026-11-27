# CASPER - workspace ROS 2 Humble

```
casper_ws/src/
├── casper_base/      nodos propios (Python)
│   ├── driver_controller.py   -> casper_driver      (ZLAC8015D por RS-485, odometría)
│   ├── imu_node.py            -> casper_imu         (IMU OAK-D Pro, solo IMU)
│   ├── calibrar_slip.py       -> calibrar_slip      (calibración del slip_factor)
│   └── diagnostico_scan.py    -> diagnostico_scan   (qué ve el lidar cerca del robot)
├── casper_bringup/   launch y configuración
│   ├── launch/casper.launch.py
│   ├── config/casper_base.yaml    parámetros calibrados del driver y la IMU
│   ├── config/ekf.yaml            robot_localization (encoders + giroscopio)
│   ├── config/laser_filter.yaml   filtro de rango del lidar
│   ├── config/slam_mapper.yaml    slam_toolbox
│   ├── config/nav2_params.yaml    Nav2 (AMCL, RPP, costmaps)
│   └── rviz/                      guardar aquí casper_mapeo.rviz / casper_navegacion.rviz
└── sllidar_ros2/     driver del RPLIDAR S2 (copiado del workspace anterior)
```

## Uso
```bash
ros2 launch casper_bringup casper.launch.py                                   # mapeo
ros2 launch casper_bringup casper.launch.py modo:=navegacion mapa:=$HOME/mapas/oficina.yaml
ros2 run casper_base calibrar_slip --ros-args -p slip_actual:=4.27
ros2 run casper_base diagnostico_scan --ros-args -p radius:=0.6 -p lidar_yaw:=3.1416
```
Argumentos útiles del launch: `motor_port:=`, `lidar_port:=`, `lidar_yaw:=`.

## Cambiar parámetros
Edita los YAML de `src/casper_bringup/config/`. Con `--symlink-install` no hace falta
recompilar; solo relanzar. Si agregas archivos nuevos: `colcon build --symlink-install`.

## Invernadero (recalibrar)
- `wheel_diameter` y `slip_factor` en `casper_base.yaml` (dependen del piso).
- `max_laser_range` (slam_mapper.yaml), `upper_threshold` (laser_filter.yaml) hasta 18 m.
- `inflation_radius` (nav2_params.yaml) según el ancho de los pasillos.

## Requisitos
- Variables de ROS en `~/.bashrc`: `RMW_IMPLEMENTATION`, `ROS_DOMAIN_ID`, `ROS_DISCOVERY_SERVER`.
- Discovery server corriendo antes que todo.
- `python3 -m pip install "depthai>=2.24,<3"` y la regla udev de Movidius (03e7).
