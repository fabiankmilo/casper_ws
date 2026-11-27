from setuptools import setup

package_name = 'casper_base'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CASPER',
    maintainer_email='casper@todo.todo',
    description='CASPER: driver, IMU y herramientas',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'casper_driver = casper_base.driver_controller:main',
            'casper_imu = casper_base.imu_node:main',
            'calibrar_slip = casper_base.calibrar_slip:main',
            'diagnostico_scan = casper_base.diagnostico_scan:main',
        ],
    },
)
