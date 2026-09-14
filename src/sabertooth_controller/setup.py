from setuptools import setup

package_name = 'sabertooth_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lasi',
    maintainer_email='seu_email@example.com',
    description='Controlador Sabertooth para ROS 2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sabertooth_node = sabertooth_controller.sabertooth_node:main',
            'publish_cmd_vel = sabertooth_controller.publish_cmd_vel:main',
            'teleop_cmd_vel = sabertooth_controller.teleop_cmd_vel:main',
            'controlador_motor = sabertooth_controller.controlador_motor:main',
            'cmd_vel_mux = sabertooth_controller.cmd_vel_mux:main',
            'radio_control_node = sabertooth_controller.radio_control_node:main',
        ],
    },
)
