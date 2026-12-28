from setuptools import setup
from pybind11.setup_helpers import Pybind11Extension, build_ext

package_name = 'carbot_vision'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    ext_modules=[Pybind11Extension(
        'carbot_vision._lane_scan_core', ['carbot_vision/lane_scan_core.cpp'], cxx_std=17)],
    cmdclass={'build_ext': build_ext},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/vision.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Yukinoykkk',
    maintainer_email='205123403+Yukinoykkk@users.noreply.github.com',
    description='Vision node for white solid/dashed road-boundary tracking',
    license='MIT',
    entry_points={
        'console_scripts': [
            'vision_node = carbot_vision.vision_node:main',
            'yolo_node = carbot_vision.yolo_node:main',
            'stm32_uart_servo_test = carbot_vision.stm32_uart_servo_test:main',
            'visual_steering = carbot_vision.visual_steering_node:main',
        ],
    },
)
