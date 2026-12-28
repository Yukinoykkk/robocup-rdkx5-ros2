from setuptools import setup
import os
from glob import glob

package_name = 'carbot_launch'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, package_name + '.scripts'],
    package_dir={
        package_name: '.',
        package_name + '.scripts': 'scripts',
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yukinoykkk',
    maintainer_email='205123403+Yukinoykkk@users.noreply.github.com',
    description='Launch files for camera-based white-road-boundary tracking',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'tuner_web = carbot_launch.scripts.tuner_web:main',
            'image_web = carbot_launch.scripts.image_web:main',
        ],
    },
)
