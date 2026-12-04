import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'jaeger_c5_control'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='jose-luis',
    maintainer_email='jose@todo.todo',
    description='Planificador de trayectorias (movej, movel, movec) y control 4 GDL para Jaeger-C5',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ik_node = jaeger_c5_control.ik_node:main',
            'ik_cli = jaeger_c5_control.ik_cli:main',
            'jaeger_commander = jaeger_c5_control.jaeger_commander:main',
        ],
    },
)
