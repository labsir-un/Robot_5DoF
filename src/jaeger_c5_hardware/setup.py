from setuptools import find_packages, setup

package_name = 'jaeger_c5_hardware'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jaeger',
    maintainer_email='jaeger@todo.todo',
    description='Puente serial ROS 2 Jazzy - ESP32-S3 para Jaeger-C5',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = jaeger_c5_hardware.serial_bridge:main',
        ],
    },
)
