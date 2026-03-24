from setuptools import find_packages, setup

package_name = 'mazebot_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/bringup.launch.py']),
    ],
    install_requires=['setuptools', 'smbus2'],
    zip_safe=True,
    maintainer='Valentin Thevoz',
    maintainer_email='valentin.thevoz@gmail.com',
    description='ROS 2 bridge node for MazeBot I2C communication with Arduino.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge_node = mazebot_bridge.bridge_node:main',
        ],
    },
)