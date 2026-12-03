from setuptools import find_packages, setup

package_name = 'turtlebot3_nodes'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
         ['config/simulation.yaml', 'config/robot.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='domin',
    maintainer_email='domin@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'keyboard_teleop = turtlebot3_nodes.keyboard_teleop:main',
            'lidar_monitor = turtlebot3_nodes.lidar_monitor:main',
        ],
    },
)
