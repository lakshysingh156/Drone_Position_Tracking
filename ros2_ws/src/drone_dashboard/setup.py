from setuptools import find_packages, setup

package_name = 'drone_dashboard'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/dashboard.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Lakshay',
    maintainer_email='lakshay@todo.todo',
    description='Live PX4 SITL drone position tracking dashboard (ROS 2 Humble + Matplotlib)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'dashboard = drone_dashboard.dashboard:main',
            'demo_flight = drone_dashboard.demo_flight:main',
        ],
    },
)
