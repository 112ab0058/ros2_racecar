from glob import glob

from setuptools import find_packages, setup

package_name = 'r550_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models/r550', glob('models/r550/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='112ab0058',
    maintainer_email='t112ab0058@ntut.org.tw',
    description='Gazebo Harmonic Ackermann simulation for WHEELTEC R550 mini akm.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_bridge_node = r550_sim.sim_bridge_node:main',
        ],
    },
)
