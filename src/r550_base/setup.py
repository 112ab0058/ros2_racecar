from glob import glob

from setuptools import find_packages, setup

package_name = 'r550_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (
            'share/ament_index/resource_index/r550_settings_schema',
            ['resource/r550_settings_schema/' + package_name],
        ),
        ('share/' + package_name, ['package.xml', 'config/settings_schema.yaml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='112ab0058',
    maintainer_email='t112ab0058@ntut.org.tw',
    description='WHEELTEC R550 C30D chassis driver, ZUPT + ScanStill gyro bias, and Safety Gate.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'base_node = r550_base.base_node:main',
            'safety_gate_node = r550_base.safety_gate_node:main',
        ],
    },
)
