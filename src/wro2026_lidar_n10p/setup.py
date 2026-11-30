from glob import glob

from setuptools import setup

package_name = 'wro2026_lidar_n10p'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'scan_node = wro2026_lidar_n10p.scan_node:main',
            'listen = wro2026_lidar_n10p.listen:main',
            'scan_memory_node = wro2026_lidar_n10p.scan_memory_node:main',
            'wall_heading_node = wro2026_lidar_n10p.wall_heading_node:main',
        ],
    },
)
