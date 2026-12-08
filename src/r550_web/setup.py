from glob import glob

from setuptools import find_namespace_packages, setup

package_name = 'r550_web'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_namespace_packages(include=['r550_web', 'r550_web.*']),
    package_data={
        'r550_web.static': ['*'],
    },
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='112ab0058',
    maintainer_email='t112ab0058@ntut.org.tw',
    description='R550 Unified Web Console (:9443).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'web_console = r550_web.server:main',
        ],
    },
)
