from glob import glob

from setuptools import find_packages, setup

package_name = 'r550_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='112ab0058',
    maintainer_email='t112ab0058@ntut.org.tw',
    description='WHEELTEC R550 mini akm URDF description and static TF launch.',
    license='MIT',
    tests_require=['pytest'],
)
