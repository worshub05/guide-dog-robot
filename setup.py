from glob import glob

from setuptools import setup

package_name = 'guide_dog_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shubham Worlikar',
    maintainer_email='worshub05@gmail.com',
    description='Robotic guide dog for blind and partially sighted people (ROS 2, Gazebo)',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'sensor_check.py = guide_dog_robot.sensor_check:main',
    ]},
)
