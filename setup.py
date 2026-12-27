from glob import glob
from setuptools import setup

package_name = 'robo_dog'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shubham Worlikar',
    maintainer_email='worshub05@gmail.com',
    description='Four-legged guide dog robot built from scratch',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stand = robo_dog.stand:main',
            'metrics = robo_dog.metrics_node:main',
            'odom = robo_dog.odom_node:main',
            'walk = robo_dog.walk_node:main',
            'trot = robo_dog.trot_node:main',
            'crawl = robo_dog.crawl_node:main',
            'body_demo = robo_dog.body_demo:main',
        ],
    },
)
