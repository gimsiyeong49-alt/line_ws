import os
from glob import glob
from setuptools import setup

package_name = 'tb3_sign_viz'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='turtlebot3_7',
    maintainer_email='turtlebot3_7@todo.todo',
    description='Camera overlay visualization for TurtleBot3 traffic and slow sign states',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sign_viz_node = tb3_sign_viz.sign_viz_node:main',
        ],
    },
)
