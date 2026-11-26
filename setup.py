from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'smc_turtlebot'


def data(dirname, pattern='*'):
    return (os.path.join('share', package_name, dirname),
            glob(os.path.join(dirname, pattern)))


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        data('launch', '*.launch.py'),
        data('config', '*.yaml'),
        data('urdf', '*.xacro'),
        data('worlds', '*.sdf'),
        data('rviz', '*.rviz'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='smc-turtle-bot maintainers',
    maintainer_email='noreply@example.com',
    description='Sliding Mode Control trajectory tracking for TurtleBot3',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'smc_tracker = smc_turtlebot.smc_node:main',
            'offline_sim = smc_turtlebot.simulation:main',
            'plot_log = smc_turtlebot.plot_log:main',
            'make_world = smc_turtlebot.world_gen:main',
        ],
    },
)
