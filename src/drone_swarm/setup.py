import os
from glob import glob
from setuptools import find_packages, setup


package_name = 'drone_swarm'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'urdf'), glob(os.path.join('urdf', '*.urdf'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='6-DOF Quadrotor Swarm Formation Control in ROS 2 Jazzy',
    license='Apache-2.0',
    tests_require=['pytest'],
        entry_points={
      'console_scripts': [
          'swarm_sim = drone_swarm.swarm_sim_node:main',
          'swarm_controller = drone_swarm.swarm_controller_node:main',
          'validate_formation = drone_swarm.validate_formation:main',
      ],
  },
)