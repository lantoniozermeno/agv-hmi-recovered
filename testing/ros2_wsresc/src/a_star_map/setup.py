import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'a_star_map_publisher'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[py]*'))),
        (os.path.join('share', package_name, 'maps'), glob(os.path.join('maps', '*.[pgm,yaml]*'))),
    ],
    install_requires=['setuptools', 'PyYAML', 'Pillow', 'numpy', 'scipy', 'transforms3d'], 
    zip_safe=True,
    maintainer='rodrigo',
    maintainer_email='A01704287@itesm.mx',
    description='A* path planning and robot control for Puzzlebot simulation using simulated encoders.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_publisher = a_star_map_publisher.map_publisher:main',
            'a_star_node = a_star_map_publisher.a_star_node:main',
            'path_follower_node = a_star_map_publisher.path_follower_node:main', 
            'cmd_vel_to_encoders_node = a_star_map_publisher.cmd_vel_to_encoders_node:main',
            'puzzlebot_kinematic_model = a_star_map_publisher.puzzlebot_sim:main',
            'localisation = a_star_map_publisher.localisation:main',
            'frame_publisher = a_star_map_publisher.joint_state_pub:main',
            'point_stabilisation_control = a_star_map_publisher.point_stabilisation_control:main',    
        ],
    },
)
