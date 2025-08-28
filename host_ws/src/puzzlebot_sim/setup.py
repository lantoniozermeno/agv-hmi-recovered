from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'puzzlebot_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.[yma]*'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.rviz'))),
        (os.path.join('share', package_name, 'meshes'), glob(os.path.join('meshes', '*.stl'))),
        (os.path.join('share', package_name, 'urdf'), glob(os.path.join('urdf', '*.urdf'))),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.*')), 
    ],
    install_requires=['setuptools', 'PyYAML', 'Pillow', 'numpy', 'scipy', 'transforms3d'],
    zip_safe=True,
    maintainer='Jose Pabllo Cedano',
    maintainer_email='josepablocedano@gmail.com',
    description='Puzzlebot Kinematic Sim',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joint_state_pub = puzzlebot_sim.joint_state_pub:main',
            'puzzlebot_kinematic_model = puzzlebot_sim.puzzlebot_sim:main',
            'localisation = puzzlebot_sim.localisation:main',
            'point_stabilisation_control = puzzlebot_sim.point_stabilisation_control:main',
            'map_loader_publisher = puzzlebot_sim.map_loader_publisher:main',
            'aruco_pose_node = puzzlebot_sim.aruco_pose:main',
            'kalman_filter_node = puzzlebot_sim.kalman_filter:main',
            'odom_comparator = puzzlebot_sim.odom_comparator:main',
        ],
    }
)
