from setuptools import find_packages
from setuptools import setup

package_name = 'blueberry_sim_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/clearpath_dingo_do100.yaml',
            'config/field_generation.yaml',
            'config/sim_nav_params.yaml',
            'config/sim_fusion.yaml',
            'config/sim_gt_bridge.yaml',
            'config/sim_rviz.rviz',
        ]),
        ('share/' + package_name + '/launch', [
            'launch/sim_row_nav.launch.py',
        ]),
        ('share/' + package_name + '/worlds', [
            'worlds/blueberry_rows.world',
            'worlds/blueberry_rows_obstacle.world',
            'worlds/blueberry_rows_front_obstacle.world',
            'worlds/blueberry_rows_front_contact.world',
            'worlds/blueberry_rows_rear_contact.world',
            'worlds/empty_test.world',
            'worlds/virtual_maize_field_heightmap.png',
            'worlds/gt_map.csv',
            'worlds/field_structure.json',
            'worlds/driving_pattern.txt',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='developer@example.com',
    description='Gazebo simulation bringup and verification for blueberry row navigation.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'feedback_vel_bridge = blueberry_sim_bringup.feedback_vel_bridge:main',
            'sim_diagnostics = blueberry_sim_bringup.sim_diagnostics:main',
            'sim_test_runner = blueberry_sim_bringup.sim_test_runner:main',
            'fusion_diagnostics = blueberry_sim_bringup.fusion_diagnostics:main',
            'tf_relay = blueberry_sim_bringup.tf_relay:main',
            'generate_blueberry_world = blueberry_sim_bringup.generate_world:main',
            'sim_rtk_bridge = blueberry_sim_bringup.sim_rtk_bridge:main',
        ],
    },
)
