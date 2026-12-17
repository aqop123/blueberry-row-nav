from setuptools import find_packages
from setuptools import setup

package_name = 'blueberry_greenhouse_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/greenhouse_map.yaml',
            'config/greenhouse_map_sim.yaml',
            'config/localization.yaml',
            'config/motion_arbiter.yaml',
            'config/aisle_controller.yaml',
            'config/row_nav_adapter.yaml',
            'config/navigation_manager.yaml',
        ]),
        ('share/' + package_name + '/launch', [
            'launch/greenhouse_navigation.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='developer@example.com',
    description='Greenhouse global navigation: RTK localization, topology '
                'planning, aisle control and row handover.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'global_map_node = '
            'blueberry_greenhouse_navigation.map.map_node:main',
            'rtk_adapter = '
            'blueberry_greenhouse_navigation.localization.rtk_adapter_node:main',
            'blueberry_localization = '
            'blueberry_greenhouse_navigation.localization.localization_node:main',
            'global_planner = '
            'blueberry_greenhouse_navigation.planner.planner_node:main',
            'motion_arbiter = '
            'blueberry_greenhouse_navigation.arbitration.arbiter_node:main',
            'aisle_controller = '
            'blueberry_greenhouse_navigation.aisle.aisle_controller_node:main',
            'row_nav_adapter = '
            'blueberry_greenhouse_navigation.row_adapter.row_nav_adapter_node:main',
            'navigation_manager = '
            'blueberry_greenhouse_navigation.manager.navigation_manager_node:main',
        ],
    },
)
