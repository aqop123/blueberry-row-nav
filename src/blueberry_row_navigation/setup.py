from setuptools import find_packages
from setuptools import setup

package_name = 'blueberry_row_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
        ('share/' + package_name + '/launch',
         ['launch/row_navigation.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='developer@example.com',
    description=(
        'Perception, precheck, temp_odom, control and orchestration '
        'for blueberry row navigation.'),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'row_perception = blueberry_row_navigation.perception.perception_node:main',
            'row_navigation = blueberry_row_navigation.navigation_node:main',
            'row_navigation_viz = blueberry_row_navigation.visualization_node:main',
        ],
    },
)
