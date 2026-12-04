from setuptools import find_packages
from setuptools import setup

package_name = 'blueberry_row_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='developer@example.com',
    description='Row centerline perception package.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'row_perception = blueberry_row_perception.perception_node:main',
        ],
    },
)
