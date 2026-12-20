from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'nav2_foxy'


def package_files(directory):
    paths = []
    for root, _, filenames in os.walk(directory):
        for filename in filenames:
            paths.append(os.path.join(root, filename))
    return paths


data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]

for directory in ('launch', 'gazebo', 'maps', 'config', 'rviz'):
    files = package_files(directory)
    if files:
        destinations = {}
        for path in files:
            relative_dir = os.path.dirname(path)
            destination = os.path.join('share', package_name, relative_dir)
            destinations.setdefault(destination, []).append(path)
        data_files.extend(destinations.items())


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maintainer',
    maintainer_email='maintainer@example.com',
    description='Standalone Gazebo and Nav2 Foxy navigation configuration.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={},
)
