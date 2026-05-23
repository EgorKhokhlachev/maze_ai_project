from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'maze_ai_project'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='egor',
    maintainer_email='egor@example.com',
    description='Maze AI project: find red ball, ignore green balls, exit maze',
    license='MIT',
    entry_points={
        'console_scripts': [
            'vision_node = maze_ai_project.vision_node:main',
            'mapping_planner_node = maze_ai_project.mapping_planner_node:main',
            'mission_node = maze_ai_project.mission_node:main',
        ],
    },
)