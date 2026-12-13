import os
from glob import glob
from setuptools import setup

package_name = 'tb3_maze'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'slam'), glob('slam/*.lua')),
        (os.path.join('share', package_name, 'mazes'), glob('mazes/*_path.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Cheonghwa Lee',
    maintainer_email='haya.c.lee@kumoh.ac.kr',
    description='TurtleBot3 maze term project (ROS 2 Humble, Gazebo)',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'scan_viewer = tb3_maze.scan_viewer:main',
            'wall_follower = tb3_maze.wall_follower:main',
            'lv4_robot = tb3_maze.lv4_robot:main',
            'scan_degrade = tb3_maze.scan_degrade:main',
            'maze_judge = tb3_maze.maze_judge:main',
            'moving_wall = tb3_maze.moving_wall:main',
            'save_map = tb3_maze.save_map:main',
            'floor_detector = tb3_maze.floor_detector:main',
            'floor_slam = tb3_maze.floor_slam:main',
            'trap_detector = tb3_maze.trap_detector:main',
            'lv4_explorer = tb3_maze.lv4_explorer:main',
            'path_follower_humble = tb3_maze.path_follower_humble:main',
            'floor_color = tb3_maze.floor_color:main',
        ],
    },
)
