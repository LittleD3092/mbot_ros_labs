from setuptools import setup
from glob import glob
import os

package_name = 'mbot_competition'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (os.path.join('share', package_name), ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
        (
            os.path.join('share', package_name, 'calibration'),
            glob('calibration/*'),
        ),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='MBot Competition Team',
    maintainer_email='maintainer@example.com',
    description='Competition missions for MBot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission_runner = mbot_competition.mission_runner:main',
            'tag_mapper = mbot_competition.tag_mapper:main',
            'wall_checker = mbot_competition.wall_checker:main',
            'scan_filter = mbot_competition.scan_filter:main',
            'check_survey = mbot_competition.warehouse:check_survey',
            'crate_dock = mbot_competition.crate_dock:main',
            'forklift_controller = mbot_competition.forklift_controller:main',
        ],
    },
)
