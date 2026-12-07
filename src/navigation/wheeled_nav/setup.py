from glob import glob
from setuptools import setup

setup(
    name='wheeled_nav', version='0.1.0', packages=['wheeled_nav'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/wheeled_nav']),
        ('share/wheeled_nav', ['package.xml']),
        ('share/wheeled_nav/config', glob('config/*.yaml') + glob('config/*.json')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='cvir', maintainer_email='maintainer@example.com',
    description='STM32 wheeled navigation execution gate', license='MIT',
    entry_points={'console_scripts': [
        'truss_alignment_preview = wheeled_nav.truss_alignment_node:main',
        'wheeled_terrain_hazards = wheeled_nav.terrain_hazards_node:main',
        'wheeled_command_gate = wheeled_nav.command_gate:main',
        'wheeled_initial_pose_converter = wheeled_nav.initial_pose_converter:main',
    ]},
)
