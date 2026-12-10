from glob import glob

from setuptools import setup

package_name = 'fff_printer_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.cfg')),
        ('share/' + package_name + '/gcode', glob('gcode/*.gcode')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='santiago',
    maintainer_email='santiago@example.com',
    description='FFF printer simulation nodes and bringup',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gcode_player = fff_printer_sim.gcode_player:main',
            'strip_tracker = fff_printer_sim.strip_tracker:main',
            'strand_lab = fff_printer_sim.strand_lab:main',
            'cfd_bridge = fff_printer_sim.cfd_bridge:main',
            'calibrate = fff_printer_sim.calibrate:main',
        ],
    },
)
