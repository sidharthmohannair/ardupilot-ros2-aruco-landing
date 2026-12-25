from glob import glob

from setuptools import setup

name = 'aruco_landing'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*')),
        ('share/' + name + '/config', glob('config/*')),
        ('share/' + name + '/worlds', glob('worlds/*')),
        ('share/' + name + '/models/iris_down_camera', glob('models/iris_down_camera/*')),
        ('share/' + name + '/models/aruco_marker', glob('models/aruco_marker/*')),
    ],
    install_requires=['setuptools'],
    maintainer='Sidharth Mohan Nair',
    license='MIT',
    entry_points={'console_scripts': [
        'marker_detector = aruco_landing.marker_detector:main',
        'land_on_marker = aruco_landing.land_on_marker:main',
    ]},
)
