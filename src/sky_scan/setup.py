from glob import glob

from setuptools import setup

PACKAGE = 'sky_scan'

setup(
    name=PACKAGE,
    version='1.0.0',
    packages=[PACKAGE],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE]),
        ('share/' + PACKAGE, ['package.xml']),
        ('share/' + PACKAGE + '/launch', glob('launch/*.py')),
        ('share/' + PACKAGE + '/urdf', glob('urdf/*')),
        ('share/' + PACKAGE + '/worlds', glob('worlds/*')),
        ('share/' + PACKAGE + '/config', glob('config/*')),
        ('share/' + PACKAGE + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sky_scan',
    maintainer_email='dev@sky-scan.local',
    description='SKY-SCAN autonomous indoor exploration drone',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission = sky_scan.mission_node:main',
        ],
    },
)
