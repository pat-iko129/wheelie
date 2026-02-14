from setuptools import find_packages, setup
from glob import glob

package_name = 'pk'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot',
    maintainer_email='robot@wheelie.local',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'encoder = pk.encoder:main',
            'wheelcontrolplus = pk.wheelcontrolplus:main',
            'driver = pk.driver:main',
            'localize = pk.localize:main',  
            'autodrive = pk.autodrive:main',
            'odometry = pk.odometry:main',
            'gyro = pk.gyro:main',
            'planner = pk.planner:main',
        ],
    },
)
