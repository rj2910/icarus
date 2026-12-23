from glob import glob

from setuptools import setup

package_name = 'icarus_bringup'

setup(
    name=package_name,
    version='0.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rj2910',
    description='Bringup for humanoid_streamlined (mock, MuJoCo, real)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'send_gains = icarus_bringup.send_gains:main',
        ],
    },
)
