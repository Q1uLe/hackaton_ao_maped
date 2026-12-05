from glob import glob

from setuptools import find_packages, setup

package_name = 'go1_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team MAPED',
    maintainer_email='team@example.com',
    description='Top-level launch files for the Go1 on-site solution.',
    license='MIT',
    tests_require=['pytest'],
)
