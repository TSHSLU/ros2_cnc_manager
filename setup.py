from glob import glob

from setuptools import find_packages, setup

package_name = 'cnc_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='timo',
    maintainer_email='timo.schaffner@stud.hslu.ch',
    description='CNC manager, fake GRBL node and launch for a GRBL CNC over ROS 2',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'manager_node = cnc_manager.manager_node:main',
            'fake_grbl_node = cnc_manager.fake_grbl_node:main',
            'handwheel_node = cnc_manager.handwheel_node:main',
        ],
    },
)
