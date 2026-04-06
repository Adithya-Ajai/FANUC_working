from setuptools import setup
import os
from glob import glob

package_name = 'fanuc_apf_brain'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # This line installs your trajectory folder so the node can find it
        (os.path.join('share', package_name, 'trajectory'), glob('trajectory/*.txt')),
(os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wh0p3',
    maintainer_email='wh0p3@todo.todo',
    description='APF Brain for Fanuc Human Avoidance',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'apf_node = fanuc_apf_brain.apf_node:main',
            'trajectory_reader = fanuc_apf_brain.trajectory_reader:main'
        ],
    },
)
