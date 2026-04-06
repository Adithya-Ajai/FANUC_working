from setuptools import find_packages, setup

package_name = 'fanuc_python_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wh0p3',
    maintainer_email='wh0p3@todo.todo',
    description='APF Control system for FANUC CRX-10iA',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # The Main Mixer (APF Math)
            'apf_controller = fanuc_python_control.apf_controller:main',
            # The Brain (Task Generator)
            'task_sim = fanuc_python_control.task_sim:main',
            # The Eyes (RealSense Perception)
            'realsense_perception = fanuc_python_control.realsense_perception:main',
            'whole_body_controller = fanuc_python_control.whole_body_controller:main',
            'udp_heartbeat_driver = fanuc_python_control.udp_heartbeat_driver:main',
            'dummy_environment = fanuc_python_control.dummy_environment:main',
        ],
    },
)
