from setuptools import setup

package_name = 'fanuc_function_demos'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Wh0p3',
    description='FANUC Interactive Terminal Showcase',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'interactive_master = fanuc_function_demos.interactive_master:main'
        ],
    },
)
