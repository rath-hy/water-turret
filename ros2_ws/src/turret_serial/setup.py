from setuptools import setup

package_name = 'turret_serial'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rath hy',
    maintainer_email='puthyrathy@gmail.com',
    description='Serial bridge: forwards /turret/command to the Arduino.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge_node = turret_serial.serial_bridge_node:main',
        ],
    },
)
