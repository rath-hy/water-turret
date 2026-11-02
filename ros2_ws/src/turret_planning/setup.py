from setuptools import setup

package_name = 'turret_planning'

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
    description='Ballistics + kinematics: TargetLocation to AimCommand.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'planning_node = turret_planning.planning_node:main',
        ],
    },
)
