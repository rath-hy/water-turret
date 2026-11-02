from setuptools import setup

package_name = 'turret_calibration'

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
    description='Camera intrinsics, camera-turret extrinsic, and pump curve calibration tools.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'calibrate_camera = turret_calibration.calibrate_camera:main',
            'calibrate_extrinsic = turret_calibration.calibrate_extrinsic:main',
            'fit_pump = turret_calibration.fit_pump:main',
        ],
    },
)
