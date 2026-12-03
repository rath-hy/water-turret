from setuptools import setup

package_name = 'turret_perception'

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
    description='Detects the target (ArUco / HSV color) and publishes TargetLocation.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = turret_perception.perception_node:main',
            'image_source_node = turret_perception.image_source_node:main',
            'web_view_node = turret_perception.web_view_node:main',
            'make_tag = turret_perception.web_view:main',
        ],
    },
)
