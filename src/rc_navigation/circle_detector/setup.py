from setuptools import find_packages, setup

package_name = 'circle_detector'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/circle_detector.launch.py']),
        ('share/circle_detector/config', ['config/circle_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='r2',
    maintainer_email='r2@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'circle_detector_node = circle_detector.circle_detector_node:main',
        ],
    },
)
