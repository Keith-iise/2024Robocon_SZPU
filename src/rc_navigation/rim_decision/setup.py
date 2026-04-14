from setuptools import find_packages, setup
import os,glob
package_name = 'rim_decision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*.launch.py')),
        # ('share/' + package_name + '/launch', ['launch/keyboard_move.launch.py']),
        
        (os.path.join('share', package_name, 'config'), glob.glob('config/*.yaml'))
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
            'rim_pose2tf = rim_decision.rim_pose2tf:main',
            'keyboard_move_rim = rim_decision.keyboard_move_rims:main',
        ],
    },
)
