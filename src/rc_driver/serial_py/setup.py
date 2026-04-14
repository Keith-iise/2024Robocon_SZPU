from setuptools import setup

package_name = 'serial_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],            # 明确指定包名，不要用 find_packages()
    package_dir={'': '.'},              # 告诉 setuptools 当前目录是包根目录
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/serial_comm.launch.py']),
        ('share/serial_py/config', ['config/serial_configs.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hsh',
    maintainer_email='13173131+tea-maple@user.noreply.gitee.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_twist_publisher = serial_py.serial_twist_publisher:main',
        ],
    },
)

# from setuptools import find_packages, setup

# package_name = 'serial_py'

# setup(
#     name=package_name,
#     version='0.0.0',
#     packages=find_packages(exclude=['test']),
#     data_files=[
#         ('share/ament_index/resource_index/packages',
#             ['resource/' + package_name]),
#         ('share/' + package_name, ['package.xml']),
#         ('share/' + package_name + '/launch', ['launch/serial_comm.launch.py']),
#         ('share/serial_py/config', ['config/serial_configs.yaml']),
#     ],
#     install_requires=['setuptools'],
#     zip_safe=True,
#     maintainer='hsh',
#     maintainer_email='13173131+tea-maple@user.noreply.gitee.com',
#     description='TODO: Package description',
#     license='TODO: License declaration',
#     tests_require=['pytest'],
#     entry_points={
#         'console_scripts': [
#             'serial_twist_publisher = serial_py.serial_twist_publisher:main',
#         ],
#     },
# )
