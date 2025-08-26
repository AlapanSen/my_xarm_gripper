from setuptools import find_packages, setup

package_name = 'my_xarm_gripper'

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
    maintainer='AlapanSen',
    maintainer_email='senalapan62@gmail.com',
    description='xArm gripper control package for ROS2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'test = my_xarm_gripper.test:main',
            'sensor = my_xarm_gripper.sensor:main',
            'xarm_arduino_comm = my_xarm_gripper.xarm_arduino_comm:main',
            'ultrasound = my_xarm_gripper.ultrasound:main',
            'action_xarm = my_xarm_gripper.action_xarm:main',
        ],
    },
)
