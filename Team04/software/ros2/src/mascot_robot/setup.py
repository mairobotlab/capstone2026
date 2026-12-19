from glob import glob
from setuptools import setup

package_name = 'mascot_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['web_ui.html']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/calibration', glob('config/calibration/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MASCOT team',
    maintainer_email='leesg0107@gmail.com',
    description='MASCOT Raspberry Pi robot driver',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['robot_driver = mascot_robot.robot_driver:main',
                                      'scan_adapter = mascot_robot.scan_adapter:main',
                                      'head_scan_proxy = mascot_robot.head_scan_proxy:main',
                                      'encoder_check = mascot_robot.encoder_check:main',
                                      'focus = mascot_robot.focus:main',
                                      'sensor_test = mascot_robot.sensor_test:main',
                                      'operator_web = mascot_robot.operator_web:main']},
)
