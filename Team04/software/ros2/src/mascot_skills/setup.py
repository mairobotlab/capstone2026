from glob import glob

from setuptools import setup

package_name = 'mascot_skills'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MASCOT team',
    maintainer_email='leesg0107@gmail.com',
    description='MASCOT skills as ROS 2 actions',
    license='Apache-2.0',
    entry_points={'console_scripts': ['dock_server = mascot_skills.dock:main', 'train_agent = mascot_skills.train:main',
                                          'calibrate = mascot_skills.calibrate:main',
                                          'load_server = mascot_skills.load:main',
                                          'unload_server = mascot_skills.unload:main']},
)
