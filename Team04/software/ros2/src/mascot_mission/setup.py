from setuptools import setup

package_name = 'mascot_mission'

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
    maintainer='MASCOT team',
    maintainer_email='leesg0107@gmail.com',
    description='MASCOT mission level: mission judge and trials, navigation, exploration, mission controller',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['mission = mascot_mission.mission_node:main',
                                      'preflight = mascot_mission.preflight:main']},
)
