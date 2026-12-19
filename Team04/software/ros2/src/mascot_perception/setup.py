from setuptools import setup

package_name = 'mascot_perception'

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
    description='MASCOT perception: boxes, tower, docking tag, lidar candidates',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['scan_candidates = mascot_perception.scan_node:main', 'objects = mascot_perception.objects_node:main']},
)
