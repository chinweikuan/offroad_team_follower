from glob import glob

from setuptools import find_packages, setup

package_name = 'offroad_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    # colcon runs pytest only when the package declares it.
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    maintainer='CWK',
    maintainer_email='207046563+ChinWeiKuan@users.noreply.github.com',
    description='The shared safety filter between every method and the robot (ADR 0014).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'safety_filter = offroad_safety.filter_node:main',
        ],
    },
)
