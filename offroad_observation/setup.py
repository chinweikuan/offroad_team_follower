from glob import glob

from setuptools import find_packages, setup

package_name = 'offroad_observation'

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
    description="The student policy's observation, and an episode recorder.",
    license='MIT',
    entry_points={
        'console_scripts': [
            'observation_builder = offroad_observation.builder_node:main',
            'episode_recorder = offroad_observation.recorder_node:main',
        ],
    },
)
