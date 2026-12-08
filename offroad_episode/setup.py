from glob import glob

from setuptools import find_packages, setup

package_name = 'offroad_episode'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    # colcon runs pytest only when the package declares it.
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    maintainer='CWK',
    maintainer_email='207046563+ChinWeiKuan@users.noreply.github.com',
    description='Episodes: start, end and run them one after another (ADR 0013).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'episode_monitor = offroad_episode.monitor_node:main',
            'forward = offroad_episode.forward_node:main',
            'trail = offroad_episode.trail_node:main',
            'run_episodes = offroad_episode.run_episodes:main',
        ],
    },
)
