from glob import glob

from setuptools import find_packages, setup

package_name = 'offroad_worlds'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    # Terrain data read by dem.py, installed with the Python package.
    package_data={'offroad_worlds': ['data/*/*']},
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
    description='Generated off-road terrain and Gazebo worlds.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'generate_world = offroad_worlds.generate:main',
        ],
    },
)
