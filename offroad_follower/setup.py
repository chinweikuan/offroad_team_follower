from setuptools import find_packages, setup

package_name = 'offroad_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    # colcon runs pytest only when the package declares it.
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    maintainer='CWK',
    maintainer_email='207046563+ChinWeiKuan@users.noreply.github.com',
    description='The rule program of the baseline and the teacher (ADR 0011, ADR 0018).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'follower = offroad_follower.follower_node:main',
        ],
    },
)
