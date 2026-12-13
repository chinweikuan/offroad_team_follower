from setuptools import find_packages, setup

package_name = 'offroad_metrics'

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
    description='Metrics computed offline from recorded episodes (ADR 0013, ADR 0017).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'check_absolute = offroad_metrics.absolute:main',
            'compare_methods = offroad_metrics.compare:main',
            'compute_metrics = offroad_metrics.compute:main',
        ],
    },
)
