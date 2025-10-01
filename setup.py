from setuptools import find_packages, setup

package_name = 'gnss_aggregator'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/f9r_full.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orangepi',
    maintainer_email='orangepi@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ntrip_to_topic = gnss_aggregator.ntrip_to_topic:main',
            'esf_from_odom_pub = gnss_aggregator.esf_from_odom_pub:main',
            'f9r_state_node = gnss_aggregator.f9r_state_node:main',
            'f9r_state_stabilizer = gnss_aggregator.f9r_state_stabilizer:main',

        ],
    },
)
