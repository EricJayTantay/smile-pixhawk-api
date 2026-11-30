from setuptools import find_packages, setup

package_name = 'mocap_px4_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Eric Tantay, Junfei Xie, Sakshi Bharambe',
    maintainer_email='ericjaytantay@gmail.com, jxie4@sdsu.edu, sakshi558701@gmail.com',
    description='Forwards OptiTrack poses from vrpn_mocap to PX4 as visual odometry (SMILE Lab)',
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'bridge_node = mocap_px4_bridge.bridge_node:main',
		'offboard_hover = mocap_px4_bridge.offboard_hover:main',
		'offboard_hover_baseline = mocap_px4_bridge.offboard_hover_baseline:main',
        ],
    },
)
