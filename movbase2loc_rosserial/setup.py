from setuptools import find_packages, setup

package_name = 'movbase2loc_rosserial'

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
    maintainer='Lisandro Maselli',
    maintainer_email='lisandromaselli@gmail.com',
    description='nodo rosserial en ROS2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_node = movbase2loc_rosserial.serial_node:main',
            'forwarding_node = movbase2loc_rosserial.serial_forwarding:main'
        ]
    },
)
