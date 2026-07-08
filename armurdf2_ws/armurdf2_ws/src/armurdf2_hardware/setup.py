from setuptools import find_packages, setup

package_name = 'armurdf2_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('lib/python3.12/site-packages/scripts/Cancom',
            ['scripts/Cancom/libcontrolcan.so']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hanegi',
    maintainer_email='hanegi@todo.todo',
    description='Hardware control interface for ARMURDF2 robotic arm',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hardware_relay=scripts.hardware_relay:main',
            'hardware_interface=scripts.hardware_interface:main',
        ],
    },
)
