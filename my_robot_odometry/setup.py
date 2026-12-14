from setuptools import setup

package_name = 'my_robot_odometry'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Adith Kolayil',
    maintainer_email='you@example.com',
    description='Hand-written differential-drive wheel odometry node',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheel_odometry = my_robot_odometry.wheel_odometry:main',
        ],
    },
)
