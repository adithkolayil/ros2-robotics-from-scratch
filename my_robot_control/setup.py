from setuptools import setup

package_name = 'my_robot_control'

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
    description='PID go-to-goal controller',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'go_to_goal = my_robot_control.go_to_goal:main',
        ],
    },
)
