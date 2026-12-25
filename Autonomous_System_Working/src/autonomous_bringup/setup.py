from setuptools import find_packages, setup

package_name = 'autonomous_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            [
                'launch/shellcar_gazebo_task1.launch.py',
                'launch/shellcar_gazebo_task2.launch.py',
                'launch/navigation.launch.py',
                'launch/physical_camera.launch.py',
                'launch/pi4_camera.launch.py',
            ]),
        ('share/' + package_name + '/config',
            ['config/gazebo.yaml', 'config/config.yaml', 'config/robot.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nouran',
    maintainer_email='mohamednouran771@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'autonomous_ui = autonomous_bringup.autonomous_ui:main',
        ],
    },
)
