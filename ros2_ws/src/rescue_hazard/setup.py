from setuptools import find_packages, setup

package_name = 'rescue_hazard'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/hazards.yaml', 'config/alarm.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jaemin6',
    maintainer_email='jaemin6@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hazard_sensor = rescue_hazard.hazard_sensor_node:main',
            'hazard_alarm = rescue_hazard.alarm_node:main',
        ],
    },
)
