from setuptools import find_packages, setup

package_name = 'referee_console'

data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vitalii Kudinov',
    maintainer_email='v.kudinov@g.nsu.ru',
    description='Simulation track control, TwistStamped adapter, and AutoRace referee console',
    license='Apache 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_vel_adapter = referee_console.cmd_vel_adapter:main',
            'sim_track_control = referee_console.sim_track_control:main',
            'mission_autorace_2025_referee = referee_console.mission_autorace_2025_referee:main',
        ],
    },
)
