from glob import glob

from setuptools import setup

package_name = 'ts_power'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TandemStow',
    maintainer_email='noreply@example.com',
    description='로봇별 전원: 모의 배터리(잔량·충전)와 저전력 감시.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['battery_sim = ts_power.battery_sim:main',
                                      'battery_monitor = ts_power.battery_monitor:main']},
)
