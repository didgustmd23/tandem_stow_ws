from setuptools import setup

package_name = 'ts_perception'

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
    maintainer='TandemStow',
    maintainer_email='noreply@example.com',
    description='집게 카메라의 깊이 영상에서 상자와 적재함의 위치를 찾는다.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['box_detector = ts_perception.box_detector:main',
                                      'tray_detector = ts_perception.tray_detector:main',
                                      'hand_monitor = ts_perception.hand_monitor:main']},
)
