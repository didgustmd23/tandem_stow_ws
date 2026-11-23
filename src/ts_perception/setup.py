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
    description='카메라 영상에서 상자와 적재함의 위치를 찾고(깊이), 상자·로봇·사람을 인식한다(YOLO).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['box_detector = ts_perception.box_detector:main',
                                      'tray_detector = ts_perception.tray_detector:main',
                                      'hand_monitor = ts_perception.hand_monitor:main',
                                      'object_detector = ts_perception.object_detector:main']},
)
