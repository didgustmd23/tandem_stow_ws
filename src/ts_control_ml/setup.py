from setuptools import setup

package_name = 'ts_control_ml'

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
    description='제어 이상 탐지: 주행 제어 신호의 특징을 뽑아 Isolation Forest로 정상에서 벗어난 동작을 찾는다.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['control_monitor = ts_control_ml.control_monitor:main',
                                      'train = ts_control_ml.train:main']},
)
