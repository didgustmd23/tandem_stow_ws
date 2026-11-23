from setuptools import setup

package_name = 'ts_localization_ml'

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
    description='TandemStow 위치 이상 탐지(Isolation Forest): 위치 추정의 이상을 찾는 진단 보조 (Python).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['localization_monitor = ts_localization_ml.localization_monitor:main', 'train = ts_localization_ml.train:main']},
)
