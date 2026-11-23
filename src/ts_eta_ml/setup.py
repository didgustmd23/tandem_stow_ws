from setuptools import setup

package_name = 'ts_eta_ml'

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
    description='TandemStow 이동시간 예측(XGBoost): 주행 구간의 예상 소요 시간. 배정 판단의 참고값 (Python).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['train = ts_eta_ml.train:main']},
)
