from setuptools import setup

package_name = 'ts_grasp_ml'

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
    description='TandemStow 집기 성공 확률 추정(XGBoost): 인식된 상자를 집었을 때의 성공 확률. 참고값 (Python).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['train = ts_grasp_ml.train:main', 'grasp_estimator = ts_grasp_ml.grasp_estimator:main',
                                      'grasp_candidates = ts_grasp_ml.grasp_candidates:main']},
)
