from setuptools import setup

package_name = 'ts_operations'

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
    description='작업 관리: 입고 사건을 작업으로 등록하고, 팀을 배정하고, 주행·조작 단계와 통로 허가를 조정한다.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['task_manager = ts_operations.task_manager:main',
                                      'dashboard_bridge = ts_operations.dashboard_bridge:main']},
)
