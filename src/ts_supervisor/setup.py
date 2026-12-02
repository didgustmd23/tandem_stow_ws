from setuptools import setup

package_name = 'ts_supervisor'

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
    description='공용 프로세스 감독기와 서비스 관리자 시험 하네스(설계 9.8절).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['supervisor = ts_supervisor.supervisor:main',
                                      'service_wrapper = ts_supervisor.service_wrapper:main',
                                      'init_ledger = ts_supervisor.restart_ledger:init_main',
                                      'time_monitor = ts_supervisor.time_monitor:main']},
)
