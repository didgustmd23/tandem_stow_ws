from setuptools import setup

package_name = 'ts_agent'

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
    description='LLM Agent: 중앙 Agent가 FleetSnapshot을 읽고 전체 계획을 만들어 작업 관리에 제출한다.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['central_agent = ts_agent.central_agent:main',
                                      'robot_agent = ts_agent.robot_agent:main']},
)
