from glob import glob

from setuptools import setup

package_name = 'agc_rl'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, package_name + '.trackers'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/rl.yaml', 'config/rl_platform.yaml']),
        ('share/' + package_name + '/launch', ['launch/rl_inference.launch.py']),
        ('share/' + package_name + '/policies', glob('policies/*.json')),
    ],
    install_requires=['setuptools'],
    extras_require={'vector': ['gymnasium>=1.1,<2']},
    # `src/agc_rl/test/` 是 pytest 风格离线单测（interface / path_consumer / pursuit /
    # policy / recovery）。不声明 `tests_require` 时 `colcon test` 会报 NO TESTS RAN 并
    # 以退出码 5 失败 —— 那等于这些判据从未被任何门槛执行。
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='AGC Dev',
    maintainer_email='agc@example.com',
    description='AGC RL 平台（地面最小版 + 研究最小平台）',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'ground_policy_rl = agc_rl.inference_node:main',
            # P2 臂 B：高层（跟踪点）决策节点；低层 = ground_baseline（Navfn + 自研 LQR）
            'agc_rl_high_level = agc_rl.high_level_node:main',
        ],
    },
)
