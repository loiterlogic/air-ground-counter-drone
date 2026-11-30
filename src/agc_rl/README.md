# AGC RL 采样

`GroundAgcEnv` 提供地面动作与观测接口，不依赖 Gymnasium。可选向量入口 [vec_env.py](agc_rl/vec_env.py) 使用同一 Gazebo/PX4、ROS 任务与安全链路，不提供奖励函数。先构建并 source ROS 2 Jazzy 与工作区，另在同一 Python 环境安装 `gymnasium>=1.1,<2`。

```python
from agc_rl.vec_env import make_async_vec_env

if __name__ == '__main__':
    env = make_async_vec_env('.', 'custom', n_workers=2)
    try:
        obs, info = env.reset(seed=42)
        obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
    finally:
        env.close()
```

入口需要原生 Linux 的 user cgroup v2、可用 `unshare` 与支持 EGL 的仿真环境；每个采样器有私有网络、共享内存挂载、进程命名空间和 PX4 写目录。工作区与工具链不能位于 worker 隔离的 `/tmp` 下。动作是现有离散动作编号；观测是 `float32`，不会裁剪噪声或另定义奖励。每次 `reset`（含自动 reset）均冷启动，避免复用 PX4 或运行期状态；启动证据与日志按回合保留。进程初始化与回收经过离线契约测试，未经实测的并行采样规模、步数和吞吐不作承诺；不用于正式验收或未经授权的 headless 统计。
