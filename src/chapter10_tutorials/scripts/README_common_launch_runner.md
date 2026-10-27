# common_launch_runner.sh 说明

## 作用
`common_launch_runner.sh` 是批处理启动脚本的公共工具库，用来抽取重复逻辑，避免每个 `.sh` 自己实现一遍相同的等待、清理和文件查找函数。

## 提供的函数
- `common_require_int name value`：校验参数是否为非负整数。
- `common_wait_master_ready uri max_wait`：等待指定 ROS master 就绪。
- `common_wait_topic_ready uri topic max_wait`：等待指定话题可查询。
- `common_kill_pids pid...`：安全终止并回收若干后台进程。
- `common_kill_ros_nodes uri node...`：向指定 master 发送 `rosnode kill`。
- `common_latest_stats_file root_dir prefix`：查找最新的 `*_stats.csv`。
- `common_wait_stats_file root_dir prefix attempts sleep_sec`：轮询等待统计文件出现。
- `common_wait_first_stats_row stats_file wait_sec`：等待统计文件出现首行数据。

## 使用方式
在批处理脚本开头直接 source：

```bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh
```

## 适用场景
- 多 case 循环。
- 多端口 `roscore` 编排。
- 等待 `/wave/*` 或 `/livox/*` 话题 ready。
- 统一清理后台进程和 ROS 节点。
