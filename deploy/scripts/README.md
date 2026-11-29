# `deploy/` —— 树莓派上的部署资产

| 目录 | 放什么 |
| --- | --- |
| `systemd/` | 开机自启的服务定义（`.service` 文件 + 逐行讲解 + 排障表） |
| `scripts/` | 在树莓派上跑的运维脚本：编译、只读验证、清理残留进程 |

这些文件**不进 ROS 2 工作区、不参与 `colcon build`**，是「拷到树莓派上执行」的运维件。

---

## `scripts/` 三个脚本

| 脚本 | 干什么 | 什么时候用 |
| --- | --- | --- |
| `build_px4_offboard.sh` | 在树莓派上编译 `px4_offboard` 并列出产物 | 改完代码、`scp` 过去之后 |
| `run_px4_node_readonly.sh` | 只读验证：查串口占用 → 起节点 → 抓一条 `/flight/status` → 量 10 Hz → 数「串口异常」 | 每次动完链路配置都跑一遍 |
| `kill_ros_nodes.sh` | 杀残留 `px4_node`，复查串口是否释放 | 上一次没退干净、串口被占时 |

都能用环境变量改路径，默认值适配当前树莓派（用户 `ljz`）：

```bash
WS=~/ros2_ws                    # ROS 2 工作区
DEV=/dev/flight_controller      # 飞控串口（udev 固定软链）
```

拷到树莓派：

```bash
scp -o HostName=192.168.100.1 deploy/scripts/*.sh raspberrypi:/tmp/
ssh -o HostName=192.168.100.1 raspberrypi 'bash /tmp/run_px4_node_readonly.sh'
```

---

## 两个必须知道的坑（脚本里已经处理，但用人肉方式敲命令时仍会踩）

### 1. `colcon build` 报 `No module named 'ament_package'`

不是没装 `ament`，而是 `colcon` 起子进程时 `PYTHONPATH` 还是系统那份。
必须显式：

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH:-}
colcon build --packages-select px4_offboard --symlink-install
```

另：构建脚本里**不要 `set -u`** —— `/opt/ros/jazzy/setup.bash` 里有未定义变量
（`AMENT_TRACE_SETUP_FILES`），`set -u` 下直接以「未绑定的变量」退出。

### 2. `pkill -f` 会把自己的 ssh 会话一起杀掉

`pkill -f px4_node` 的模式串同样出现在**执行这条命令的远端 bash 的命令行**里，
于是 pkill 杀掉了自己 ⇒ 表现为「没有任何输出、exit code 1」，看起来像脚本崩了。

- 用 `pkill -x <可执行文件名>`（精确匹配进程名）
- 或把模式串写进 `.sh` 再执行（`kill_ros_nodes.sh` 就是这么做的）
- 另外：`bash x.sh | head -20` 会 SIGPIPE 掉脚本，**末尾的清理不执行**，
  留下僵尸进程继续占串口 —— 测完一定 `fuser -v /dev/ttyUSB0` 复查

---

## 和 `systemd/` 的关系

`systemd/micro-xrce-agent.service` 是**已退役**的 uXRCE-DDS 路线留下的服务定义。
项目从 v3.1.0 起改走 MAVLink，这个服务现在**只会抢串口**，应先禁用：

```bash
sudo systemctl disable --now micro-xrce-agent
```

`systemd/pos-link.service` 是车链路（`pos_link` TCP Server）的服务定义，仍然有效。
