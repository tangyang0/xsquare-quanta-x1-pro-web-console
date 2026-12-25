# X Square 双臂控制台

轮式 EX001 和固定桌面双臂共用一个服务入口。每个进程只加载一种机型。运行在机器人本机，浏览器打开时默认只读。

| 机型 | 启动命令 | 说明 |
| --- | --- | --- |
| 轮式 | `./run.sh --profile wheeled` | [底盘、导航、升降、双臂和 SDK](docs/wheeled.md) |
| 桌面 | `./run.sh --profile desktop` | [双臂、夹爪、诊断和工位模型](docs/desktop.md) |

机器人本机打开 [localhost:8088](http://localhost:8088/)，局域网客户端使用 `http://机器人IP:8088/`。两种地址共享控制席位。桌面版仅监听回环地址和指定网卡的私有 IPv4 地址。未设置密码，限受信网络使用，切勿映射到公网。

## 安装与测试

从仓库根目录执行，推荐 Python 3.12。实机还需要对应机型的原厂 SDK、ROS 容器和本机配置。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-dev.txt
.venv/bin/python -m unittest discover -s tests -v
./run.sh --help
```

生产依赖见 `requirements.txt`。旧轮式入口 `./run.sh` 和旧桌面入口 `./run-desktop.sh` 仍可用。新部署请显式选择机型，端口可用 `--port` 或 `CONSOLE_PORT` 指定。只运行一个 worker。

## 目录

| 路径 | 职责 |
| --- | --- |
| [src/api](src/api/) | FastAPI、请求校验、网页与相机路由、桌面控制连接 |
| [src/core](src/core/) | gRPC 和 Protobuf、ROS 反馈缓存、六轴几何、路径定位 |
| [src/robots](src/robots/) | 机型专用 SDK、控制会话、规划和执行、容器内的 ROS 脚本 |
| [frontend](frontend/) | 共用角度换算及两套机型界面 |
| [config](config/) | 机型模板和协议描述，设备专属文件留在 config/local/ |
| [deploy](deploy/) | 安装、systemd 用户服务、只读碰撞模型管理 |
| [tests](tests/) | 通用、桌面及轮式离线回归 |

桌面版点击「开启控制」才会接管。后台标签页保持原状态，退出、关闭或断连时释放。不要依靠网络停止替代物理急停。桌面工位模型只覆盖已配置的障碍物，主相机支架未纳入该配置。

[升级、配置迁移与回滚](docs/migration.md)
