# 部署和回滚

## 机型隔离

每台机器人用独立目录和虚拟环境。每个进程只加载一种机型，禁止在运行时切换。两种机型共享 HTTP 入口、协议描述加载、六轴偏移量和反馈工作进程管理。轮式使用 SDK 反射、相机流和原厂回零，桌面使用固定协议、ROS 相机和按侧顺序规划回零。两个机型的末端坐标系、控制权生命周期和动作执行器各自保留。

## 从旧版升级

1. 在同一主机的独立目录解包新版。保留旧目录、配置、运行日志、虚拟环境和用户服务文件用于回滚。旧版基线为 fcad2f5。
2. 按根目录说明安装依赖。桌面机将该机旧目录中 `desktop/runtime/config/` 下的 `desktop.local.json`、`desktop.local.urdf` 和 `workcell.local.json` 复制到新版 `config/local/`，检查主机名、设备编号、运动开关和工位。轮式核对 `config/wheeled.json` 和原机硬件配置。不要跨机器人复制标定。
3. 运行离线测试。使用备用端口验证页面、状态和摄像头。每次只允许一个控制台接管。桌面模型的端点由模型源码和工位配置计算，文件未变时可沿用原只读进程。
4. 确认无任务、无占用后停止对应机型的旧服务。在新目录运行 `./deploy/install.sh desktop` 或 `./deploy/install.sh wheeled` 写入用户服务并启用自启动。脚本不会启动服务或申请控制权。用 `systemctl --user start xsquare-workcell xsquare-desktop` 或 `systemctl --user start quanta-console` 启动。
5. 检查本机和 LAN 地址、诊断及控制权释放。需要无人登录开机启动时，核实目标用户的 linger 已启用。

## 回滚

等待机器人空闲并退出控制。停止新版服务，将备份的对应 service 文件放回 ~/.config/systemd/user/，执行 `systemctl --user daemon-reload` 并启动旧服务。若模型文件或工位也发生变化，先用对应版本的 `deploy/model_service.sh stop` 退出本项目只读模型，再让匹配的守护服务加载旧模型。不要同时启动两个同端口的服务。

桌面控制连接只在主动点击时建立。更新前已打开的网页需要刷新，旧页面的 HTTP 申请方式不再有效。后台标签页不会自动让出控制权。
