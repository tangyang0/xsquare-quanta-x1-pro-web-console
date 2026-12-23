# X Square · 桌面双臂

网页和执行程序均在桌面机器人运行。连接同一受信局域网后打开 `http://机器人IP:8088/`。默认绑定 wlo1 的私有 IPv4 地址，只接受同网段客户端。轮式版在另一台主机上运行，两者互相独立。

**仅限受信、隔离的控制网络**。沿用轮式版的免密码方式，同网段访问者可以查看相机并申请控制权。不要将端口转发到公网。网页同源检查和单人会话不能代替用户身份验证。

## 部署

桌面版运行代码、协议描述和配置模板均随本仓库提供，位于 desktop/runtime。机器人需具备原厂 SDK 服务、ROS、MoveIt 容器和已启用 linger 的用户。使用独立 Python 3.12 环境。将本机对应的 desktop.local.json、workcell.local.json 和官方装配 desktop.local.urdf 放入 desktop/runtime/config。这些文件包含实例和现场信息，不随代码分发。新机器需按实机核对配置，不能照搬其他机器人标定。

```bash
cd ~/xsquare-quanta-x1-pro-web-console
python3 -m venv desktop/runtime/.venv
desktop/runtime/.venv/bin/python -m pip install -r desktop/runtime/requirements.txt
mkdir -p ~/.config/systemd/user
cp desktop/xsquare-*.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now xsquare-desktop.service xsquare-workcell.service
systemctl --user status xsquare-desktop.service xsquare-workcell.service
```

用 `ip -4 addr show dev wlo1` 查询地址。网卡名称不同可在网页服务的 systemd override 中设置 DESKTOP_INTERFACE。网页服务等待网络并在 DHCP 地址变化后重启。只读碰撞模型由独立服务监看，容器重启后自动补启。两项服务开机均不接管、不执行动作。相机按需订阅，最后一个页面关闭约 12 秒后释放。

`桌面双臂.command` 仅为 Mac 浏览器快捷方式，从本地 SSH 配置读取 IP，不启动服务。浏览器直接使用 IP 无需 SSH。离线测试可运行 `desktop/runtime/.venv/bin/python desktop/test_web.py`。

## 单屏布局

浏览器可用区域至少 900 × 540 像素时，顶栏、三路画面、操作区和记录同屏显示。长记录在记录框内滚动。点击或用键盘选中相机后按 Enter 可切换主视角。「控制台全屏」保留全部按钮，「画面全屏」仅供只读查看。小窗口和手机采用可滚动布局。

## 使用范围

打开页面只读。选择主视角、保存原始 JPEG、切换左右臂、查看六轴角度及以桌面装配系表示的 TCP 毫米坐标。夹爪开度依据电机角度与标称上限的比值，不能当作毫米夹距。点击「设备诊断」打开只读弹窗，查看设备状态、关节角、夹爪、电机、控制器、相机和 MoveIt 当前姿态检查结果。运动检查单列。仅在底层电机和运动单元正常时省略已知的夹爪 SDK 误报。闭合时微小负值显示为 0，低于模型下限超过 0.002 rad 仍提示异常。可在弹窗中重新检测。

单击「开启控制」后立即连接机器人并申请 SDK 控制权，进入关节控制模式，不发送运动计划。页面显示「已接管」后才能提交动作。申请期间可取消。空闲 25 秒、退出控制或失联后释放，下一次须手动开启。每段动作重新取得 ready 起点和一次性令牌，使用实时关节反馈，逐点执行 MoveIt 检查。操作记录的开始执行时间从提交命令算到执行端报告 begin，实际电机响应另有延迟。

- 关节滑块在该侧关节限位内预览绝对角度，释放后确认。加减按钮可微调 0.1°、0.5° 或 1°。滑块和微调的规划 TCP 速度参数分别为 90 和 25 mm/s。
- 夹爪开度统一为 0 至 1，步长 0.001。0 闭合，1 对应原厂模型上限 1.526 rad。点击设定并确认才执行。桌面网页会话采用梯形速度曲线，夹爪短行程最短 0.34 秒，全行程约 1.37 秒，均包含末端反馈等待。切换机械臂会重置目标。执行端需支持独立的 desktop_opening 计划。
- 大按钮「双臂回零」依次执行左臂和右臂六关节归零，规划 TCP 速度参数为 90 mm/s，不改变夹爪。每段独立检查，左侧未确认则不启动右侧。执行中断时可能只完成部分动作。

没有自动回零、急停恢复、底盘、升降或任意 SDK 调用入口。

动作前确认人员、设备、线缆及容器与运动范围无冲突，安排人员看护物理急停。工位模型不识别临时障碍。Esc 或停止动作会取消本网页任务并退出网页控制，无法停止其他客户端。切换到后台请求释放，网页续约失联 5 秒超时，执行端另设心跳。网络和进程调度均可能延迟。急停按钮调用原厂 EmergencyStop，网络急停不能替代物理急停。不要在带载状态依赖网页维持夹持。服务内存仅保留最近 40 条操作记录。

## 关节限位与主相机支架

滑块两端显示当前设备配置中的规划范围，按 0.1° 步长向内取整。设备诊断中对比运行 URDF 限位。J1 标称角度约 ±160°，该范围不能保证每种姿态下都可达。左右臂向内转动时方向相反。

主相机支架来自 [FX001 原厂装配](https://github.com/X-Square-Robot/sdk_robot/tree/fb48e143f78251ffc7fff12bd727f7e31b21ef38/urdf/desktop/slave)。按 slave_base_link.STL、camera_base_Link.STL、camera_link.STL 及固定变换提取外包框，在装配系内建模底脚、立柱、相机与安装座。立柱标称中心 X 约 30 mm，Y 为 0，截面约 30 × 30 mm。保留 15 mm 的活动连杆检查余量。若支架或线缆布置不同，需要在设备现场配置中补充障碍。网页控制台使用独立碰撞服务，其他控制程序不会自动获得该模型更新。
