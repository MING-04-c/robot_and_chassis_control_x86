# 路线存储

当前统一默认目录：运行此软件的工作区 `ros_ws/routes`，自动定位，不依赖用户名、主机名或终端当前目录。
robot电脑和tiema电脑各自保存到自己的工作区，不再写死/home/robot。

自定义录制目录：`ros2 launch robot_task_control record_route.launch.py routes_dir:=/绝对路径/routes`。
也可修改录制配置的routes_directory；默认routes表示当前工作区的routes，支持绝对路径。
录制与其他任务需要统一使用自定义根目录时，在启动终端设置 `export ROBOT_ROUTES_DIR=/绝对路径/routes`。
主配置标准路线保持 `routes/standards/route_01/standard_route.json`，会使用同一目录解析。
显式配置的绝对路径优先；routes_dir只影响该次录制，不会自动改写主任务配置。
录制启动前先验证存储目录可写，失败时不启动底盘/相机动作，不需要用sudo运行ROS。

- `recordings/last_route.json`：前进原始记录，录制下一轮时会更新；停稳并封存后才可用于对应路线返程。
- `recordings/last_station_log.json`：最近运行的站点日志，可能与旧路线不是同一轮，不作为路线标定。
- `recordings/snapshots/`：停稳后封存的不可变返程快照，由 save_route 自动创建。
- `standards/route_01/standard_route.json`：主任务当前默认选用的标准路线。
- `standards/<路线名>/versions/`：该命名路线的原始文件、质量报告、CSV和预览历史。
- `standards/shuttle_test_01/`：保留的旧实车基线路线，未直接作为主配置的默认名称。

## 2026年11月22日检查

原项目内 shuttle_test_01 的标准及原始记录结构校验通过：107点、2.071197米，5条站点事件。
事件为出发横线的忽略/通过记录、终点横线的检测/到站记录，并非5个不同站点。
没有额外的中途到站事件；不能据此认为已录好多个中途检测站。
版本 raw_route.json 与标准记录中的 raw_sha256 匹配。

原主配置默认使用工作区外的 `~/.ros/line_follow/standards/route_01/standard_route.json`。
本次将这个完整命名目录及两份历史版本复制到项目内，保留原文件，继续使用 route_01，避免切换实际轨迹。
当前 route_01 与 shuttle_test_01 的轨迹点和站点事件相同；不是新录制或已验证的多站路线。
其两个历史版本分别为108点/2.174725米、107点/2.071197米，均通过结构检查。
旧的 last_route.json、last_station_log.json 同时原样复制到 recordings，原文件仍保留。
运行数据会在后续录制时更新，不应将旧记录直接视为当前车辆位置对应的返程路线。

归档JSON中的 standard_route.version_dir 保留原生成位置，属于来源追溯信息；
运行时按当前指定的标准JSON读取轨迹，不依赖这个旧元数据目录能否访问。
保留历史原始字节，不改写原始记录或其校验和。
结构有效只代表格式和连续性通过，不代表当前场地、相机安装、路线或实体停车位置仍匹配。

## 新录制及发布

现在只需一个命令。先退出其他底盘/robot_task任务，确认机械臂已收在行车位、CAN已配置、起步横线可见：

```bash
source scripts/robot_env.bash
ros2 launch robot_task_control record_route.launch.py
```

该命令会真实行驶：设备就绪→停稳→起步对齐→沿蓝线前进并录制→中途站停稳5秒后自动继续→终点停车→
轮速连续停稳1秒→自动封存和质量检查→发布标准路线→自动倒车→中途站停稳5秒后自动继续→起点停稳完成。
不需要再调用enable、resume、save_route或手动发布Python；一轮完成后保持停车，不自动重复。
不启动机械臂、测厚和深度相机；录制时操作员必须事先收好机械臂。
沿途事件随原始记录保存，识别不明、输入失效或保护故障仍停车；不是远处见到横线就直接越过。
无效记录保存失败或质量检查失败时保持停止，不更新上一版标准，不自动倒车。

默认原始记录为 recordings/route_01.json，停稳快照在 recordings/snapshots/，
标准为 standards/route_01/standard_route.json；每次成功发布都保留versions历史。
自动使用的名字与主任务默认route_01一致，下一次启动主任务即读取新标准；已运行的任务不会热切换。
标准在终点停稳后、倒车前发布，返程故障不会删除已经合格保存的前进标准。
结构检查通过不代表返程实测通过或场地位置经过标定。

配置在 robot_task_control/config/recording/route_recording.yaml：录制速度0.03m/s、倒车上限0.05m/s，默认显示画面。
中途站停留时间为intermediate_stop_seconds: 5.0，计时依赖新鲜、有效且连续静止的轮速反馈。
默认回起点、不追加充电搜索；需要充电确认时可修改该配置的charging_mode为true。
这份录制配置独立于生产重放配置；控制器仍使用同一套循迹、横线、CAN和停车保护。
需要新名称时：`ros2 launch robot_task_control record_route.launch.py route_name:=route_02`。
新名称不会改写主任务选路；需要改用route_02时另改robot_task.yaml的standard_route_file。
只校验、不启动设备：`ros2 launch robot_task_control record_route.launch.py validate_only:=true`。
更新源码配置和启动文件后需重新构建并加载环境；默认相对路径随工作区迁移，自己指定的绝对路径需自行核对。
原独立line_follow.launch.py保留作专项调试，仍不自动倒车，不再作为推荐的一键录制入口。
