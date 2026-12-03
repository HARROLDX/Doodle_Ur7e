# 真机运行指南

适用于课程工作站上的 UR7e、腕部 D435i 和 ROS 2 Humble。首次部署按第 2–5 节建立工位基准。已标定的工位从第 6 节开始，每次先回固定起点再识别纸面。真机运动由现场操作者监督，另一人负责急停。

## 1. 已验证方案与夹笔基准

**今后统一夹法：笔尾（远离笔尖的一端）直接抵住法兰盘，再由夹爪夹紧。** 保持笔轴沿腕部 +Z，检查笔尖横向偏移和夹持牢固程度。不要把“抵住法兰盘”理解为笔尖接触法兰盘。

这个机械止挡用于重复定位。同一支笔、同一支架和夹爪安装可沿用已核验参数；换笔、磨损、笔尖伸缩、偏心或支架移动后仍须复核。不能仅凭抵住法兰盘就假定所有笔的 TCP 相同。

当前工位参数如下。

| 项目 | 数值/行为 |
| --- | --- |
| 有效 TCP | `tip_in_link: [0.0, 0.0, 0.259]` m，以 `wrist_3_link` 表达 |
| 落笔 | `--hover 0`，沿标定纸面定位，无负下压 |
| 滑块 | 当前默认 100%，按规划限速运行；11 月 24 日成功试画使用 80% |
| 原轨迹限速 | 关节 0.10 rad/s、加速度 0.20 rad/s²、笔尖 0.015 m/s；滑块再缩放 |
| 抬笔 | 15 mm |
| 起点允许距离 | `motion.max_approach: 0.20` m |
| 计时 | `motion.geometry_tip_timing: true`，双 URDF 保守速度界 |
| 每次执行 | 从实时状态重新完整规划、检查碰撞；不重放旧轨迹 |
| 起止流程 | 回到保存的关节起点 → 重新配准四码 → 执行笔画 → 末笔抬起 |

259 mm 是本工位的**有效参数**：间隙核验得到约 264 mm，最后总修正 5 mm 后成功接触试画；不是在 259 mm 基础上继续向下压 5 mm，也不是独立 pivot TCP 标定结果。后续若仍有间隙，应检查笔、相机和纸面，不持续盲目增加补偿。没有笔压闭环，不允许负 hover 硬压桌面。

最终本地记录 `runs/smiley-contact-20261124-140300/plan.json` 为 `executed: true`，223 点、名义轨迹约 262.6 秒；80% 滑块下绘画约 5 分 28 秒，加返回起点通常合计约 6 分钟。操作者确认执行成功。此结果仅代表这支笔和本工位，不代表所有安装均已验证。

## 2. 容器、安装与更新

宿主机的新终端先进入容器：

```bash
distrobox enter ros2
```

已在容器、能运行 `ros2` 时，不要再次调用 `distrobox`。各容器终端均进入项目并加载环境：

```bash
cd ~/ros_workspaces/Doodle_Ur7e
source /opt/ros/humble/setup.bash
source install/setup.bash
```

保留课程分配的 `ROS_DOMAIN_ID`、`EE106_UR_ROBOT_NAME`、`EE106_UR_ROBOT_IP`。不从其他工位复制，也不把隔离测试域 231 用于真机。

首次部署才需要：

```bash
cd ~/ros_workspaces
git clone https://github.com/HARROLDX/Doodle_Ur7e.git
cd Doodle_Ur7e
sudo apt-get update
sudo apt-get install python3-opencv python3-numpy python3-scipy python3-yaml python3-pil ros-humble-cv-bridge
bash scripts/build_lab.sh
source install/setup.bash
test -f config/local.yaml || cp config/lab.yaml config/local.yaml
```

课程镜像还须有 `ur7e_utils`、支持 ur7e 的 `ur_description`/`ur_moveit_config`、`realsense2_camera`、`ros2bag`。私人仓库需要自己的访问权限。模板值和 `verified: false` 不可当作现场事实；按[标定说明](docs/calibration.md)配置。

已有副本先保留自己的修改，适合快进更新时使用 `git pull --ff-only`，随后构建。不要覆盖 `config/local.yaml`。

## 3. 启动唯一的驱动、相机与 RViz

接好 D435i USB 3 数据线；只保留一套驱动、一个相机节点和一个 RViz。已有相应进程时不要重复启动。

终端 A：**夹笔之前**启动并保持运行：

```bash
ros2 run ur7e_utils enable_comms
```

这个命令初始化时会开合夹爪。已经持笔时先安全取下笔，不为普通 ROS 超时持笔重启通信。

终端 B：

```bash
ros2 launch doodle_ur7e bringup.launch.py config:="$PWD/config/local.yaml"
```

它启动相机、MoveIt/RViz、腕部相机 TF，不发送绘画轨迹。已有相机用 `camera:=false`；已有 MoveIt/RViz 用 `moveit:=false`；已有正确唯一的安装 TF 用 `mount:=false`。不要叠加 Lab5/Lab7 的相机 TF、抓取或视觉伺服节点。

如果启动时没接相机，连接后相机可恢复，但 mount 可能已经超时退出；确认没有同类 TF 发布者后，仅补启：

```bash
ros2 run doodle_ur7e doodle --config config/local.yaml mount
```

RViz 中添加 `Image`，topic 选 `/camera/camera/color/image_raw`，Reliability 选 `Best Effort`，即可看 RealSense 彩色视角。保留现有窗口，不重复打开相机。

## 4. 夹笔、Freedrive 与恢复

终端 C：以下同一命令交替开/合，每次只调用一次并观察：

```bash
ros2 service call /toggle_gripper std_srvs/srv/Trigger '{}'
```

确认夹爪打开 → 笔尾直接抵住法兰盘并对齐 → 闭合夹爪 → 检查笔不滑动、手已离开。随后手动定位：

```bash
ros2 run ur7e_utils freedrive
```

调整到笔尖向下、绘图区附近、相机能看见四码的高位观察姿态。新保存起点建议至少 115 mm 净空，便于先做 100 mm 悬空验收；当前已保存并核验的工位起点无需重录。

按 Ctrl+C 退出 Freedrive，再显式恢复轨迹控制器：

```bash
ros2 service call /controller_manager/switch_controller controller_manager_msgs/srv/SwitchController \
  '{activate_controllers: [scaled_joint_trajectory_controller], deactivate_controllers: [freedrive_mode_controller, forward_position_controller, forward_velocity_controller], strictness: 1, activate_asap: true, timeout: {sec: 5, nanosec: 0}}'
ros2 control list_controllers
```

必须返回 `ok: true`，scaled 控制器为 `active`，Freedrive、forward position/velocity 均非 active。运行脚本不自动切换控制器、不自动夹笔、不 tuck。

## 5. 四码、纸面标定与固定起点

打印 [A4 一体式纸板](docs/print/ur7e_drawing_board_A4.pdf)，实际尺寸 100%；核对黑色码边长 25 mm、中心距 150 mm。使用 `DICT_4X4_50` 的 ID 0–3，不是 Lab7 的 5X5 字典。

```bash
python3 scripts/check_markers.py
```

默认读取 90 帧新鲜唯一图像，输出每个 ID 的检出次数和“四码同时出现”帧数。没有图像查 USB，少码先调视野。

初始化或配置变化后：

```bash
ros2 run doodle_ur7e doodle --config config/local.yaml scene
ros2 run doodle_ur7e doodle --config config/local.yaml doctor
```

`scene` 更新本项目碰撞盒；`doctor` 检查静止状态、姿态、控制器、场景、图像和曝光时刻 TF。二者不发运动。桌面、笔身、相机支架等包络必须与实物相符，不删除障碍物或关闭碰撞来让规划通过。

**首次建立基准或更换工位时**，在保存的高位姿态获取原始视觉标定：

```bash
mkdir -p runs
trial_dir=$(mktemp -d runs/trial-XXXXXXXX)
trial_paper="$trial_dir/paper.yaml"
ros2 run doodle_ur7e doodle --config config/local.yaml calibrate --output "$trial_paper"
```

标定用 12 帧求纸面，输出为 `verified: false`。保留原始文件。核验后将带实测高度的基准另存为 `runs/paper.yaml`，保留原始 `captured_unix`，用 `raw_calibration_file` 指向原始文件，`measured_vertical_clearance_m` 记录起点实测垂直间隙，记录核验方法并设为已核验。本工位已有 0.120 m 基准。更换笔、夹法、相机支架或桌面后重新核验。

准备小脸笔画，不移动机器人：

```bash
ros2 run doodle_ur7e doodle prepare images/external/smiley.png --output runs/smiley
```

白边高对比线稿优先沿每条墨迹的内外边界连续描一圈，曲线按形状保留顶点。照片与不适合闭合描边的线稿沿用扫描算法。更换算法后从原图重新运行 `prepare`，已有的其他 `strokes.json` 保留原笔画。

所有图案共用 `paper.center_strokes: true` 的默认设置。程序将所有实际笔画的包围盒中心对齐四码几何中心（当前纸板坐标 75 mm、75 mm），保持图案尺寸和方向。

首次建立工位时，处于上述高位并完成配置/纸面核验后保存起点：

```bash
python3 scripts/save_drawing_start.py --paper runs/paper.yaml
```

这只保存静止姿态，不移动；默认输出 `runs/drawing_start.json`，已存在时拒绝覆盖。不要把绘画末端姿态覆盖到已验收起点。确需新起点时使用不同 `--output`，并重新悬空验收。

当前日常流程需要的文件：

| 用途 | 默认文件 |
| --- | --- |
| 现场参数 | `config/local.yaml` |
| 已核验的桌面基准 | `runs/paper.yaml` 及其引用的原始视觉标定 |
| 保存的高位起点 | `runs/drawing_start.json` |
| 小脸笔画和预览 | `runs/smiley/strokes.json`、`preview.svg` |

新克隆需要在工位创建现场参数、起点和标定文件。当前工位的固定起点于 12 月 3 日实测，笔尖垂直离纸 120 mm。

## 6. 从固定起点绘画

完成上述准备后，在容器项目目录运行：

```bash
bash scripts/run_smiley_from_start.sh
```

脚本检查输入、确认 100% 滑块，从当前姿态保持手腕朝向抬笔，到两端较高净空再加 15 mm 处绕笔尖对正，然后平移、下降并核对实测关节已回到固定起点。返回可从工作区内不同位置与朝向规划，全程检查碰撞、净空、关节连续性和末端配置。单独保存起点和直接画图的初始角度容差默认 30°。

到位后自动读取 12 帧四码，按新观测更新纸面 XY 和朝向，在已核验桌面上居中绘画。起点垂直间隙与实测值允许相差 2 mm。纸面四角分别与原始视觉基准比较，每个角允许相差 3 mm。同一桌面平移、旋转纸张后按此流程直接启动。缺码、纸面升降或工具设置不符时停止检查。这里的 12 cm 是固定起点离纸间隙，绘画时使用 `hover=0`，抬笔 15 mm。

要先只看返回路径：

```bash
python3 scripts/return_drawing_start.py --paper runs/paper.yaml
```

只返回，不画图：

```bash
python3 scripts/return_drawing_start.py --paper runs/paper.yaml --execute --supervised
```

单独规划接触小脸，不执行：

```bash
ros2 run doodle_ur7e doodle --config config/local.yaml draw \
  runs/smiley/strokes.json --paper "$trial_paper" \
  --hover 0 --output runs/smiley-contact-plan
```

若已另行获得本次实物核验过的纸面，可用以下显式覆盖方式，跳过自动配准：

```bash
PAPER_FILE="$trial_paper" START_FILE=runs/start-new.json \
  bash scripts/run_smiley_from_start.sh
```

还可通过 `CONFIG_FILE`、`STROKES_FILE` 指定其他本地配置/笔画。返回脚本也有 `--config`、`--paper`、`--start` 参数；新图案须重新检查规划。

新笔或新工位先做 100 mm → 50 mm → 按需更低正高度 → 接触验收；使用 CLI 的 `--hover 0.10`、`0.05`、`0`，每一级先规划、再由现场验收。CLI 默认仍是 100 mm，当前脚本显式传 0。不要对新工位直接使用本次接触参数。

每次创建独立的 `runs/drawing-XXXXXXXX/`，其中保存返回报告、自动配准产生的纸面和 `execution/plan.json`。只有绘画 action 成功终止才写 `executed: true`。

### 更换图案

新图案可以先通过 `prepare` 生成笔画，查看输出目录中的 `preview.svg`，再把 `STROKES_FILE` 指向同目录的 `strokes.json`。使用日常基准时，清除上一轮终端可能留下的 `PAPER_FILE`，让脚本在回到起点后重新识别纸面。

```bash
# 容器内，先将自己的线稿路径赋给 image_file
ros2 run doodle_ur7e doodle prepare "$image_file" --output runs/my-drawing
# 查看预览并完成现场准备后，此命令会驱动真机
PAPER_FILE= STROKES_FILE=runs/my-drawing/strokes.json bash scripts/run_smiley_from_start.sh
```

### 12 月 3 日《蒙娜丽莎》试画

本次使用 73 笔线稿、0.8 mm 笛卡尔规划步长和 100% 滑块。机械臂回到 120 mm 高位起点后读取 12 帧四码，四角最大偏差为 2.06 mm。操作者此前在低位实测笔尖离纸约 4 mm，因此本次在**新配准的平面上沿底座 Z 方向下移 4 mm，一次**，使用 `--hover 0` 绘画。259 mm 有效 TCP 与这项纸面修正分别记录。日常一键脚本使用配置的基准高度，该试验使用单独的接触面文件。

原工位的复现命令如下，依赖本地保存的肖像笔画、笔配置、核验过的接触面及其引用的原始配准文件。纸板支撑、夹笔或相机安装发生变化时，按第 5 节重建基准。先在另一终端按第 7 节启动记录。下面的命令会驱动真机。

```bash
(
  set -eo pipefail
  profile=runs/mona-lisa-contour/portrait.local.yaml
  strokes=runs/mona-lisa-contour/strokes.json
  previous=runs/mona-lisa-4mm-19HyhTzo
  for input in "$profile" "$strokes" "$previous/paper-contact.yaml" \
    "$previous/paper-registered.yaml" runs/drawing_start.json runs/paper.yaml; do
    test -r "$input" || { echo "缺少本地试验文件 $input"; exit 1; }
  done
  trial=$(mktemp -d runs/mona-lisa-XXXXXXXX)
  slider=$(timeout 15s ros2 service call /io_and_status_controller/set_speed_slider \
    ur_msgs/srv/SetSpeedSliderFraction '{speed_slider_fraction: 1.0}')
  [[ "$slider" == *'success=True'* ]] || { echo "$slider"; exit 1; }
  python3 scripts/return_drawing_start.py --config "$profile" --start runs/drawing_start.json \
    --paper "$previous/paper-contact.yaml" --output "$trial/return.json" --execute --supervised
  ros2 run doodle_ur7e doodle --config "$profile" calibrate \
    --reference-plane runs/paper.yaml --output "$trial/paper-registered.yaml"
  python3 scripts/reuse_contact_plane.py --registration "$trial/paper-registered.yaml" \
    --contact-reference "$previous/paper-contact.yaml" --output "$trial/paper-contact.yaml"
  ros2 run doodle_ur7e doodle --config "$profile" draw "$strokes" \
    --paper "$trial/paper-contact.yaml" --hover 0 --output "$trial/execution" --execute --supervised
)
```

执行报告记录了 499 个轨迹点、完整路径比例 `1.0`、规划时长 546.7 秒和 `executed: true`。回位与绘画均已完成。相机记录了试验开始后的 61.5 秒（387 帧），随后 rosbag 因 SQLite 锁冲突退出。本次记录可用于检查开头的动作，整幅成画效果需查看实物。

## 7. 记录与结束

如需调参记录，先在独立容器终端启动：

```bash
python3 scripts/record_trial.py --output "runs/record-$(date +%Y%m%d-%H%M%S)" --duration 1200
```

它只记录 RealSense MP4、逐帧 ROS/接收时间戳、关节/控制器/TF/力反馈 rosbag 和输入快照，不发送运动。默认 20 分钟自动结束；看见 `VIDEO_RECORDING_READY` 并核对 rosbag 日志后，再在另一终端执行画图。视频标称 10 fps，实际时间对齐以 CSV 为准。Ctrl+C 停止此记录器不会取消其他终端的绘画。

使用其他图案时，给记录器传入本次的 `--config`、`--strokes` 和 `--paper`。若在回位后才生成最终接触面，将该文件与执行报告保存在同一试验目录。录制期间通过 ROS topic 查看状态，等记录器退出后再打开 rosbag 数据库。

记录结束后，终端会打印项目 `videos/` 下的 MP4 归档路径。各次录像独立命名，试验目录仍保留原录像、时间戳、rosbag 和参数。

停止绘画时，在**绘画终端**按 Ctrl+C，等待取消终态并确认机器人停稳。不用 Ctrl+Z，不叠加运动命令；终态未确认、明显顶纸/弯笔或状态不明时立即物理急停。

结束后先安全离桌、取下笔，确认归位路径无遮挡，再手动：

```bash
ros2 run ur7e_utils tuck
```

急停后先排除原因、按课程流程释放急停并保持原通信运行，再由现场操作者运行 `ros2 run ur7e_utils reset_state`。不要持笔重启会开合夹爪的 `enable_comms`。

## 8. 常见问题与开发验证

- `distrobox: command not found` 且能运行 ros2：通常已在容器内，不要重复进入。
- `complete measured config verification`：配置或纸面未核验；检查实物，不直接翻验证开关。
- 只读控制器/场景查询超时：有限重试一次，两次失败即停止。运动 action 不自动重试；不为此重启通信。
- `robot must be stationary`：先确认正在执行的任务并等待/正确取消，再重试。
- 取消后低位返回：计算净空至少 1 mm，首段只上抬；两套 URDF 校验插值全过程保持正净空。已接触/压住纸面或净空不明时，应由现场操作者处理，不能强行返回。
- `incomplete path`、起点过远或姿态不符：调整姿态/环境并重规划，不接受部分路径。
- 相机/TF 时间戳异常：检查唯一相机和安装 TF；不改用最新 TF 代替曝光时刻 TF。

图片/GPT入口见 [Baymax](docs/baymax.md)，测量见 [标定说明](docs/calibration.md)，尺寸见 [打印说明](docs/print/README.md)，来源见 [third_party](third_party/README.md)。

开发测试在容器运行 `bash scripts/test_humble.sh`，其 localhost/domain231 与真机隔离。实际模型离线检查为 `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=231 python3 scripts/verify_moveit.py`，不连接驱动或发送 action。测试和规划通过不替代现场验收。
