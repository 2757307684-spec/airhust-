# AirHUST 2026 梯队任务｜第一至第三关

本仓库记录我在 AirHUST 梯队任务中对 ROS 通信、圆周轨迹控制与人工势场法避障的学习和实现。下面是按**验收展示顺序**整理的代码入口，不需要从头逐个翻文件夹。

## 一眼找到每关的主要代码

| 关卡 | 核心内容 | 展示时直接打开 | 补充材料 |
| --- | --- | --- | --- |
| **第一关** | ROS 基础通信、持续设定点、障碍物距离判断 | [**flight_node.cpp**](code_stage1/drone_bringup/src/flight_node.cpp) | [第一关问答](code_stage1/README.md) |
| **第二关** | MAVROS 状态与指令、圆周轨迹、里程计反馈、异常处理 | [**template.cpp**](code_stage2/template%202/src/template.cpp) | [template.h](code_stage2/template%202/include/template.h) · [参数 YAML](code_stage2/template%202/config/template.yaml) · [第二关问答](code_stage2/README.md) |
| **第三关** | 点云处理、人工势场法、机体系到 ENU 坐标变换 | [**avoidance.h**](code_stage3/template/include/avoidance.h) | [avoidance.cpp](code_stage3/mission/src/avoidance.cpp) · [避障参数](code_stage3/mission/config/avoidance.yaml) · [第三关问答](code_stage3/README.md) |

## 个人展示时的阅读顺序（约 4–5 分钟）

### 第一关｜ROS 基础通信（约 45 秒）

打开 [flight_node.cpp](code_stage1/drone_bringup/src/flight_node.cpp)：

- **第 16–22 行**：`ros::Rate(10.0)`、向 `/drone/setpoint` 创建 Publisher、订阅 `/drone/sensor/obstacle_distance`。
- **第 24–28、35–42 行**：设置 1.5 m 目标高度，障碍距离小于 0.5 m 时修改目标高度；更新时间戳、发布设定点、处理回调。
- 解释：`subscribe` 注册回调、`spinOnce` 处理回调、`publish` 发出设定点；`advertise(...,10)` 的 10 是队列长度，`Rate(10.0)` 才是期望 10 Hz。

### 第二关｜MAVROS 通信与绕圈任务（约 2 分钟）

打开 [template.cpp](code_stage2/template%202/src/template.cpp)：

- **第 33–48 行**：ROS 初始化、订阅 `/mavros/state` 与里程计、发布 `/mavros/setpoint_raw/local`、创建模式切换与解锁 Service Client，主循环 20 Hz。
- **第 55–76 行**：圆心默认 `(2,0)`，半径 `1.0 m`，理想周期 `30 s`，前视角 `0.30 rad`，超时 `90 s`；参数可由 YAML 加载。
- **第 184–215 行（case 2）**：飞往圆周起点，检查状态并初始化实际角度和计时器。
- **第 218–318 行（case 3）**：计算 `dx,dy`、`atan2`、相邻位置反馈的角度增量 `delta`、累计角度 `total_angle`；用时间角度与前视角限制目标点推进；用 `sin/cos` 生成目标；检查完成与异常。
- **第 319–340 行**：正常悬停、降落与异常停止 `case 6`（不是紧急迫降）。

需要解释回调或位置目标时，再打开 [template.h](code_stage2/template%202/include/template.h)：**第 18–48 行**是状态及里程计回调，**第 54–79 行**是位置目标函数和 `type_mask`。

### 第三关｜人工势场法与调试（约 1 分 45 秒）

先打开 [avoidance.cpp](code_stage3/mission/src/avoidance.cpp)：

- **第 67–88 行**：初始化避障节点，订阅飞控状态、里程计和 `/cloud_registered` 点云，并发布控制设定点。
- **第 226–255 行（case 2）**：调用 `collision_avoidance()`，采用水平速度目标和高度位置目标。

然后打开 [avoidance.h](code_stage3/template/include/avoidance.h)：

- **第 46–53 行**：`rotation_yaw()` 将二维避障向量按偏航角旋转至世界坐标轴。
- **第 55–73 行**：从点云方向 bin 中寻找最近障碍物。
- **第 78 行起**：目标吸引、障碍排斥、速度合成和限幅。

最后可打开 [avoidance.yaml](code_stage3/mission/config/avoidance.yaml) 展示参数：`R_outside=2.3 m`、`R_inside=0.9 m`、`z_band=0.25 m` 等。

## 当前验证情况

- **第一关**：提交了 `drone_bringup` 相关代码和学习问答；完整端到端仿真结果需以实际运行记录为准。
- **第二关**：实现了个人圆周任务逻辑，但未提供可确认完整稳定绕圈成功的运行证据。
- **第三关**：避障工程曾成功编译，也进行了点云和控制调试；仍存在点云过滤、人工势场法局部极小值等问题，尚未确认完整无碰撞通过。

**说明**：第三关有两个 ROS 功能包：`mission` 中的 `src/avoidance.cpp` 是运行入口，`template/include/avoidance.h` 中存放主要算法函数；它们不是两份互相重复的避障程序。

## ROS 项目文件怎么读？

| 文件/目录 | 作用 |
| --- | --- |
| `src/*.cpp` | 程序的主要执行逻辑 |
| `include/*.h` | 数据结构、回调函数、辅助算法 |
| `config/*.yaml` | 控制参数 |
| `launch/*.launch` | 启动已编译的节点、加载参数；**不是编译器** |
| `CMakeLists.txt` | 定义如何编译和链接程序 |
| `package.xml` | 定义 ROS 包及其依赖 |
| `README.md` | 用于说明任务、学习内容和验证情况 |

老师的原始任务资料见 [AirHUST 2026 教学仓库](https://github.com/HarryGit-HUST/airhust_tutorial2026_ws)。
