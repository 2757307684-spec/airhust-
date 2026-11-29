第二关：Template、反馈控制与绕圈任务——逐题回答
任务资料： 老师的第二关练习与绕圈任务
说明： 本文按练习问题顺序作答；其中绕圈方案属于已讨论的个人设计，不表示完整绕圈演示已通过。

本关目标与程序流程
在 ROS + MAVROS + PX4 SITL 环境中，理解 template 的订阅/回调 → 更新状态 → 任务状态机 → 持续发布设定点，再设计圆周轨迹与完成判定。

任务主流程：起飞准备 → 前往圆周起点 → 绕圈 → 悬停 → 降落。
一、`case 2` 为什么切换到 case 3？
1. mission_pos_cruise() 何时返回 true？
在 case 2 中，程序调用位置任务函数，例如 mission_pos_cruise(4.0, 0.0, ALTITUDE, 1.57, err_max)。函数判断无人机实际位置与目标位置的 X、Y、Z 误差和偏航角 yaw 误差是否同时处于允许范围。要注意函数可能使用记录的起飞初始位置作为偏移量，具体以个人代码为准。满足全部条件后才返回 true，主程序通过 mission_num = 3 改变状态。通常要到下一轮主循环才进入 case 3。

我理解到：到达目标位置不等于任务完成；如果机头朝向仍未满足要求，就继续在当前 case 调整，而不是直接进入下一关任务。
2. local_pos.pose.pose.position.x/y/z 何时更新、由谁更新？
MAVROS 在 /mavros/local_position/odom 发布里程计消息。`subscribe()` 注册这个话题和 local_pos_cb() 回调；当主循环通过 ros::spinOnce() 等机制处理回调时，`local_pos_cb()` 才将最新消息写入 local_pos。因此更新者是回调函数，不是 subscribe() 自动对变量赋值，也不是 spinOnce() 主动计算新位置。
3. 函数返回 false 时发生什么？
本轮不执行 mission_num = 3，保持当前任务编号 2。`break` 结束本轮的 switch 分支，外层 while 仍运行：继续发布设定点、处理回调、按循环频率休眠；下一轮仍然进入 case 2，直到到达条件满足为止。
二、从位置控制改为速度控制
4. 要使用速度指令，应该填写哪些字段？
速度控制要将 setpoint_raw.velocity.x / y / z 填入本轮计算出的速度；`type_mask` 要屏蔽不使用的位置和加速度字段，保留需要使用的速度字段。老师讲义给出的示例：
setpoint_raw.type_mask = 1 + 2 + 4 + 64 + 128 + 256 + 2048;
setpoint_raw.coordinate_frame = 1;
setpoint_raw.yaw = 0.0;
setpoint_raw.velocity.x = vx;
setpoint_raw.velocity.y = vy;
setpoint_raw.velocity.z = vz;
掩码中的 1+2+4 忽略 XYZ 位置；`64+128+256` 忽略三轴加速度；`2048` 忽略 yaw_rate；没有忽略 8+16+32，所以速度字段被使用。`512` 是力模式标志，不是普通的“忽略速度”开关。`coordinate_frame=1` 的 MAVROS 消息约定是本地 NED 枚举值；实际 ROS 本地坐标与 MAVLink 坐标的转换由 MAVROS 负责，不能把数值直接当作机头前后方向。
5. 怎样由当前位置计算目标速度？
采用 P 控制：
\[
e_x=x_{target}-x_{actual},\qquad v_x=k_p e_x
\]
Y 方向相同；高度控制根据具体任务独立设计。比如目标 x=4，`k_p=0.5`，当前 x=1 时 v_x=1.5 m/s；到 x=3 时 v_x=0.5 m/s。这个例子说明越接近目标，控制速度越小。这些是未限速前的指令值，不等于实际测得的飞行速度。
6. 怎样限速？为什么分别限速与合速度限速不同？
可先计算水平方向合速度 v = sqrt(vx*vx + vy*vy)，若大于限速 v_max，就把 vx、`vy` 按比例缩小：
float horizontal_speed = std::hypot(vx, vy);
if (horizontal_speed > v_max && horizontal_speed > 1e-6f) {
    float scale = v_max / horizontal_speed;
    vx *= scale;
    vy *= scale;
}
如果只把 vx、`vy` 各自限制到 1 m/s，那么 (1,1) 的合速度仍为 sqrt(2) ≈ 1.41 m/s，未达到总速度不超过 1 m/s 的要求。
7. 到达目标后怎样停止？
在满足目标位置及 yaw 误差条件时，将 velocity.x/y/z 设为零，并继续发布零速度指令。飞控需要收到指令并实际减速，因此不是程序赋零后物理速度立即归零。然后按任务状态机转入下一个阶段。
8. 速度计算应该放在什么位置？
应在对应任务 case 或任务辅助函数的循环控制逻辑中，基于本轮最新的 local_pos 重新计算误差、更新速度、限速并发布。`spinOnce()` 负责处理回调，但还需要控制逻辑主动用更新后的变量再计算目标速度。
9. 如果速度只计算一次会怎样？
例如初始 x=1、目标 x=4，用 P 控制算出 1.5 m/s 后不再重算，之后即使无人机到达目标仍在发送旧速度，可能冲过目标。应每轮根据反馈重新计算，接近目标时自动减速。这是闭环反馈控制的关键。
三、绕圈任务设计
10. 选择什么方案，为什么？
我学习并讨论的是基于时间推进的圆周目标 + 实际位置前视限制的组合方案。用时间计算理想目标角度，用当前位置约束目标领先距离，避免目标点走得太快而无人机跟不上。相较于离散航点，该方案目标可以更连续；但需要特别处理实际进度与完成判定。目前不宣称已有稳定完成一圈并降落的演示。
11. 如何生成圆周目标？
设圆心 (cx,cy)、半径 r、飞行高度 h，则：
\[
x=c_x+r\cos\theta,\qquad y=c_y+r\sin\theta,\qquad z=h
\]
通过不断改变 theta 生成新目标。时间推进可取 theta_nominal = theta0 + 2*pi*(t-t0)/T。为了避免目标过度领先，可以利用实际位置角度 phi 和前视角 delta 约束目标推进。所有位置必须放在一致的坐标参考下解释，特别是要注意老师任务函数可能添加起飞初始位置偏移。
12. 如何判断真实绕完一圈？
不能只看理想目标角度变化 2*pi；要根据实际位置相对圆心计算：
\[
\phi=\operatorname{atan2}(y-c_y,x-c_x)
\]
相邻时刻做角度展开（unwrap），把越过 -pi/pi 边界的角度增量恢复为连续变化，再累计真实转角；真实累计角度达到约 2*pi 且回到起点附近，才能认定完成一圈。还应考虑轨迹半径偏差和任务超时。
13. YAML 中有哪些参数？
本次学习方案中使用或讨论过的示例参数：
参数	示例值	作用
circle_radius	1.0	圆周半径，单位 m
circle_period	30.0	理想绕圈周期，单位 s
circle_lookahead	0.30	前视角，单位 rad
circle_timeout	90.0	超时限制，单位 s


参数需要由程序读取，修改 YAML 后应按启动流程重新加载参数；并不是 YAML 写了某个参数程序就会自动使用它。
14. 调试时遇到了什么问题，怎么处理？
学习过程中遇到 ROS Master 通信失败、PX4/MAVROS 连接不成功、工作空间环境没有加载、`atan2` 角度跳变等问题。主要处理方式是先确认 ROS Master、PX4、MAVROS 各进程与 /mavros/state，再检查话题数据、编译的个人工作空间，最后调整任务控制逻辑。对绕圈进度，我理解到必须使用实际位置反馈而不是仅凭时间判断任务完成。尚未保存可证明完整第二关绕圈成功的演示证据。
四、补充：我在考核练习中已回答的题目
问：为什么不可以只 publish() 一次？
OFFBOARD 依赖持续的外部控制指令流。若停止发送设定点，PX4 可能触发 OFFBOARD 丢失保护并切换模式。另一方面，旧速度不随着位置误差变化，可能冲过目标。
问：有订阅却没有 spinOnce() 会怎样？
在没有其他 spinner / 回调执行线程的情况下，`local_pos_cb()` 不会及时运行，程序使用的 local_pos 就不能根据新位置消息更新。
问：case 2 的位置满足了，只有 yaw 没满足，会进入 case 3 吗？
不会。`mission_pos_cruise()` 仍返回 false，`mission_num` 保持 2；直到位置误差和 yaw 误差全部满足条件，才会进入下个任务阶段。
问：用 P 控制从 x=1 飞到 x=4，k=0.5 会怎样？
- 初始目标速度：`0.5 × (4 - 1) = 1.5 m/s`。
- 到 x=3：目标速度变为 0.5 × (4 - 3) = 0.5 m/s。
- 这是未限幅的目标速度，不是实际测量速度。随着位置误差减小，P 控制主动降低速度。
本人代码与验证说明
个人工程目录：`~/Desktop/stage2_my_ws/src/template/`。

应该上传完整的 template/ 功能包（包括 include/、`src/`、`config/`、`launch/`、`CMakeLists.txt`、`package.xml`），路径放在 code_stage2/template/。

当前报告记录了状态机、反馈控制和绕圈方案的学习过程；尚无可靠证据说明完整绕圈—悬停—降落仿真已经通过。
