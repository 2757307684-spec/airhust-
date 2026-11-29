#include <template.h>

#include <clocale>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

using std::cout;
using std::endl;

// 全局变量定义
int mission_num = 0;
float if_debug = 0;
float err_max = 0.2;
void print_param()
{
  std::cout << "=== 控制参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  if(if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;
}


int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "template");
  ros::NodeHandle nh;

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // 参数读取

  nh.param<float>("err_max", err_max, 0);
  nh.param<float>("if_debug", if_debug, 0);

  // Personal circle parameters. Example values are NOT real-flight approvals.
  double circle_cx = 2.0;
  double circle_cy = 0.0;
  double circle_radius = 1.0;
  double circle_period = 30.0;
  double circle_lookahead = 0.30;
  double circle_timeout = 90.0;
  nh.param("circle_radius", circle_radius, circle_radius);
  nh.param("circle_period", circle_period, circle_period);
  nh.param("circle_lookahead", circle_lookahead, circle_lookahead);
  nh.param("circle_timeout", circle_timeout, circle_timeout);
  if (!std::isfinite(circle_radius) || circle_radius <= 0.0 ||
      !std::isfinite(circle_period) || circle_period <= 0.0 ||
      !std::isfinite(circle_lookahead) ||
      circle_lookahead <= 0.0 || circle_lookahead >= M_PI ||
      !std::isfinite(circle_timeout) || circle_timeout <= circle_period)
  {
    ROS_ERROR("Invalid circle parameters");
    return 1;
  }
  ROS_INFO("Circle settings: r=%.2f m, period=%.2f s, lookahead=%.2f rad, timeout=%.2f s",
           circle_radius, circle_period, circle_lookahead, circle_timeout);
  print_param();

  
  int choice = 0;
  std::cout << "1 to go on , else to quit" << std::endl;
  std::cin >> choice;
  if (choice != 1) return 0;
  ros::spinOnce();
  rate.sleep();
  
  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }
  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();

  // State persists through both preparation and mission loops.
  ros::Time circle_start;
  ros::Time last_odom_stamp;
  double last_phi = 0.0;
  double total_angle = 0.0;
  double circle_cmd_angle = 0.0;
  double hold_x = 0.0;
  double hold_y = 0.0;
  double hold_z = 0.0;

  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if(if_debug == 1)
      {
        if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
        {
          ROS_INFO("Offboard enabled");
        }
      }
      else
      {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    }
    else
    {
      if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
      {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success)
        {
          ROS_INFO("Vehicle armed");
        }
        last_request = ros::Time::now();
      }
    }
    // 当无人机到达起飞点高度后，悬停3秒后进入任务模式，提高视觉效果
    if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
    {
      if (ros::Time::now() - last_request > ros::Duration(1.0))
      {
        mission_num = 1;
 	      last_request = ros::Time::now();
        break;
      }
    }

    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max); 
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }
  

  while (ros::ok())
  {
    ROS_WARN("mission_num = %d", mission_num);
    
    switch (mission_num)
    {
      // mission1: 起飞
      case 1:
        if (mission_pos_cruise(0, 0, ALTITUDE, 0, err_max))
        {
          if(lib_time_record_func(1.0, ros::Time::now()))
          {
            mission_num = 2;
            last_request = ros::Time::now();
          } 
        }
	    else if(ros::Time::now() - last_request >= ros::Duration(3.0))
        {
          mission_num = 2;
          last_request = ros::Time::now();
          lib_time_init_flag = true;
        }
        break;

      // Personal task: reach the circle start point (relative to takeoff origin).
      case 2:
      {
        if (mission_pos_cruise(circle_cx + circle_radius, circle_cy,
                               ALTITUDE, 0.0, err_max))
        {
          const auto &p = local_pos.pose.pose.position;
          if (!flag_init_position || !current_state.connected ||
              !current_state.armed || current_state.mode != "OFFBOARD" ||
              local_pos.header.stamp.isZero() ||
              !std::isfinite(p.x) || !std::isfinite(p.y) ||
              !std::isfinite(p.z) || !std::isfinite(yaw))
          {
            ROS_ERROR("Circle start denied: position/state not ready");
            mission_num = 6;
            break;
          }
          const double ax = p.x - init_position_x_take_off;
          const double ay = p.y - init_position_y_take_off;
          last_phi = std::atan2(ay - circle_cy, ax - circle_cx);
          total_angle = 0.0;
          circle_cmd_angle = 0.0;
          last_odom_stamp = local_pos.header.stamp;
          hold_x = p.x;
          hold_y = p.y;
          hold_z = p.z;
          circle_start = ros::Time::now();
          mission_num = 3;
          last_request = circle_start;
          ROS_INFO("Circle started");
        }
        break;
      }

      // Personal task: continuously send circle targets, using fresh odometry.
      case 3:
      {
        const ros::Time now = ros::Time::now();
        const double elapsed = (now - circle_start).toSec();
        const ros::Time stamp = local_pos.header.stamp;
        const auto &p = local_pos.pose.pose.position;

        // Safe fallback within this example: request a position hold and
        // stop advancing. This is NOT a replacement for FCU failsafes.
        setpoint_raw.type_mask =
            mavros_msgs::PositionTarget::IGNORE_VX |
            mavros_msgs::PositionTarget::IGNORE_VY |
            mavros_msgs::PositionTarget::IGNORE_VZ |
            mavros_msgs::PositionTarget::IGNORE_AFX |
            mavros_msgs::PositionTarget::IGNORE_AFY |
            mavros_msgs::PositionTarget::IGNORE_AFZ |
            mavros_msgs::PositionTarget::FORCE |
            mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
        setpoint_raw.coordinate_frame = 1;
        setpoint_raw.position.x = hold_x;
        setpoint_raw.position.y = hold_y;
        setpoint_raw.position.z = hold_z;
        setpoint_raw.yaw = 0.0;

        const bool valid =
            flag_init_position && current_state.connected &&
            current_state.armed && current_state.mode == "OFFBOARD" &&
            !stamp.isZero() && stamp <= now &&
            (now - stamp).toSec() < 0.5 &&
            std::isfinite(p.x) && std::isfinite(p.y) &&
            std::isfinite(p.z) && std::isfinite(yaw);
        if (!valid || elapsed < 0.0 || elapsed > circle_timeout)
        {
          ROS_ERROR("Circle stopped: stale feedback, FCU state, or timeout");
          mission_num = 6;
          break;
        }

        const double ax = p.x - init_position_x_take_off;
        const double ay = p.y - init_position_y_take_off;
        const double dx = ax - circle_cx;
        const double dy = ay - circle_cy;
        const double radius_error = std::fabs(std::hypot(dx,dy) - circle_radius);
        const bool fresh_odom = (stamp > last_odom_stamp);

        if (fresh_odom)
        {
          const double phi = std::atan2(dy, dx);
          double delta = phi - last_phi;
          if (delta > M_PI) delta -= 2.0*M_PI;
          else if (delta < -M_PI) delta += 2.0*M_PI;
          if (std::fabs(delta) > 0.5 || radius_error > 0.4)
          {
            ROS_ERROR("Circle stopped: pose jump or radial deviation");
            mission_num = 6;
            break;
          }
          total_angle += delta;
          last_phi = phi;
          last_odom_stamp = stamp;
          hold_x = p.x;
          hold_y = p.y;
          hold_z = p.z;
        }

        const double omega = 2.0*M_PI/circle_period;
        const double nominal_angle = std::min(2.0*M_PI, omega*elapsed);
        const double allowed_angle = std::max(0.0,total_angle) + circle_lookahead;
        const double next_angle = std::min(nominal_angle,allowed_angle);
        circle_cmd_angle = std::min(2.0*M_PI,
                                    std::max(circle_cmd_angle,next_angle));

        const double target_x = circle_cx + circle_radius*std::cos(circle_cmd_angle);
        const double target_y = circle_cy + circle_radius*std::sin(circle_cmd_angle);
        setpoint_raw.position.x = target_x + init_position_x_take_off;
        setpoint_raw.position.y = target_y + init_position_y_take_off;
        setpoint_raw.position.z = ALTITUDE + init_position_z_take_off;

        const double start_error =
            std::hypot(ax - (circle_cx+circle_radius),ay-circle_cy);
        const bool completed = fresh_odom &&
            circle_cmd_angle >= 2.0*M_PI - 0.001 &&
            total_angle >= 2.0*M_PI - 0.12 &&
            start_error < err_max && radius_error < err_max &&
            std::fabs(p.z - setpoint_raw.position.z) < err_max &&
            std::fabs(yaw) < 0.1;

        ROS_INFO_THROTTLE(1.0,
            "Circle target=%.1f deg actual=%.1f deg radius_err=%.2f m start_err=%.2f m",
            circle_cmd_angle*180.0/M_PI, total_angle*180.0/M_PI,
            radius_error, start_error);

        if (completed)
        {
          ROS_INFO("Circle complete: entering hover");
          mission_num = 4;
          last_request = now;
        }
        break;
      }
      //悬停
      case 4:
        if(hover(3.0))
        {
          mission_num = 5;
          last_request = ros::Time::now();
        }
        break;

      //降落
        case 5:
        if(precision_land())
        {
          mission_num = -1; // 任务结束
          last_request = ros::Time::now();
        }
        break;
      case 6:
        // Halt mission progression, hold previous position target.
        // This is not an emergency flight controller failsafe.
        ROS_ERROR_THROTTLE(1.0, "Circle mission halted; check flight state manually");
        break;
    }
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
    
    if(mission_num == -1) 
    {
      exit(0);
    }
  }
  return 0;
}


