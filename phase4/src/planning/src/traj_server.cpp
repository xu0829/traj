// 轨迹服务器：接收规划器给出的多项式轨迹，按当前时间采样，持续发布期望位置/速度/加速度。
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PolyTraj.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <visualization_msgs/Marker.h>

#include <traj_opt/poly_traj_utils.hpp>

// 全局运行状态：ROS 发布器、规划器心跳时间、当前/上一条轨迹，以及最近一次发布的期望点。
// 这些变量在 ROS 回调之间共享；本文件没有显式互斥锁。
ros::Publisher pos_cmd_pub_;
ros::Time heartbeat_time_;
bool receive_traj_ = false;
bool flight_start_ = false;
quadrotor_msgs::PolyTraj trajMsg_, trajMsg_last_;
Eigen::Vector3d last_p_;
double last_yaw_ = 0;

// 【输出边界】把一个时刻的期望状态打包成 PositionCommand 并发布。
// p/v/a 是世界系位置、速度、加速度；y/yd 是偏航角和偏航角速度。
// 调用链：exe_traj 或 cmdCallback -> publish_cmd -> position_cmd 订阅者。
void publish_cmd(int traj_id,
                 const Eigen::Vector3d &p,
                 const Eigen::Vector3d &v,
                 const Eigen::Vector3d &a,
                 double y, double yd) {
  // 创建 ROS 消息并填写时间、坐标系和轨迹标识。frame_id="world" 是坐标系声明，
  // 这段代码不会自动执行坐标变换；上游状态和下游控制器必须遵守同一约定。
  quadrotor_msgs::PositionCommand cmd;
  cmd.header.stamp = ros::Time::now();
  cmd.header.frame_id = "world";
  cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = traj_id;

  // 位置、速度、加速度分别作为期望值发布，供后级控制器跟踪。
  cmd.position.x = p(0);
  cmd.position.y = p(1);
  cmd.position.z = p(2);
  cmd.velocity.x = v(0);
  cmd.velocity.y = v(1);
  cmd.velocity.z = v(2);
  cmd.acceleration.x = a(0);
  cmd.acceleration.y = a(1);
  cmd.acceleration.z = a(2);
  cmd.yaw = y;
  cmd.yaw_dot = yd;
  // ROS 发布到 position_cmd 话题；rostopic echo 可查看消息。
  // 保存最近一次“发布的期望位置”，心跳超时时会再次用它作为位置设定值。
  pos_cmd_pub_.publish(cmd);
  last_p_ = p;
}

// 【轨迹采样】根据轨迹开始时间，计算此刻应执行的期望状态。
// 返回 true 表示本次成功发布；false 表示轨迹尚未开始、已过期或格式不支持。
bool exe_traj(const quadrotor_msgs::PolyTraj &trajMsg) {
  // t 是相对轨迹起点的执行时间（秒）
  double t = (ros::Time::now() - trajMsg.start_time).toSec();
  if (t > 0) {

    // 悬停轨迹。
    if (trajMsg.hover) {
      // 预期 hover_p = [x,y,z]。注意：这里只报错，没有 return；长度错误仍可能导致越界读取。
      if (trajMsg.hover_p.size() != 3) {
        ROS_ERROR("[traj_server] hover_p is not 3d!");
      }
      Eigen::Vector3d p, v0;
      p.x() = trajMsg.hover_p[0];
      p.y() = trajMsg.hover_p[1];
      p.z() = trajMsg.hover_p[2];
      // 悬停设定速度与加速度均置零；偏航沿用上次值。
      v0.setZero();
      publish_cmd(trajMsg.traj_id, p, v0, v0, last_yaw_, 0);  // TODO yaw
      return true;
    }


    // 非悬停轨迹当前只接受五阶多项式（每段每个轴 6 个系数）。
    if (trajMsg.order != 5) {
      ROS_ERROR("[traj_server] Only support trajectory order equals 5 now!");
      return false;
    }
    if (trajMsg.duration.size() * (trajMsg.order + 1) != trajMsg.coef_x.size()) {
      ROS_ERROR("[traj_server] WRONG trajectory parameters!");
      return false;
    }
    // 将 ROS 消息里的分段系数和每段持续时间恢复成 Trajectory 对象。
    int piece_nums = trajMsg.duration.size();
    std::vector<double> dura(piece_nums);
    std::vector<CoefficientMat> cMats(piece_nums);
    // 每段依次读取 x/y/z 三个轴各自的 6 个多项式系数。
    for (int i = 0; i < piece_nums; ++i) {
      int i6 = i * 6;
      cMats[i].row(0) << trajMsg.coef_x[i6 + 0], trajMsg.coef_x[i6 + 1], trajMsg.coef_x[i6 + 2],
          trajMsg.coef_x[i6 + 3], trajMsg.coef_x[i6 + 4], trajMsg.coef_x[i6 + 5];
      cMats[i].row(1) << trajMsg.coef_y[i6 + 0], trajMsg.coef_y[i6 + 1], trajMsg.coef_y[i6 + 2],
          trajMsg.coef_y[i6 + 3], trajMsg.coef_y[i6 + 4], trajMsg.coef_y[i6 + 5];
      cMats[i].row(2) << trajMsg.coef_z[i6 + 0], trajMsg.coef_z[i6 + 1], trajMsg.coef_z[i6 + 2],
          trajMsg.coef_z[i6 + 3], trajMsg.coef_z[i6 + 4], trajMsg.coef_z[i6 + 5];

      dura[i] = trajMsg.duration[i];
    }
    // 轨迹类负责根据分段系数计算任意相对时间 t 的位置/速度/加速度。
    Trajectory traj(dura, cMats);
    if (t > traj.getTotalDuration()) {
      ROS_ERROR("[traj_server] trajectory too short left!");
      return false;
    }
    // 对当前时刻采样轨迹：这就是输出控制设定值的来源。
    Eigen::Vector3d p, v, a;
    p = traj.getPos(t);
    v = traj.getVel(t);
    a = traj.getAcc(t);
    // 偏航角处理：每次最多向目标 yaw 推进 0.02 rad，避免设定角突变。
    // yd 暂时固定发布为 0；原代码也标注了 yaw 处理仍待完善。
    double yaw = trajMsg.yaw;
    double d_yaw = yaw - last_yaw_;
    d_yaw = d_yaw >= M_PI ? d_yaw - 2 * M_PI : d_yaw;
    d_yaw = d_yaw <= -M_PI ? d_yaw + 2 * M_PI : d_yaw;
    double d_yaw_abs = fabs(d_yaw);
    if (d_yaw_abs >= 0.02) {
      yaw = last_yaw_ + d_yaw / d_yaw_abs * 0.02;
    }
    publish_cmd(trajMsg.traj_id, p, v, a, yaw, 0);  // TODO yaw
    last_yaw_ = yaw;
    return true;
  }
  return false;
}

// 规划器每次发心跳时记录本机接收时刻。
// 不能证明 odom、目标或地图数据仍然新鲜。
void heartbeatCallback(const std_msgs::EmptyConstPtr &msg) {
  heartbeat_time_ = ros::Time::now();
}

// 收到新轨迹就替换当前轨迹；第一次收到时，也用它初始化上一条轨迹缓存。
void polyTrajCallback(const quadrotor_msgs::PolyTrajConstPtr &msgPtr) {
  trajMsg_ = *msgPtr;
  if (!receive_traj_) {
    trajMsg_last_ = trajMsg_;
    receive_traj_ = true;
  }
}

// 【主执行回调】由 100 Hz 定时器调用：检查心跳，优先执行新轨迹，失败时尝试旧轨迹。
void cmdCallback(const ros::TimerEvent &e) {
  if (!receive_traj_) {
    return;
  }
  ros::Time time_now = ros::Time::now();
  // 超过 0.5 秒没收到规划器心跳时，停止跟踪轨迹并持续发送 last_p_ 悬停设定。
  // last_p_ 是最近一次发布的期望位置，不是传感器测得的无人机当前位置。
  if ((time_now - heartbeat_time_).toSec() > 0.5) {
    ROS_ERROR_ONCE("[traj_server] Lost heartbeat from the planner, is he dead?");
    publish_cmd(trajMsg_.traj_id, last_p_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0, 0);  // TODO yaw
    return;
  }
  // 优先执行当前轨迹；只有当前轨迹不能执行时，才尝试缓存的上一条轨迹。
  if (exe_traj(trajMsg_)) {
    trajMsg_last_ = trajMsg_;
    return;
  } else if (exe_traj(trajMsg_last_)) {
    return;
  }
}

// 【程序入口】建立 ROS 节点、订阅轨迹和心跳、发布位置指令，然后进入回调循环。
int main(int argc, char **argv) {
  ros::init(argc, argv, "traj_server");
  ros::NodeHandle nh("~");

  // 输入：规划器的分段多项式轨迹和存活心跳。
  ros::Subscriber poly_traj_sub = nh.subscribe("trajectory", 10, polyTrajCallback);
  ros::Subscriber heartbeat_sub = nh.subscribe("heartbeat", 10, heartbeatCallback);

  // 输出期望状态；队列长度 50。实际控制器在其他节点中订阅此话题。
  pos_cmd_pub_ = nh.advertise<quadrotor_msgs::PositionCommand>("position_cmd", 50);

  // 每 0.01 秒触发一次，即目标采样频率 100 Hz。
  ros::Timer cmd_timer = nh.createTimer(ros::Duration(0.01), cmdCallback);

  ros::Duration(1.0).sleep();

  ROS_WARN("[Traj server]: ready.");

  // 进入 ROS 回调循环；轨迹回调、心跳回调和定时器回调由 ROS 调度。
  ros::spin();

  return 0;
}