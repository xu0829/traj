// SO3 位置控制节点：把轨迹服务器发布的 PositionCommand 转换为 SO3Command。
//
// 数据链：
//   position_cmd（期望位置/速度/加速度/偏航）
//       + odom（实测位置/速度）
//       + imu（实测加速度）
//       -> SO3Controller::calculateControl()
//       -> so3cmd（期望合力 + 期望姿态）
//
// 这里仍未直接控制电机。仿真中，so3cmd 会继续交给四旋翼动力学节点；
// 真机接入时，则需要由后级控制器或飞控接口消费这些期望量。
#include "so3_controller/so3_controller.hpp"
#include <quadrotor_msgs/PositionCommand.h>
#include <quadrotor_msgs/SO3Command.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <tf/transform_datatypes.h>
#include <nodelet/nodelet.h>
#include <ros/ros.h>

namespace so3_controller {
class Nodelet : public nodelet::Nodelet{
 private:
  // 控制律对象保存最近一次反馈状态，并根据期望状态计算合力和姿态。
  std::shared_ptr<SO3Controller> so3ControlPtr_;

  // 三个输入：规划指令、自身里程计和 IMU；一个输出：SO3 控制指令。
  ros::Subscriber position_cmd_sub_, odom_sub_, imu_sub_;
  ros::Publisher  so3cmd_pub_;

  // 10 Hz 状态定时器用于在没有新 PositionCommand 的周期里维持上一目标。
  ros::Timer state_timer_;
  quadrotor_msgs::SO3Command so3cmd_;

  // 收到 PositionCommand 后置 true。定时器第一次看到 true 时只把它清零；
  // 如果接下来 0.1 s 内没有新指令，定时器便按上一目标重新计算并发布悬停指令。
  bool position_cmd_received_flag_ = false;
  Eigen::Vector3d des_pos_;
  double des_yaw_;

  // 【无新指令时的保持逻辑】每 0.1 s 调用一次。
  void timer_callback(const ros::TimerEvent& event) {
    if (position_cmd_received_flag_) {
      // 最近一个定时周期内收到过新指令；该指令已在回调中即时计算和发布，
      // 因而这里仅清除标志，避免重复发布。
      position_cmd_received_flag_ = false;
    } else {
      // 一个定时周期内没有收到新指令：以最近保存的 des_pos_/des_yaw_ 为目标，
      // 同时要求速度和加速度为零，相当于要求飞机停在上一目标位置。
      Eigen::Vector3d des_vel(0, 0, 0);
      Eigen::Vector3d des_acc(0, 0, 0);

      // 这里使用固定的位置增益 kx 和速度增益 kv。
      Eigen::Vector3d kx(5.7, 5.7, 6.2);
      Eigen::Vector3d kv(3.4, 3.4, 4.0);

      // calculateControl 读取对象中最近保存的反馈状态，输出期望合力 f 和姿态 q。
      so3ControlPtr_->calculateControl(des_pos_, des_vel, des_acc, 
                                       des_yaw_, 0, kx, kv);
      const Eigen::Vector3d& f = so3ControlPtr_->getF();
      const Eigen::Quaterniond& q = so3ControlPtr_->getQ();

      // 把控制律结果填入 SO3Command 并发布给下一级。
      so3cmd_.force.x = f(0);
      so3cmd_.force.y = f(1);
      so3cmd_.force.z = f(2);
      so3cmd_.orientation.x = q.x();
      so3cmd_.orientation.y = q.y();
      so3cmd_.orientation.z = q.z();
      so3cmd_.orientation.w = q.w();
      so3cmd_pub_.publish(so3cmd_);
    }
  }

  // 【正常轨迹指令入口】每收到一条 PositionCommand 立即执行一次。
  void position_cmd_callback(const quadrotor_msgs::PositionCommand::ConstPtr& msg) {
    // 告诉 10 Hz 定时器：本周期已经有正常指令，不必额外发布保持指令。
    position_cmd_received_flag_ = true;

    // 从 ROS 消息中取出期望平移状态。所有量都必须与 odom 使用同一坐标约定。
    Eigen::Vector3d des_pos(msg->position.x, msg->position.y, msg->position.z);
    Eigen::Vector3d des_vel(msg->velocity.x, msg->velocity.y, msg->velocity.z);
    Eigen::Vector3d des_acc(msg->acceleration.x, msg->acceleration.y, msg->acceleration.z);

    // PositionCommand 允许上游携带控制增益。当前 traj_server 没有填写 kx/kv，
    // ROS 消息默认值为 0，因此下面会切换到仿真默认增益。
    Eigen::Vector3d kx(msg->kx[0], msg->kx[1], msg->kx[2]);
    Eigen::Vector3d kv(msg->kv[0], msg->kv[1], msg->kv[2]);
    if (msg->kx[0] == 0) {
      kx(0) = 5.7; kx(1) = 5.7; kx(2) = 6.2;
      kv(0) = 3.4; kv(1) = 3.4; kv(2) = 4.0;
    }

    // 偏航角及偏航角速度也来自轨迹服务器。
    double des_yaw = msg->yaw;
    double des_yaw_dot = msg->yaw_dot;

    // 控制律并不是把期望位置直接交给动力学模型：它会结合 odom/imu 反馈，
    // 计算需要的世界系合力向量 f，以及与该合力方向对应的期望姿态 q。
    so3ControlPtr_->calculateControl(des_pos, des_vel, des_acc, 
                                     des_yaw, des_yaw_dot, kx, kv);
    const Eigen::Vector3d& f = so3ControlPtr_->getF();
    const Eigen::Quaterniond& q = so3ControlPtr_->getQ();
    so3cmd_.force.x = f(0);
    so3cmd_.force.y = f(1);
    so3cmd_.force.z = f(2);
    so3cmd_.orientation.x = q.x();
    so3cmd_.orientation.y = q.y();
    so3cmd_.orientation.z = q.z();
    so3cmd_.orientation.w = q.w();
    so3cmd_pub_.publish(so3cmd_);

    // 保存最后的目标，供 10 Hz 定时器在指令中断后执行位置保持。
    des_pos_ = des_pos;
    des_yaw_ = des_yaw;
  }

  // 【位置和速度反馈】仿真中来自四旋翼动力学真值；真机中应来自状态估计。
  void odom_callback(const nav_msgs::Odometry::ConstPtr& msg) {
    Eigen::Vector3d pos(msg->pose.pose.position.x, 
                        msg->pose.pose.position.y,
                        msg->pose.pose.position.z);
    Eigen::Vector3d vel(msg->twist.twist.linear.x,
                        msg->twist.twist.linear.y,
                        msg->twist.twist.linear.z);
    so3ControlPtr_->setPos(pos);
    so3ControlPtr_->setVel(vel);

    // current_yaw 随 SO3Command 一起发送，但 use_external_yaw=false 时，
    // 下游仿真动力学不会用它覆盖自身姿态中的偏航。
    so3cmd_.aux.current_yaw = tf::getYaw(msg->pose.pose.orientation);

    // 在第一条规划指令到达前，把保持目标初始化为当前位置和当前偏航，
    // 避免默认目标为未初始化值。
    des_pos_ = pos;
    des_yaw_ = tf::getYaw(msg->pose.pose.orientation);
  }

  // 【加速度反馈】更新控制器内部的当前加速度。
  void imu_callback(const sensor_msgs::Imu::ConstPtr& msg) {
    Eigen::Vector3d acc(msg->linear_acceleration.x,
                        msg->linear_acceleration.y,
                        msg->linear_acceleration.z);
    so3ControlPtr_->setAcc(acc);
  }
 public:
  // Nodelet 入口：读取参数、创建控制器、连接 ROS 输入输出和定时器。
  void onInit(void) {
    ros::NodeHandle nh(getMTPrivateNodeHandle());

    // 飞行器质量和重力加速度参与合力计算；参数来自 launch/yaml。
    double mass, g;
    nh.getParam("mass", mass);
    nh.getParam("g", g);
    so3ControlPtr_ = std::make_shared<SO3Controller>(mass, g);
    so3cmd_.header.frame_id = "world";

    // kR 和 kOm 是下一级姿态/角速度控制使用的增益，随 SO3Command 发出。
    nh.getParam("gains/rot/x", so3cmd_.kR[0]);
    nh.getParam("gains/rot/y", so3cmd_.kR[1]);
    nh.getParam("gains/rot/z", so3cmd_.kR[2]);
    nh.getParam("gains/ang/x", so3cmd_.kOm[0]);
    nh.getParam("gains/ang/y", so3cmd_.kOm[1]);
    nh.getParam("gains/ang/z", so3cmd_.kOm[2]);

    // 模型修正量：推力系数修正以及横滚、俯仰角修正。
    nh.getParam("corrections/z", so3cmd_.aux.kf_correction);
    nh.getParam("corrections/r", so3cmd_.aux.angle_corrections[0]);
    nh.getParam("corrections/p", so3cmd_.aux.angle_corrections[1]);
    so3cmd_.aux.enable_motors = true;
    so3cmd_.aux.use_external_yaw = false;

    // 建立话题连接。这里使用私有 NodeHandle，最终话题名由 namespace/remap 决定。
    position_cmd_sub_ = nh.subscribe("position_cmd", 10, &Nodelet::position_cmd_callback, 
                                     this, ros::TransportHints().tcpNoDelay());
    odom_sub_ = nh.subscribe("odom", 10, &Nodelet::odom_callback, this, ros::TransportHints().tcpNoDelay());
    imu_sub_ = nh.subscribe("imu", 10, &Nodelet::imu_callback, this, ros::TransportHints().tcpNoDelay());
    so3cmd_pub_ = nh.advertise<quadrotor_msgs::SO3Command>("so3cmd", 10);

    // 0.1 秒一次，即 10 Hz；正常 PositionCommand 到达时仍会在回调中即时发布。
    state_timer_ = nh.createTimer(ros::Duration(0.1), &Nodelet::timer_callback, this);
  }
};

} // so3_controller

// 将本类注册为 ROS Nodelet 插件。launch 文件通过 type="so3_controller/Nodelet" 加载它，
// 所以本文件没有普通可执行程序常见的 main()。
#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(so3_controller::Nodelet, nodelet::Nodelet);
