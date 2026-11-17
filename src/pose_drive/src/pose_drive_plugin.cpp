// -*- coding: utf-8 -*-
/**
 * 位姿直写底盘控制器（替换 libgazebo_ros_planar_move）。
 *
 * planar_move 每帧只做 SetLinearVel / SetAngularVel（速度驱动），
 * 转向依赖地面摩擦传力。实测 wz=0.30 转 1.5 s 只转 0.012 rad。
 *
 * 本插件每帧直接写回位姿，接口与 planar_move 一致：
 *   /cmd_vel 输入、/odom 输出、odom->base_footprint TF。
 */
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/ContactManager.hh>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>

#include <cmath>
#include <memory>
#include <mutex>
#include <string>

namespace gazebo {

class PoseDrivePlugin : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;

    command_topic_ = "/cmd_vel";
    if (sdf->HasElement("commandTopic")) {
      command_topic_ = sdf->GetElement("commandTopic")->Get<std::string>();
    }
    odometry_topic_ = "/odom";
    if (sdf->HasElement("odometryTopic")) {
      odometry_topic_ = sdf->GetElement("odometryTopic")->Get<std::string>();
    }
    odometry_frame_ = "odom";
    if (sdf->HasElement("odometryFrame")) {
      odometry_frame_ = sdf->GetElement("odometryFrame")->Get<std::string>();
    }
    base_frame_ = "base_footprint";
    if (sdf->HasElement("robotBaseFrame")) {
      base_frame_ = sdf->GetElement("robotBaseFrame")->Get<std::string>();
    }
    odometry_rate_ = 30.0;
    if (sdf->HasElement("odometryRate")) {
      odometry_rate_ = sdf->GetElement("odometryRate")->Get<double>();
    }
    cmd_timeout_ = 0.5;
    if (sdf->HasElement("cmdTimeout")) {
      cmd_timeout_ = sdf->GetElement("cmdTimeout")->Get<double>();
    }
    pose_scale_ = 1.0;
    if (sdf->HasElement("poseScale")) {
      pose_scale_ = sdf->GetElement("poseScale")->Get<double>();
    }

    if (!ros::isInitialized()) {
      ROS_FATAL("PoseDrivePlugin: ROS not initialized");
      return;
    }
    nh_ = std::make_shared<ros::NodeHandle>("");
    cmd_sub_ = nh_->subscribe<geometry_msgs::Twist>(
        command_topic_, 1, &PoseDrivePlugin::OnCmd, this);
    odom_pub_ = nh_->advertise<nav_msgs::Odometry>(odometry_topic_, 1);
    // 用 tf2 广播器：tf1 的 tf::TransformBroadcaster 在 Gazebo 插件里
    // 依赖 ros::spin() 的异步队列，实测完全不发 TF（/tf 里查不到
    // odom->base_footprint，move_base 因此拿不到 map 链）。
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>();

    last_update_ = model_->GetWorld()->SimTime();
    last_odom_ = last_update_;
    ROS_INFO("PoseDrivePlugin loaded: %s -> %s (pose write mode)",
             command_topic_.c_str(), odometry_topic_.c_str());

    update_conn_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&PoseDrivePlugin::OnUpdate, this));
  }

 private:
  void OnCmd(const geometry_msgs::Twist::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    vx_ = msg->linear.x;
    vy_ = msg->linear.y;
    wz_ = msg->angular.z;
    last_cmd_ = ros::Time::now();
    have_cmd_ = true;
  }

  void OnUpdate() {
    double vx = 0.0, vy = 0.0, wz = 0.0;
    bool moving = false;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (have_cmd_ && (ros::Time::now() - last_cmd_).toSec() <= cmd_timeout_) {
        vx = vx_;
        vy = vy_;
        wz = wz_;
        moving = (std::abs(vx) > 1e-6 || std::abs(vy) > 1e-6 || std::abs(wz) > 1e-6);
      }
    }

    common::Time now = model_->GetWorld()->SimTime();
    double dt = (now - last_update_).Double();
    last_update_ = now;
    if (dt <= 0.0 || dt > 0.5) return;
    dt *= pose_scale_;

    // 位姿状态由插件自己持有（cmd_pose_），不再每帧从 WorldPose() 读取。
    // 旧实现读 WorldPose() 再原样写回，等于"跟随"物理引擎算出的位置——
    // 机械臂伸展的反作用力会逐帧推动底盘，空闲时整车持续漂移。
    if (!pose_initialized_) {
      cmd_pose_ = model_->WorldPose();
      cmd_pose_.Pos().Z() = 0.0;
      cmd_pose_.Rot() = ignition::math::Quaterniond(
          0.0, 0.0, cmd_pose_.Rot().Yaw());
      pose_initialized_ = true;
    } else {
      // 外部传送（/gazebo/set_model_state、巡逻脚本等）会让世界位姿突然跳变。
      // 检测到明显跳变就采纳外部位姿，避免插件把车拉回旧位置。
      const ignition::math::Pose3d world = model_->WorldPose();
      const double dxy = std::hypot(world.Pos().X() - cmd_pose_.Pos().X(),
                                    world.Pos().Y() - cmd_pose_.Pos().Y());
      double dyaw = world.Rot().Yaw() - cmd_pose_.Rot().Yaw();
      while (dyaw > M_PI) dyaw -= 2 * M_PI;
      while (dyaw < -M_PI) dyaw += 2 * M_PI;
      if (dxy > 0.30 || std::abs(dyaw) > 0.60) {
        cmd_pose_ = ignition::math::Pose3d(
            world.Pos().X(), world.Pos().Y(), 0.0, 0.0, 0.0, world.Rot().Yaw());
      }
    }

    double yaw = cmd_pose_.Rot().Yaw();
    double px = cmd_pose_.Pos().X();
    double py = cmd_pose_.Pos().Y();

    if (moving) {
      yaw += wz * dt;
      if (std::abs(vx) > 1e-6 || std::abs(vy) > 1e-6) {
        px += (vx * std::cos(yaw) - vy * std::sin(yaw)) * dt;
        py += (vx * std::sin(yaw) + vy * std::cos(yaw)) * dt;
      }
    }
    cmd_pose_ = ignition::math::Pose3d(px, py, 0.0, 0.0, 0.0, yaw);

    model_->SetWorldPose(cmd_pose_);
    model_->SetLinearVel(ignition::math::Vector3d(0, 0, 0));
    model_->SetAngularVel(ignition::math::Vector3d(0, 0, 0));

    // 碰撞让步：每帧硬写位姿时，ODE 算出的接触力无处释放，
    // 全部转成对方物体的动能——0.02 kg 的物块会被弹到几十米外（实测 87 m）。
    // 这里检测本帧内是否发生接触，若有则把写回位置沿"被推方向"让开一点，
    // 相当于给接触一个缓冲，物块只会被推开而不会飞走。
    {
      unsigned int n = model_->GetWorld()->Physics()->GetContactManager()->GetContactCount();
      static unsigned int last_count = 0;
      if (n != last_count) {
        last_count = n;
        // 用世界位姿与指令位姿的差判断被推方向
        const ignition::math::Pose3d world = model_->WorldPose();
        double sx = world.Pos().X() - cmd_pose_.Pos().X();
        double sy = world.Pos().Y() - cmd_pose_.Pos().Y();
        double mag = std::hypot(sx, sy);
        if (mag > 1e-4 && mag < 0.15) {
          const double yield = std::min(mag, 0.004);
          cmd_pose_.Pos().X() += yield * sx / mag;
          cmd_pose_.Pos().Y() += yield * sy / mag;
          model_->SetWorldPose(cmd_pose_);
        }
      }
    }
    if ((now - last_odom_).Double() > 1.0 / odometry_rate_) {
      publishOdometry(cmd_pose_, now);
      last_odom_ = now;
    }
  }

  void publishOdometry(const ignition::math::Pose3d& pose, const common::Time& now) {
    nav_msgs::Odometry odom;
    odom.header.stamp = ros::Time::now();
    odom.header.frame_id = odometry_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation.x = pose.Rot().X();
    odom.pose.pose.orientation.y = pose.Rot().Y();
    odom.pose.pose.orientation.z = pose.Rot().Z();
    odom.pose.pose.orientation.w = pose.Rot().W();
    odom.pose.covariance[0] = 1e-5;
    odom.pose.covariance[7] = 1e-5;
    odom.pose.covariance[35] = 1e-3;

    // ---- 真实速度：用位姿差分算，而不是回填指令值 ----
    // 旧实现直接把 vx_/vy_/wz_（cmd_vel 指令）塞进 odom.twist，
    // 带来两个后果：
    //   1. 没收到 cmd_vel 时 twist 恒为 0，即使车被推着走也报 0；
    //   2. 指令与真实运动存在延迟/超调，DWA 用它推算速度窗口会判空，
    //      表现为 local_plan 恒为 1 个点、cmd_vel 恒为 ~0（实测卡死）。
    // 差分得到的才是导航栈需要的"实际速度"。
    if (have_last_odom_pose_) {
      const double dx = pose.Pos().X() - last_odom_pose_.Pos().X();
      const double dy = pose.Pos().Y() - last_odom_pose_.Pos().Y();
      double dyaw = pose.Rot().Yaw() - last_odom_pose_.Rot().Yaw();
      while (dyaw > M_PI) dyaw -= 2 * M_PI;
      while (dyaw < -M_PI) dyaw += 2 * M_PI;
      const double dt = std::max((now - last_odom_pose_time_).Double(), 1e-6);
      // 转到车身坐标系：twist 是 child_frame(base_footprint) 下的速度
      const double cy = std::cos(-pose.Rot().Yaw()), sy = std::sin(-pose.Rot().Yaw());
      odom.twist.twist.linear.x = (cy * dx - sy * dy) / dt;
      odom.twist.twist.linear.y = (sy * dx + cy * dy) / dt;
      odom.twist.twist.angular.z = dyaw / dt;
    }
    last_odom_pose_ = pose;
    last_odom_pose_time_ = now;
    have_last_odom_pose_ = true;

    odom_pub_.publish(odom);

    geometry_msgs::TransformStamped tf_msg;
    tf_msg.header.stamp = odom.header.stamp;
    tf_msg.header.frame_id = odometry_frame_;
    tf_msg.child_frame_id = base_frame_;
    tf_msg.transform.translation.x = pose.Pos().X();
    tf_msg.transform.translation.y = pose.Pos().Y();
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf_msg);
  }
  physics::ModelPtr model_;
  event::ConnectionPtr update_conn_;
  std::shared_ptr<ros::NodeHandle> nh_;
  ros::Subscriber cmd_sub_;
  ros::Publisher odom_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::string command_topic_, odometry_topic_, odometry_frame_, base_frame_;
  double odometry_rate_ = 30.0, cmd_timeout_ = 0.5, pose_scale_ = 1.0;
  std::mutex mtx_;
  double vx_ = 0, vy_ = 0, wz_ = 0;
  ros::Time last_cmd_;
  bool have_cmd_ = false;
  // 插件自己持有的指令位姿（底盘状态真源，见 OnUpdate 注释）
  ignition::math::Pose3d cmd_pose_;
  bool pose_initialized_ = false;
  common::Time last_update_, last_odom_;

  // 里程计真实速度差分用（见 publishOdometry 注释）
  ignition::math::Pose3d last_odom_pose_;
  common::Time last_odom_pose_time_;
  bool have_last_odom_pose_ = false;
};

GZ_REGISTER_MODEL_PLUGIN(PoseDrivePlugin)

}  // namespace gazebo
