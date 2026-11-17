// -*- coding: utf-8 -*-
/**
 * 仿真用"真值定位"节点（C++ 版）：用 Gazebo 模型状态发布 map->odom。
 *
 * 链路：map --(本节点)--> odom --(pose_drive)--> base_footprint --(robot_state_publisher)--> 各连杆
 *
 * 与旧版的区别：旧版每帧都先检查 /odom 是否收到，收不到就直接 return，
 * 导致 move_base 启动时长时间拿不到 map 帧而反复报错。
 * 新版在 /odom 尚未就绪时也照常发布 map->odom（此时把 odom 当作与世界重合），
 * 保证 map 帧从一开始就存在；等 /odom 到达后再切换到精确换算。
 *
 * 注意：只适用于仿真。实车换回 amcl。
 */
#include <ros/ros.h>

#include <geometry_msgs/TransformStamped.h>
#include <gazebo_msgs/GetModelState.h>
#include <nav_msgs/Odometry.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>
#include <mutex>
#include <string>

namespace {
double yawOf(const geometry_msgs::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class GroundTruthTf {
 public:
  GroundTruthTf() : pnh_("~") {
    robot_ = pnh_.param<std::string>("robot_model", "car3");
    double rate = pnh_.param("rate", 30.0);
    get_model_ = nh_.serviceClient<gazebo_msgs::GetModelState>("/gazebo/get_model_state");
    odom_sub_ = nh_.subscribe("/odom", 1, &GroundTruthTf::odomCallback, this);
    timer_ = nh_.createTimer(ros::Duration(1.0 / rate), &GroundTruthTf::tick, this);
    ROS_INFO("ground_truth_tf(C++) 启动：发布 map->odom（robot=%s, %.0f Hz）", robot_.c_str(), rate);
  }

 private:
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    odom_ = msg;
  }

  void tick(const ros::TimerEvent&) {
    // 服务还没起来就跳过本帧（不阻塞，避免节点在启动阶段卡死无日志）
    if (!get_model_.exists()) {
      ROS_WARN_THROTTLE(5.0, "ground_truth_tf: 等待 /gazebo/get_model_state ...");
      return;
    }
    gazebo_msgs::GetModelState srv;
    srv.request.model_name = robot_;
    srv.request.relative_entity_name = "world";
    if (!get_model_.call(srv) || !srv.response.success) {
      ROS_WARN_THROTTLE(5.0, "ground_truth_tf: get_model_state 失败（robot=%s）", robot_.c_str());
      return;
    }

    const auto& p = srv.response.pose.position;
    const double byaw = yawOf(srv.response.pose.orientation);

    nav_msgs::Odometry::ConstPtr odom;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      odom = odom_;
    }

    double tx, ty, tyaw;
    if (odom) {
      // T_map_odom = T_map_base * inv(T_odom_base)
      const double ox = odom->pose.pose.position.x;
      const double oy = odom->pose.pose.position.y;
      const double oyaw = yawOf(odom->pose.pose.orientation);
      const double c = std::cos(oyaw), s = std::sin(oyaw);
      const double dx = p.x - ox, dy = p.y - oy;
      tx = c * dx + s * dy;
      ty = -s * dx + c * dy;
      tyaw = byaw - oyaw;
    } else {
      // /odom 还没到：先让 odom 与世界重合，保证 map 帧存在
      tx = p.x;
      ty = p.y;
      tyaw = byaw;
    }

    geometry_msgs::TransformStamped t;
    t.header.stamp = ros::Time::now();
    t.header.frame_id = "map";
    t.child_frame_id = "odom";
    t.transform.translation.x = tx;
    t.transform.translation.y = ty;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = std::sin(tyaw / 2.0);
    t.transform.rotation.w = std::cos(tyaw / 2.0);
    br_.sendTransform(t);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber odom_sub_;
  ros::Timer timer_;
  ros::ServiceClient get_model_;
  std::mutex mtx_;
  nav_msgs::Odometry::ConstPtr odom_;
  std::string robot_;
  tf2_ros::TransformBroadcaster br_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "ground_truth_tf");
  GroundTruthTf node;
  ros::spin();
  return 0;
}

