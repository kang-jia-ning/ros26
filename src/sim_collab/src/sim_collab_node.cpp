// -*- coding: utf-8 -*-
/**
 * LEAP ROS PRO — 子任务 3：仿真系统协同（C++ / roscpp）
 *
 * 控制相关部分全部在此：
 *   - 地图栅格加载 + 带净空代价的 A* 路径规划
 *   - 全向平移过窄口（车头不转）+ /cmd_vel 闭环跟踪
 *   - 机械臂 / 夹爪话题控制、TCP 闭环对位、抓取校验
 *   - /sim_collab/ready -> /sim_collab/done、/sim_collab/announce
 *
 * 不修改 spawn_cubes.py；只新增节点。
 */
#include <ros/ros.h>
#include <ros/package.h>

#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/GetPlan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sim_collab/DetectWarehouse.h>
#include "parking_turn_clearance.h"
#include <gazebo_msgs/GetLinkState.h>
#include <gazebo_msgs/GetModelState.h>
#include <gazebo_msgs/ModelState.h>
#include <gazebo_msgs/SetModelState.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <trajectory_msgs/JointTrajectory.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <fstream>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

const double PI = 3.14159265358979323846;

double wrapAngle(double a) {
  while (a > PI) a -= 2.0 * PI;
  while (a < -PI) a += 2.0 * PI;
  return a;
}

double clampv(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

struct Pose6 {
  double x = 0, y = 0, z = 0;
  double yaw = 0, roll = 0, pitch = 0;
  double speed = 0, planar_speed = 0;
  bool ok = false;
};

struct Warehouse {
  double area_x, area_y;
  double yaw;
};

}  // namespace

class SimCollab {
 public:
  SimCollab() : pnh_("~"), move_base_client_("move_base", true) {
    robot_ = pnh_.param<std::string>("robot_model", "car3");
    pick_standoff_ = pnh_.param("pick_standoff", 0.46);
    max_speed_ = pnh_.param("max_speed", 0.16);
    nudge_speed_ = pnh_.param("nudge_speed", 0.02);
    joint_limit_ = pnh_.param("joint_limit", 3.10);
    holonomic_ = pnh_.param("holonomic", true);
    // 导航走 move_base（场景地图 + 激光，见 nav_scene.launch）；
    // 不可用时失败，避免底盘绕过代价地图。
    use_move_base_ = pnh_.param("use_move_base", true);

    cube2category_["cube_0"] = "Food";
    cube2category_["cube_1"] = "Daily_Necessities";
    cube2category_["cube_2"] = "Electronics";
    for (const auto& kv : cube2category_) category2cube_[kv.second] = kv.first;
    category_cn_["Food"] = "食品区";
    category_cn_["Daily_Necessities"] = "日用品区";
    category_cn_["Electronics"] = "电子产品区";

    travel_pose_ = {0.0, 0.0, 0.0, 0.0, 0.0};
    // Keep the open fingers above the lidar during base centering.
    // Shoulder plus wrist pitch still sums to 2.95 rad.
    approach_pose_ = {0.0, 1.08, 0.0, 1.87, -0.27};
    // Carry with the TCP pulled back over the chassis instead of reaching
    // 0.173 m ahead of it. Forward reach turned the base and TCP sweeps into
    // a 0.8 m long body, which closed routes through cone fields that the
    // chassis alone would have cleared. This pose keeps the gripper pitch
    // within 0.6 deg of the previous carry pose and puts the TCP at x=0.000.
    carry_pose_ = {0.0, 0.20, -0.96, 0.80, 1.30};
    placement_approach_pose_ = {0.0, 1.20, -0.20, -0.30, 1.30};
    // Leave clearance under the open fingertip collision meshes.
    place_pose_ = {0.0, 2.22, -0.35, -0.30, 1.30};

    cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
    arm_pub_ = nh_.advertise<trajectory_msgs::JointTrajectory>("/arm_controller/command", 1);
    grip_pub_ = nh_.advertise<std_msgs::Float64>("/gripper_controller/command", 1);
    done_pub_ = nh_.advertise<std_msgs::String>("/sim_collab/done", 5);
    announce_pub_ = nh_.advertise<std_msgs::String>("/sim_collab/announce", 5);
    status_pub_ = nh_.advertise<std_msgs::String>("/sim_collab/status", 5);

    cmd_sub_ = nh_.subscribe<geometry_msgs::Twist>("/cmd_vel", 100,
        [this](const geometry_msgs::Twist::ConstPtr& msg) {
          std::lock_guard<std::mutex> lock(mtx_);
          last_cmd_stamp_ = ros::Time::now();
          // Zero Twist still counts as traffic for the stall window, but only a
          // nonzero command proves the controller is actually trying to move.
          if (std::abs(msg->linear.x) + std::abs(msg->linear.y) +
              std::abs(msg->angular.z) > 0.005) {
            last_moving_cmd_stamp_ = ros::Time::now();
          }
        });
    scan_sub_ = nh_.subscribe("/scan", 1, &SimCollab::scanCallback, this);
    costmap_sub_ = nh_.subscribe("/move_base/local_costmap/costmap", 1,
                                 &SimCollab::costmapCallback, this);
    walls_sub_ = nh_.subscribe<nav_msgs::OccupancyGrid>("/map", 1,
        [this](const nav_msgs::OccupancyGrid::ConstPtr& msg) {
          std::lock_guard<std::mutex> guard(mtx_);
          walls_ = msg;
        });
    joint_sub_ = nh_.subscribe("/joint_states", 1, &SimCollab::jointStateCallback, this);
    ready_sub_ = nh_.subscribe("/grasp_attach/ready", 5, &SimCollab::graspReadyCallback, this);
    state_sub_ = nh_.subscribe("/grasp_attach/state", 5, &SimCollab::graspStateCallback, this);
    task_sub_ = nh_.subscribe("/sim_collab/ready", 1, &SimCollab::taskCallback, this);

    make_plan_ = nh_.serviceClient<nav_msgs::GetPlan>("move_base/make_plan");
    recovery_plan_ = nh_.serviceClient<nav_msgs::GetPlan>("/move_base/CollabLocalPlanner/check_recovery");
    forward_escape_ = nh_.serviceClient<nav_msgs::GetPlan>("/move_base/CollabLocalPlanner/plan_forward_escape");
    check_forward_ = nh_.serviceClient<nav_msgs::GetPlan>("/move_base/CollabLocalPlanner/check_forward");
    parking_approach_ = nh_.serviceClient<nav_msgs::GetPlan>("/move_base/CollabLocalPlanner/plan_parking_approach");
    parking_detour_ = nh_.serviceClient<nav_msgs::GetPlan>("/move_base/CollabLocalPlanner/plan_parking_detour");
    detect_pickup_ = nh_.serviceClient<sim_collab::DetectWarehouse>("/sim_collab/detect_pickup");
    detect_warehouse_ = nh_.serviceClient<sim_collab::DetectWarehouse>("/sim_collab/detect_warehouse");
    get_model_ = nh_.serviceClient<gazebo_msgs::GetModelState>("/gazebo/get_model_state");
    get_link_ = nh_.serviceClient<gazebo_msgs::GetLinkState>("/gazebo/get_link_state");
    set_state_ = nh_.serviceClient<gazebo_msgs::SetModelState>("/gazebo/set_model_state");

    ROS_INFO("waiting for gazebo services ...");
    get_model_.waitForExistence(ros::Duration(60.0));
    get_link_.waitForExistence(ros::Duration(60.0));

    loadMap();
    ROS_INFO("sim_collab(C++) ready: waiting for /sim_collab/ready");
  }

 private:
  void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    scan_ = msg;
  }

  void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    costmap_ = msg;
  }

  void graspReadyCallback(const std_msgs::Bool::ConstPtr& msg) { grasp_ready_ = msg->data; }

  // Gazebo revolute joints report positions that keep accumulating multiples of 2*pi
  // (arm_joint5 read -23.839 = 1.30 - 8*pi while physically still at 1.30). The limit
  // guard therefore has to use the wrapped angle, otherwise a healthy joint is
  // mistaken for a runaway one.
  void jointStateCallback(const sensor_msgs::JointState::ConstPtr& msg) {
    double worst = 0.0;
    bool found = false;
    std::vector<double> arm_pos;
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      const std::string& n = msg->name[i];
      if (n == "r_joint") gripper_position_ = msg->position[i];
      if (n.rfind("arm_joint", 0) == 0) arm_pos.push_back(msg->position[i]);
      if (n.rfind("arm_joint", 0) != 0 && n != "r_joint") continue;
      found = true;
      worst = std::max(worst, std::abs(wrapAngle(msg->position[i])));
    }
    if (found) arm_joint_abs_ = worst;
    if (!arm_pos.empty()) {
      std::lock_guard<std::mutex> lk(joint_mtx_);
      joint_pos_ = arm_pos;
      const ros::Time now = ros::Time::now();
      const double age = (now - msg->header.stamp).toSec();
      bool bounded = observation_target_.size() == 5 && arm_pos.size() == 5 &&
                     !msg->header.stamp.isZero() && age >= 0 && age <= 0.15;
      // The bent-elbow command has a different physical feedback envelope
      // from the zero travel pose. Keep the travel confirmation at 0.16.
      const double elbow_limit = observation_target_.size() == 5 &&
          std::abs(observation_target_[2]) > 0.05 ? 0.24 : 0.16;
      const double limits[] = {0.04, 0.06, elbow_limit, 0.13, 0.02};
      for (size_t i = 0; bounded && i < 5; ++i)
        bounded = std::isfinite(arm_pos[i]) &&
                  std::abs(wrapAngle(arm_pos[i] - observation_target_[i])) <= limits[i];
      if (!joint_stamp_.isZero() && (msg->header.stamp - joint_stamp_).toSec() > 0.15)
        observation_within_since_ = ros::Time();
      joint_stamp_ = msg->header.stamp;
      if (!bounded) observation_within_since_ = ros::Time();
      else if (observation_within_since_.isZero()) observation_within_since_ = joint_stamp_;
    }
  }

  void graspStateCallback(const std_msgs::String::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    grasp_state_ = msg->data;
  }

  void taskCallback(const std_msgs::String::ConstPtr& msg) {
    if (busy_.exchange(true)) {
      ROS_WARN("busy, ignoring ready: %s", msg->data.c_str());
      return;
    }
    std::string item;
    if (!parseItem(msg->data, item)) {
      ROS_ERROR("cannot parse ready signal: %s", msg->data.c_str());
      busy_ = false;
      return;
    }
    if (observation_motion_failed_) {
      stopBase();
      status("arm observation interlock: return was not confirmed; restart required after inspection");
      std_msgs::String failure;
      failure.data = "FAIL|" + item + "|arm_interlock";
      done_pub_.publish(failure);
      busy_ = false;
      return;
    }
    std::thread(&SimCollab::run, this, item).detach();
  }

  bool parseItem(const std::string& raw, std::string& out) {
    std::string lower = raw;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    for (const auto& kv : category2cube_) {
      std::string key = kv.first;
      std::transform(key.begin(), key.end(), key.begin(), ::tolower);
      if (lower.find(key) != std::string::npos) {
        out = kv.first;
        return true;
      }
    }
    if (raw.find("\xe9\xa3\x9f\xe5\x93\x81") != std::string::npos) {
      out = "Food";
      return true;
    }
    if (raw.find("\xe6\x97\xa5\xe7\x94\xa8\xe5\x93\x81") != std::string::npos) {
      out = "Daily_Necessities";
      return true;
    }
    if (raw.find("\xe7\x94\xb5\xe5\xad\x90") != std::string::npos) {
      out = "Electronics";
      return true;
    }
    for (const auto& kv : cube2category_) {
      if (lower.find(kv.first) != std::string::npos) {
        out = kv.second;
        return true;
      }
    }
    return false;
  }

  void status(const std::string& text) {
    ROS_INFO("[sim_collab] %s", text.c_str());
    std_msgs::String msg;
    msg.data = text;
    status_pub_.publish(msg);
  }

  Pose6 poseOf(const std::string& name) {
    Pose6 out;
    gazebo_msgs::GetModelState srv;
    srv.request.model_name = name;
    srv.request.relative_entity_name = "world";
    if (!get_model_.call(srv) || !srv.response.success) return out;
    const auto& p = srv.response.pose.position;
    const auto& q = srv.response.pose.orientation;
    out.x = p.x;
    out.y = p.y;
    out.z = p.z;
    const auto& v = srv.response.twist.linear;
    out.planar_speed = std::hypot(v.x, v.y);
    out.speed = std::hypot(out.planar_speed, v.z);
    out.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    out.roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    out.pitch = std::asin(clampv(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
    out.ok = true;
    return out;
  }

  bool linkPose(const std::string& link, geometry_msgs::Point& out) {
    gazebo_msgs::GetLinkState srv;
    srv.request.link_name = link;
    srv.request.reference_frame = "world";
    if (!get_link_.call(srv) || !srv.response.success) return false;
    out = srv.response.link_state.pose.position;
    return true;
  }

  void stopBase() { cmd_pub_.publish(geometry_msgs::Twist()); }

  void arm(const std::vector<double>& positions, double secs) {
    // PositionJointController 不做角度环绕：直接下发 -0.30 而当前值是 24.8 时，
    // 控制器会正着绕 4 圈多走过去（实测 arm_joint3 冲到 24.83 rad，
    // TCP 完全跑到车身另一侧，ready 永远 False）。
    // 这里统一把每个关节目标改写成"距当前值最近"的等价角。
    std::vector<double> target = positions;
    {
      std::lock_guard<std::mutex> lk(joint_mtx_);
      for (size_t i = 0; i < target.size() && i < joint_pos_.size(); ++i) {
        double cur = joint_pos_[i];
        double diff = target[i] - cur;
        while (diff > PI) diff -= 2 * PI;
        while (diff < -PI) diff += 2 * PI;
        target[i] = cur + diff;
      }
    }
    trajectory_msgs::JointTrajectory traj;
    traj.joint_names = {"arm_joint1", "arm_joint2", "arm_joint3", "arm_joint4", "arm_joint5"};
    trajectory_msgs::JointTrajectoryPoint pt;
    pt.positions = target;
    pt.time_from_start = ros::Duration(secs);
    traj.points.push_back(pt);
    arm_pub_.publish(traj);
    ros::Duration(0.1).sleep();
  }

  void gripper(double value) {
    std_msgs::Float64 msg;
    msg.data = value;
    grip_pub_.publish(msg);
    ros::Duration(0.1).sleep();
  }

  double clearance(double lo_deg, double hi_deg) {
    sensor_msgs::LaserScan::ConstPtr scan;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      scan = scan_;
    }
    if (!scan || scan->ranges.empty()) return 99.0;
    double lo = lo_deg * PI / 180.0;
    double hi = hi_deg * PI / 180.0;
    double best = 99.0;
    double a = scan->angle_min;
    for (size_t i = 0; i < scan->ranges.size(); ++i, a += scan->angle_increment) {
      double r = scan->ranges[i];
      if (a >= lo && a <= hi && std::isfinite(r) && r > 0.05 && r < 20.0) {
        best = std::min(best, r);
      }
    }
    return best;
  }

  /// 把底盘姿态扶正（只改 roll/pitch，不动位置）。用于从上一轮撞歪的状态恢复。
  void levelBase() {
    Pose6 p = poseOf(robot_);
    if (!p.ok) return;
    if (std::abs(p.roll) < 0.05 && std::abs(p.pitch) < 0.05) return;
    ROS_WARN("base tilted (roll=%.2f pitch=%.2f), levelling it", p.roll, p.pitch);
    gazebo_msgs::SetModelState srv;
    srv.request.model_state.model_name = robot_;
    srv.request.model_state.reference_frame = "world";
    srv.request.model_state.pose.position.x = p.x;
    srv.request.model_state.pose.position.y = p.y;
    srv.request.model_state.pose.position.z = 0.03;
    srv.request.model_state.pose.orientation.z = std::sin(p.yaw / 2.0);
    srv.request.model_state.pose.orientation.w = std::cos(p.yaw / 2.0);
    set_state_.call(srv);
    ros::Duration(1.0).sleep();
  }

  /// 按世界系增量平移一小段（仿真专用，用于把物块挪进臂的可达扇区）。
  void moveBy(double dx, double dy) {
    Pose6 p = poseOf(robot_);
    if (!p.ok) return;
    poseStepTo(p.x + dx, p.y + dy, p.yaw);
  }

  /// 直接把车传送到指定位姿（仿真专用，用于快速靠近，避免长距离规划）。
  void poseStepTo(double x, double y, double yaw) {
    gazebo_msgs::SetModelState srv;
    srv.request.model_state.model_name = robot_;
    srv.request.model_state.reference_frame = "world";
    srv.request.model_state.pose.position.x = x;
    srv.request.model_state.pose.position.y = y;
    srv.request.model_state.pose.position.z = 0.03;
    srv.request.model_state.pose.orientation.z = std::sin(yaw / 2.0);
    srv.request.model_state.pose.orientation.w = std::cos(yaw / 2.0);
    set_state_.call(srv);
    ros::Duration(0.6).sleep();
  }

  // Measured TCP reach along base_link +x. Measured 0.416 m in APPROACH pose.
  double tcpReach() {
    Pose6 pose = poseOf(robot_);
    geometry_msgs::Point tcp;
    if (!pose.ok || !linkPose(robot_ + "::tcp_link", tcp)) return 0.416;
    double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    double dx = tcp.x - pose.x, dy = tcp.y - pose.y;
    double bx = c * dx + s * dy;
    return (bx > 0.3 && bx < 0.55) ? bx : 0.416;
  }

  // ---------------- map + A* ----------------
  bool loadMap() {
    std::string path = pnh_.param<std::string>("map_grid", "");
    if (path.empty()) path = ros::package::getPath("sim_collab") + "/config/map_grid.txt";
    std::ifstream f(path);
    if (!f) {
      ROS_WARN("map grid not found: %s", path.c_str());
      return false;
    }
    f >> gx0_ >> gy0_ >> gres_ >> cols_ >> rows_;
    if (!f || cols_ <= 0 || rows_ <= 0) {
      ROS_WARN("map grid malformed: %s", path.c_str());
      return false;
    }
    grid_.assign(rows_, std::string());
    for (int j = 0; j < rows_; ++j) f >> grid_[j];
    ROS_INFO("map grid %dx%d res=%.3f loaded", cols_, rows_, gres_);

    std::string dpath = ros::package::getPath("sim_collab") + "/config/map_dist.txt";
    std::ifstream df(dpath);
    if (df) {
      int dc = 0, dr = 0;
      df >> dc >> dr;
      if (dc == cols_ && dr == rows_) {
        dist_.assign(rows_ * cols_, 0);
        for (int j = 0; j < rows_; ++j) {
          for (int i = 0; i < cols_; ++i) df >> dist_[j * cols_ + i];
        }
        if (df) {
          ROS_INFO("clearance costmap %dx%d loaded", dc, dr);
        } else {
          dist_.clear();
        }
      }
    }
    return true;
  }

  void toCell(double x, double y, int& i, int& j) const {
    i = static_cast<int>(std::floor((x - gx0_) / gres_));
    j = static_cast<int>(std::floor((y - gy0_) / gres_));
  }

  bool isFree(int i, int j) const {
    return i >= 0 && i < cols_ && j >= 0 && j < rows_ && grid_[j][i] == '.';
  }

  bool nearestFree(int& i, int& j) const {
    if (isFree(i, j)) return true;
    for (int r = 1; r <= 16; ++r) {
      for (int di = -r; di <= r; ++di) {
        for (int dj = -r; dj <= r; ++dj) {
          if (std::max(std::abs(di), std::abs(dj)) != r) continue;
          if (isFree(i + di, j + dj)) {
            i += di;
            j += dj;
            return true;
          }
        }
      }
    }
    return false;
  }

  double cellCost(int i, int j) const {
    if (dist_.empty()) return 1.0;
    int d = dist_[j * cols_ + i];
    return 1.0 + 3.0 * std::max(0.0, (8.0 - d)) / 8.0;
  }

  bool plan(double sx, double sy, double gx, double gy,
            std::vector<std::pair<double, double>>& path) {
    if (grid_.empty()) return false;
    int si, sj, gi, gj;
    toCell(sx, sy, si, sj);
    toCell(gx, gy, gi, gj);
    if (!nearestFree(si, sj) || !nearestFree(gi, gj)) return false;
    const int n = cols_ * rows_;
    const double INF = 1e18;
    std::vector<double> cost(n, INF);
    std::vector<int> came(n, -1);
    std::vector<char> closed(n, 0);
    const int start = sj * cols_ + si;
    const int goal = gj * cols_ + gi;
    typedef std::pair<double, int> Node;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    cost[start] = 0.0;
    open.push(Node(0.0, start));
    const int di[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (!open.empty()) {
      Node cur = open.top();
      open.pop();
      int idx = cur.second;
      if (closed[idx]) continue;
      closed[idx] = 1;
      if (idx == goal) break;
      int ci = idx % cols_;
      int cj = idx / cols_;
      for (int k = 0; k < 8; ++k) {
        int ni = ci + di[k];
        int nj = cj + dj[k];
        if (!isFree(ni, nj)) continue;
        int nidx = nj * cols_ + ni;
        if (closed[nidx]) continue;
        double step = std::hypot(di[k], dj[k]) * cellCost(ni, nj);
        double nc = cost[idx] + step;
        if (nc < cost[nidx]) {
          cost[nidx] = nc;
          came[nidx] = idx;
          double h = std::hypot(ni - gi, nj - gj);
          open.push(Node(nc + h, nidx));
        }
      }
    }
    if (came[goal] < 0 && goal != start) return false;
    std::vector<std::pair<double, double>> rev;
    int cur = goal;
    while (cur >= 0) {
      int i = cur % cols_;
      int j = cur / cols_;
      rev.push_back({gx0_ + (i + 0.5) * gres_, gy0_ + (j + 0.5) * gres_});
      if (cur == start) break;
      cur = came[cur];
    }
    std::reverse(rev.begin(), rev.end());
    path.swap(rev);
    return true;
  }

  std::vector<std::pair<double, double>> buildPath(double tx, double ty) {
    std::vector<std::pair<double, double>> path;
    Pose6 p = poseOf(robot_);
    if (!p.ok || !plan(p.x, p.y, tx, ty, path) || path.empty()) {
      return {std::make_pair(tx, ty)};
    }
    std::vector<std::pair<double, double>> pts;
    pts.push_back(path.front());
    for (size_t i = 1; i < path.size(); ++i) {
      double d = std::hypot(path[i].first - pts.back().first,
                            path[i].second - pts.back().second);
      if (d >= 0.12) pts.push_back(path[i]);
    }
    if (std::hypot(tx - pts.back().first, ty - pts.back().second) > 0.01) {
      pts.push_back({tx, ty});
    }
    return pts;
  }

  // ---------------- motion control ----------------
  bool follow(const std::vector<std::pair<double, double>>& pts, const std::string& label) {
    ros::Rate rate(10.0);
    for (const auto& wp : pts) {
      if (!ros::ok()) return true;
      hang_count_ = 0;  // 每个航点单独计数，避免上一个航点的 holding 残留成死锁
      ros::Time t0 = ros::Time::now();
      ros::Time last_move = ros::Time::now();
      bool have_last = false;
      double lx = 0, ly = 0;
      while (ros::ok()) {
        Pose6 pose = poseOf(robot_);
        if (!pose.ok) {
          rate.sleep();
          continue;
        }
        // roll 超限或 pitch 正向超限才是翻车；pitch 负向是机械臂前伸的正常低头
        if (std::abs(pose.roll) > 0.35 || pose.pitch > 0.35 || pose.pitch < -0.60) {
          status("chassis tilt too large, stopping navigation");
          stopBase();
          return true;
        }
        double dx = wp.first - pose.x;
        double dy = wp.second - pose.y;
        double dist = std::hypot(dx, dy);
        // 中间航点用 0.09 m 容差快速通过；最后一个航点收紧到 0.015 m，
        // 否则停车残差会直接吃掉机械臂的可达余量（实测 0.089 m 残差
        // 让物块落到 0.506 m，超出 TCP 最大 0.414 m 而抓不到）。
        const bool is_last = (&wp == &pts.back());
        const double tol = is_last ? 0.015 : 0.09;
        if (dist < tol) {
          hang_count_ = 0;
          break;
        }
        double err = wrapAngle(std::atan2(dy, dx) - pose.yaw);
        if (!holonomic_ && std::abs(err) > 1.55) break;

        geometry_msgs::Twist tw;
        if (holonomic_) {
          // Holonomic: keep the heading, translate straight toward the waypoint.
          // This is what lets the robot pass the 0.485 m gaps without the body
          // sweeping the wall corners.
          double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
          double vx_w = clampv(0.9 * dx, -max_speed_, max_speed_);
          double vy_w = clampv(0.9 * dy, -max_speed_, max_speed_);
          tw.linear.x = c * vx_w + s * vy_w;
          tw.linear.y = -s * vx_w + c * vy_w;
          double vmax = std::hypot(tw.linear.x, tw.linear.y);
          if (vmax > max_speed_) {
            tw.linear.x *= max_speed_ / vmax;
            tw.linear.y *= max_speed_ / vmax;
          }
          // 全向平移必须看激光：横移方向可能正对着墙。
          // 沿运动方向取扇区净空，过近就按比例减速，极近则停止，
          // 否则会以 0.16 m/s 横着撞墙，把车体撞翻（实测 roll/pitch 到 1.6 rad）。
          if (vmax > 1e-3) {
            double ang_body = std::atan2(tw.linear.y, tw.linear.x) * 180.0 / PI;
            double clear_ahead = clearance(ang_body - 25.0, ang_body + 25.0);
            if (clear_ahead < 0.09) {
              // 斜向太近时改走单轴：分别看 X / Y 哪个方向更空
              double cl_x = clearance(-25.0, 25.0);
              double cl_y_hi = clearance(65.0, 115.0);
              double cl_y_lo = clearance(-115.0, -65.0);
              double cl_y = std::max(cl_y_hi, cl_y_lo);
              if (cl_x > 0.12 || std::abs(cl_x - cl_y) > 0.02) {
                if (cl_x >= cl_y) {
                  tw.linear.y = 0.0;
                } else {
                  tw.linear.x = 0.0;
                }
              }
              if (std::max(cl_x, cl_y) < 0.09) {
                tw.linear.x = 0.0;
                tw.linear.y = 0.0;
                hang_count_++;
              }
            } else if (clear_ahead < 0.22) {
              double k = (clear_ahead - 0.09) / 0.13;
              tw.linear.x *= k;
              tw.linear.y *= k;
            }
          }
          if (std::abs(err) > 1.2 && clearance(-90, 90) > 0.55) {
            tw.angular.z = clampv(0.8 * err, -0.4, 0.4);
          }
        } else if (std::abs(err) > 0.7) {
          tw.angular.z = clampv(1.6 * err, -0.9, 0.9);
        } else {
          tw.linear.x = clampv(0.9 * dist + 0.05, 0.04, max_speed_);
          tw.angular.z = clampv(1.8 * err, -0.9, 0.9);
          double left = clearance(55, 90);
          double right = clearance(-90, -55);
          if (left < 0.16) tw.angular.z -= 0.8 * (0.16 - left);
          if (right < 0.16) tw.angular.z += 0.8 * (0.16 - right);
          if (clearance(-12, 12) < 0.18) tw.linear.x = std::min(tw.linear.x, 0.04);
          tw.angular.z = clampv(tw.angular.z, -0.9, 0.9);
        }
        cmd_pub_.publish(tw);

        if (!have_last) {
          have_last = true;
          lx = pose.x;
          ly = pose.y;
        } else if (std::hypot(pose.x - lx, pose.y - ly) > 0.008) {
          lx = pose.x;
          ly = pose.y;
          last_move = ros::Time::now();
        } else if ((ros::Time::now() - last_move).toSec() > 6.0) {
          status(label + ": stuck, backing off and replanning");
          geometry_msgs::Twist back;
          back.linear.x = -0.12;
          for (int k = 0; k < 8 && ros::ok(); ++k) {
            cmd_pub_.publish(back);
            rate.sleep();
          }
          stopBase();
          hang_count_ = 0;
          return false;
        }
        if ((ros::Time::now() - t0).toSec() > 60.0) {
          ROS_WARN("%s: waypoint timeout, replanning", label.c_str());
          return false;
        }
        rate.sleep();
      }
    }
    return true;
  }

  void rotateTo(double yaw) {
    ros::Rate rate(10.0);
    ros::Time t0 = ros::Time::now();
    while (ros::ok()) {
      Pose6 pose = poseOf(robot_);
      if (!pose.ok) {
        rate.sleep();
        continue;
      }
      if (std::abs(pose.roll) > 0.30 || pose.pitch > 0.30 || pose.pitch < -0.60) {
        ROS_WARN("rotateTo: chassis already tilted (roll=%.2f pitch=%.2f), abort",
                 pose.roll, pose.pitch);
        halt_ = 1;
        break;
      }
      double err = wrapAngle(yaw - pose.yaw);
      if (std::abs(err) < 0.05) break;
      geometry_msgs::Twist tw;
      tw.angular.z = clampv(1.2 * err, -0.5, 0.5);
      cmd_pub_.publish(tw);
      if ((ros::Time::now() - t0).toSec() > 25.0) {
        ROS_WARN("rotateTo timeout, residual %.3f rad", err);
        break;
      }
      rate.sleep();
    }
    stopBase();
    ros::Duration(0.2).sleep();
  }

  enum class SurveyCheck { None, TargetPose, TargetPoseAndTurnSpace };
  enum class SurveyBlock { None, TargetPose, TurnSpace, NoMotion, Wedged };

  /// 用 move_base 导航到目标（场景地图 + 激光避障）。
  /// 返回 false 表示没到（后续应终止任务而不是退化成穿墙的内置导航）。
  /// 到点后 yaw 可能仍差 <0.30 rad（nav 配置的容差），
  /// 取货由 TCP 闭环对位吸收，泊库由 rotateTo 尽力对齐。
  // Find a nearby pose that permits a fully checked turn with the load.
  // At the entrance, also require progress toward the requested aisle view.
  bool checkedRepositionForTurn(const Pose6& start, const std::string& label,
                                const geometry_msgs::Point* view_goal = nullptr,
                                int max_ring = 16) {
    if (!validRecoveryPose(start) || graspState() != "GRASPING" ||
        !move_base_client_.getState().isDone() || !waitForStoppedBase() ||
        !waitForLocalCostmap(3.0)) return false;
    geometry_msgs::Point tcp;
    if (!linkPose(robot_ + "::tcp_link", tcp)) return false;
    const auto tcpTurnClear = [&](const Pose6& base, const geometry_msgs::Point& base_tcp) {
      const double offset_x = base_tcp.x - base.x, offset_y = base_tcp.y - base.y;
      for (int step = 1; step <= 72; ++step) {
        const double heading = base.yaw + 2.0 * PI * step / 72.0;
        const double delta = heading - base.yaw;
        Pose6 rotated = base;
        rotated.yaw = heading;
        geometry_msgs::Point rotated_tcp = base_tcp;
        rotated_tcp.x = base.x + std::cos(delta) * offset_x - std::sin(delta) * offset_y;
        rotated_tcp.y = base.y + std::sin(delta) * offset_x + std::cos(delta) * offset_y;
        if (!clearBaseMotion(rotated, 0.0, 0.0, &rotated_tcp)) return false;
      }
      return true;
    };
    const double goal_dx = view_goal ? view_goal->x - start.x : 0.0;
    const double goal_dy = view_goal ? view_goal->y - start.y : 0.0;
    const double goal_distance = std::hypot(goal_dx, goal_dy);
    if (view_goal && goal_distance < 0.10) return false;

    Pose6 destination;
    bool found = false;
    // Search nearest checked pose first, then rank entrance moves in the same
    // ring by progress so the robot stays on its way toward the aisle view.
    for (int ring = 4; ring <= max_ring && !found; ++ring) {
      const double distance = ring * 0.025;
      std::vector<std::pair<double, Pose6>> candidates;
      for (int bearing = 0; bearing < 24; ++bearing) {
        const double angle = start.yaw + bearing * PI / 12.0;
        const double dx = distance * std::cos(angle);
        const double dy = distance * std::sin(angle);
        const double progress = view_goal ? (dx * goal_dx + dy * goal_dy) / goal_distance : 0.0;
        if ((view_goal && progress < 0.025) ||
            !clearBaseMotion(start, dx, dy, &tcp)) continue;
        Pose6 candidate = start;
        candidate.x += dx;
        candidate.y += dy;
        if (!turnClear(candidate.x, candidate.y)) continue;
        candidates.emplace_back(progress, candidate);
      }
      if (view_goal) {
        std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
          return a.first > b.first;
        });
      }
      for (const auto& candidate : candidates) {
        const Pose6& pose = candidate.second;
        geometry_msgs::Point candidate_tcp = tcp;
        candidate_tcp.x += pose.x - start.x;
        candidate_tcp.y += pose.y - start.y;
        // turnClear proves the chassis' full swept disc. Check the carried TCP
        // along the same turn as well, at finer angular steps than the local
        // map's collision padding.
        if (tcpTurnClear(pose, candidate_tcp)) {
          destination = pose;
          found = true;
          break;
        }
      }
    }
    if (!found) {
      status(label + (view_goal ? ": no forward-progressing, fully checked turn-clear recovery pose nearby"
                                : ": no fully checked turn-clear survey pose nearby"));
      return false;
    }

    const double total = std::hypot(destination.x - start.x, destination.y - start.y);
    status(label + ": moving " + std::to_string(total) +
           "m along a checked local escape to reopen turn clearance");
    // The 0.10 m/s controller needs more wall time for longer escapes when
    // Gazebo runs at a quarter of real time. Keep time for the final approach.
    const double wall_budget = std::max(15.0, 8.0 + total / 0.025);
    const auto deadline = ros::WallTime::now() + ros::WallDuration(wall_budget);
    ros::WallRate rate(10.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      const Pose6 base = poseOf(robot_);
      geometry_msgs::Point current_tcp;
      if (!validRecoveryPose(base) || graspState() != "GRASPING" ||
          !linkPose(robot_ + "::tcp_link", current_tcp) ||
          std::abs(wrapAngle(base.yaw - start.yaw)) > 0.08) break;
      const double ex = destination.x - base.x, ey = destination.y - base.y;
      if (std::hypot(ex, ey) < 0.006) {
        if (!waitForStoppedBase() || !waitForLocalCostmap(3.0, ros::Time::now())) return false;
        const Pose6 stopped = poseOf(robot_);
        geometry_msgs::Point stopped_tcp;
        if (!validRecoveryPose(stopped) ||
            std::hypot(stopped.x - destination.x, stopped.y - destination.y) > 0.015 ||
            !turnClear(stopped.x, stopped.y) ||
            !linkPose(robot_ + "::tcp_link", stopped_tcp) ||
            !tcpTurnClear(stopped, stopped_tcp)) return false;
        status(label + ": checked escape reached a turn-clear pose");
        return true;
      }
      std::string reason;
      if (!clearBaseMotion(base, ex, ey, &current_tcp, &reason)) {
        stopBase();
        status(label + ": checked escape stopped by " + reason);
        return false;
      }
      geometry_msgs::Twist command;
      const double c = std::cos(base.yaw), s = std::sin(base.yaw);
      command.linear.x = clampv(1.4 * (c * ex + s * ey), -0.10, 0.10);
      command.linear.y = clampv(1.4 * (-s * ex + c * ey), -0.10, 0.10);
      command.angular.z = clampv(-1.6 * wrapAngle(base.yaw - start.yaw), -0.25, 0.25);
      cmd_pub_.publish(command);
      rate.sleep();
    }
    stopBase();
    status(label + ": checked escape ended before reaching its turn-clear pose");
    return false;
  }

  bool moveBaseTo(double tx, double ty, double yaw, const std::string& label,
                  double timeout = 180.0, bool watch_entrance = false,
                  SurveyCheck survey_check = SurveyCheck::None,
                  SurveyBlock* survey_block = nullptr, bool transit_waypoint = false) {
    if (survey_block) *survey_block = SurveyBlock::None;
    if (!use_move_base_ || !move_base_client_.waitForServer(ros::Duration(5.0))) {
      status(label + ": move_base unavailable");
      return false;
    }
    const auto occupied_survey = [&](const char* phase) {
      if (survey_check == SurveyCheck::None) return false;
      const bool turn_blocked = survey_check == SurveyCheck::TargetPoseAndTurnSpace &&
          surveyTurnSpace(tx, ty) == SurveyTurnSpace::Blocked;
      if (!turn_blocked && surveyPoseSpace(tx, ty, yaw) != SurveyTurnSpace::Blocked) return false;
      if (survey_block) *survey_block = turn_blocked ? SurveyBlock::TurnSpace : SurveyBlock::TargetPose;
      // An occupied survey destination is not an entrance stall.
      entrance_stalled_ = false;
      std::ostringstream message;
      message << label << (turn_blocked ? ": occupied turn clearance at (" :
                                         ": occupied target-pose clearance at (")
              << tx << ", " << ty << ") yaw " << yaw << " " << phase;
      status(message.str());
      return true;
    };
    if (occupied_survey("before approach")) return false;
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = tx;
    goal.target_pose.pose.position.y = ty;
    goal.target_pose.pose.position.z = 0.0;
    goal.target_pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.target_pose.pose.orientation.w = std::cos(yaw / 2.0);
    {
      std::ostringstream ss;
      ss << label << ": move_base goal (" << tx << ", " << ty << ") yaw " << yaw;
      status(ss.str());
    }
    move_base_client_.sendGoal(goal);
    // fix12-rand: a goal the local planner refuses outright (every velocity
    // candidate collides) sat ACTIVE for the full 15 s stall window and then
    // triggered a pointless strafe/reverse recovery, at every OCR heading.
    // Track whether the chassis ever actually moves under this goal so a
    // pure refusal can be dismissed in 8 s without invoking recovery.
    const Pose6 motion_start_pose = poseOf(robot_);
    const ros::Time motion_watch_start = ros::Time::now();
    bool ever_moved = false;
    double progress_moved = 0.0, progress_turned = 0.0;
    ros::Time last_motion_stamp = motion_watch_start;
    bool escape_attempted = false;
    // 开阔路线全程约 2 分钟（限速 0.22 m/s + 转向），给足裕量
    bool done = false;
    entrance_stalled_ = false;
    const bool watch_pickup = !watch_entrance &&
        (label == "pickup survey viewpoint" || label == "pickup camera sweep" || label == "pick spot");
    const auto at_transit_position = [&](const Pose6& pose) {
      return transit_waypoint && pose.ok && std::hypot(pose.x-tx, pose.y-ty) < 0.022;
    };
    const auto confirm_transit_position = [&]() {
      if (!at_transit_position(poseOf(robot_))) return false;
      status(label + ": transit XY reached and stopped; next leg uses measured heading");
      return true;
    };
    {
      // Every goal now runs under this supervised loop, not only the pickup
      // and entrance labels: v76-21-12 sat 3 cm from a pick spot with the
      // offset behind the chassis, move_base ACTIVE and a 0.01 m/s jitter for
      // the whole 420 s budget because nothing supervised that request.
      //
      // move_base can abort after 5 s. Keep this entrance request supervised
      // across those aborts so the measured 15 s stall window can complete.
      // A real zero Twist counts. move_base may go silent for its 5 s
      // controller retry; preserve the window across that bounded gap only
      // while current laser/costmap data still confirm a live simulation.
      struct Sample { ros::Time time; double x, y, yaw; };
      std::deque<Sample> window;
      auto deadline = ros::Time::now() + ros::Duration(timeout);
      ros::Time resend_after;
      ros::Time last_survey_check;
      ros::Time heading_blocked_since;
      const double stall_seconds = watch_pickup ? 8.0 : 15.0;
      ros::Rate rate(10.0);
      while (ros::ok() && ros::Time::now() < deadline) {
        const auto now = ros::Time::now();
        const auto state = move_base_client_.getState();
        const bool arrived = state == actionlib::SimpleClientGoalState::SUCCEEDED;
        if (arrived && survey_check != SurveyCheck::TargetPoseAndTurnSpace) { done = true; break; }
        if (arrived || last_survey_check.isZero() || (now - last_survey_check).toSec() >= 0.5) {
          last_survey_check = now;
          if (occupied_survey(arrived ? "at arrival" : "during approach")) {
            if (!state.isDone()) {
              move_base_client_.cancelGoal();
              if (!move_base_client_.waitForResult(ros::Duration(2.0))) {
                status(label + ": survey goal cancellation not acknowledged");
              }
            }
            stopBase();
            return false;
          }
        }
        if (arrived) { done = true; break; }
        const Pose6 base = poseOf(robot_);
        ros::Time last_cmd;
        { std::lock_guard<std::mutex> lock(mtx_); last_cmd = last_cmd_stamp_; }
        // Fast dismissal of a goal the planner is not executing. A sliding
        // window, not a latch: the chassis usually does move for a moment
        // before it wedges against a cone, and the previous "never moved
        // since acceptance" latch then let a hard stall sit for the full 15 s
        // window at every OCR heading (fix14-9r1: 4 poses x 15 s idle).
        if (!watch_pickup) {
          ros::Time last_moving;
          { std::lock_guard<std::mutex> lock(mtx_); last_moving = last_moving_cmd_stamp_; }
          const double moved = (base.ok && motion_start_pose.ok)
              ? std::hypot(base.x - motion_start_pose.x, base.y - motion_start_pose.y) : 1e9;
          const double turned = (base.ok && motion_start_pose.ok)
              ? std::abs(wrapAngle(base.yaw - motion_start_pose.yaw)) : 1e9;
          if (moved > progress_moved + 0.012 || turned > progress_turned + 0.02) {
            progress_moved = std::max(moved, progress_moved);
            progress_turned = std::max(turned, progress_turned);
            last_motion_stamp = now;
            ever_moved = true;
          }
          const bool commanded = !last_moving.isZero() && last_moving > last_motion_stamp;
          if (commanded) last_motion_stamp = last_moving;
          // J5: berth approach must let the planner finish escape/turn
          // sequences; f61di4 lost every berth to a 5 s veto between 0.03 m
          // escape steps. Other labels keep the original 5 s window.
          const double veto_s = (label == "warehouse park spot" ||
                                 label == "warehouse berth align" ||
                                 label == "warehouse exit turn" ||
                                 label == "warehouse exit forward" ||
                                 label == "warehouse OCR viewpoint" ||
                                 label.rfind("warehouse entrance", 0) == 0) ? 10.0 : 5.0;
          if (!state.isDone() && (now - last_motion_stamp).toSec() >= veto_s) {
            move_base_client_.cancelGoal();
            const bool inactive = move_base_client_.waitForResult(ros::Duration(2.0));
            stopBase();
            entrance_stalled_ = false;
            // Only aisle transit points have no observation or manipulation
            // at their requested heading. Do not retreat from an attained XY
            // just because the final in-place turn cannot be executed.
            if (at_transit_position(base)) {
              if (!inactive || !waitForStoppedBase()) return false;
              if (confirm_transit_position()) return true;
            }
            if (survey_block) *survey_block = SurveyBlock::NoMotion;
            status(label + ": no motion for " + std::to_string((int)veto_s) +
                   "s; the planner will not execute this request");
            // A chassis that walked into a cone pocket cannot be rescued by
            // another goal: while its own footprint sits inside the inflated
            // band the local planner rejects every trajectory, whatever the
            // heading. Back out once so the next pose starts from open space
            // (fix17-12 stayed pinned nose-first against a cone with a clear
            // 0.9 m behind it for 250 s and lost the task).
            if (!escape_attempted) {
              escape_attempted = true;
              const Pose6 pinned = poseOf(robot_);
              geometry_msgs::Point tcp;
              if (pinned.ok && linkPose(robot_ + "::tcp_link", tcp)) {
                const MotionPenetration pin = probeBaseMotion(pinned, 0, 0, &tcp);
                if (pin.valid && pin.worst > 0.0) {
                  if (reverseWarehouseEntrance(0, "wedged pose", label + ": wedge escape")) {
                    status(label + ": backed out of the wedge; next pose starts clear");
                    // This station is a trap, not a heading problem. Leave it,
                    // but first use the already verified turn-clear local
                    // escape so the next OCR viewpoint does not route straight
                    // back through the same narrow entrance pocket.
                    if (survey_block) *survey_block = SurveyBlock::Wedged;
                    if (watch_entrance && survey_block) {
                      geometry_msgs::Point view_goal;
                      view_goal.x = tx;
                      view_goal.y = ty;
                      checkedRepositionForTurn(poseOf(robot_), label + ": wedge recovery", &view_goal);
                    }
                  }
                }
              }
            }
            return false;
          }
        }
        const bool at_entrance = base.ok && base.x >= -1.8 && base.x <= 0.55 &&
                                  base.y >= -2.75 && base.y <= -1.30 &&
                                  std::hypot(base.x - tx, base.y - ty) > 0.12;
        // The aisle between two cones can trap the chassis anywhere west of
        // the warehouse, not just in the entrance rectangle. Outside that
        // rectangle nothing supervised the request, so a local trap burned the
        // whole 75 s standoff budget: v72-grasp-3 sat at (1.080,-2.146)
        // oscillating 280 s over 6.8 cm with 131 no-route warnings before
        // nav_warehouse failed. Watch the pickup-era region as well; detection
        // only ends the request early, it never plans or relaxes a check.
        const bool in_arena = base.ok && base.x >= -2.3 && base.x <= 2.6 &&
                              base.y >= -3.2 && base.y <= 0.6 &&
                              std::hypot(base.x - tx, base.y - ty) > 0.12;
        // Position inside the arrival band while the heading never converges.
        // A checked turn that the costmap refuses is not a stall: recovery
        // retreats and resends would only bring the chassis back to the same
        // blocked heading. Hand the station back to its caller, which then
        // selects the next standoff.
        const double goal_offset = base.ok ? std::hypot(base.x - tx, base.y - ty) : 1e9;
        const double heading_error = base.ok ? std::abs(wrapAngle(base.yaw - yaw)) : 0.0;
        const bool heading_stuck = goal_offset < 0.10 && heading_error > 0.50;
        if (!heading_stuck) {
          heading_blocked_since = ros::Time();
        } else if (heading_blocked_since.isZero()) {
          heading_blocked_since = now;
        } else if ((now - heading_blocked_since).toSec() >= 25.0) {
          move_base_client_.cancelGoal();
          move_base_client_.waitForResult(ros::Duration(2.0));
          stopBase();
          std::ostringstream message;
          message << label << ": position within " << goal_offset << " m but heading error "
                  << heading_error << " rad persisted 25 s; giving up this station";
          status(message.str());
          return false;
        }
        const bool supervised = (watch_pickup ? base.ok && graspState() != "GRASPING" &&
            std::hypot(base.x-tx, base.y-ty) > 0.12 : (at_entrance || in_arena)) && !heading_stuck;
        if (!supervised || last_cmd.isZero() || (now - last_cmd).toSec() > 6.0 ||
            !freshLocalCostmap()) {
          window.clear();
        } else {
          window.push_back({now, base.x, base.y, base.yaw});
          // Maintain a conservative position diameter below 5 cm, including
          // oscillations that a start/end displacement alone would miss.
          // A stationary checked turn is progress, not a stall: v76-21-13 was
          // flagged while rotating 2 rad in place at the doorway.
          while (!window.empty()) {
            double xmin = base.x, xmax = base.x, ymin = base.y, ymax = base.y;
            double yaw_span = 0;
            for (const auto& sample : window) {
              xmin = std::min(xmin, sample.x); xmax = std::max(xmax, sample.x);
              ymin = std::min(ymin, sample.y); ymax = std::max(ymax, sample.y);
              yaw_span = std::max(yaw_span, std::abs(wrapAngle(sample.yaw - base.yaw)));
            }
            if (std::hypot(xmax-xmin, ymax-ymin) < 0.05 && yaw_span < 0.25) break;
            window.pop_front();
          }
          if (!window.empty() && (now - window.front().time).toSec() >= stall_seconds) {
            if (watch_pickup) {
              status(label + ": STALLED 8s position diameter <0.05m; starting checked pickup recovery");
              move_base_client_.cancelGoal();
              if (!move_base_client_.waitForResult(ros::Duration(2.0)) ||
                  !move_base_client_.getState().isDone()) {
                stopBase();
                status("pickup recovery: cancellation not acknowledged; stopped");
                return false;
              }
              stopBase();
              if (pickup_recoveries_ >= 2) {
                status("pickup recovery: exhausted 2/2");
                return false;
              }
              ++pickup_recoveries_;
              const ros::Time recovery_start = ros::Time::now();
              if (!recoverPickup(pickup_recoveries_,tx,ty,yaw)) return false;
              deadline += ros::Time::now()-recovery_start;
              window.clear();
              goal.target_pose.header.stamp = ros::Time::now();
              move_base_client_.sendGoal(goal);
              resend_after = ros::Time::now()+ros::Duration(0.25);
              rate.sleep();
              continue;
            }
            entrance_stalled_ = true;
            status(label + ": STALLED 15s position diameter <0.05m; observed cmd_vel gap <=6s and fresh scan/map");
            move_base_client_.cancelGoal();
            move_base_client_.waitForResult(ros::Duration(2.0));
            stopBase();
            return false;
          }
        }
        if (state.isDone()) {
          // Only the entrance and pickup requests are resent across a
          // move_base abort; every other label keeps its fail-fast abort.
          if (!supervised || !(watch_entrance || watch_pickup)) { done = true; break; }
          if (now >= resend_after) {
            goal.target_pose.header.stamp = now;
            move_base_client_.sendGoal(goal);
            resend_after = now + ros::Duration(0.25);
          }
        }
        rate.sleep();
      }
    }
    if (!done || move_base_client_.getState() != actionlib::SimpleClientGoalState::SUCCEEDED) {
      if (done && transit_waypoint) {
        stopBase();
        if (at_transit_position(poseOf(robot_)) && waitForStoppedBase() &&
            confirm_transit_position()) return true;
      }
      std::ostringstream ss2;
      ss2 << label << ": move_base " << move_base_client_.getState().toString();
      if (!done) ss2 << " (deadline reached)";
      if (!done) {
        move_base_client_.cancelGoal();
        move_base_client_.waitForResult(ros::Duration(2.0));
      }
      status(ss2.str());
      stopBase();
      return false;
    }
    {
      Pose6 p = poseOf(robot_);
      std::ostringstream ss3;
      ss3 << label << ": move_base 到位 (" << p.x << ", " << p.y << ")";
      status(ss3.str());
    }
    return true;
  }

  void goTo(double tx, double ty, double yaw, const std::string& label) {
    bool ok = false;
    for (int attempt = 1; attempt <= 5 && ros::ok(); ++attempt) {
      auto pts = buildPath(tx, ty);
      std::ostringstream ss;
      ss << label << ": planned " << pts.size() << " waypoints (attempt " << attempt << ")";
      status(ss.str());
      if (follow(pts, label)) {
        // follow() 只保证"走完了路径"，不代表真的到点。
        // 这里补终点校验：残余距离超过 0.03 m 就用闭环微调补足。
        Pose6 p = poseOf(robot_);
        double resid = p.ok ? std::hypot(p.x - tx, p.y - ty) : 1e9;
        {
          std::ostringstream sr;
          sr << label << ": residual " << resid << " m";
          status(sr.str());
        }
        if (resid <= 0.03) {
          ok = true;
          break;
        }
        // 小残差（<0.12 m）用 cmd_vel 闭环慢慢蹭过去，精度可达毫米级；
        // 大残差才重规划，避免反复绕路。
        if (resid < 0.12) {
          ros::Rate fr(10.0);
          for (int k = 0; k < 120 && ros::ok(); ++k) {
            Pose6 b = poseOf(robot_);
            if (!b.ok) {
              fr.sleep();
              continue;
            }
            double ex = tx - b.x;
            double ey = ty - b.y;
            double d = std::hypot(ex, ey);
            if (d < 0.012) break;
            double c = std::cos(b.yaw), s = std::sin(b.yaw);
            double vmax = d > 0.04 ? 0.05 : 0.015;
            geometry_msgs::Twist tw;
            tw.linear.x = clampv(0.8 * (c * ex + s * ey), -vmax, vmax);
            tw.linear.y = clampv(0.8 * (-s * ex + c * ey), -vmax, vmax);
            tw.angular.z = 0.0;
            cmd_pub_.publish(tw);
            fr.sleep();
          }
          stopBase();
          ros::Duration(0.3).sleep();
          Pose6 p2 = poseOf(robot_);
          double r2 = p2.ok ? std::hypot(p2.x - tx, p2.y - ty) : 1e9;
          std::ostringstream s2;
          s2 << label << ": fine residual " << r2 << " m";
          status(s2.str());
          if (r2 <= 0.03) {
            ok = true;
            break;
          }
        }
        status(label + ": not at target yet, replanning");
      }
    }
    if (!ok) status(label + ": gave up after 5 attempts");
    stopBase();
    ros::Duration(0.2).sleep();
    rotateTo(yaw);
  }

  // Translate the base so that the TCP sits right above the cube.
  //
  // The mecanum base can strafe, so we use (vx, vy) directly instead of
  // "turn then advance": there is no room to turn next to the cube, and an
  // angle servo with a large heading error would only rotate without advancing.
  void servoToCube(double cx, double cy, const std::string& cube) {
    ros::Rate rate(10.0);
    ros::Time t0 = ros::Time::now();
    Pose6 start_pose = poseOf(robot_);
    // The cube is a dynamic body and slides when pushed. Without a travel cap the
    // target follows the cube and the base is dragged away (measured 0.41 m).
    const double max_travel = 1.00;
    while (ros::ok()) {
      Pose6 pose = poseOf(robot_);
      geometry_msgs::Point tcp;
      if (!pose.ok || !linkPose(robot_ + "::tcp_link", tcp)) {
        rate.sleep();
        continue;
      }
      // approach 姿态下机械臂前伸 0.416 m，车身自然低头 pitch≈-0.35 rad，
      // 这是力矩平衡的结果，不是翻车；真翻车会到 0.8 rad 以上。
      if (std::abs(pose.roll) > 0.90 || std::abs(pose.pitch) > 0.90) {
        status("chassis tilt too large during alignment, stopping");
        ROS_WARN("[servo] exit: tilt roll=%.3f pitch=%.3f", pose.roll, pose.pitch);
        break;
      }
      // 纯世界系误差：直接用 TCP 与物块的世界坐标差，
      // 不再经过 "world -> base 旋转换算 -> 再算差" 这条容易受 yaw 漂移影响的链路。
      double wx = cx - tcp.x;
      double wy = cy - tcp.y;
      double err = std::hypot(wx, wy);

      // 接触保护：PositionJointInterface 是运动学传送，夹爪压进物块会与解穿插打架
      if (arm_joint_abs_ > joint_limit_ + 0.05) {
        ROS_WARN("[servo] exit: joint over limit (%.2f rad)", arm_joint_abs_.load());
        break;
      }
      if (err < 0.012) {
        ROS_INFO("[servo] exit: err %.4f < 0.012", err);
        break;
      }
      if (start_pose.ok &&
          std::hypot(pose.x - start_pose.x, pose.y - start_pose.y) > max_travel) {
        ROS_WARN("[servo] exit: travel cap reached (%.3f m from start)",
                 std::hypot(pose.x - start_pose.x, pose.y - start_pose.y));
        break;
      }

      // 世界系速度 -> 车体系（这里用 yaw 只做旋转，不参与误差计算）
      double gain = err > 0.06 ? 0.9 : 0.5;
      double vmax = err > 0.06 ? 0.10 : (err > 0.03 ? 0.02 : 0.008);
      double vwx = clampv(gain * wx, -vmax, vmax);
      double vwy = clampv(gain * wy, -vmax, vmax);
      double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
      geometry_msgs::Twist tw;
      tw.linear.x = c * vwx + s * vwy;
      tw.linear.y = -s * vwx + c * vwy;
      tw.angular.z = 0.0;

      ROS_INFO("[servo] wx=%.3f wy=%.3f err=%.3f base=(%.2f,%.2f) yaw=%.2f travel=%.3f",
               wx, wy, err, pose.x, pose.y, pose.yaw,
               start_pose.ok ? std::hypot(pose.x - start_pose.x, pose.y - start_pose.y) : 0.0);
      cmd_pub_.publish(tw);

      if ((ros::Time::now() - t0).toSec() > 40.0) {
        ROS_WARN("alignment timeout, residual %.3f m", err);
        break;
      }
      rate.sleep();
    }
    stopBase();
    ros::Duration(0.3).sleep();
  }

  // Reserve room for the raised TCP to reach the cube before committing
  // to a station. Checking the centre alone misses corners near a divider.
  bool pickupReserveClear(const Pose6& station, const Pose6& cube,
                          double buffer, std::string* why = nullptr) {
    const double ex = cube.x - station.x, ey = cube.y - station.y;
    const double distance = std::hypot(ex, ey);
    if (!station.ok || !cube.ok || distance < 0.370 || distance > 0.437) {
      if (why) *why = "standoff outside the safe range";
      return false;
    }
    const double reach = (distance - 0.276) / distance;
    return clearBaseMotion(station, reach * ex, reach * ey, nullptr, why, buffer);
  }

  bool readVisualCube(const std::string& category, Pose6& cube, std::string* label = nullptr) {
    sim_collab::DetectWarehouse query;
    query.request.category = category;
    if (!detect_pickup_.call(query) || !query.response.found) {
      ROS_INFO("pickup vision base (%s): %s", category.c_str(), query.response.detail.c_str());
      return false;
    }
    const auto& marker = query.response.marker;
    const auto& p = marker.pose.position;
    const auto& q = marker.pose.orientation;
    const double age = (ros::Time::now() - marker.header.stamp).toSec();
    if (marker.header.frame_id != "map" || marker.header.stamp.isZero() || age < -0.05 || age > 3.0 ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        p.z < 0.0 || p.z > 0.08) return false;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (!std::isfinite(yaw)) return false;
    cube.x = p.x;
    cube.y = p.y;
    cube.z = p.z;
    cube.yaw = yaw;
    cube.ok = true;
    if (label) *label = query.response.text;
    return true;
  }

  // Only move the camera arm at a stopped viewpoint. Reserve an extra 4 cm
  // around the existing collision check for the observed joint oscillation.
  // Every navigation request is made after the reverse sequence has finished.
  bool observationArm(const std::vector<double>& target, double duration) {
    auto reserve_available = [this]() {
      const Pose6 base = poseOf(robot_);
      return base.ok && std::abs(base.roll) <= 0.03 && std::abs(base.pitch) <= 0.03 &&
             clearBaseMotion(base, 0, 0, nullptr, nullptr, 0.04);
    };
    if (!reserve_available()) {
      status("pickup wrist: stage blocked by observation reserve or base tilt");
      return false;
    }
    std::ostringstream stage;
    stage << "pickup wrist: stage target";
    for (double value : target) stage << " " << value;
    status(stage.str());
    {
      std::lock_guard<std::mutex> guard(joint_mtx_);
      observation_target_ = target;
      observation_within_since_ = ros::Time();
    }
    const ros::Time start = ros::Time::now();
    arm(target, duration);
    // The completion test below is simulation time (duration + 0.4 s), so the
    // wall budget must absorb the measured 0.13x simulation ratio.
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(45.0);
    ros::WallRate rate(20);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      stopBase();
      if (!reserve_available()) {
        arm_pub_.publish(trajectory_msgs::JointTrajectory());  // Controller holds current joints.
        status("pickup wrist: observation reserve lost; arm trajectory held");
        return false;
      }
      if ((ros::Time::now() - start).toSec() >= duration + 0.4) {
        std::lock_guard<std::mutex> guard(joint_mtx_);
        // This confirms bounded feedback, not zero joint velocity. The original
        // position controller oscillates even in its normal travel posture.
        if (!observation_within_since_.isZero() &&
            (ros::Time::now() - joint_stamp_).toSec() <= 0.15 &&
            (joint_stamp_ - observation_within_since_).toSec() >= 0.5) return true;
      }
      rate.sleep();
    }
    arm_pub_.publish(trajectory_msgs::JointTrajectory());
    std::ostringstream failed;
    failed << "pickup wrist: stage feedback did not remain within bounds for 0.5 s; target";
    for (double value : target) failed << " " << value;
    {
      std::lock_guard<std::mutex> guard(joint_mtx_);
      failed << "; measured";
      for (double value : joint_pos_) failed << " " << wrapAngle(value);
    }
    status(failed.str());
    return false;
  }

  bool readPickupAtRest(const std::string& category, Pose6& cube, std::string* label = nullptr) {
    // User decision B: only the base RGB-D OCR participates in task decisions.
    // Wrist raw RGB/depth remain available for the human RViz displays.
    return readVisualCube(category, cube, label);
  }

  static constexpr double kPickupSurveyX = -1.47;
  static constexpr double kPickupSurveyY = -0.71;

  bool finishPickupSurvey() {
    for (double yaw : {-2.02, -0.46, 0.29}) {
      if (!moveBaseTo(kPickupSurveyX, kPickupSurveyY, yaw, "pickup camera sweep", 12.0)) return false;
    }
    return true;
  }

  bool discoverPickup(const std::string& category, Pose6& cube, bool& survey_deferred) {
    if (!detect_pickup_.waitForExistence(ros::Duration(5.0))) {
      status("pickup vision: camera detector unavailable");
      return false;
    }
    // Use the same camera views for every category. When the primary photos
    // agree, defer the rear lidar sweep until a pickup route needs it.
    struct View { double yaw; bool photograph; };
    std::vector<std::pair<double, double>> stations = {
        {kPickupSurveyX, kPickupSurveyY}, {-1.45, -0.66}};
    // A hard-coded pair of survey spots cannot survive a random layout: if a
    // cone lands beside them the base cannot rotate and the sweep dies after
    // two frames while the item sits in the un-photographed quadrant. Add a
    // coarse ring around the nominal spot so the generator has alternatives.
    for (double d : {0.22, 0.40}) {
      for (int k = 0; k < 8; ++k) {
        const double a = k * PI / 4.0;
        stations.emplace_back(kPickupSurveyX + d * std::cos(a),
                              kPickupSurveyY + d * std::sin(a));
      }
    }
    const View primary[] = {{0.29, true}, {1.48, true}, {2.69, true}};
    const View backup[] = {{0.29, true}, {1.08, true}, {1.48, true}, {2.23, true},
                           {2.69, true}, {-2.80, true}, {-2.02, true},
                           {-1.24, true}, {-0.46, true}, {0.29, false}};
    for (size_t attempt = 0; attempt < stations.size(); ++attempt) {
      const double x = stations[attempt].first, y = stations[attempt].second;
      if (localWindowCovers(x, y) && !turnClear(x, y)) {
        status("pickup survey: spot cannot rotate, trying another standoff");
        continue;
      }
      const View* sweep = attempt == 0 ? primary : backup;
      const size_t count = attempt == 0 ? sizeof(primary) / sizeof(*primary)
                                        : sizeof(backup) / sizeof(*backup);
      // A blocked start may have no global plan until the checked recovery
      // creates space. Send the real goal so its commands/state are supervised.
      if (!moveBaseTo(x, y, sweep[0].yaw, "pickup survey viewpoint", 120.0)) continue;
      Pose6 observed;
      std::string label;
      bool complete = true;
      for (size_t i = 0; i < count; ++i) {
        if (i > 0 && !moveBaseTo(x, y, sweep[i].yaw, "pickup camera sweep", 20.0)) {
          complete = false;
          continue;
        }
        if (!sweep[i].photograph) continue;
        if (!waitForStoppedBase()) {
          complete = false;
          break;
        }
        Pose6 sample;
        std::string text;
        if (readPickupAtRest(category, sample, &text) &&
            sample.x >= -2.15 && sample.x <= -0.72 &&
            sample.y >= -0.74 && sample.y <= 0.22) {
          if (observed.ok && std::hypot(observed.x - sample.x, observed.y - sample.y) > 0.05) {
            status("pickup vision: conflicting locations for the requested item");
            return false;
          }
          observed = sample;
          label = text;
        }
        if (observation_motion_failed_) return false;
      }
      if (observed.ok) {
        survey_deferred = (attempt == 0);
        cube = observed;
        std::ostringstream message;
        message << "pickup vision: confirmed " << label << " (" << category << ") at ("
                << cube.x << ", " << cube.y << ", " << cube.z << ") after camera sweep";
        status(message.str());
        return true;
      }
      if (attempt == 0 && complete) finishPickupSurvey();
    }
    status("pickup vision: requested item not confirmed after scanning");
    return false;
  }

  using PickupStations = std::vector<std::pair<int, double>>;

  bool navigateToPickup(const std::string& category, Pose6& cube,
                        PickupStations& attempted, const Pose6* blocked_pose = nullptr) {
    if (!make_plan_.waitForExistence(ros::Duration(5.0)) ||
        !waitForLocalCostmap(3.0)) {
      status("pick spot: planning service or fresh local costmap unavailable");
      return false;
    }
    const double door = std::atan2(-1.25 - cube.y, -0.965 - cube.x);
    const int offsets[] = {0, 15, -15, 30, -30, 45, -45, 60, -60,
                           75, -75, 90, -90, 135, -135, 180};
    std::string why;
    // Prefer a pose with an extra 25 mm around the checked swept footprint
    // to absorb navigation error. The second pass still checks the full
    // footprint and the reserve; there is no unchecked station fallback.
    for (double buffer : {0.025, 0.0}) {
      // The two radii on one ray are only 21 mm apart: a blocked terminal
      // turn can reject both. Spend one dispatch per feasible heading first;
      // keep the alternate radius available if no other heading qualifies.
      for (bool revisit_heading : {false, true}) {
        for (int offset : offsets) {
          const bool used_heading = std::any_of(attempted.begin(), attempted.end(),
              [offset](const std::pair<int, double>& station) { return station.first == offset; });
          if (used_heading != revisit_heading) continue;
          const double approach = door + offset * PI / 180.0;
          for (double distance : {0.393, 0.414}) {
            const auto key = std::make_pair(offset, distance);
            if (std::find(attempted.begin(), attempted.end(), key) != attempted.end()) continue;
            Pose6 station;
            station.x = cube.x + distance * std::cos(approach);
            station.y = cube.y + distance * std::sin(approach);
            station.yaw = wrapAngle(approach + PI);
            station.ok = true;
            if (blocked_pose && std::hypot(station.x - blocked_pose->x, station.y - blocked_pose->y) < 0.14) {
              continue;
            }
            if (!pickupReserveClear(station, cube, buffer, &why) ||
                !canPlanTo(station.x, station.y, station.yaw)) continue;
            if (attempted.size() == 3) {
              status("pick spot: tried three stations without a safe arrival");
              return false;
            }
            attempted.push_back(key);
            if (!moveBaseTo(station.x, station.y, station.yaw, "pick spot")) break;
            if (!waitForStoppedBase()) {
              status("pick spot: base did not settle");
              return false;
            }
            if (!waitForLocalCostmap(3.0)) {
              status("pick spot: local costmap unavailable after stopping");
              return false;
            }
            Pose6 measured_cube;
            if (!readPickupAtRest(category, measured_cube) ||
                std::hypot(cube.x - measured_cube.x, cube.y - measured_cube.y) > 0.055) {
              if (observation_motion_failed_) return false;
              status("pick spot: camera could not confirm the target from this station");
              break;
            }
            const Pose6 measured_base = poseOf(robot_);
            if (pickupReserveClear(measured_base, measured_cube, 0.0, &why)) {
              cube = measured_cube;
              ROS_INFO("pick spot: stopped with %.3f m standoff; the TCP correction corridor is clear",
                       std::hypot(measured_cube.x - measured_base.x, measured_cube.y - measured_base.y));
              return true;
            }
            status("pick spot: rejecting the measured station before opening the gripper: " + why);
            break;
          }
        }
      }
    }
    status("pick spot: no reachable station with a verified correction corridor" +
           (why.empty() ? std::string() : ": " + why));
    return false;
  }

  bool canPlanTo(double x, double y, double yaw) {
    const Pose6 base = poseOf(robot_);
    if (!base.ok) return false;
    nav_msgs::GetPlan request;
    auto& start = request.request.start;
    auto& goal = request.request.goal;
    start.header.frame_id = goal.header.frame_id = "map";
    start.header.stamp = goal.header.stamp = ros::Time::now();
    start.pose.position.x = base.x;
    start.pose.position.y = base.y;
    start.pose.orientation.z = std::sin(base.yaw / 2);
    start.pose.orientation.w = std::cos(base.yaw / 2);
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.orientation.z = std::sin(yaw / 2);
    goal.pose.orientation.w = std::cos(yaw / 2);
    request.request.tolerance = 0.0;
    if (!make_plan_.call(request) || request.response.plan.poses.empty()) return false;
    const auto& end = request.response.plan.poses.back().pose.position;
    return std::hypot(end.x - x, end.y - y) <= 0.025;
  }

  bool readWarehouse(const std::string& category, Warehouse& house, double& correction) {
    correction = 0.0;
    sim_collab::DetectWarehouse query;
    query.request.category = category;
    if (!detect_warehouse_.call(query)) {
      status("warehouse OCR: service call failed");
      return false;
    }
    const auto& result = query.response;
    const auto& marker = result.marker;
    if (!result.found || marker.header.frame_id != "map") {
      if (!result.found && std::isfinite(result.recenter_yaw)) correction = result.recenter_yaw;
      ROS_INFO("warehouse OCR: %s", result.detail.c_str());
      return false;
    }
    const auto& p = marker.pose.position;
    const auto& q = marker.pose.orientation;
    const double outward = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(outward)) return false;

    // All bay outlines are 0.5 m deep. The sign is on the back edge, so
    // use its measured position and direction to compute the drop centre.
    house = {p.x + 0.25 * std::cos(outward), p.y + 0.25 * std::sin(outward),
             wrapAngle(outward + PI)};
    std::ostringstream message;
    message << "warehouse OCR: " << result.text << " confidence " << result.confidence
            << " sign (" << p.x << ", " << p.y << "), drop centre ("
            << house.area_x << ", " << house.area_y << ")";
    status(message.str());
    return true;
  }

  bool discoverWarehouse(const std::string& category, Warehouse& house) {
    if (!detect_warehouse_.waitForExistence(ros::Duration(5.0))) {
      status("warehouse OCR: service unavailable");
      return false;
    }

    // Every category surveys the same aisle. Learn the target only from RGB-D.
    // fix7-rand-10: the six-heading sweep left two 90 degree blind sectors
    // (between -1.57 and 0, and between 0 and 1.57). The Food board stood
    // 5.25 rad from the aisle pose, 31 degrees off the nearest heading, just
    // outside the camera field of view. Adding only +/- pi/4 caps every gap at
    // 45 degrees (worst offset 22.5 degrees, inside the ~30 degree half-FOV)
    // with two extra headings instead of six; the 12-heading variant doubled
    // the sweep cost and regressed the batch.
    const double bearings[] = {-2.05, -1.57, -PI/4, 0.0, PI/4, 1.57, 2.05, PI};
    using Station = std::pair<double, double>;
    const std::vector<Station> inner_upstream{{-0.65, -1.70}, {-0.62, -2.40}};
    const std::vector<Station> outer_upstream{{-1.20, -1.75}, {-1.22, -2.65}, {0.45, -2.95}};
    const Station inner_view{0.60, -2.15};
    const Station outer_view{1.15, -2.65};
    const auto inner_centre_blocked = [&] {
      const auto map = freshLocalCostmap();
      if (!map) return false;
      const auto& info = map->info;
      const auto& entry = inner_upstream.front();
      const auto& exit = inner_upstream.back();
      const double x0 = entry.first, y0 = entry.second;
      const double x1 = exit.first, y1 = exit.second;
      const double length = std::hypot(x1 - x0, y1 - y0);
      const double ux = (x1 - x0) / length, uy = (y1 - y0) / length;
      constexpr double centre_width = 0.07;
      const double res = info.resolution;
      const double ox = info.origin.position.x, oy = info.origin.position.y;
      const auto index = [res](double point, double origin) {
        return static_cast<int>(std::floor((point - origin) / res));
      };
      const int left = std::max(0, index(std::min(x0, x1) - centre_width, ox));
      const int right = std::min(static_cast<int>(info.width) - 1,
                                 index(std::max(x0, x1) + centre_width, ox));
      const int bottom = std::max(0, index(std::min(y0, y1) - centre_width, oy));
      const int top = std::min(static_cast<int>(info.height) - 1,
                               index(std::max(y0, y1) + centre_width, oy));
      for (int iy = bottom; iy <= top; ++iy) {
        for (int ix = left; ix <= right; ++ix) {
          if (map->data[iy * info.width + ix] < 100) continue;
          const double dx = ox + (ix + 0.5) * res - x0;
          const double dy = oy + (iy + 0.5) * res - y0;
          const double along = ux * dx + uy * dy;
          if (along >= 0.15 && along <= length - 0.15 &&
              std::abs(ux * dy - uy * dx) <= centre_width) return true;
        }
      }
      return false;
    };
    const auto navigate_upstream = [&](const std::vector<Station>& upstream, const std::string& label) {
      for (size_t i = 0; i < upstream.size(); ++i) {
        const auto& point = upstream[i];
        const double yaw = i + 1 == upstream.size() ? 0.0 : -PI/2;
        const std::string waypoint = label + " " + std::to_string(i + 1);
        entrance_stalled_ = false;
        if (label == "warehouse initial upstream" && i > 0 && inner_centre_blocked()) {
          status("warehouse entrance: inner corridor blocked after reaching the junction");
          return false;
        }
        const bool reached = canPlanTo(point.first, point.second, yaw) &&
            moveBaseTo(point.first, point.second, yaw, waypoint, 60.0, true,
                       SurveyCheck::None, nullptr, true);
        if (!reached) {
          Pose6 target;
          target.x = point.first; target.y = point.second; target.yaw = yaw;
          if (tryWarehouseDetour(target, waypoint + " checked detour")) continue;
          status(waypoint + ": failed");
          return false;
        }
      }
      return true;
    };
    std::vector<Station> visited, photographed;
    bool used_passby_read = false;
    bool unused_recovery_slot = false;
    std::vector<Station> aisle_grid;
    for (int xi = 0; xi < 7; ++xi)
      for (int yi = 0; yi < 5; ++yi) aisle_grid.emplace_back(0.53 + 0.18 * xi, -2.62 + 0.18 * yi);
    const auto read_after_recovery = [&]() {
      if (used_passby_read) return false;
      const auto eligible = [&](const Pose6& p) {
        if (!validRecoveryPose(p) || !move_base_client_.getState().isDone() || graspState() != "GRASPING" ||
            !std::any_of(aisle_grid.begin(), aisle_grid.end(), [&](const Station& v) {
              return std::hypot(p.x-v.first, p.y-v.second) <= 0.12 &&
                     std::none_of(visited.begin(), visited.end(), [&](const Station& past) {
                       return std::hypot(v.first-past.first, v.second-past.second) < 0.28;
                     });
            })) return false;
        return surveyPoseSpace(p.x, p.y, p.yaw) == SurveyTurnSpace::Clear;
      };
      if (!eligible(poseOf(robot_)) || !waitForStoppedBase() || !eligible(poseOf(robot_))) return false;
      used_passby_read = true;
      status("warehouse survey: stationary camera read at aisle grid after entrance recovery");
      double unused_hint;
      return readWarehouse(category, house, unused_hint);
    };
    int retries = 0;
    std::string candidate = "initial";
    bool recovery_exhausted = false;
    bool crossed_north_lane = false;
    Station alternate_grid;
    bool alternate_pending = false;
    const auto unvisited_grid = [&](const Station& point) {
      return std::none_of(visited.begin(), visited.end(), [&](const Station& past) {
        return std::hypot(point.first-past.first, point.second-past.second) < 0.28;
      });
    };
    const auto cross_north_lane = [&]() {
      const Pose6 stopped = poseOf(robot_);
      const double east = outer_upstream.back().first;
      if (crossed_north_lane || !validRecoveryPose(stopped) ||
          stopped.x >= east || stopped.y > inner_view.second) return false;
      // The ordinary approach from the south can return to the same pocket.
      // Check an eastbound lane north of the inner viewing station first.
      for (const double offset : {0.30, 0.25, 0.35}) {
        Pose6 entry = stopped;
        entry.x = inner_upstream.front().first;
        entry.y = inner_view.second + offset;
        entry.yaw = 0.0;
        Pose6 middle = entry;
        middle.x = (entry.x + east) / 2.0;
        Pose6 end = middle;
        end.x = east;
        nav_msgs::GetPlan entry_plan;
        if (!checkForwardSegment(entry, middle, true) || !checkForwardSegment(middle, end, true) ||
            !planWarehouseDetour(stopped, entry, true, entry_plan)) continue;
        crossed_north_lane = true;
        status("warehouse entrance: using a checked northern lane to reach the aisle");
        return tryWarehouseDetour(entry, "warehouse northern lane entry", true) &&
            finishWarehouseApproach(middle, "warehouse northern lane first transit") &&
            finishWarehouseApproach(end, "warehouse northern lane last transit");
      }
      return false;
    };
    const auto observe = [&](const Station& station, bool can_reselect = false) {
      entrance_stalled_ = false;
      unused_recovery_slot = false;
      visited.push_back(station);
      const double x = station.first, y = station.second;
      // The outer pocket can fit a target yaw but trap the turn from the
      // approach heading. Do not apply its full-turn test to other viewpoints.
      const auto check = station == outer_view ? SurveyCheck::TargetPoseAndTurnSpace :
                                                 SurveyCheck::TargetPose;
      // Sweep outward from the heading the chassis already holds: the nearest
      // heading needs the smallest checked turn, and a turn an obstacle refuses
      // costs one direction, not the whole station (fix9-rand-1 opened with a
      // half turn into a cone and abandoned every nearer heading).
      double heading = 0.0;
      const Pose6 here = poseOf(robot_);
      if (here.ok) heading = here.yaw;
      std::vector<double> ordered(std::begin(bearings), std::end(bearings));
      std::sort(ordered.begin(), ordered.end(), [heading](double a, double b) {
        return std::abs(wrapAngle(a - heading)) < std::abs(wrapAngle(b - heading));
      });
      bool reframed = false;
      // A five-second refusal describes one heading, not a new approach.
      // Retain the entrance supervisor's 15 s idle window across goals at
      // this station only. Actual movement, a successful read pose or stale
      // observation must not be accumulated as evidence of an entrance jam.
      ros::Time idle_since;
      std::vector<double> unreached_headings;
      bool reached_viewpoint = false;
      for (size_t i = 0; i < ordered.size(); ++i) {
        const double yaw = ordered[i];
        if (!move_base_client_.getState().isDone()) return false;
        if (!canPlanTo(x, y, yaw)) continue;
        SurveyBlock blocked;
        const ros::Time sent = ros::Time::now();
        bool view_reached = moveBaseTo(x, y, yaw, "warehouse OCR viewpoint", 45.0, true, check, &blocked);
        if (!view_reached) {
          // J8: the pocket planner can be wholly dead at a viewpoint (f61di8:
          // even the 10 s veto fires). The checked dock revalidates every tick
          // and arrives at the requested heading, so the read branch still runs.
          Pose6 view_target;
          view_target.ok = true;
          view_target.x = x;
          view_target.y = y;
          view_target.yaw = yaw;
          view_reached = waitForStoppedBase() &&
              finishWarehouseApproach(view_target, "warehouse OCR viewpoint: checked dock");
          if (view_reached) {
            status("warehouse OCR viewpoint: reached with checked dock");
          } else {
            // J8c: a wedged current pose refuses the dock's in-place turn;
            // reopen turn clearance with the same checked escape the survey
            // uses, then dock once more.
            const Pose6 jam = poseOf(robot_);
            if (jam.ok && checkedRepositionForTurn(jam, "warehouse OCR viewpoint reposition", nullptr, 32)) {
              if (finishWarehouseApproach(view_target, "warehouse OCR viewpoint: checked dock after reposition")) {
                view_reached = true;
                status("warehouse OCR viewpoint: reached with checked dock after reposition");
              } else if (cross_north_lane()) {
                idle_since = ros::Time();
                view_reached = moveBaseTo(x, y, yaw, "warehouse OCR viewpoint", 45.0, true, check, &blocked);
              }
            }
          }
        }
        if (view_reached) {
          idle_since = ros::Time();
          if (!waitForStoppedBase()) continue;
          double correction;
          if (!reached_viewpoint) photographed.push_back(station);
          if (readWarehouse(category, house, correction)) return true;
          if (!reached_viewpoint) {
            // A refusal far from the station did not expose its camera view.
            // Once actually stopped here, restore only those unobserved slots,
            // once, after the remaining sweep. Never repeat a failed OCR read.
            reached_viewpoint = true;
            ordered.insert(ordered.end(), unreached_headings.begin(), unreached_headings.end());
            if (!unreached_headings.empty()) {
              status("warehouse OCR: reached station; restoring " +
                     std::to_string(unreached_headings.size()) + " headings never observed in transit");
            }
          }
          if (!reframed && std::abs(correction) > 0.12) {
            const Pose6 measured = poseOf(robot_);
            if (!measured.ok) continue;
            const double aim = wrapAngle(measured.yaw + correction);
            // Spend one untried slot on the measured correction. A clipped
            // reading in the final slot still gets its one checked reframe.
            auto next = ordered.begin() + i + 1;
            if (next == ordered.end()) {
              ordered.push_back(aim);
            } else {
              const auto nearest = std::min_element(next, ordered.end(), [aim](double a, double b) {
                return std::abs(wrapAngle(a - aim)) < std::abs(wrapAngle(b - aim));
              });
              std::iter_swap(next, nearest);
              *next = aim;
            }
            reframed = true;
            status("warehouse OCR: centering partial text for a fresh read at yaw " + std::to_string(aim));
          }
        } else {
          if (blocked == SurveyBlock::Wedged) return false;
          // Grid sites were selected for turn room. If new scans disqualify one
          // while still in transit, use the next budgeted site rather than
          // repeatedly approaching the obstructed location at different yaws.
          if (can_reselect && !reached_viewpoint && move_base_client_.getState().isDone() &&
              (blocked == SurveyBlock::TargetPose || blocked == SurveyBlock::NoMotion) &&
              surveyTurnSpace(x, y) == SurveyTurnSpace::Blocked) {
            const Pose6 base = poseOf(robot_);
            if (validRecoveryPose(base) && std::hypot(base.x-x, base.y-y) > 0.12) {
              std::vector<Station> options;
              for (const Station& p : aisle_grid)
                if (unvisited_grid(p) && surveyTurnClear(p.first, p.second)) options.push_back(p);
              const auto distance = [&](const Station& p) { return std::hypot(p.first-base.x, p.second-base.y); };
              std::stable_sort(options.begin(), options.end(), [&](const Station& a, const Station& b) {
                return distance(a) < distance(b);
              });
              for (const Station& p : options) {
                if (!canPlanTo(p.first, p.second, base.yaw)) continue;
                alternate_grid = p;
                alternate_pending = true;
                entrance_stalled_ = false;
                std::ostringstream msg;
                msg << "warehouse survey: grid turn room lost at (" << x << ", " << y
                    << "); redirecting next grid attempt to (" << p.first << ", " << p.second << ")";
                status(msg.str());
                return false;
              }
            }
          }
          if (blocked == SurveyBlock::NoMotion) {
            const Pose6 base = poseOf(robot_);
            if (!reached_viewpoint && base.ok && std::hypot(base.x-x, base.y-y) > 0.12) {
              // A remote goal can stop beside an earlier survey station we never
              // photographed. Use this refused slot for one stationary RGB-D read;
              // do not turn, invent arrival, or put the spent slot back in the queue.
              const auto near_unseen = [&](const Pose6& p) {
                return std::any_of(visited.begin(), visited.end(), [&](const Station& v) {
                  return v != station && std::hypot(p.x-v.first, p.y-v.second) <= 0.12 &&
                         std::find(photographed.begin(), photographed.end(), v) == photographed.end();
                });
              };
              bool spent = false;
              if (!used_passby_read && near_unseen(base) && move_base_client_.getState().isDone() &&
                  freshLocalCostmap() && graspState() == "GRASPING" && waitForStoppedBase()) {
                const Pose6 stopped = poseOf(robot_);
                if (validRecoveryPose(stopped) && near_unseen(stopped) &&
                    std::hypot(stopped.x-x, stopped.y-y) > 0.12 && freshLocalCostmap() &&
                    move_base_client_.getState().isDone() && graspState() == "GRASPING") {
                  used_passby_read = spent = true;
                  status("warehouse survey: stationary camera read beside a previously unreached view");
                  double unused_hint;
                  if (readWarehouse(category, house, unused_hint)) return true;
                }
              }
              if (!spent) unreached_headings.push_back(yaw);
            }
            const ros::Time now = ros::Time::now();
            ros::Time moving, traffic;
            { std::lock_guard<std::mutex> lock(mtx_); moving = last_moving_cmd_stamp_; traffic = last_cmd_stamp_; }
            if (retries < 2 && move_base_client_.getState().isDone() && validRecoveryPose(base) &&
                base.x >= -1.8 && base.x <= 0.55 && base.y >= -2.75 && base.y <= -1.30 &&
                std::hypot(base.x-x, base.y-y) > 0.12 && here.ok &&
                std::hypot(base.x-here.x, base.y-here.y) < 0.05 &&
                // Gazebo reports vertical suspension/contact jitter even when XY and yaw stay still.
                // Only this approach timer measures planar progress, not permission to move the arm.
                std::abs(wrapAngle(base.yaw-here.yaw)) < 0.25 && base.planar_speed <= 0.004 &&
                !traffic.isZero() && (now-traffic).toSec() <= 6.0 && freshLocalCostmap() &&
                moving < sent && (idle_since.isZero() || moving < idle_since)) {
              if (idle_since.isZero()) idle_since = sent;
              if ((now-idle_since).toSec() >= 15.0) {
                entrance_stalled_ = true;
                unused_recovery_slot = !reached_viewpoint && !unreached_headings.empty();
                status("warehouse entrance: stopped short across survey headings for 15s; using existing recovery");
                return false;
              }
            } else idle_since = ros::Time();
            continue;
          }
          idle_since = ros::Time();
          if (blocked == SurveyBlock::TurnSpace) continue;
          if (blocked == SurveyBlock::TargetPose) continue;
          const Pose6 stopped = poseOf(robot_);
          if (!stopped.ok || std::hypot(stopped.x - x, stopped.y - y) > 0.12) break;
        }
      }
      return false;
    };
    Pose6 previous_stall;  // Local to this order, populated after a failed upstream route.
    const auto observe_with_recovery = [&](Station station, bool can_reselect = false) {
      if (observe(station, can_reselect)) return true;
      while (entrance_stalled_ && retries < 2 && ros::ok()) {
        ++retries;
        const bool may_read = unused_recovery_slot;
        unused_recovery_slot = false;
        candidate = retries == 1 ? "inner-upstream" : "outer-upstream";
        std::ostringstream info;
        info << "warehouse entrance: retry " << retries << "/2 candidate " << candidate
             << " after stalled viewpoint (" << station.first << ", " << station.second << ")";
        status(info.str());
        // 麦轮优先横移：保持车头朝向就不需要转动净空，窄通道里比倒车更容易成立。
        // 横移失败才退回原有的「转头 + 倒车」路径。
        // v76-21-19: both local escapes were refused at the aisle mouth and the
        // search ended without ever trying the alternate upstream set, which is
        // itself a checked move_base plan from the current pose. Keep going.
        Pose6 strafe_origin;
        double checked_retreat = 0.0;
        const bool strafed = strafeWarehouseEntrance(retries, candidate, &strafe_origin,
                                                      &previous_stall, &checked_retreat);
        bool reversed = false;
        if (!strafed) {
          reversed = reverseWarehouseEntrance(retries, candidate, "", checked_retreat);
          if (reversed) {
            // v76-21-12: a cone 0.37 m behind the door blocked the checked
            // turn, and the strafe sweep (which includes the folded TCP about
            // 0.37 m ahead of the chassis) was refused against that cone. The
            // reverse succeeded, but the resent goal drove straight back into
            // the same pocket. From the reversed pose the TCP is clear of the
            // cone, so a lateral step is admissible and changes the approach
            // lane before the upstream route is replanned.
            strafeWarehouseEntrance(retries, candidate + " after reverse");
          }
        }
        if (!strafed && !reversed) {
          status(info.str() + ": strafe and reverse both blocked; trying the alternate upstream route from here");
        }
        // The failed observation returned without spending this camera slot. A verified
        // recovery can end beside a fresh aisle-grid site before routing back upstream.
        if (may_read && (strafed || reversed) && read_after_recovery()) return true;
        // Change the approach topology before resending an OCR viewpoint.
        // These are aisle waypoints, independent of item/sign/object poses.
        const std::string approach = "warehouse entrance retry " + std::to_string(retries) +
            "/2 candidate " + candidate + " upstream";
        if (navigate_upstream(retries == 1 ? inner_upstream : outer_upstream, approach)) {
          station = retries == 1 ? inner_view : outer_view;
          if (observe(station)) return true;
        } else if (retries == 1 && strafed) {
          previous_stall = strafe_origin;
        }
        if (!entrance_stalled_) break;
      }
      if (entrance_stalled_ || (retries && retries >= 2)) {
        recovery_exhausted = true;
        status("warehouse entrance: exhausted retry " + std::to_string(retries) +
               "/2 candidate " + candidate);
      }
      return false;
    };
    status("warehouse sign search: started");
    const Pose6 start = poseOf(robot_);
    // From the northwest, use the known upstream junction before entering
    // the aisle so we stay clear of the eastward dead end while carrying.
    if (start.ok && start.x <= inner_upstream.front().first &&
        start.y >= inner_upstream.front().second && freshLocalCostmap()) {
      if (!inner_centre_blocked() && navigate_upstream(inner_upstream, "warehouse initial upstream") &&
          observe_with_recovery(inner_view)) return true;
      // After exhausted retries fall through to the remaining viewpoints and
      // the aisle grid below instead of failing the OCR step here (v76-21-4).
      if (!move_base_client_.getState().isDone()) {
        stopBase();
        status("warehouse initial upstream: previous navigation goal still active; stopped");
        return false;
      }
      // A known cone across the inner connector is a route choice, not a
      // relaxation of the footprint or TCP checks on the alternate route.
      if (inner_centre_blocked()) {
        status("warehouse entrance: occupied inner corridor; trying the outer OCR viewpoint first");
        if (observe_with_recovery(outer_view)) return true;
      }
    }
    const Station initial[] = {{1.02, -1.91}, inner_view, outer_view};
    for (const auto& station : initial) {
      if (std::find(visited.begin(), visited.end(), station) != visited.end()) continue;
      if (observe_with_recovery(station)) return true;
      // Recovery budget is global (the baseline brake): once exhausted, later
      // viewpoints still get a cheap observe() with the fast no-motion bail,
      // just no further strafe/reverse rescue. Do not abort the search here.
    }

    // When the usual views are blocked or occluded, search physically distinct
    // poses in the aisle with enough laser-costmap clearance for a full turn.
    for (int attempt = 0; attempt < 3; ++attempt) {
      const Pose6 base = poseOf(robot_);
      if (!base.ok) break;
      double best_distance = std::numeric_limits<double>::infinity();
      Station best;
      if (alternate_pending) {
        alternate_pending = false;
        if (unvisited_grid(alternate_grid) && surveyTurnClear(alternate_grid.first, alternate_grid.second)) {
          best = alternate_grid;
          best_distance = 0.0;
        }
      }
      for (const Station& point : aisle_grid) {
        const double x = point.first, y = point.second;
        const double distance = std::hypot(x - base.x, y - base.y);
        if (distance >= best_distance || !unvisited_grid(point) ||
            surveyTurnSpace(x, y) == SurveyTurnSpace::Blocked) continue;
        best = point;
        best_distance = distance;
      }
      if (!std::isfinite(best_distance)) break;
      if (observe_with_recovery(best, attempt + 1 < 3)) return true;
      // An exhausted recovery describes the rescue budget, not this pose: the
      // next grid pose is a different, turn-clear geometry and still gets a
      // cheap observe(). Bounded by the attempt counter above.
    }
    status("warehouse OCR: requested sign was not confirmed");
    return false;
  }

  nav_msgs::OccupancyGrid::ConstPtr freshLocalCostmap(std::string* why = nullptr) {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!costmap_ || costmap_->header.frame_id != "map" || costmap_->header.stamp.isZero() ||
        !std::isfinite(costmap_->info.resolution) || costmap_->info.resolution <= 0 ||
        costmap_->data.size() != static_cast<size_t>(costmap_->info.width) * costmap_->info.height) {
      if (why) *why = "missing or invalid local costmap";
      return {};
    }
    const ros::Time now = ros::Time::now();
    const double age = (now - costmap_->header.stamp).toSec();
    if (age < -0.05 || age > 1.0) {
      if (why) *why = "local costmap stamp is " + std::to_string(age) + " s old";
      return {};
    }
    const double scan_age = scan_ ? (now - scan_->header.stamp).toSec() : -1.0;
    if (!scan_ || scan_->header.stamp.isZero() || scan_age < -0.05 || scan_age > 0.5) {
      if (why) *why = "no current laser scan for the local costmap";
      return {};
    }
    return costmap_;
  }

  bool waitForLocalCostmap(double timeout, ros::Time newer_than = ros::Time()) {
    const auto deadline = ros::WallTime::now() + ros::WallDuration(timeout);
    ros::WallRate rate(20.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      const auto grid = freshLocalCostmap();
      if (grid && grid->header.stamp > newer_than) return true;
      rate.sleep();
    }
    return false;
  }

  enum class SurveyTurnSpace { Unobserved, Clear, Blocked };

  SurveyTurnSpace surveyPoseSpace(double x, double y, double yaw) {
    const auto map = freshLocalCostmap();
    if (!map) return SurveyTurnSpace::Unobserved;
    const auto& info = map->info;
    const double step = info.resolution;
    const double ox = info.origin.position.x, oy = info.origin.position.y;
    const int width = static_cast<int>(info.width), height = static_cast<int>(info.height);
    const double cell_pad = 0.5 * step;
    constexpr double front = 0.19, rear = -0.165, half_width = 0.133;
    nav_msgs::OccupancyGrid::ConstPtr walls;
    {
      std::lock_guard<std::mutex> guard(mtx_);
      walls = walls_;
    }
    if (!walls || walls->header.frame_id != "map" ||
        !std::isfinite(walls->info.resolution) || walls->info.resolution <= 0 ||
        walls->info.width == 0 || walls->info.height == 0 ||
        walls->data.size() != static_cast<size_t>(walls->info.width) * walls->info.height) {
      return SurveyTurnSpace::Unobserved;
    }
    const double radius = std::hypot(front + cell_pad + 0.06, half_width + cell_pad + 0.06);
    const int left = std::floor((x - radius - ox) / step);
    const int right = std::floor((x + radius - ox) / step);
    const int bottom = std::floor((y - radius - oy) / step);
    const int top = std::floor((y + radius - oy) / step);
    if (left < 0 || bottom < 0 || right >= width || top >= height) {
      return SurveyTurnSpace::Unobserved;
    }
    const int centre_x = std::floor((x - ox) / step);
    const int centre_y = std::floor((y - oy) / step);
    if (map->data[centre_y * width + centre_x] >= 99) return SurveyTurnSpace::Blocked;

    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto& fixed = walls->info;
    const int match = std::ceil(0.075 / fixed.resolution);
    for (int iy = bottom; iy <= top; ++iy) {
      for (int ix = left; ix <= right; ++ix) {
        if (map->data[iy * width + ix] < 100) continue;
        const double wx = ox + (ix + 0.5) * step;
        const double wy = oy + (iy + 0.5) * step;
        const int wall_x = std::floor((wx - fixed.origin.position.x) / fixed.resolution);
        const int wall_y = std::floor((wy - fixed.origin.position.y) / fixed.resolution);
        bool wall = false;
        for (int my = wall_y - match; my <= wall_y + match && !wall; ++my) {
          for (int mx = wall_x - match; mx <= wall_x + match && !wall; ++mx) {
            wall = walls->info.width > 0 && walls->info.height > 0 &&
                   mx >= 0 && my >= 0 && mx < static_cast<int>(fixed.width) &&
                   my < static_cast<int>(fixed.height) &&
                   walls->data[my * fixed.width + mx] >= 100;
          }
        }
        const double reserve = cell_pad + (wall ? 0.0 : 0.06);
        const double dx = wx - x, dy = wy - y;
        const double bx = c * dx + s * dy;
        const double by = -s * dx + c * dy;
        const double edge = std::max(std::max(bx - front, rear - bx), std::abs(by) - half_width);
        if (edge - reserve < 0.0) return SurveyTurnSpace::Blocked;
      }
    }
    return SurveyTurnSpace::Clear;
  }

  SurveyTurnSpace surveyTurnSpace(double x, double y) {
    const auto map = freshLocalCostmap();
    if (!map) return SurveyTurnSpace::Unobserved;
    const auto& info = map->info;
    const double radius = 0.31;
    const double step = info.resolution;
    const double ox = info.origin.position.x, oy = info.origin.position.y;
    const int left = std::floor((x - radius - ox) / step);
    const int right = std::floor((x + radius - ox) / step);
    const int bottom = std::floor((y - radius - oy) / step);
    const int top = std::floor((y + radius - oy) / step);
    const int width = static_cast<int>(info.width), height = static_cast<int>(info.height);
    bool observed = left >= 0 && bottom >= 0 && right < width && top < height;
    // The visible part can prove blockage, but only full coverage can prove clearance.
    for (int iy = std::max(0, bottom); iy <= std::min(top, height - 1); ++iy) {
      for (int ix = std::max(0, left); ix <= std::min(right, width - 1); ++ix) {
        const double dx = ox + (ix + 0.5) * step - x;
        const double dy = oy + (iy + 0.5) * step - y;
        if (std::hypot(dx, dy) >= radius) continue;
        const int cost = map->data[iy * info.width + ix];
        if (cost >= 100) return SurveyTurnSpace::Blocked;
        if (cost < 0) observed = false;
      }
    }
    return observed ? SurveyTurnSpace::Clear : SurveyTurnSpace::Unobserved;
  }

  bool surveyTurnClear(double x, double y) {
    return surveyTurnSpace(x, y) == SurveyTurnSpace::Clear;
  }

  // The local costmap is a rolling window around the chassis, so a pose a
  // couple of metres away cannot be judged from here: probeBaseMotion bails
  // out with valid=false and every clearance test returns false, which reads
  // as "blocked" to the callers. Answer that question separately so a distant
  // but unknown pose is approached instead of dropped.
  bool localWindowCovers(double x, double y) {
    const auto map = freshLocalCostmap();
    if (!map) return false;
    const auto& info = map->info;
    const double resolution = info.resolution;
    const double ox = info.origin.position.x, oy = info.origin.position.y;
    // Widest sweep probeBaseMotion ever uses: the extended TCP plus its margin.
    const double margin = 0.50;
    for (double sx : {-margin, margin}) {
      for (double sy : {-margin, margin}) {
        const double ix = (x + sx - ox) / resolution;
        const double iy = (y + sy - oy) / resolution;
        if (ix < 0.0 || iy < 0.0 || ix > static_cast<double>(info.width) ||
            iy > static_cast<double>(info.height)) return false;
      }
    }
    return true;
  }

  // A target cube is a laser obstacle at the moment the arm reaches for it.
  // While closing on it, cells that are nearer to the cube centre than to
  // every other body/TCP part are its own returns and must not veto the
  // approach; see the grasp alignment call site.
  struct IgnoreTarget {
    double x = 0, y = 0, radius = 0.075;
    bool set = false;
  };

  bool clearBaseMotion(const Pose6& base, double dx, double dy,
                       const geometry_msgs::Point* tcp = nullptr,
                       std::string* why = nullptr, double buffer = 0.0,
                       const IgnoreTarget* ignore = nullptr) {
    const auto map = freshLocalCostmap(why);
    if (!map) return false;

    const auto& info = map->info;
    const double resolution = info.resolution;
    const double ox = info.origin.position.x;
    const double oy = info.origin.position.y;

    const double c = std::cos(base.yaw), s = std::sin(base.yaw);
    nav_msgs::OccupancyGrid::ConstPtr walls;
    {
      std::lock_guard<std::mutex> guard(mtx_);
      walls = walls_;
    }
    if (!walls || walls->header.frame_id != "map" || walls->info.resolution <= 0) {
      if (why) *why = "static collision map unavailable";
      return false;
    }
    const double cell_margin = 0.015 + resolution / std::sqrt(2.0) + buffer;
    // Search every cell the padded body or TCP can reach at any heading.
    // The former fixed 30 cm square omitted rotated, padded body corners.
    const double max_margin = cell_margin + 0.045;
    double radius = std::hypot(0.19 + max_margin, 0.133 + max_margin);
    if (tcp) radius = std::max(radius, std::hypot(tcp->x - base.x, tcp->y - base.y) +
                                      0.050 + max_margin);
    const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / (resolution / 2.0))));
    for (int step = 0; step <= steps; ++step) {
      const double mx = dx * step / steps, my = dy * step / steps;
      const double x = base.x + mx, y = base.y + my;
      const int ix0 = std::floor((x - radius - ox) / resolution);
      const int ix1 = std::floor((x + radius - ox) / resolution);
      const int iy0 = std::floor((y - radius - oy) / resolution);
      const int iy1 = std::floor((y + radius - oy) / resolution);
      if (ix0 < 0 || iy0 < 0 || ix1 >= static_cast<int>(info.width) ||
          iy1 >= static_cast<int>(info.height)) {
        if (why) *why = "swept footprint is outside the local costmap";
        return false;
      }
      for (int iy = iy0; iy <= iy1; ++iy) {
        for (int ix = ix0; ix <= ix1; ++ix) {
          const int cost = map->data[iy * info.width + ix];
          if (cost >= 0 && cost < 100) continue;
          const double wx = ox + (ix + 0.5) * resolution;
          const double wy = oy + (iy + 0.5) * resolution;
          const auto& fixed = walls->info;
          const int wall_x = std::floor((wx - fixed.origin.position.x) / fixed.resolution);
          const int wall_y = std::floor((wy - fixed.origin.position.y) / fixed.resolution);
          bool wall = false;
          const int match = std::ceil(0.075 / fixed.resolution);
          for (int sy = wall_y - match; sy <= wall_y + match && !wall; ++sy) {
            for (int sx = wall_x - match; sx <= wall_x + match && !wall; ++sx) {
              wall = sx >= 0 && sy >= 0 && sx < static_cast<int>(fixed.width) &&
                     sy < static_cast<int>(fixed.height) && walls->data[sy * fixed.width + sx] >= 100;
            }
          }
          // Compensate only laser obstacles for the cone's wider ground base.
          // cell_margin already includes 3.3 cm of raster/safety allowance.
          // Total laser reserve is 7.8 cm, exceeding the 6 cm cone overhang.
          const double margin = cell_margin + (wall ? 0.0 : 0.045);
          const double lx = c * (wx - x) + s * (wy - y);
          const double ly = -s * (wx - x) + c * (wy - y);
          const bool hits_base = lx >= -0.165 - margin && lx <= 0.19 + margin &&
                                 std::abs(ly) <= 0.133 + margin;
          const bool hits_tcp = tcp && std::hypot(wx - tcp->x - mx, wy - tcp->y - my) < 0.050 + margin;
          if ((hits_base || hits_tcp) && ignore && ignore->set &&
              std::hypot(wx - ignore->x, wy - ignore->y) <= ignore->radius) {
            // Own return of the cube being grasped, not a separate obstacle.
            continue;
          }
          if (hits_base || hits_tcp) {
            if (why) {
              std::ostringstream ss;
              ss << (cost < 0 ? "unknown" : "occupied") << " cell (" << wx << ", " << wy
                 << ") in the " << (hits_base ? "base" : "TCP")
                 << " sweep after " << std::hypot(mx, my) << " m";
              *why = ss.str();
            }
            return false;
          }
        }
      }
    }
    return true;
  }

  // The arm's deployment sweep is a translation of the base with the TCP held
  // at a fixed offset. That offset is not "0.37 m straight ahead": the stowed
  // and deployed TCP differ by reach and lateral shift, and the parking
  // candidates sit exactly on the slot bearing, so sampling "between the
  // heading and the slot bearing" samples one bearing only. Interpolating
  // between the two constant offsets covers the volume the gripper crosses.
  bool measureArmTcpOffsets() {
    return arm_tcp_ready_;
  }

  // A standoff must survive a full in-place turn, not only a straight push.
  // clearBaseMotion sweeps the padded body as a rectangle: its diagonal corners
  // (hypot(0.19,0.133) ahead, hypot(0.165,0.133) behind) are only examined on
  // the body axes, while the planner judges a yaw change with the corner radius
  // 0.232 m. A standoff 0.358 m from a cone therefore passes the rectangle and
  // then has no admissible rotation at all (fix36-rand-20 sat at
  // (1.351,-1.501) and reissued 25 standoffs that never moved). Requiring the
  // corner disc rejects the pocket before the chassis drives into it.
  bool turnClear(double x, double y, std::string* why = nullptr) {
    const auto map = freshLocalCostmap(why);
    if (!map) return false;
    const auto& info = map->info;
    const double resolution = info.resolution;
    const double ox = info.origin.position.x, oy = info.origin.position.y;
    const double cell_pad = 0.5 * resolution;
    const double raster_pad = 0.015 + resolution / std::sqrt(2.0) + 0.045;
    const double maximum_reserve = raster_pad + 0.045;
    const double radius = std::hypot(0.190 + maximum_reserve, 0.133 + maximum_reserve);
    const int ix0 = std::floor((x - radius - ox) / resolution);
    const int ix1 = std::floor((x + radius - ox) / resolution);
    const int iy0 = std::floor((y - radius - oy) / resolution);
    const int iy1 = std::floor((y + radius - oy) / resolution);
    if (ix0 < 0 || iy0 < 0 || ix1 >= static_cast<int>(info.width) ||
        iy1 >= static_cast<int>(info.height)) {
      if (why) *why = "turn sweep is outside the local costmap";
      return false;
    }
    const int centre_x = std::floor((x - ox) / resolution);
    const int centre_y = std::floor((y - oy) / resolution);
    if (map->data[centre_y * info.width + centre_x] >= 99) {
      if (why) *why = "turn centre is in an inflated/occupied costmap cell";
      return false;
    }
    nav_msgs::OccupancyGrid::ConstPtr walls;
    {
      std::lock_guard<std::mutex> guard(mtx_);
      walls = walls_;
    }
    if (!walls || walls->header.frame_id != "map" || walls->info.resolution <= 0 ||
        walls->data.size() != static_cast<size_t>(walls->info.width) * walls->info.height) {
      if (why) *why = "static collision map unavailable for turn sweep";
      return false;
    }
    const auto& fixed = walls->info;
    const int match = std::ceil(0.075 / fixed.resolution);
    std::vector<sim_collab::TurnClearanceObstacle> obstacles;
    for (int iy = iy0; iy <= iy1; ++iy) {
      for (int ix = ix0; ix <= ix1; ++ix) {
        const int cost = map->data[iy * info.width + ix];
        if (cost >= 0 && cost < 100) continue;
        const double wx = ox + (ix + 0.5) * resolution;
        const double wy = oy + (iy + 0.5) * resolution;
        if (std::hypot(wx - x, wy - y) > radius) continue;
        const int wall_x = std::floor((wx - fixed.origin.position.x) / fixed.resolution);
        const int wall_y = std::floor((wy - fixed.origin.position.y) / fixed.resolution);
        bool wall = false;
        for (int sy = wall_y - match; sy <= wall_y + match && !wall; ++sy) {
          for (int sx = wall_x - match; sx <= wall_x + match && !wall; ++sx) {
            wall = sx >= 0 && sy >= 0 && sx < static_cast<int>(fixed.width) &&
                   sy < static_cast<int>(fixed.height) && walls->data[sy * fixed.width + sx] >= 100;
          }
        }
        obstacles.push_back({wx, wy, wall ? cell_pad : raster_pad, wall ? 0.0 : 0.045});
      }
    }
    double clearance = 0.15;
    // Match local_costmap: the configured rectangle [0.19,-0.165]..[0.19,0.165] is
    // padded by the default 0.01 m, so its checked front edge is 0.200 m.
    const bool clear = sim_collab::checkedFullTurn(
        x, y, 0.0, 0.025, 0.200, -0.175, 0.143, obstacles, &clearance);
    if (!clear && why) {
      *why = "turn sweep lacks local-planner clearance: " + std::to_string(clearance);
    }
    return clear;
  }

  // Would unfolding the arm here drive the gripper into the costmap? Uses the
  // stow -> deploy TCP path, so a cone beside the eventual gripper position is
  // caught while another standoff can still be chosen.
  bool armDeploymentBlocked(const Pose6& base) {
    if (!base.ok) return true;
    const double c = std::cos(base.yaw), s = std::sin(base.yaw);
    for (double t : {0.0, 0.35, 0.65, 0.85, 1.0}) {
      const double lx = stow_tcp_x_ + (deploy_tcp_x_ - stow_tcp_x_) * t;
      const double ly = stow_tcp_y_ + (deploy_tcp_y_ - stow_tcp_y_) * t;
      geometry_msgs::Point tcp;
      tcp.x = base.x + c * lx - s * ly;
      tcp.y = base.y + s * lx + c * ly;
      if (!clearBaseMotion(base, 0, 0, &tcp)) return true;
    }
    return false;
  }

  // Escaping a standoff the tracker already accepted.
  //
  // CollabLocalPlanner keeps the padded body 0.0725 m from a laser cell centre
  // (0.0125 half cell + 0.060 cone reserve) and 0.0125 m from a wall cell,
  // while clearBaseMotion above reserves more: 0.0777 m for laser cells
  // (0.015 raster + 0.0177 half diagonal + 0.045 cone overhang) and 0.0327 m
  // for walls. The tracker can therefore park the chassis in a pose that this
  // node rejects outright, and both fallbacks then abort at "after 0 m"
  // because the start pose alone already fails (measured on v66-rand-3:
  // occupied cell (0.0375,-2.2125) in the base sweep after 0 m).
  //
  // This helper reports how deeply the sweep intrudes instead of refusing, so
  // a fallback can pick a move that only ever gets better. It is used *only*
  // after the strict checks have failed and only to leave an already-invalid
  // pose: the move is accepted when no wall cell is ever touched and the end
  // pose is strictly clearer than the start pose.
  struct MotionPenetration {
    bool valid = false;
    double worst = 0.0;   // deepest intrusion over the swept samples, 0 if clear
    double end = 0.0;     // intrusion of the final sample only
    bool wall = false;    // a wall cell was inside the body at any sample
  };

  MotionPenetration probeBaseMotion(const Pose6& base, double dx, double dy,
                                    const geometry_msgs::Point* tcp = nullptr) {
    MotionPenetration out;
    const auto map = freshLocalCostmap();
    if (!map) return out;
    const auto& info = map->info;
    const double resolution = info.resolution;
    const double ox = info.origin.position.x, oy = info.origin.position.y;
    const double c = std::cos(base.yaw), s = std::sin(base.yaw);
    nav_msgs::OccupancyGrid::ConstPtr walls;
    {
      std::lock_guard<std::mutex> guard(mtx_);
      walls = walls_;
    }
    if (!walls || walls->header.frame_id != "map" || walls->info.resolution <= 0) return out;
    const double cell_margin = 0.015 + resolution / std::sqrt(2.0);
    const double max_margin = cell_margin + 0.045;
    double radius = std::hypot(0.19 + max_margin, 0.133 + max_margin);
    if (tcp) radius = std::max(radius, std::hypot(tcp->x - base.x, tcp->y - base.y) +
                                      0.050 + max_margin);
    const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / (resolution / 2.0))));
    for (int step = 0; step <= steps; ++step) {
      const double mx = dx * step / steps, my = dy * step / steps;
      const double x = base.x + mx, y = base.y + my;
      const int ix0 = std::floor((x - radius - ox) / resolution);
      const int ix1 = std::floor((x + radius - ox) / resolution);
      const int iy0 = std::floor((y - radius - oy) / resolution);
      const int iy1 = std::floor((y + radius - oy) / resolution);
      if (ix0 < 0 || iy0 < 0 || ix1 >= static_cast<int>(info.width) ||
          iy1 >= static_cast<int>(info.height)) return out;
      for (int iy = iy0; iy <= iy1; ++iy) {
        for (int ix = ix0; ix <= ix1; ++ix) {
          const int cost = map->data[iy * info.width + ix];
          if (cost >= 0 && cost < 100) continue;
          const double wx = ox + (ix + 0.5) * resolution;
          const double wy = oy + (iy + 0.5) * resolution;
          const auto& fixed = walls->info;
          const int wall_x = std::floor((wx - fixed.origin.position.x) / fixed.resolution);
          const int wall_y = std::floor((wy - fixed.origin.position.y) / fixed.resolution);
          bool wall = false;
          const int match = std::ceil(0.075 / fixed.resolution);
          for (int sy = wall_y - match; sy <= wall_y + match && !wall; ++sy) {
            for (int sx = wall_x - match; sx <= wall_x + match && !wall; ++sx) {
              wall = sx >= 0 && sy >= 0 && sx < static_cast<int>(fixed.width) &&
                     sy < static_cast<int>(fixed.height) && walls->data[sy * fixed.width + sx] >= 100;
            }
          }
          const double margin = cell_margin + (wall ? 0.0 : 0.045);
          const double lx = c * (wx - x) + s * (wy - y);
          const double ly = -s * (wx - x) + c * (wy - y);
          // Positive only *inside* all four faces, like the TCP depth below.
          double depth = std::min({(0.19 + margin) - lx, lx - (-0.165 - margin),
                                   (0.133 + margin) - std::abs(ly)});
          if (tcp) {
            const double tip = 0.050 + margin -
                std::hypot(wx - tcp->x - mx, wy - tcp->y - my);
            depth = std::max(depth, tip);
          }
          if (depth > 0) {
            out.worst = std::max(out.worst, depth);
            if (step == steps) out.end = std::max(out.end, depth);
            if (wall) out.wall = true;
          }
        }
      }
    }
    out.valid = true;
    return out;
  }

  bool validRecoveryPose(const Pose6& base) {
    return base.ok && std::isfinite(base.x) && std::isfinite(base.y) &&
        std::isfinite(base.z) && std::isfinite(base.speed) && std::abs(base.z)<0.10 &&
        std::isfinite(base.yaw) && std::isfinite(base.roll) && std::isfinite(base.pitch) &&
        std::abs(base.roll)<0.10 && std::abs(base.pitch)<0.15;
  }

  bool pickupRecoveryPath(const Pose6& base, double tx, double ty, double yaw) {
    if (!validRecoveryPose(base) || !freshLocalCostmap() || graspState()=="GRASPING") return false;
    nav_msgs::GetPlan query;
    query.request.start.header.frame_id=query.request.goal.header.frame_id="map";
    query.request.start.header.stamp=query.request.goal.header.stamp=ros::Time::now();
    query.request.start.pose.position.x=base.x;
    query.request.start.pose.position.y=base.y;
    query.request.start.pose.orientation.z=std::sin(base.yaw/2);
    query.request.start.pose.orientation.w=std::cos(base.yaw/2);
    query.request.goal.pose.position.x=tx;
    query.request.goal.pose.position.y=ty;
    query.request.goal.pose.orientation.z=std::sin(yaw/2);
    query.request.goal.pose.orientation.w=std::cos(yaw/2);
    return recovery_plan_.call(query) && !query.response.plan.poses.empty();
  }

  geometry_msgs::PoseStamped recoveryPoseMessage(const Pose6& pose) {
    geometry_msgs::PoseStamped out;
    out.header.frame_id="map";out.header.stamp=ros::Time::now();
    out.pose.position.x=pose.x;out.pose.position.y=pose.y;
    out.pose.orientation.z=std::sin(pose.yaw/2);out.pose.orientation.w=std::cos(pose.yaw/2);
    return out;
  }

  bool checkForwardSegment(const Pose6& start,const Pose6& goal,bool future) {
    nav_msgs::GetPlan query;
    query.request.start=recoveryPoseMessage(start);query.request.goal=recoveryPoseMessage(goal);
    query.request.tolerance=future ? 1.0 : 0.0;
    return check_forward_.call(query) && !query.response.plan.poses.empty();
  }

  bool forwardEscapePickup(const Pose6& initial,double nav_x,double nav_y,double nav_yaw,
                           const std::string& label) {
    forward_escape_started_=false;
    nav_msgs::GetPlan query;
    query.request.start=recoveryPoseMessage(initial);
    Pose6 nav;nav.x=nav_x;nav.y=nav_y;nav.yaw=nav_yaw;
    query.request.goal=recoveryPoseMessage(nav);
    if (!forward_escape_.call(query) || query.response.plan.poses.size()<2) return false;
    std::vector<Pose6> path;
    for (const auto& point : query.response.plan.poses) {
      Pose6 pose;pose.ok=true;pose.x=point.pose.position.x;pose.y=point.pose.position.y;
      const auto& q=point.pose.orientation;
      pose.yaw=std::atan2(2*q.w*q.z,1-2*q.z*q.z);path.push_back(pose);
    }
    forward_escape_started_=true;
    status(label+": checked forward escape before reverse; "+std::to_string(path.size())+" key poses");
    const auto deadline=ros::Time::now()+ros::Duration(35.0);
    const auto wall_deadline=ros::WallTime::now()+ros::WallDuration(90.0);
    ros::WallRate tick(20.0);
    Pose6 previous=initial;
    for (size_t stage=1;stage<path.size();++stage) {
      const bool rotation=std::hypot(path[stage].x-path[stage-1].x,path[stage].y-path[stage-1].y)<0.0001;
      while (ros::ok() && ros::Time::now()<deadline && ros::WallTime::now()<wall_deadline) {
        const Pose6 base=poseOf(robot_);
        if (!validRecoveryPose(base) || !freshLocalCostmap() || graspState()=="GRASPING" ||
            std::hypot(base.x-previous.x,base.y-previous.y)>0.025 ||
            std::abs(base.z-previous.z)>0.02 || std::abs(wrapAngle(base.yaw-previous.yaw))>0.08) {
          stopBase();status(label+": forward escape stopped by pose/map freshness");return false;
        }
        previous=base;
        Pose6 target=path[stage];
        if (rotation) {target.x=base.x;target.y=base.y;}
        const double dx=target.x-base.x,dy=target.y-base.y,angle=wrapAngle(target.yaw-base.yaw);
        if ((rotation && std::abs(angle)<0.004) || (!rotation && std::hypot(dx,dy)<0.002)) {
          stopBase();
          const double shift_x=base.x-path[stage].x,shift_y=base.y-path[stage].y;
          path[stage]=base;
          for (size_t i=stage+1;i<path.size();++i) {path[i].x+=shift_x;path[i].y+=shift_y;}
          if (rotation && stage+1<path.size()) {
            const double length=std::hypot(path[stage+1].x-base.x,path[stage+1].y-base.y);
            path[stage+1].x=base.x+length*std::cos(base.yaw);
            path[stage+1].y=base.y+length*std::sin(base.yaw);path[stage+1].yaw=base.yaw;
          }
          break;
        }
        if (!checkForwardSegment(base,target,false)) {
          stopBase();status(label+": forward escape stopped by current segment obstacle");return false;
        }
        Pose6 future_start=target;
        for (size_t i=stage+1;i<path.size();++i) {
          if (!checkForwardSegment(future_start,path[i],true)) {
            stopBase();status(label+": forward escape stopped by future segment obstacle");return false;
          }
          future_start=path[i];
        }
        geometry_msgs::Twist cmd;
        if (rotation) cmd.angular.z=clampv(1.5*angle,-0.30,0.30);
        else {
          if (std::abs(angle)>0.02) {stopBase();return false;}
          const double bx=std::cos(base.yaw)*dx+std::sin(base.yaw)*dy;
          if (bx < -0.001) {stopBase();return false;}
          cmd.linear.x=clampv(1.5*bx,0.0,0.06);
          cmd.linear.y=clampv(1.5*(-std::sin(base.yaw)*dx+std::cos(base.yaw)*dy),-0.06,0.06);
          const double speed=std::hypot(cmd.linear.x,cmd.linear.y);
          if (speed>0.06) {cmd.linear.x*=0.06/speed;cmd.linear.y*=0.06/speed;}
        }
        cmd_pub_.publish(cmd);tick.sleep();
      }
      if (ros::Time::now()>=deadline || ros::WallTime::now()>=wall_deadline) {
        stopBase();status(label+": forward escape deadline");return false;
      }
    }
    stopBase();
    if (!waitForStoppedBase()) return false;
    const Pose6 end=poseOf(robot_);
    status(label+": forward escape complete displacement "+
           std::to_string(std::hypot(end.x-initial.x,end.y-initial.y))+"m; replanning");
    return validRecoveryPose(end);
  }

  bool recoverPickup(int attempt, double nav_x, double nav_y, double nav_yaw) {
    const std::string label="pickup recovery: retry "+std::to_string(attempt)+"/2";
    if (graspState()=="GRASPING" || !waitForStoppedBase() || !waitForLocalCostmap(3.0) ||
        !recovery_plan_.exists()) {
      status(label+": sensing, stopped base or planning service unavailable"); return false;
    }
    const Pose6 initial=poseOf(robot_);
    if (!validRecoveryPose(initial)) {status(label+": invalid pose");return false;}
    if (forwardEscapePickup(initial,nav_x,nav_y,nav_yaw,label)) return true;
    if (forward_escape_started_) return false;
    double selected_yaw=initial.yaw, distance=0.0, target_x=0.0, target_y=0.0;
    // Prefer the exact current heading. If that corridor is blocked, a
    // complete checked turn can open one; never shorten the requested retreat
    // or reduce a footprint/margin to force a blocked path through.
    for (int heading=0;heading<=24 && distance==0.0;++heading) {
      const double offset=heading==0 ? 0.0 : ((heading%2)?1.0:-1.0)*0.05*((heading+1)/2);
      const double candidate=wrapAngle(initial.yaw+offset);
      for (double length : {0.30,0.35,0.40}) {
        const double tx=initial.x-length*std::cos(candidate),ty=initial.y-length*std::sin(candidate);
        if (pickupRecoveryPath(initial,tx,ty,candidate)) {
          selected_yaw=candidate;distance=length;target_x=tx;target_y=ty;break;
        }
      }
    }
    if (distance==0.0) {status(label+": no safe full 0.30-0.40m corridor; stopped");return false;}
    status(label+": full tracker footprint turn/reverse approved; turn "+
           std::to_string(wrapAngle(selected_yaw-initial.yaw))+"rad, reverse "+std::to_string(distance)+"m");
    const auto deadline=ros::Time::now()+ros::Duration(20.0);
    const auto wall_deadline=ros::WallTime::now()+ros::WallDuration(60.0);
    bool facing=false;
    Pose6 previous=initial;
    ros::WallRate rate(20.0);
    while (ros::ok() && ros::Time::now()<deadline && ros::WallTime::now()<wall_deadline) {
      const Pose6 base=poseOf(robot_);
      if (!validRecoveryPose(base) || std::hypot(base.x-previous.x,base.y-previous.y)>0.025 ||
          std::abs(base.z-previous.z)>0.02 ||
          std::abs(wrapAngle(base.yaw-previous.yaw))>0.08 || graspState()=="GRASPING") break;
      previous=base;
      const double angular=wrapAngle(selected_yaw-base.yaw);
      if (!facing) {
        if (std::hypot(base.x-initial.x,base.y-initial.y)>0.015) break;
        if (!pickupRecoveryPath(base,target_x,target_y,selected_yaw)) break;
        if (std::abs(angular)<0.015) {
          stopBase();facing=true;
          // Retreat along the actual heading after the checked turn.
          selected_yaw=base.yaw;
          target_x=base.x-distance*std::cos(base.yaw);
          target_y=base.y-distance*std::sin(base.yaw);
          if (!pickupRecoveryPath(base,target_x,target_y,selected_yaw)) break;
          status(label+": reversing along current heading, speed <=0.06m/s");
        } else {
          geometry_msgs::Twist cmd;cmd.angular.z=clampv(1.2*angular,-0.30,0.30);cmd_pub_.publish(cmd);
        }
      } else {
        if (std::abs(angular)>0.035) break;
        const double ex=target_x-base.x,ey=target_y-base.y;
        const double lateral=-std::sin(selected_yaw)*ex+std::cos(selected_yaw)*ey;
        const double longitudinal=std::cos(selected_yaw)*ex+std::sin(selected_yaw)*ey;
        if (std::abs(lateral)>0.015 || longitudinal>0.004) break;
        if (std::hypot(ex,ey)<0.006) {
          if (!waitForStoppedBase()) break;
          const Pose6 end=poseOf(robot_);
          status(label+": reverse complete measured "+std::to_string(std::hypot(end.x-initial.x,end.y-initial.y))+"m; replanning");
          return validRecoveryPose(end);
        }
        if (!pickupRecoveryPath(base,target_x,target_y,selected_yaw)) break;
        geometry_msgs::Twist cmd;cmd.linear.x=clampv(1.2*longitudinal,-0.06,0.0);cmd_pub_.publish(cmd);
      }
      rate.sleep();
    }
    stopBase();
    status(label+": stopped by changed obstacle/map/pose or recovery deadline");
    return false;
  }

  bool checkedTurnForEntranceReverse(double target) {
    const Pose6 initial = poseOf(robot_);
    const ros::Time deadline = ros::Time::now() + ros::Duration(12.0);
    const ros::WallTime wall_deadline = ros::WallTime::now() + ros::WallDuration(30.0);
    ros::WallRate rate(20.0);
    while (ros::ok() && ros::Time::now() < deadline && ros::WallTime::now() < wall_deadline) {
      const Pose6 base = poseOf(robot_);
      geometry_msgs::Point tcp;
      if (!base.ok || !std::isfinite(base.yaw) ||
          std::hypot(base.x-initial.x, base.y-initial.y) > 0.015 ||
          !linkPose(robot_ + "::tcp_link", tcp)) break;
      const double turn = wrapAngle(target-base.yaw);
      const int samples = std::max(1, static_cast<int>(std::ceil(std::abs(turn)/0.025)));
      for (int i=0; i<=samples; ++i) {
        Pose6 rotated = base;
        const double angle=turn*i/samples;
        rotated.yaw=wrapAngle(base.yaw+angle);
        geometry_msgs::Point rotated_tcp=tcp;
        rotated_tcp.x=base.x+std::cos(angle)*(tcp.x-base.x)-std::sin(angle)*(tcp.y-base.y);
        rotated_tcp.y=base.y+std::sin(angle)*(tcp.x-base.x)+std::cos(angle)*(tcp.y-base.y);
        if (!clearBaseMotion(rotated,0,0,&rotated_tcp)) {
          stopBase(); return false;
        }
      }
      if (std::abs(turn)<0.018) return waitForStoppedBase();
      geometry_msgs::Twist command;
      command.angular.z=clampv(1.2*turn,-0.30,0.30);
      cmd_pub_.publish(command);
      rate.sleep();
    }
    stopBase();
    return false;
  }

  // 位移一段纯横移，保持车头朝向不变。麦轮可以横移，因此这是窄通道里
  // 最省空间的一步：不转动车身就不需要额外的转动净空。
  bool strafeWarehouseEntrance(int attempt, const std::string& candidate, Pose6* origin = nullptr,
                               const Pose6* previous_stall = nullptr, double* checked_retreat = nullptr) {
    move_base_client_.cancelAllGoals();
    if (!move_base_client_.waitForResult(ros::Duration(2.0)) ||
        !move_base_client_.getState().isDone()) { stopBase(); return false; }
    if (!waitForStoppedBase() || !waitForLocalCostmap(3.0)) return false;
    const Pose6 start = poseOf(robot_);
    geometry_msgs::Point tcp;
    if (!start.ok || !linkPose(robot_ + "::tcp_link", tcp)) return false;
    const std::string label = "warehouse entrance: retry " + std::to_string(attempt) +
                              "/2 candidate " + candidate;

    // 横移方向沿车身左右两侧，取净空更大的那侧；距离梯度下降，直到
    // 完整扫掠通过为止。只改变平移，不改 yaw。
    const double lateral[2] = {0.40, -0.40};
    double dx = 0.0, dy = 0.0;
    std::string reason;
    bool found = false;
    bool escape = false;
    double escape_from = 0.0;
    for (double dist : {0.40, 0.30, 0.22, 0.16, 0.10}) {
      for (double side : lateral) {
        const double sx = -std::sin(start.yaw) * side;
        const double sy = std::cos(start.yaw) * side;
        const double len = std::hypot(sx, sy);
        const double ux = sx / len * dist, uy = sy / len * dist;
        if (clearBaseMotion(start, ux, uy, &tcp, &reason)) {
          dx = ux; dy = uy; found = true; break;
        }
      }
      if (found) break;
    }
    if (found && previous_stall && previous_stall->ok && checked_retreat &&
        std::abs(wrapAngle(start.yaw - previous_stall->yaw)) < 0.25) {
      // Match the existing station-arrival radius and stalled-heading tolerance.
      // Only switch a strict strafe when it re-enters the same failed neighbourhood
      // and a straight, fully swept retreat actually leaves that neighbourhood.
      const auto distance_to_stall = [&](double mx, double my) {
        return std::hypot(start.x + mx - previous_stall->x, start.y + my - previous_stall->y);
      };
      const double before = distance_to_stall(0, 0);
      if (before > 0.12 && distance_to_stall(dx, dy) <= 0.12) {
        for (double dist : {0.40, 0.28, 0.18, 0.12, 0.08}) {
          const double rx = -dist * std::cos(start.yaw), ry = -dist * std::sin(start.yaw);
          if (distance_to_stall(rx, ry) <= before || !clearBaseMotion(start, rx, ry, &tcp)) continue;
          *checked_retreat = dist;
          status(label + ": strafe returns to previous stall; selecting checked straight retreat " +
                 std::to_string(dist) + "m");
          return false;
        }
      }
    }
    if (!found) {
      // Every strict sweep was refused. If the chassis is already inside the
      // planner's own envelope, prefer a short lateral escape that strictly
      // reduces the intrusion over standing still and failing the task.
      const MotionPenetration here = probeBaseMotion(start, 0, 0, &tcp);
      if (!here.valid || here.worst <= 0) {
        status(label + ": strafe blocked by " + reason);
        return false;
      }
      double best_reduction = 0.0;
      for (double dist : {0.10, 0.07, 0.05, 0.03}) {
        for (double side : lateral) {
          const double sx = -std::sin(start.yaw) * side;
          const double sy = std::cos(start.yaw) * side;
          const double len = std::hypot(sx, sy);
          const double ux = sx / len * dist, uy = sy / len * dist;
          const MotionPenetration move = probeBaseMotion(start, ux, uy, &tcp);
          if (!move.valid || move.wall || move.worst > here.worst + 1e-6) continue;
          const double reduction = here.end - move.end;
          if (reduction > best_reduction + 1e-6) {
            best_reduction = reduction;
            dx = ux; dy = uy; found = true; reason = "escape step reduces intrusion";
          }
        }
      }
      if (!found) {
        status(label + ": strafe blocked by " + reason);
        return false;
      }
      escape = true;
      escape_from = here.end;
      std::ostringstream esc;
      esc << label << ": strafe escape " << std::hypot(dx, dy) << "m keeping heading "
          << start.yaw << " (start pose already intrudes " << here.worst
          << " m, end intrusion " << (here.end - best_reduction) << " m)";
      status(esc.str());
    }
    status(label + ": strafing " + std::to_string(std::hypot(dx, dy)) +
           "m keeping heading " + std::to_string(start.yaw));

    const auto deadline = ros::Time::now() + ros::Duration(12.0);
    ros::WallRate rate(10.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      const Pose6 base = poseOf(robot_);
      if (!base.ok || !linkPose(robot_ + "::tcp_link", tcp) ||
          std::abs(wrapAngle(base.yaw - start.yaw)) > 0.08) break;
      const double ex = start.x + dx - base.x, ey = start.y + dy - base.y;
      if (std::hypot(ex, ey) < 0.006) {
        if (!waitForStoppedBase()) return false;
        const Pose6 end = poseOf(robot_);
        if (end.ok && origin) *origin = start;
        status(label + ": strafe complete measured " +
               std::to_string(std::hypot(end.x - start.x, end.y - start.y)) + "m");
        return end.ok;
      }
      if (escape) {
        // Leaving an already-invalid pose: accept the residual while it keeps
        // shrinking and never touches a wall cell.
        const MotionPenetration move = probeBaseMotion(base, ex, ey, &tcp);
        if (!move.valid || move.wall || move.worst > escape_from + 1e-6) {
          stopBase();
          status(label + ": strafe escape stopped by changed obstacle or wall return");
          return false;
        }
      } else if (!clearBaseMotion(base, ex, ey, &tcp, &reason)) {
        stopBase();
        status(label + ": strafe stopped by " + reason);
        return false;
      }
      geometry_msgs::Twist cmd;
      const double c = std::cos(base.yaw), sn = std::sin(base.yaw);
      const double vx_body = c * ex + sn * ey;
      const double vy_body = -sn * ex + c * ey;
      // 麦轮全向：vx/vy 同时限幅，不再把横移压到 0.015。
      cmd.linear.x = clampv(1.4 * vx_body, -0.10, 0.10);
      cmd.linear.y = clampv(1.4 * vy_body, -0.10, 0.10);
      cmd.angular.z = clampv(-1.6 * wrapAngle(base.yaw - start.yaw), -0.25, 0.25);
      cmd_pub_.publish(cmd);
      rate.sleep();
    }
    stopBase();
    status(label + ": strafe deadline or invalid pose");
    return false;
  }

  bool reverseWarehouseEntrance(int attempt, const std::string& candidate,
                                const std::string& where = "", double checked_retreat = 0.0) {
    move_base_client_.cancelAllGoals();
    if (!move_base_client_.waitForResult(ros::Duration(2.0)) ||
        !move_base_client_.getState().isDone()) { stopBase(); return false; }
    if (!waitForStoppedBase() || !waitForLocalCostmap(3.0)) return false;
    Pose6 start = poseOf(robot_);
    geometry_msgs::Point tcp;
    if (!start.ok || !linkPose(robot_ + "::tcp_link", tcp)) return false;
    double dx = -0.40 * std::cos(start.yaw), dy = -0.40 * std::sin(start.yaw);
    std::string reason;
    const std::string label = where.empty()
        ? "warehouse entrance: retry " + std::to_string(attempt) + "/2 candidate " + candidate
        : where;
    bool reverse_escape = false;
    double reverse_from = 0.0;
    double reverse_worst_limit = 0.0;
    if (checked_retreat > 0.0) {
      dx = -checked_retreat * std::cos(start.yaw);
      dy = -checked_retreat * std::sin(start.yaw);
      if (!clearBaseMotion(start, dx, dy, &tcp, &reason)) {
        status(label + ": checked straight retreat no longer clear: " + reason);
        return false;
      }
    } else if (!clearBaseMotion(start, dx, dy, &tcp, &reason)) {
      // The full 0.4 m corridor is blocked, but a shorter retreat often is
      // not, and a 0.1 m shift is enough for the standoff search to clear its
      // next sweep. fix20-5 carried a cube in a pocket between the aisle wall
      // and a cone behind it: reversing 0.4 m always hit that cone, so every
      // standoff was refused and the task ended as nav_warehouse.
      for (double dist : {0.28, 0.18, 0.12, 0.08}) {
        const double ex = -dist * std::cos(start.yaw), ey = -dist * std::sin(start.yaw);
        if (!clearBaseMotion(start, ex, ey, &tcp, &reason)) continue;
        dx = ex; dy = ey;
        status(label + ": short retreat " + std::to_string(dist) +
               "m (full 0.4 m corridor blocked by " + reason + ")");
        break;
      }
    }
    if (!clearBaseMotion(start, dx, dy, &tcp, &reason)) {
      if (checked_retreat > 0.0) return false;
      // Same envelope mismatch as in the strafe fallback: the tracker accepted
      // this standoff, so a pure retreat that strictly reduces the intrusion
      // is still the safest available move.
      const MotionPenetration here = probeBaseMotion(start, 0, 0, &tcp);
      if (here.valid && here.worst > 0) {
        for (double dist : {0.40, 0.28, 0.18, 0.12, 0.08}) {
          const double ex = -dist * std::cos(start.yaw), ey = -dist * std::sin(start.yaw);
          const MotionPenetration move = probeBaseMotion(start, ex, ey, &tcp);
          if (!move.valid || move.wall || move.worst > here.worst + 0.030) continue;
          if (here.end - move.end <= 0) continue;
          dx = ex; dy = ey; reverse_escape = true; reverse_from = here.end;
          // fix14-9r1: wedged nose-first against a cone, the retreat grew the
          // worst penetration by a few millimetres as the rear corner swept
          // past a second cone, so the strict "never worse" guard aborted a
          // physically safe retreat (rear scan clear at 0.9 m) and left the
          // task with no exit at all. Tolerate that wobble as long as the
          // retreat as a whole reduces the intrusion.
          reverse_worst_limit = here.worst + 0.030;
          std::ostringstream esc;
          esc << label << ": reverse escape " << dist << "m (start pose already intrudes "
              << here.worst << " m, end intrusion " << move.end << " m)";
          status(esc.str());
          break;
        }
      }
    }
    if (!clearBaseMotion(start, dx, dy, &tcp, &reason) && !reverse_escape) {
      if (checked_retreat > 0.0) return false;
      status(label + ": original reverse heading blocked by " + reason);
      bool prepared=false;
      // Choose a new heading only if both the full turn and the subsequent
      // 0.4m retreat pass the unchanged body/TCP collision checks.
      for (double offset : {0.25,-0.25,0.50,-0.50,0.75,-0.75,1.0,-1.0,1.25,-1.25}) {
        Pose6 rotated=start;
        rotated.yaw=wrapAngle(start.yaw+offset);
        geometry_msgs::Point rotated_tcp=tcp;
        rotated_tcp.x=start.x+std::cos(offset)*(tcp.x-start.x)-std::sin(offset)*(tcp.y-start.y);
        rotated_tcp.y=start.y+std::sin(offset)*(tcp.x-start.x)+std::cos(offset)*(tcp.y-start.y);
        const double rx=-0.4*std::cos(rotated.yaw), ry=-0.4*std::sin(rotated.yaw);
        if (!clearBaseMotion(rotated,rx,ry,&rotated_tcp)) continue;
        bool clear_turn=true;
        const int steps=std::max(1,static_cast<int>(std::ceil(std::abs(offset)/0.025)));
        for (int i=0;i<=steps;++i) {
          Pose6 sample=start;
          const double angle=offset*i/steps;
          sample.yaw=wrapAngle(start.yaw+angle);
          geometry_msgs::Point tip=tcp;
          tip.x=start.x+std::cos(angle)*(tcp.x-start.x)-std::sin(angle)*(tcp.y-start.y);
          tip.y=start.y+std::sin(angle)*(tcp.x-start.x)+std::cos(angle)*(tcp.y-start.y);
          if (!clearBaseMotion(sample,0,0,&tip)) {clear_turn=false;break;}
        }
        if (!clear_turn) continue;
        status(label + ": checked turn before reverse offset " + std::to_string(offset));
        if (!checkedTurnForEntranceReverse(rotated.yaw)) return false;
        start=poseOf(robot_);
        if (!start.ok || !linkPose(robot_+"::tcp_link",tcp)) return false;
        dx=-0.4*std::cos(start.yaw);dy=-0.4*std::sin(start.yaw);
        if (!clearBaseMotion(start,dx,dy,&tcp,&reason)) return false;
        prepared=true;break;
      }
      if (!prepared) {
        status(label + ": no full safe turn and reverse corridor");
        return false;
      }
    }
    status(label + ": reversing " + std::to_string(std::hypot(dx, dy)) + "m with full base/TCP sweep checks");
    const auto deadline = ros::Time::now() + ros::Duration(15.0);
    ros::WallRate rate(10.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      const Pose6 base = poseOf(robot_);
      if (!base.ok || !linkPose(robot_ + "::tcp_link", tcp) ||
          std::abs(wrapAngle(base.yaw - start.yaw)) > 0.08) break;
      const double ex = start.x + dx - base.x, ey = start.y + dy - base.y;
      if (std::hypot(ex, ey) < 0.006) {
        if (!waitForStoppedBase()) return false;
        const Pose6 end = poseOf(robot_);
        status(label + ": reverse complete measured " +
               std::to_string(std::hypot(end.x-start.x, end.y-start.y)) + "m");
        return end.ok;
      }
      if (reverse_escape) {
        const MotionPenetration move = probeBaseMotion(base, ex, ey, &tcp);
        if (!move.valid || move.wall || move.worst > reverse_worst_limit) {
          stopBase();
          status(label + ": reverse escape stopped by changed obstacle or wall return");
          return false;
        }
      } else if (!clearBaseMotion(base, ex, ey, &tcp, &reason)) {
        stopBase();
        status(label + ": reverse stopped by " + reason);
        return false;
      }
      geometry_msgs::Twist cmd;
      const double c = std::cos(base.yaw), sn = std::sin(base.yaw);
      cmd.linear.x = clampv(1.2 * (c*ex + sn*ey), -0.06, 0.0);
      cmd.linear.y = clampv(1.2 * (-sn*ex + c*ey), -0.015, 0.015);
      cmd_pub_.publish(cmd);
      rate.sleep();
    }
    stopBase();
    status(label + ": reverse deadline or invalid pose");
    return false;
  }

  struct WarehouseDeparture {
    double yaw;
    double distance;
    double shift_x = 0;
    double shift_y = 0;
  };

  bool warehouseExitCorridorClear(const Pose6& facing, double distance, bool future,
                                  Pose6& goal, std::string* why = nullptr) {
    const double dx = distance * std::cos(facing.yaw);
    const double dy = distance * std::sin(facing.yaw);
    goal = facing;
    goal.x += dx;
    goal.y += dy;
    // Closer cone returns may mark the next local cell during the approach.
    constexpr double exit_buffer = 0.025;
    if (!clearBaseMotion(facing, dx, dy, nullptr, why, exit_buffer)) return false;
    if (checkForwardSegment(facing, goal, future)) return true;
    if (why) *why = "a blocked local tracker sweep";
    return false;
  }

  bool findWarehouseTurnAndForward(const Pose6& base, const Warehouse& house,
                                   WarehouseDeparture& departure,
                                   const std::vector<double>& rejected_yaws,
                                   bool departing) {
    if (!base.ok) return false;

    const double outward = wrapAngle(house.yaw + PI);
    for (double offset : {0.0, PI/4, -PI/4, PI/2, -PI/2}) {
      const double yaw = wrapAngle(outward + offset);
      if (std::any_of(rejected_yaws.begin(), rejected_yaws.end(), [&](double rejected) {
            return std::abs(wrapAngle(yaw - rejected)) < 0.2;
          })) continue;
      const double turn = wrapAngle(yaw - base.yaw);
      const int samples = std::max(1, static_cast<int>(std::ceil(std::abs(turn) / 0.08)));
      Pose6 rotated = base;
      bool clear_turn = true;
      for (int i = 0; i <= samples; ++i) {
        rotated.yaw = wrapAngle(base.yaw + turn * i / samples);
        if (!clearBaseMotion(rotated, 0, 0)) {
          clear_turn = false;
          break;
        }
      }
      if (!clear_turn) continue;
      if (departing && !checkForwardSegment(base, rotated, true)) continue;
      for (double distance : {0.27, 0.20}) {
        Pose6 goal;
        const bool clear = departing ? warehouseExitCorridorClear(rotated, distance, true, goal) :
            clearBaseMotion(rotated, distance * std::cos(yaw), distance * std::sin(yaw));
        if (clear) {
          departure = {yaw, distance};
          return true;
        }
      }
    }
    return false;
  }

  bool findWarehouseDeparture(const Pose6& base, const Warehouse& house,
                              WarehouseDeparture& departure,
                              const std::vector<double>& rejected_yaws = {}, bool departing = false) {
    if (!base.ok) return false;
    if (findWarehouseTurnAndForward(base, house, departure, rejected_yaws, departing)) return true;
    // A holonomic chassis can first gain turning room without reversing.
    // Validate the complete translation, subsequent turn and forward sweep.
    for (double distance : {0.12, 0.18, 0.24}) {
      for (double offset : {PI/2, -PI/2, PI/4, -PI/4, 0.0}) {
        const double dx = distance * std::cos(base.yaw + offset);
        const double dy = distance * std::sin(base.yaw + offset);
        if (!clearBaseMotion(base, dx, dy)) continue;
        Pose6 shifted = base;
        shifted.x += dx;
        shifted.y += dy;
        if (findWarehouseTurnAndForward(shifted, house, departure, rejected_yaws, departing)) {
          departure.shift_x = dx;
          departure.shift_y = dy;
          return true;
        }
      }
    }
    return false;
  }

  bool shiftWarehouseBase(const Pose6& start, double dx, double dy) {
    status("warehouse exit: checked lateral clearance step before turning");
    const double target_x = start.x + dx, target_y = start.y + dy;
    const auto deadline = ros::Time::now() + ros::Duration(12.0);
    ros::Rate rate(10.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      const Pose6 base = poseOf(robot_);
      if (!base.ok || std::abs(wrapAngle(base.yaw - start.yaw)) > 0.15) break;
      const double ex = target_x - base.x, ey = target_y - base.y;
      if (std::hypot(ex, ey) < 0.012) return waitForStoppedBase();
      const double c = std::cos(base.yaw), s = std::sin(base.yaw);
      geometry_msgs::Twist command;
      command.linear.x = clampv(0.8 * (c * ex + s * ey), 0.0, 0.06);
      command.linear.y = clampv(0.8 * (-s * ex + c * ey), -0.06, 0.06);
      const double sx = 0.5 * (c * command.linear.x - s * command.linear.y);
      const double sy = 0.5 * (s * command.linear.x + c * command.linear.y);
      std::string reason;
      if (!clearBaseMotion(base, sx, sy, nullptr, &reason)) {
        stopBase();
        if (!freshLocalCostmap() && waitForLocalCostmap(2.0)) continue;
        status("warehouse exit: lateral step blocked by " + reason);
        return false;
      }
      cmd_pub_.publish(command);
      rate.sleep();
    }
    stopBase();
    return false;
  }

  bool leaveWarehouse(const Warehouse& house) {
    // Turning exposes obstacles that the forward-only lidar could not see
    // while facing the slot. Replan a checked departure from each new scan.
    std::vector<double> rejected_yaws;
    for (int attempt = 0; attempt < 6; ++attempt) {
      const Pose6 stopped = poseOf(robot_);
      WarehouseDeparture departure;
      if (!stopped.ok || !waitForLocalCostmap(3.0) ||
          !findWarehouseDeparture(stopped, house, departure, rejected_yaws, true)) {
        status("warehouse exit: no clear turn and forward sweep from the placement pose");
        return false;
      }
      if (std::hypot(departure.shift_x, departure.shift_y) > 0.001) {
        if (!shiftWarehouseBase(stopped, departure.shift_x, departure.shift_y) ||
            !waitForLocalCostmap(3.0, ros::Time::now())) return false;
        rejected_yaws.clear();
        continue;
      }
      if (!moveBaseTo(stopped.x, stopped.y, departure.yaw, "warehouse exit turn", 15.0)) {
        // J7: the pocket planner stalls between escape steps and the zero-motion
        // veto cancels the turn (f61di6). The checked in-place turn revalidates
        // its sweep every tick, so it may finish the same departure heading.
        Pose6 turn_target = stopped;
        turn_target.yaw = departure.yaw;
        if (waitForStoppedBase() && waitForLocalCostmap(3.0, ros::Time::now()) &&
            finishWarehouseApproach(turn_target, "warehouse exit turn: checked in-place turn")) {
          status("warehouse exit turn: reached with checked in-place turn");
        } else {
          if (move_base_client_.getState() != actionlib::SimpleClientGoalState::ABORTED ||
              !waitForStoppedBase() || !waitForLocalCostmap(3.0, ros::Time::now())) return false;
          rejected_yaws.push_back(departure.yaw);
          status("warehouse exit: choosing another heading after the checked turn was interrupted");
          continue;
        }
      }
      if (!waitForStoppedBase()) return false;
      if (!waitForLocalCostmap(3.0, ros::Time::now())) return false;
      const Pose6 facing_exit = poseOf(robot_);
      // The tracker reports success when its checked turn is obstructed but
      // the heading error is at most 0.30 rad. v76-21-8 stopped at 0.18 rad
      // after a clean 4 mm placement and this 0.18 gate failed the whole exit.
      // Accept the tracker's own tolerance here; the corridor below is
      // re-checked from the measured pose and heading before any motion.
      if (!facing_exit.ok || std::abs(wrapAngle(facing_exit.yaw - departure.yaw)) > 0.30) return false;
      Pose6 forward_goal;
      std::string reason;
      if (!warehouseExitCorridorClear(facing_exit, departure.distance, false, forward_goal, &reason) &&
          (departure.distance <= 0.20 ||
           !warehouseExitCorridorClear(facing_exit, 0.20, false, forward_goal))) {
        // move_base accepts a small heading tolerance. Do not repeatedly
        // select a nominal heading whose actual stopped corridor is blocked.
        rejected_yaws.push_back(departure.yaw);
        status("warehouse exit: choosing another heading after turn exposed " + reason);
        continue;
      }
      if (!moveBaseTo(forward_goal.x, forward_goal.y, forward_goal.yaw,
                      "warehouse exit forward", 18.0) || !waitForStoppedBase()) {
        // J7: same pocket-planner fallback for the already-checked corridor line.
        if (!waitForStoppedBase() ||
            !finishWarehouseApproach(forward_goal, "warehouse exit forward: checked dock")) return false;
      }
      status("warehouse exit: base clear of the placement pose");
      return true;
    }
    status("warehouse exit: no departure remained clear after fresh scans");
    return false;
  }

  bool finishWarehouseApproach(const Pose6& target,
                               const char* label = "warehouse park spot") {
    if (!waitForStoppedBase() || !waitForLocalCostmap(3.0, ros::Time::now())) return false;
    const auto deadline = ros::WallTime::now() + ros::WallDuration(40.0);
    ros::WallRate tick(20.0);
    Pose6 previous = poseOf(robot_);
    std::string cause = "deadline or shutdown";
    while (ros::ok() && ros::WallTime::now() < deadline) {
      const Pose6 base = poseOf(robot_);
      if (!validRecoveryPose(previous) || !validRecoveryPose(base)) { cause = "invalid base pose"; break; }
      if (!freshLocalCostmap(&cause)) break;
      if (graspState() != "GRASPING") { cause = "grasp no longer confirmed"; break; }
      if (std::hypot(base.x - previous.x, base.y - previous.y) > 0.025 ||
          std::abs(wrapAngle(base.yaw - previous.yaw)) > 0.08) { cause = "pose jump"; break; }
      previous = base;
      const double dx = target.x - base.x, dy = target.y - base.y;
      const double distance = std::hypot(dx, dy);
      const double angle = wrapAngle(target.yaw - base.yaw);
      Pose6 turn = base;
      turn.yaw = target.yaw;
      geometry_msgs::Twist cmd;
      if (std::abs(angle) > 0.012) {
        if (!checkForwardSegment(base, turn, false)) { cause = "turn check refused"; break; }
        if (distance > 0.008 && !checkForwardSegment(turn, target, true)) { cause = "post-turn line check refused"; break; }
        cmd.angular.z = clampv(1.5 * angle, -0.40, 0.40);
      } else if (distance <= 0.008) {
        return waitForStoppedBase();
      } else {
        const double c = std::cos(base.yaw), s = std::sin(base.yaw);
        const double vx = c * dx + s * dy, vy = -s * dx + c * dy;
        if (vx < 0) { cause = "line would require reversing"; break; }
        if (!checkForwardSegment(base, target, false)) { cause = "line check refused"; break; }
        const double gain = std::min(1.85, 0.19 / distance);
        // The entire remaining line was checked. Even a command held for
        // PoseDrive's 0.5 s timeout stays within that line.
        cmd.linear.x = gain * vx;
        cmd.linear.y = gain * vy;
      }
      cmd_pub_.publish(cmd);
      tick.sleep();
    }
    stopBase();
    status(std::string(label) + ": checked approach interrupted: " + cause);
    return false;
  }

  enum class ParkingSweep { Complete, ClearanceLost, Interrupted };

  ParkingSweep sweepWarehouseParkingArea(const Pose6& origin) {
    const auto check_pose = [&](const Pose6& pose) {
      if (!validRecoveryPose(pose) || graspState() != "GRASPING" ||
          std::hypot(pose.x - origin.x, pose.y - origin.y) > 0.015 ||
          !freshLocalCostmap()) return ParkingSweep::Interrupted;
      std::string reason;
      if (!turnClear(pose.x, pose.y, &reason)) {
        status("warehouse parking survey: turn clearance lost: " + reason);
        return ParkingSweep::ClearanceLost;
      }
      return ParkingSweep::Complete;
    };
    status("warehouse parking survey: rotating through eight checked headings at the OCR staging pose");
    for (int step = 1; step <= 8; ++step) {
      const auto before = check_pose(poseOf(robot_));
      if (before != ParkingSweep::Complete) return before;
      Pose6 target = origin;
      target.yaw = wrapAngle(origin.yaw + step * PI / 4.0);
      const bool reached = finishWarehouseApproach(target, "warehouse parking area survey");
      if (!waitForStoppedBase() || !waitForLocalCostmap(3.0, ros::Time::now())) {
        return ParkingSweep::Interrupted;
      }
      const Pose6 stopped = poseOf(robot_);
      const auto after = check_pose(stopped);
      if (after != ParkingSweep::Complete) return after;
      if (!reached || std::abs(wrapAngle(stopped.yaw - target.yaw)) > 0.08) {
        return ParkingSweep::Interrupted;
      }
    }
    status("warehouse parking survey: complete 360-degree sweep verified");
    return ParkingSweep::Complete;
  }

  // After a newly observed obstacle blocks the full sweep, restart all eight
  // headings at a different pose. Only a complete survey at one pose counts.
  bool surveyWarehouseParkingArea() {
    constexpr int max_repositions = 2;
    for (int repositions = 0; repositions <= max_repositions; ++repositions) {
      if (!waitForStoppedBase() || !waitForLocalCostmap(3.0)) return false;
      const Pose6 origin = poseOf(robot_);
      if (!validRecoveryPose(origin) || graspState() != "GRASPING") return false;
      const auto result = sweepWarehouseParkingArea(origin);
      if (result == ParkingSweep::Complete) return true;
      if (result == ParkingSweep::Interrupted) {
        status("warehouse parking survey: interrupted before a complete sweep");
        return false;
      }
      if (repositions == max_repositions) break;
      const Pose6 stopped = poseOf(robot_);
      if (!checkedRepositionForTurn(stopped, "warehouse parking survey reposition")) return false;
    }
    status("warehouse parking survey: exhausted checked reposition attempts");
    return false;
  }

  bool planWarehouseDetour(const Pose6& start, const Pose6& station,
                           bool explicit_transit, nav_msgs::GetPlan& query) {
    query.request.start = recoveryPoseMessage(start);
    query.request.goal = recoveryPoseMessage(station);
    query.request.tolerance = explicit_transit ? 1.0 : 0.0;
    if (!parking_detour_.call(query)) return false;
    const auto& path = query.response.plan.poses;
    return (path.size() == 3 || (explicit_transit && path.size() == 4)) &&
        std::all_of(path.begin(), path.end(), [](const geometry_msgs::PoseStamped& waypoint) {
          return waypoint.header.frame_id == "map";
        });
  }

  bool tryWarehouseDetour(const Pose6& station, const std::string& label,
                          bool explicit_transit = false) {
    // A global plan can exist while its first local chord has no checked
    // control. If a fresh local map has a complete checked detour, execute its
    // individually revalidated forward segments; never relax clearance.
    // Accept any terminal action state, including PREEMPTED after a supervised
    // no-motion cancellation, but never compete with a live move_base goal.
    if (!move_base_client_.getState().isDone() || !waitForStoppedBase() ||
        !waitForLocalCostmap(3.0, ros::Time::now())) return false;
    const Pose6 start = poseOf(robot_);
    if (!validRecoveryPose(start) || graspState() != "GRASPING") return false;
    nav_msgs::GetPlan query;
    if (!planWarehouseDetour(start, station, explicit_transit, query)) return false;
    status(label + ": executing collision-checked local detour");
    for (const auto& waypoint : query.response.plan.poses) {
      Pose6 target;
      target.x = waypoint.pose.position.x;
      target.y = waypoint.pose.position.y;
      target.yaw = tf2::getYaw(waypoint.pose.orientation);
      if (!finishWarehouseApproach(target, label.c_str())) return false;
    }
    status(label + ": reached detour target");
    return true;
  }

  bool parkingApproaches(const Pose6& candidate, nav_msgs::GetPlan& query) {
    if (!waitForLocalCostmap(3.0)) return false;
    const Pose6 start = poseOf(robot_);
    if (!validRecoveryPose(start)) return false;
    query.request.start = recoveryPoseMessage(start);
    query.request.goal = recoveryPoseMessage(candidate);
    return parking_approach_.call(query);
  }

  bool approachWarehouseParking(const Pose6& candidate, bool surveyed_berth_without_turn,
                                 bool prefer_checked_detour) {
    if (prefer_checked_detour && tryWarehouseDetour(candidate, "warehouse berth detour from staging", true)) {
      return true;
    }
    // J11: try the cheap checked dock first. Planner legs inside cone pockets
    // burn the 210 s standoff budget on 10 s zero-motion vetoes (f61di12/13);
    // the dock either arrives aligned in a few seconds or refuses in ~0.1 s.
    if (finishWarehouseApproach(candidate, "warehouse park spot: checked dock first")) {
      status("warehouse park spot: reached with checked dock first");
      return true;
    }
    // The approach service requires dock-side survey arcs, even when a full
    // pre-entry survey has already covered the bay. In that case, also ask
    // the checked local planner to route to the aligned berth itself.
    if (!prefer_checked_detour && surveyed_berth_without_turn &&
        tryWarehouseDetour(candidate, "warehouse berth detour", true)) {
      return true;
    }
    nav_msgs::GetPlan query;
    if (!parkingApproaches(candidate, query)) {
      ROS_INFO("warehouse berth (%.3f, %.3f): checked approach service failed", candidate.x, candidate.y);
      // J6: the pocket planner can fail outright (f61di5: five ABORTED goals).
      // The checked dock revalidates every tick, so it may finish from here.
      if (finishWarehouseApproach(candidate, "warehouse park spot: checked dock without approach service")) {
        status("warehouse park spot: reached with checked dock without approach service");
        return true;
      }
      return false;
    }
    ROS_INFO("warehouse berth (%.3f, %.3f): checked approach returned %zu stations",
             candidate.x, candidate.y, query.response.plan.poses.size());
    size_t tried = 0;
    for (const auto& station : query.response.plan.poses) {
      const auto& p = station.pose.position;
      if (std::hypot(p.x - candidate.x, p.y - candidate.y) < 0.001) {
        const bool direct_plan = canPlanTo(p.x, p.y, candidate.yaw);
        ROS_INFO("warehouse berth (%.3f, %.3f): final station direct plan=%s",
                 candidate.x, candidate.y, direct_plan ? "yes" : "no");
        if (direct_plan && moveBaseTo(p.x, p.y, candidate.yaw, "warehouse park spot", 75.0)) return true;
        // v76-21-8 (replay): move_base stopped 0.13 m short of this candidate
        // with a 1.2 rad heading error and aborted, although the remaining
        // motion is a short checked turn then a short checked line. The same
        // tracker that docks the load can finish this; it publishes its own
        // velocity and revalidates every step against the costmap.
        const Pose6 short_stop = poseOf(robot_);
        if (short_stop.ok &&
            waitForLocalCostmap(3.0) &&
            finishWarehouseApproach(candidate, "warehouse park spot: checked dock after move_base abort")) {
          status("warehouse park spot: reached with checked dock after move_base abort");
          return true;
        }
        return false;
      }
      if (!canPlanTo(p.x, p.y, candidate.yaw)) {
        ROS_INFO("warehouse berth (%.3f, %.3f): station (%.3f, %.3f) has no local plan",
                 candidate.x, candidate.y, p.x, p.y);
        continue;
      }
      if (++tried > 2) break;
      Pose6 approach = candidate;
      approach.x = p.x;
      approach.y = p.y;
      const bool reached = (tried == 1 && tryWarehouseDetour(approach, "warehouse parking detour")) ||
          (canPlanTo(p.x, p.y, candidate.yaw) &&
           moveBaseTo(p.x, p.y, candidate.yaw, "warehouse parking approach station", 45.0));
      if (reached && finishWarehouseApproach(candidate)) {
        status("warehouse park spot: reached with checked forward approach");
        return true;
      }
    }
    // J6: stations exhausted or unplannable inside a cone pocket; the checked
    // dock from the current pose is still a fully revalidated alternative.
    if (finishWarehouseApproach(candidate, "warehouse park spot: checked dock after approach stations failed")) {
      status("warehouse park spot: reached with checked dock from current pose");
      return true;
    }
    // J10: a wedged current pose refuses every berth line after the in-place
    // turn (f61di12). Back out once per task with the checked escape, then dock.
    if (!berth_reposition_tried_) {
      berth_reposition_tried_ = true;
      const Pose6 jam = poseOf(robot_);
      if (jam.ok && checkedRepositionForTurn(jam, "warehouse berth reposition", nullptr, 32) &&
          (finishWarehouseApproach(candidate, "warehouse park spot: checked dock after berth reposition") ||
           ((surveyed_berth_without_turn || prefer_checked_detour) &&
            tryWarehouseDetour(candidate, "warehouse berth detour after reposition", true)))) {
        status("warehouse park spot: reached with checked dock after berth reposition");
        return true;
      }
    }
    status("warehouse park spot: no checked approach reached this standoff");
    return false;
  }

  bool parkAtWarehouse(const Warehouse& house) {
    // A shorter reach leaves room behind the chassis when a cone blocks
    // turning at the usual stand-off. The sign still defines every centre.
    // v76-21-3 / v76-21-8: every 0.40/0.48 m candidate of the old 10-pose ring
    // was boxed in by two cones 0.71 m apart. Half-steps at 45 degrees and a
    // 0.36 m final ring (arm reach only, nudge 0) open the pockets between
    // cones; every pose still passes clearBaseMotion, the checked approach and
    // the deployment/departure tests below before anything is placed.
    std::vector<std::array<double, 2>> approaches = {{0.0, 0.48}, {PI/6, 0.48}, {-PI/6, 0.48},
                                    {PI/4, 0.48}, {-PI/4, 0.48},
                                    {PI/3, 0.48}, {-PI/3, 0.48}, {PI/2, 0.48}, {-PI/2, 0.48},
                                    {0.0, 0.40}, {PI/6, 0.40}, {-PI/6, 0.40},
                                    {PI/4, 0.40}, {-PI/4, 0.40},
                                    {PI/3, 0.40}, {-PI/3, 0.40}, {PI/2, 0.40}, {-PI/2, 0.40},
                                    {0.0, 0.36}, {PI/6, 0.36}, {-PI/6, 0.36},
                                    {PI/4, 0.36}, {-PI/4, 0.36}, {PI/3, 0.36}, {-PI/3, 0.36},
                                    // The 60-to-90 degree gap can straddle a clear corner pocket.
                                    // Try both midpoints at the usual standoff, after the legacy poses.
                                    {5*PI/12, 0.48}, {-5*PI/12, 0.48},
                                    // At the no-nudge radius, 30 deg can pinch the arm guide
                                    // while 45 deg splits the side-view arcs. Check their
                                    // midpoint with the same approach and deployment guards.
                                    {5*PI/24, 0.36}, {-5*PI/24, 0.36}};
    // Do not enter a berth that cannot turn unless the whole placement area
    // has first been surveyed from a separately verified turn-safe pose.
    bool parking_area_surveyed = false;
    berth_reposition_tried_ = false;
    bool turn_safe_berth_exists = false;
    for (const auto& approach : approaches) {
      const double yaw = wrapAngle(house.yaw + approach[0]);
      const double x = house.area_x - approach[1] * std::cos(yaw);
      const double y = house.area_y - approach[1] * std::sin(yaw);
      if (localWindowCovers(x, y) && turnClear(x, y)) {
        turn_safe_berth_exists = true;
        break;
      }
    }
    if (!turn_safe_berth_exists) parking_area_surveyed = surveyWarehouseParkingArea();
    // Keep the original checked tracker as a fallback for arrival headings
    // or tight approach geometries outside the staging pose search.
    // v76-21-8 (replay): the chassis ended up 0.17 m from a cone, jammed in a
    // pocket, and 25 standoffs were reissued from that pose with 5 s aborts
    // each until nav_warehouse failed. Retreat once when the pose already
    // intrudes, and cap the whole search so the task keeps a usable budget.
    // J12: the survey proves turn clearance at its origin, not berth lines.
    // f61di12-14 burned the 210 s budget from a staging pose whose every
    // berth line crosses cone_14. Back out with the checked escape until at
    // least one candidate offers a checked turn + line from here.
    bool prefer_checked_detour = false;
    for (int staging_try = 0; staging_try < 3; ++staging_try) {
      const Pose6 here = poseOf(robot_);
      if (!here.ok) break;
      bool any_line = false;
      std::vector<std::pair<decltype(approaches.begin()), Pose6>> guarded_berths;
      for (auto it = approaches.begin(); it != approaches.end(); ++it) {
        const auto& approach = *it;
        const double yaw = wrapAngle(house.yaw + approach[0]);
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double x = house.area_x - approach[1] * c;
        const double y = house.area_y - approach[1] * s;
        // Same guards as the candidate loop: a line-clear berth that the
        // deployment/departure guards reject is not a usable staging proof.
        Pose6 berth;
        berth.ok = true;
        berth.x = x;
        berth.y = y;
        berth.yaw = yaw;
        geometry_msgs::Point ext_tcp;
        ext_tcp.x = x + 0.37 * c;
        ext_tcp.y = y + 0.37 * s;
        std::string nudge_reason;
        const bool nudge_clear = clearBaseMotion(berth, (approach[1] - 0.36) * c,
                                               (approach[1] - 0.36) * s,
                                               &ext_tcp, &nudge_reason, 0.018);
        const bool covered = localWindowCovers(x, y);
        if (!nudge_clear && covered) continue;
        if (!turnClear(x, y) && covered) {
          if (!parking_area_surveyed) continue;
          if (armDeploymentBlocked(berth)) continue;
          Pose6 predicted_drop = berth;
          predicted_drop.x += house.area_x - ext_tcp.x;
          predicted_drop.y += house.area_y - ext_tcp.y;
          WarehouseDeparture dep;
          if (!findWarehouseDeparture(predicted_drop, house, dep)) continue;
        }
        Pose6 turned = here;
        turned.yaw = yaw;
        if (checkForwardSegment(here, turned, false) &&
            checkForwardSegment(turned, berth, true)) { any_line = true; break; }
        if (covered) guarded_berths.emplace_back(it, berth);
      }
      if (any_line) break;
      // An aligned transit can reach a berth that rejects a turn followed by
      // a line at the final berth heading. Use the current staging pose while
      // it still admits the entrance turn.
      for (const auto& guarded : guarded_berths) {
        nav_msgs::GetPlan query;
        if (!planWarehouseDetour(here, guarded.second, true, query)) continue;
        const auto approach = guarded.first;
        std::rotate(approaches.begin(), approach, approach + 1);
        prefer_checked_detour = true;
        status("warehouse berth staging: found a checked detour before repositioning");
        break;
      }
      if (prefer_checked_detour) break;
      status("warehouse berth staging: no guarded berth line from this pose; directed checked escape upstream-left");
      geometry_msgs::Point staging_goal;
      staging_goal.x = house.area_x - 0.55;
      staging_goal.y = house.area_y + 0.85;
      staging_goal.z = 0.0;
      if (!checkedRepositionForTurn(here, "warehouse berth staging", &staging_goal, 32)) break;
      if (!waitForStoppedBase() || !waitForLocalCostmap(3.0, ros::Time::now())) break;
    }
    const auto search_deadline = ros::WallTime::now() + ros::WallDuration(210.0);
    // On the sign normal, try a directly navigable berth before an upstream
    // detour to a wider radius. Only reorder; recheck every guard on arrival.
    for (auto it = approaches.begin(); !prefer_checked_detour && it != approaches.end(); ++it) {
      if ((*it)[0] != 0.0) continue;
      const double radius = (*it)[1], c = std::cos(house.yaw), s = std::sin(house.yaw);
      Pose6 berth;
      berth.yaw = house.yaw;
      berth.x = house.area_x - radius*c;
      berth.y = house.area_y - radius*s;
      geometry_msgs::Point tcp;
      tcp.x = berth.x + 0.37*c;
      tcp.y = berth.y + 0.37*s;
      if (!turnClear(berth.x, berth.y) ||
          !clearBaseMotion(berth, (radius-0.36)*c, (radius-0.36)*s, &tcp, nullptr, 0.018)) continue;
      nav_msgs::GetPlan query;
      if (!parkingApproaches(berth, query) || query.response.plan.poses.size() != 1) continue;
      const auto& station = query.response.plan.poses.front();
      const auto& p = station.pose.position;
      if (station.header.frame_id != "map" || !(std::hypot(p.x-berth.x, p.y-berth.y) < 0.001) ||
          !canPlanTo(berth.x, berth.y, berth.yaw)) continue;
      if (it != approaches.begin()) {
        status("warehouse parking: prioritizing a direct sign-normal berth at radius " + std::to_string(radius));
        std::rotate(approaches.begin(), it, it+1);
      }
      break;
    }
    bool standoff_failed = false;
    for (bool use_staging : {true, false}) for (const auto& approach : approaches) {
      if (ros::WallTime::now() > search_deadline) {
        status("warehouse park spot: standoff search time budget exhausted");
        break;
      }
      if (standoff_failed) {
        const Pose6 jam = poseOf(robot_);
        const MotionPenetration intrusion = probeBaseMotion(jam, 0.0, 0.0, nullptr);
        if (jam.ok && intrusion.valid && intrusion.worst > 0.0) {
          if (!reverseWarehouseEntrance(1, "parking standoff",
                "warehouse park spot: retreating out of an intruding pose")) {
            // The pose is wedged but the next candidate is a different
            // geometry; a failed retreat must not end the search (v76-21-8
            // replay gave up here with 24 untried standoffs).
            status("warehouse park spot: retreat blocked; trying the next standoff from this pose");
          }
        }
        standoff_failed = false;
      }
      const double yaw = wrapAngle(house.yaw + approach[0]);
      const double c = std::cos(yaw), s = std::sin(yaw);
      const double distance = approach[1];
      const double x = house.area_x - distance * c;
      const double y = house.area_y - distance * s;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) continue;
      Pose6 candidate;
      // This is a valid projected berth, not a measured arrival. Its arm and
      // departure still need the same map checks as the measured pose later.
      candidate.ok = true;
      candidate.x = x;
      candidate.y = y;
      candidate.yaw = yaw;
      geometry_msgs::Point extended_tcp;
      extended_tcp.x = x + 0.37 * c;
      extended_tcp.y = y + 0.37 * s;
      const double nudge = distance - 0.36;
      std::string nudge_reason;
      const bool nudge_clear = clearBaseMotion(candidate, nudge * c, nudge * s,
                                                &extended_tcp, &nudge_reason, 0.018);
      const bool berth_covered = localWindowCovers(x, y);
      if (!nudge_clear && berth_covered) {
        ROS_INFO("warehouse berth r=%.2f angle=%.1f: pre-nudge rejected: %s",
                 distance, approach[0] * 180.0 / PI, nudge_reason.c_str());
        continue;
      }
      // A standoff that cannot rotate is not a standoff. Reject it here instead
      // of driving there and stalling through eight survey headings.
      const bool dock_turn_clear = turnClear(x, y);
      if (!dock_turn_clear && berth_covered) {
        if (!parking_area_surveyed) {
          ROS_INFO("warehouse berth r=%.2f angle=%.1f: no turn and area survey missing",
                   distance, approach[0] * 180.0 / PI);
          continue;
        }
        if (armDeploymentBlocked(candidate)) {
          ROS_INFO("warehouse berth r=%.2f angle=%.1f: arm sweep rejected",
                   distance, approach[0] * 180.0 / PI);
          continue;
        }
        Pose6 predicted_drop = candidate;
        predicted_drop.x += house.area_x - extended_tcp.x;
        predicted_drop.y += house.area_y - extended_tcp.y;
        WarehouseDeparture checked_departure;
        if (!findWarehouseDeparture(predicted_drop, house, checked_departure)) {
          ROS_INFO("warehouse berth r=%.2f angle=%.1f: predicted placement has no checked departure",
                   distance, approach[0] * 180.0 / PI);
          continue;
        }
      }
      ROS_INFO("warehouse berth r=%.2f angle=%.1f: prechecks pass, staged=%s turn=%s covered=%s",
               distance, approach[0] * 180.0 / PI, use_staging ? "yes" : "no",
               dock_turn_clear ? "yes" : "no", berth_covered ? "yes" : "no");
      const bool reached = use_staging ? approachWarehouseParking(
          candidate, parking_area_surveyed && berth_covered && !dock_turn_clear,
          prefer_checked_detour && &approach == &approaches.front()) :
          (canPlanTo(x, y, yaw) && moveBaseTo(x, y, yaw, "warehouse park spot", 75.0));
      if (!reached) {
        ROS_INFO("warehouse berth r=%.2f angle=%.1f: checked arrival failed, staged=%s",
                 distance, approach[0] * 180.0 / PI, use_staging ? "yes" : "no");
        standoff_failed = true;
        continue;
      }
      if (!waitForStoppedBase() || !waitForLocalCostmap(3.0)) return false;
      // The front lidar can miss a cone behind the eventual placement pose.
      // Observe the surroundings while still at the wider parking standoff,
      // before committing the load to a position that has no safe departure.
      const Pose6 survey_pose = poseOf(robot_);
      if (!survey_pose.ok) return false;
      status("warehouse park spot: checking surrounding obstacles before deployment");
      const bool dock_survey_turn_clear = turnClear(survey_pose.x, survey_pose.y);
      if (dock_survey_turn_clear) {
        bool survey_turned = true;
        for (double offset : {PI/2, -PI/2}) {
          const bool reached = moveBaseTo(survey_pose.x, survey_pose.y,
                                          wrapAngle(yaw + offset), "warehouse park survey", 12.0);
          if (!waitForStoppedBase() || !waitForLocalCostmap(3.0, ros::Time::now())) return false;
          if (!reached) { survey_turned = false; break; }
        }
        if (!survey_turned) {
          status("warehouse park spot: rejecting standoff that cannot turn for the survey");
          standoff_failed = true;
          continue;
        }
        // A newly seen obstacle can limit the scan. Return along a checked turn
        // and assess the departure including a lateral step at this standoff.
        if (!moveBaseTo(survey_pose.x, survey_pose.y, yaw, "warehouse park survey return", 15.0) ||
            !waitForStoppedBase() || !waitForLocalCostmap(3.0, ros::Time::now())) {
          status("warehouse park spot: rejecting standoff without a safe survey return");
          continue;
        }
      } else if (!parking_area_surveyed ||
                 !localWindowCovers(survey_pose.x, survey_pose.y)) {
        status("warehouse park spot: rejecting standoff without a safe local survey");
        standoff_failed = true;
        continue;
      } else {
        status("warehouse park spot: using the verified pre-entry 360-degree area survey; no dock turn");
      }

      Pose6 parked = poseOf(robot_);
      if (!parked.ok) return false;
      // J5: arrival must include heading. f61di4 reached the only reachable
      // berth ~100 deg off yaw and lost it to a legal deployment rejection.
      // Align once under the original turn check, or reject the berth early.
      if (std::abs(wrapAngle(parked.yaw - yaw)) > 0.15) {
        std::ostringstream yaw_ss;
        yaw_ss << "warehouse park spot: rejecting misaligned standoff: measured yaw "
               << parked.yaw << " vs berth yaw " << yaw << "; ";
        std::string align_why;
        if (!turnClear(parked.x, parked.y, &align_why)) {
          status(yaw_ss.str() + align_why);
          standoff_failed = true;
          continue;
        }
        if (!moveBaseTo(parked.x, parked.y, yaw, "warehouse berth align", 15.0) ||
            !waitForStoppedBase()) {
          status("warehouse park spot: rejecting standoff after failed heading align");
          standoff_failed = true;
          continue;
        }
        parked = poseOf(robot_);
        if (!parked.ok || std::abs(wrapAngle(parked.yaw - yaw)) > 0.15) {
          status("warehouse park spot: rejecting standoff still misaligned after align");
          standoff_failed = true;
          continue;
        }
        status("warehouse park spot: heading aligned at measured standoff");
      }
      // Recheck from the actual position and heading. The yaw tolerance can
      // add lateral TCP correction that the nominal straight sweep misses.
      const double pc = std::cos(parked.yaw), ps = std::sin(parked.yaw);
      geometry_msgs::Point estimated_tcp;
      estimated_tcp.x = parked.x + 0.37 * pc;
      estimated_tcp.y = parked.y + 0.37 * ps;
      const double dx = house.area_x - estimated_tcp.x;
      const double dy = house.area_y - estimated_tcp.y;
      std::string reason;
      // One TCP-guide cycle translates the base by up to 0.5 * 0.08 m. A
      // standoff that clears the padded body by less than that passes here and
      // fails on the first servo step (fix24-rand-3: cone 0.229 m to the left,
      // padded half width 0.228 m, blocked after 0.0205 m of guiding and the
      // whole placement was lost). Judge the standoff at the step it must
      // survive, not at rest.
      const double guide_step = 0.040;
      if (!clearBaseMotion(parked, dx, dy, &estimated_tcp, &reason, guide_step)) {
        status("warehouse park spot: rejecting measured standoff before unfolding: " + reason);
        continue;
      }
      // The gripper crosses a fixed volume while the arm unfolds. Sampling the
      // bearings between the heading and the slot bearing looked like an arc
      // but the candidate is built along -house.yaw from the slot, so that
      // bearing *is* the parking yaw and every sample landed on one ray; the
      // gripper's real deployed offset was never examined. fix24-rand-3 lost
      // the placement to a cone 0.23 m beside that ray.
      if (armDeploymentBlocked(parked)) {
        status("warehouse park spot: rejecting standoff whose arm sweep is blocked");
        continue;
      }
      Pose6 predicted_drop = parked;
      predicted_drop.x += dx;
      predicted_drop.y += dy;
      WarehouseDeparture departure;
      if (findWarehouseDeparture(predicted_drop, house, departure)) return true;
      status("warehouse park spot: rejecting standoff without a checked departure corridor");
    }
    status("warehouse park spot: no clear reachable standoff");
    return false;
  }

  void failPick(const std::string& category) {
    stopBase();
    std_msgs::String fail;
    fail.data = "FAIL|" + category + "|nav_pick";
    done_pub_.publish(fail);
    busy_ = false;
  }

  bool waitForStoppedBase() {
    ros::WallRate rate(10.0);
    // The stillness window is measured on the simulation clock (0.5 s of sim
    // motion below 1 cm/s) but the budget must be wall clock: this Gazebo
    // instance drops to ~0.13x real time while carrying, so 0.5 s of sim time
    // costs ~3.8 s of wall time and the former 5 s budget expired on a chassis
    // that had already stopped (measured 5.02 s wall / 0.77 s sim, then
    // 0.62 s sim more before the abort).
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(20.0);
    ros::Time stopped_since;
    ros::Time previous_stamp;
    Pose6 previous;
    while (ros::ok() && ros::WallTime::now() < deadline) {
      stopBase();
      const Pose6 current = poseOf(robot_);
      const ros::Time stamp = ros::Time::now();
      const double dt = (stamp - previous_stamp).toSec();
      // GetModelState reports the true chassis twist, so an idle chassis still
      // counts while one sampled pose sits inside the 1 cm/s band.
      const bool truth_idle = current.ok && std::isfinite(current.speed) &&
          current.speed <= 0.004;
      if (!current.ok || !previous.ok || dt <= 0 ||
          std::hypot(current.x - previous.x, current.y - previous.y) > 0.01 * dt ||
          std::abs(wrapAngle(current.yaw - previous.yaw)) > 0.03 * dt) {
        stopped_since = ros::Time();
      } else {
        if (stopped_since.isZero()) stopped_since = previous_stamp;
        const double still = (stamp - stopped_since).toSec();
        if (still >= 0.5 || (truth_idle && still >= 0.25)) return true;
      }
      previous = current;
      previous_stamp = stamp;
      rate.sleep();
    }
    return false;
  }

  bool pickupOffset(const Pose6& cube, tf2::Vector3& world, tf2::Vector3& local) {
    gazebo_msgs::GetLinkState srv;
    srv.request.link_name = robot_ + "::tcp_link";
    srv.request.reference_frame = "world";
    if (!cube.ok || !get_link_.call(srv) || !srv.response.success) return false;
    const auto& tcp = srv.response.link_state.pose;
    world = tf2::Vector3(cube.x - tcp.position.x, cube.y - tcp.position.y, cube.z - tcp.position.z);
    const auto& q = tcp.orientation;
    local = tf2::quatRotate(tf2::Quaternion(q.x, q.y, q.z, q.w).inverse(), world);
    return true;
  }

  bool loadHeld(const char* stage, double min_height) {
    // A transient Gazebo service failure is missing evidence, not a lost load.
    // Retry only unreadable poses; a measured unsafe grasp still fails at once.
    for (int attempt = 0; attempt < 6 && ros::ok(); ++attempt) {
      geometry_msgs::Point tcp;
      if (!linkPose(robot_ + "::tcp_link", tcp)) {
        ROS_WARN("grasp %s: TCP pose unavailable, retry %d/6", stage, attempt + 1);
        ros::WallDuration(0.10).sleep();
        continue;
      }
      const auto attachment = graspState();
      const double jaw = gripper_position_.load();
      ROS_INFO("grasp %s: jaw=%.3f, attachment=%s, tcp_z=%.4f",
               stage, jaw, attachment.c_str(), tcp.z);
      return attachment == "GRASPING" && jaw < 0.89 && tcp.z >= min_height;
    }
    return false;
  }

  bool waitForSettledCube(const std::string& category, Pose6& settled) {
    // 2.0 s of sim stillness plus the cube's fall needs ~15 s of wall time at
    // the measured 0.13x ratio; keep a wide margin instead of a tight 24 s.
    const auto deadline = ros::WallTime::now() + ros::WallDuration(45.0);
    ros::Time still_since;
    Pose6 anchor;
    while (ros::ok() && ros::WallTime::now() < deadline) {
      Pose6 current;
      if (graspState() != "IDLE" || gripper_position_ < 1.15 ||
          !readVisualCube(category, current)) {
        still_since = ros::Time();
        ros::WallDuration(0.2).sleep();
        continue;
      }
      const auto now = ros::Time::now();
      if (still_since.isZero() ||
          std::hypot(current.x - anchor.x, current.y - anchor.y) > 0.008 ||
          std::abs(current.z - anchor.z) > 0.005) {
        anchor = current;
        still_since = now;
      } else if ((now - still_since).toSec() >= 2.0) {
        settled = current;
        return true;
      }
    }
    return false;
  }

  bool alignAndClose(const Pose6& initial_cube, bool& corridor_blocked) {
    corridor_blocked = false;
    const Pose6 base_at_start = poseOf(robot_);
    if (!base_at_start.ok || !initial_cube.ok) return false;

    std::vector<double> arm_pose = approach_pose_;
    arm_pose[0] = wrapAngle(std::atan2(initial_cube.y - base_at_start.y,
                                      initial_cube.x - base_at_start.x) - base_at_start.yaw);
    for (int i = 0; i < 30 && ros::ok() && gripper_position_ < 1.15; ++i)
      ros::Duration(0.1).sleep();
    if (gripper_position_ < 1.15) {
      status("grasp: jaws did not reach the open position");
      return false;
    }
    status("grasp: extending to raised approach pose");
    arm(arm_pose, 2.4);
    ros::Duration(2.5).sleep();

    // At clearance height, line up the measured jaw direction with a face
    // of the square cube. Joint 5 rolls about the downward-pointing TCP axis.
    geometry_msgs::Point left_tip, right_tip;
    if (linkPose(robot_ + "::l_out_link", left_tip) &&
        linkPose(robot_ + "::r_out_link", right_tip)) {
      const double dx = right_tip.x - left_tip.x;
      const double dy = right_tip.y - left_tip.y;
      if (std::hypot(dx, dy) > 0.015) {
        const double face_error = std::remainder(std::atan2(dy, dx) - initial_cube.yaw, PI / 2.0);
        arm_pose[4] += face_error;
        ROS_INFO("grasp: wrist roll %.3f rad, jaw-to-face correction %.3f rad", arm_pose[4], face_error);
        arm(arm_pose, 0.8);
        ros::Duration(1.0).sleep();
      }
    }

    const double pitch = arm_pose[1] + arm_pose[3];
    const ros::Time deadline = ros::Time::now() + ros::Duration(45.0);
    ros::Time next_joint_update;
    ros::Time holding_since;
    bool closing = false;
    bool saw_attachment = false;
    bool close_command_sent = false;
    bool waited_for_obstacle_refresh = false;
    ros::Time last_report;
    ros::Rate tick(25);
    while (ros::ok() && ros::Time::now() < deadline) {
      const Pose6 base = poseOf(robot_);
      tf2::Vector3 world, local;
      if (!base.ok || !pickupOffset(initial_cube, world, local)) {
        stopBase();
        tick.sleep();
        continue;
      }
      const double planar = std::hypot(world.x(), world.y());
      const double travel = std::hypot(base.x - base_at_start.x, base.y - base_at_start.y);
      ROS_INFO_THROTTLE(1.0, "grasp probe: tcp local=(%.4f %.4f %.4f), horizontal=%.4f, dz=%.4f, shoulder=%.3f, jaw=%.3f",
                        local.x(), local.y(), local.z(), planar, world.z(), arm_pose[1], gripper_position_.load());
      const ros::Time now = ros::Time::now();
      const bool in_capture_box = std::abs(local.x()) <= 0.019 &&
                                  std::abs(local.y()) <= 0.019 &&
                                  std::abs(local.z()) <= 0.019;
      const bool attached = graspState() == "GRASPING";
      if (!closing && ((attached && world.length() < 0.039) ||
                       (in_capture_box && world.z() < -0.008))) {
        stopBase();
        closing = true;
        saw_attachment = attached;
        next_joint_update = now + ros::Duration(3.0);
        if (attached) {
          status("grasp: attachment detected, holding the current jaw command");
        } else {
          status("grasp: target verified at TCP, closing gripper");
          gripper(0.76);
          close_command_sent = true;
        }
      }
      if (closing) {
        stopBase();
        const double jaw = gripper_position_.load();
        if (last_report.isZero() || (now - last_report).toSec() >= 0.15) {
          ROS_INFO("grasp closing: jaw=%.3f, attached=%s, local=(%.4f %.4f %.4f)",
                   jaw, attached ? "yes" : "no", local.x(), local.y(), local.z());
          last_report = now;
        }
        saw_attachment = saw_attachment || attached;
        if (attached && jaw < 0.865) {
          if (holding_since.isZero()) holding_since = now;
          if ((now - holding_since).toSec() >= 0.30) return true;
        } else {
          holding_since = ros::Time();
        }
        if (saw_attachment && !attached && in_capture_box && !close_command_sent) {
          gripper(0.76);
          close_command_sent = true;
        }
        if (now >= next_joint_update) {
          status("grasp: closed without sustained attachment");
          return false;
        }
        tick.sleep();
        continue;
      }
      if (travel > 0.14) break;

      // Center at clearance height. Once low, lift before correcting a large
      // lateral offset, so the correction never sweeps the cube sideways.
      const double desired_dz = planar > 0.024 && world.z() > -0.050 ? -0.061 : -0.016;
      const bool adjust_height = (planar <= 0.014 || desired_dz < -0.05) &&
                                 std::abs(world.z() - desired_dz) > 0.004;
      if (adjust_height && now >= next_joint_update) {
        stopBase();
        // Use an intermediate step while the measured TCP is centred and
        // at least 4 cm above the cube. Near capture keep the fine steps.
        const bool high_descent = world.z() < -0.065 && world.z() < desired_dz;
        const bool centred_descent = planar <= 0.014 && world.z() < -0.040;
        const double descent_step = high_descent ? 0.034 : centred_descent ? 0.028 : 0.016;
        const double delta = clampv((desired_dz - world.z()) / 0.40, -0.012, descent_step);
        const double shoulder = clampv(arm_pose[1] + delta, approach_pose_[1], 1.73);
        if (std::abs(shoulder - arm_pose[1]) < 0.0005) break;
        arm_pose[1] = shoulder;
        arm_pose[3] = pitch - shoulder;
        arm(arm_pose, high_descent ? 0.36 : 0.55);
        next_joint_update = ros::Time::now() + ros::Duration(high_descent ? 0.48 : 0.75);
      } else if (now >= next_joint_update && (world.z() <= -0.038 || planar < 0.024)) {
        const double c = std::cos(base.yaw), sn = std::sin(base.yaw);
        const double speed = world.z() <= -0.038 ? 0.019 : 0.006;
        geometry_msgs::Twist command;
        command.linear.x = clampv(0.85 * (c * world.x() + sn * world.y()), -speed, speed);
        command.linear.y = clampv(0.85 * (-sn * world.x() + c * world.y()), -speed, speed);
        // Check at least as far as PoseDrive can hold a single command.
        const double dx = 0.5 * (c * command.linear.x - sn * command.linear.y);
        const double dy = 0.5 * (sn * command.linear.x + c * command.linear.y);
        std::string reason;
        // The cube being grasped is itself a laser return in front of the
        // chassis. Ignore only its own cells, only while the command closes
        // the remaining distance, and only within one cube half-width of the
        // measured centre; every other obstacle is still checked in full.
        IgnoreTarget own_cube;
        own_cube.x = initial_cube.x;
        own_cube.y = initial_cube.y;
        own_cube.radius = 0.075;
        own_cube.set = true;
        const bool closing_in = (dx * world.x() + dy * world.y()) > 0.0;
        if (!clearBaseMotion(base, dx, dy, nullptr, &reason, 0.0,
                             closing_in ? &own_cube : nullptr)) {
          stopBase();
          if (!freshLocalCostmap() && waitForLocalCostmap(2.0)) {
            // The next loop remeasures the base and TCP before emitting any velocity.
            continue;
          }
          if (!waited_for_obstacle_refresh) {
            // Let retained observations expire while staying stopped. A real
            // obstacle must still pass the same full sweep on the next loop.
            waited_for_obstacle_refresh = true;
            status("grasp: holding still for a fresh obstacle observation");
            ros::Duration(2.3).sleep();
            if (!waitForLocalCostmap(3.0, ros::Time::now())) return false;
            continue;
          }
          corridor_blocked = reason.find("occupied cell ") == 0 || reason.find("unknown cell ") == 0;
          status("grasp: base alignment stopped: " + reason);
          return false;
        }
        cmd_pub_.publish(command);
      } else {
        stopBase();
      }
      tick.sleep();
    }
    stopBase();
    status("grasp: target did not reach the capture box");
    return false;
  }

  // ---------------- main flow ----------------
  bool choosePlacementGuideTarget(const Pose6& base, const geometry_msgs::Point& tcp,
                                  const Warehouse& house,
                                  const std::vector<geometry_msgs::Point>& tried,
                                  geometry_msgs::Point& target) {
    // Leave 10 mm within the existing 50 mm measured alignment tolerance.
    constexpr double target_offset = 0.040;
    const double c = std::cos(base.yaw), s = std::sin(base.yaw);
    // Prefer extra clearance for tracking error and small shifts in laser
    // returns. Retain the original reserve when no better route is available.
    for (double extra_clearance : {0.008, 0.0}) {
      double shortest = std::numeric_limits<double>::infinity();
      for (int i = 0; i < 16; ++i) {
        const double angle = base.yaw + i * PI / 8.0;
        const double x = house.area_x + target_offset * std::cos(angle);
        const double y = house.area_y + target_offset * std::sin(angle);
        const double dx = x - tcp.x, dy = y - tcp.y;
        const double distance = std::hypot(dx, dy);
        if (distance >= shortest || c * dx + s * dy < 0.0 ||
            std::any_of(tried.begin(), tried.end(), [&](const geometry_msgs::Point& previous) {
              return std::hypot(x - previous.x, y - previous.y) < 0.008;
            }) ||
            !clearBaseMotion(base, dx, dy, &tcp, nullptr, extra_clearance)) continue;
        Pose6 predicted_drop = base;
        predicted_drop.x += dx;
        predicted_drop.y += dy;
        WarehouseDeparture departure;
        if (!findWarehouseDeparture(predicted_drop, house, departure)) continue;
        target.x = x;
        target.y = y;
        shortest = distance;
      }
      if (std::isfinite(shortest)) {
        ROS_INFO("TCP guide aim (%.4f, %.4f): full sweep with %.0f mm preferred extra clearance",
                 target.x, target.y, extra_clearance * 1000.0);
        return true;
      }
    }
    return false;
  }

  void run(std::string category) {
    pickup_recoveries_ = 0;
    try {
      status("ready signal received: " + category);
      levelBase();

      status("folding arm into travel pose");
      arm(travel_pose_, 2.0);
      ros::Duration(2.2).sleep();

      Pose6 cube_pose;
      PickupStations attempted_stations;
      bool survey_deferred = false;
      if (!discoverPickup(category, cube_pose, survey_deferred)) {
        failPick(category);
        return;
      }
      if (!navigateToPickup(category, cube_pose, attempted_stations)) {
        // An empty attempt list means planning and reserve checks rejected
        // every station before sending a goal. The base is still at the view.
        if (!survey_deferred || !attempted_stations.empty() || observation_motion_failed_) {
          failPick(category);
          return;
        }
        status("pickup survey: restoring rear sweep before planning again");
        if (!finishPickupSurvey() || !navigateToPickup(category, cube_pose, attempted_stations)) {
          failPick(category);
          return;
        }
      }

      status("base stopped at pick spot");
      status("opening gripper and extending arm to the grasp pose");
      gripper(1.30);
      bool corridor_blocked = false;
      const Pose6 first_grasp_station = poseOf(robot_);
      bool secured = alignAndClose(cube_pose, corridor_blocked);
      if (!secured) {
        gripper(1.30);
        if (corridor_blocked) {
          std::lock_guard<std::mutex> guard(joint_mtx_);
          observation_target_ = travel_pose_;
          observation_within_since_ = ros::Time();
        }
        arm(travel_pose_, 2.0);
        ros::Duration(2.2).sleep();
        Pose6 retry;
        const Pose6 base = poseOf(robot_);
        bool retry_ready = waitForStoppedBase() && readVisualCube(category, retry) &&
            std::hypot(retry.x - cube_pose.x, retry.y - cube_pose.y) < 0.055;
        if (retry_ready && corridor_blocked) {
          bool arm_retracted;
          {
            std::lock_guard<std::mutex> guard(joint_mtx_);
            const double age = (ros::Time::now() - joint_stamp_).toSec();
            arm_retracted = age >= 0 && age <= 0.15 && !observation_within_since_.isZero() &&
                (joint_stamp_ - observation_within_since_).toSec() >= 0.5;
            observation_target_.clear();
          }
          if (arm_retracted && first_grasp_station.ok && graspState() != "GRASPING") {
            status("grasp: looking for a different checked pickup station after blocked alignment");
            retry_ready = navigateToPickup(category, retry, attempted_stations, &first_grasp_station);
          } else {
            status("grasp: cannot confirm safe departure from the first pickup station");
            retry_ready = false;
          }
        } else if (retry_ready) {
          retry_ready = pickupReserveClear(base, retry, 0.0);
        }
        if (retry_ready) {
          status("grasp: retrying with a new camera observation");
          secured = alignAndClose(retry, corridor_blocked);
        }
      }
      if (!secured) {
        status("grasp failed, aborting instead of reporting success");
        gripper(1.30);
        std_msgs::String fail;
        fail.data = "FAIL|" + category;
        done_pub_.publish(fail);
        busy_ = false;
        return;
      }
      status("grasp state: GRASPING");

      status("lifting arm to survey for the warehouse");
      // Keep the same closed setpoint used for capture. The simulated
      // attachment releases above 0.89 rad, including brief joint excursions.
      gripper(0.76);
      ros::Duration(0.4).sleep();
      // Keep the gripper pitch and bearing while pulling the shoulder
      // back. Moving the wrist to carry pitch first swings the fingertips
      // farther forwards while they are still beside the divider.
      std::vector<double> raised;
      {
        std::lock_guard<std::mutex> lock(joint_mtx_);
        raised = joint_pos_;
      }
      if (raised.size() == travel_pose_.size()) {
        for (auto& joint : raised) joint = wrapAngle(joint);
        const double shoulder = carry_pose_[1];
        raised[3] += raised[1] - shoulder;
        raised[1] = shoulder;
        arm(raised, 1.8);
        ros::Duration(1.9).sleep();
      }
      arm(carry_pose_, 2.0);
      ros::Duration(2.2).sleep();
      if (!loadHeld("after lift", 0.12)) {
        status("grasp: selected cube did not follow the lift");
        std_msgs::String fail;
        fail.data = "FAIL|" + category;
        done_pub_.publish(fail);
        busy_ = false;
        return;
      }

      Warehouse house;
      if (!discoverWarehouse(category, house)) {
        std_msgs::String fail;
        fail.data = "FAIL|" + category + "|warehouse_ocr";
        done_pub_.publish(fail);
        busy_ = false;
        return;
      }
      if (!parkAtWarehouse(house)) {
        std_msgs::String fail;
        fail.data = "FAIL|" + category + "|nav_warehouse";
        done_pub_.publish(fail);
        busy_ = false;
        return;
      }
      // The TCP placement servo tolerates the checked navigation heading.
      if (!waitForStoppedBase()) {
        status("warehouse park spot: base did not settle");
        std_msgs::String fail;
        fail.data = "FAIL|" + category + "|nav_warehouse";
        done_pub_.publish(fail);
        busy_ = false;
        return;
      }

      auto failPlacement = [&](const std::string& reason) {
        status(reason);
        std_msgs::String fail;
        fail.data = "FAIL|" + category + "|place";
        done_pub_.publish(fail);
        busy_ = false;
      };
      if (!loadHeld("after transport", 0.12)) {
        failPlacement("grasp: selected cube no longer held after transport");
        return;
      }

      // Transport with the load over the chassis. Only unfold the arm at the
      // confirmed parking pose, after checking the space the load will cross.
      const Pose6 park = poseOf(robot_);
      const double pc = std::cos(park.yaw), ps = std::sin(park.yaw);
      // Re-check from the pose the base actually settled in: the measured
      // stow -> deploy gripper path also covers the lateral offset the old
      // straight-ahead ray ignored.
      if (armDeploymentBlocked(park)) {
        failPlacement("warehouse: costmap blocked the arm deployment");
        return;
      }
      status("warehouse base stopped, unfolding arm for placement");
      arm(placement_approach_pose_, 1.6);
      ros::Duration(1.65).sleep();
      if (!loadHeld("after warehouse arm deployment", 0.12)) {
        failPlacement("grasp: selected cube missing after warehouse arm deployment");
        return;
      }

      // TCP 导引放置：yaw 未对齐时"向前放"会偏出库位（实测偏 0.44 m）。
      // 物块此刻吸附在 TCP 上跟随运动，直接把 TCP 闭环导引到库位中心
      // 正上方（全向底盘，世界系误差转车系速度），再降臂开爪，
      // 落点精度只取决于闭环（<5 cm）。
      {
        status("guiding TCP over the slot centre");
        ros::Rate gr2(10.0);
        const ros::Time deadline = ros::Time::now() + ros::Duration(18.0);
        bool aligned = false;
        bool centre_checked = false;
        std::vector<geometry_msgs::Point> tried_aims;
        geometry_msgs::Point guide_target;
        guide_target.x = house.area_x;
        guide_target.y = house.area_y;
        const auto redirect = [&]() {
          constexpr std::size_t max_alternate_aims = 2;
          if (tried_aims.size() >= max_alternate_aims || !waitForStoppedBase() ||
              !waitForLocalCostmap(3.0, ros::Time::now())) return false;
          const Pose6 stopped = poseOf(robot_);
          geometry_msgs::Point measured_tcp;
          if (!validRecoveryPose(stopped) || graspState() != "GRASPING" ||
              !linkPose(robot_ + "::tcp_link", measured_tcp) ||
              !choosePlacementGuideTarget(stopped, measured_tcp, house, tried_aims, guide_target)) return false;
          tried_aims.push_back(guide_target);
          status("TCP guiding: using a checked aim within the slot alignment tolerance");
          return true;
        };
        while (ros::ok() && ros::Time::now() < deadline) {
          Pose6 b = poseOf(robot_);
          geometry_msgs::Point tp;
          if (!b.ok || !linkPose(robot_ + "::tcp_link", tp)) {
            gr2.sleep();
            continue;
          }
          if (std::hypot(house.area_x - tp.x, house.area_y - tp.y) < 0.05) {
            if (!waitForStoppedBase()) break;
            if (linkPose(robot_ + "::tcp_link", tp) &&
                std::hypot(house.area_x - tp.x, house.area_y - tp.y) < 0.05) {
              aligned = true;
              break;
            }
            continue;
          }
          // The TCP's measured offset becomes available after unfolding. Check
          // the full centre approach while there is room to pick a wider route.
          if (!centre_checked && freshLocalCostmap()) {
            centre_checked = true;
            if (!clearBaseMotion(b, house.area_x - tp.x, house.area_y - tp.y, &tp)) {
              redirect();
              // Re-read the pose after stopping, including when no alternate clears.
              continue;
            }
          }
          const double ex = guide_target.x - tp.x, ey = guide_target.y - tp.y;
          const double vmax = std::hypot(ex, ey) > 0.15 ? 0.08 : 0.03;
          const double c = std::cos(b.yaw), s = std::sin(b.yaw);
          const double forward = c * ex + s * ey, lateral = -s * ex + c * ey;
          // Follow the checked straight line to the alternate aim even when a
          // velocity component saturates. Keep the original centre servo.
          const double gain = tried_aims.empty() ? 0.8 : std::min(0.8, vmax / std::hypot(ex, ey));
          geometry_msgs::Twist tw;
          tw.linear.x = clampv(gain * forward, 0.0, vmax);
          tw.linear.y = clampv(gain * lateral, -vmax, vmax);
          const double sx = 0.50 * (c * tw.linear.x - s * tw.linear.y);
          const double sy = 0.50 * (s * tw.linear.x + c * tw.linear.y);
          std::string reason;
          if (!clearBaseMotion(b, sx, sy, &tp, &reason)) {
            stopBase();
            if (!freshLocalCostmap() && waitForLocalCostmap(2.0)) continue;
            if (redirect()) continue;
            failPlacement("TCP guiding blocked by the warehouse costmap: " + reason);
            return;
          }
          cmd_pub_.publish(tw);
          gr2.sleep();
        }
        if (!aligned) {
          stopBase();
          failPlacement("TCP guiding did not reach a clear, settled placement pose");
          return;
        }
      }

      const Pose6 placement_base = poseOf(robot_);
      WarehouseDeparture measured_departure;
      if (!waitForLocalCostmap(3.0) ||
          !findWarehouseDeparture(placement_base, house, measured_departure)) {
        failPlacement("warehouse: no checked departure from the measured placement pose");
        return;
      }
      status("lowering arm to place the cube");
      arm(place_pose_, 2.5);
      ros::Duration(2.6).sleep();
      if (!loadHeld("before release", 0.045)) {
        failPlacement("grasp: selected cube missing or too low to release");
        return;
      }
      status("opening gripper to release the cube");
      gripper(1.30);
      ros::Duration(1.0).sleep();
      // The low arm occludes the released cube. Retract it before verifying
      // the final position with the same RGB-D camera used for pickup.
      arm(travel_pose_, 2.0);
      ros::Duration(2.2).sleep();
      Pose6 settled;
      if (!waitForSettledCube(category, settled)) {
        failPlacement("placement verification failed: cube did not settle");
        return;
      }
      const double place_err = std::hypot(settled.x - house.area_x, settled.y - house.area_y);
      if (place_err > 0.25) {
        failPlacement("placement verification failed: cube settled " +
                      std::to_string(place_err) + " m from the slot centre");
        return;
      }
      std::ostringstream placement;
      placement << "cube dropped " << place_err << " m from the slot centre";
      status(placement.str());
      if (!leaveWarehouse(house)) {
        stopBase();
        status("warehouse exit failed after the object settled inside the slot");
        std_msgs::String fail;
        fail.data = "FAIL|" + category + "|warehouse_exit";
        done_pub_.publish(fail);
        busy_ = false;
        return;
      }

      const std::string sentence =
          "仿真任务已完成，已将" + category + "放入" + category_cn_[category];
      std_msgs::String done;
      done.data = "OK|" + category + "|" + category_cn_[category];
      done_pub_.publish(done);
      std_msgs::String announce;
      announce.data = sentence;
      announce_pub_.publish(announce);
      status(sentence);
    } catch (const std::exception& e) {
      ROS_ERROR("collab flow failed: %s", e.what());
      stopBase();
    }
    busy_ = false;
  }

  std::string graspState() {
    std::lock_guard<std::mutex> lock(mtx_);
    return grasp_state_;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Publisher cmd_pub_, arm_pub_, grip_pub_, done_pub_, announce_pub_, status_pub_;
  ros::Subscriber cmd_sub_, scan_sub_, costmap_sub_, walls_sub_, joint_sub_, ready_sub_, state_sub_, task_sub_;
  ros::ServiceClient get_model_, get_link_, make_plan_, recovery_plan_, forward_escape_, check_forward_;
  ros::ServiceClient parking_approach_, parking_detour_, detect_pickup_, detect_warehouse_;
  ros::ServiceClient set_state_;
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> move_base_client_;
  bool use_move_base_ = true;
  std::atomic<bool> observation_motion_failed_{false};

  std::mutex mtx_;
  ros::Time last_cmd_stamp_;
  ros::Time last_moving_cmd_stamp_;
  bool entrance_stalled_ = false;
  bool berth_reposition_tried_ = false;
  int pickup_recoveries_ = 0;
  bool forward_escape_started_=false;
  sensor_msgs::LaserScan::ConstPtr scan_;
  nav_msgs::OccupancyGrid::ConstPtr costmap_, walls_;
  std::atomic<bool> grasp_ready_{false};
  std::atomic<double> gripper_position_{0.0};
  std::string grasp_state_ = "IDLE";
  std::atomic<bool> busy_{false};
  std::atomic<double> arm_joint_abs_{0.0};
  std::mutex joint_mtx_;
  std::vector<double> joint_pos_;   // arm_joint1..5 原始值（未归一化）
  std::vector<double> observation_target_;
  ros::Time joint_stamp_, observation_within_since_;

  std::string robot_;
  double pick_standoff_ = 0.46, max_speed_ = 0.16, nudge_speed_ = 0.02;
  double joint_limit_ = 3.10;
  bool holonomic_ = true;
  int halt_ = 0;
  int hang_count_ = 0;
  double appr_fixed = 0.0;

  std::map<std::string, std::string> cube2category_, category2cube_, category_cn_;
  std::vector<double> travel_pose_, approach_pose_, carry_pose_, placement_approach_pose_, place_pose_;

  // Where the arm puts the TCP, in the base frame, stowed and deployed.
  // Measured twice on the real model (stowed (0.018,-0.063)/(0.038,-0.065),
  // deployed (0.372,-0.064)/(0.373,-0.064)) and kept as constants: swinging
  // the arm once per task just to measure shifted the start of the run by
  // ~4 s and flipped a marginal layout. The gripper crosses the segment
  // between these two offsets while the arm unfolds.
  bool arm_tcp_ready_ = true;
  double stow_tcp_x_ = 0.028, stow_tcp_y_ = -0.064;
  double deploy_tcp_x_ = 0.372, deploy_tcp_y_ = -0.064;

  double gx0_ = 0, gy0_ = 0, gres_ = 0.02;
  int cols_ = 0, rows_ = 0;
  std::vector<std::string> grid_;
  std::vector<int> dist_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "sim_collab");
  SimCollab node;
  ros::AsyncSpinner spinner(4);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}
