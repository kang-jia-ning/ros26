#include <costmap_2d/cost_values.h>
#include <costmap_2d/static_layer.h>
#include <nav_core/base_local_planner.h>
#include <nav_msgs/GetPlan.h>
#include <pluginlib/class_list_macros.h>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <limits>
#include "checked_lateral_turn.h"

namespace sim_collab {

class CollabLocalPlanner : public nav_core::BaseLocalPlanner {
 public:
  void initialize(std::string name, tf2_ros::Buffer* buffer, costmap_2d::Costmap2DROS* costmap) override {
    costmap_ = costmap;
    tf_ = buffer;
    ros::NodeHandle nh("~/" + name);
    nh.param("max_speed", max_speed_, 0.28);
    // Test-only fault injection, off unless requested. See testBoxBlocks().
    std::string box;
    nh.param("test_deadlock_box", box, std::string(""));
    if (box.empty()) {
      const char* from_env = std::getenv("SIM_COLLAB_TEST_DEADLOCK_BOX");
      if (from_env) box = from_env;
    }
    test_box_armed_ = sscanf(box.c_str(), "%lf,%lf,%lf,%lf", &test_box_[0], &test_box_[1],
                             &test_box_[2], &test_box_[3]) == 4 &&
                      test_box_[0] < test_box_[2] && test_box_[1] < test_box_[3];
    if (test_box_armed_) {
      ROS_WARN("CollabLocalPlanner: TEST deadlock box armed x[%.3f, %.3f] y[%.3f, %.3f]",
               test_box_[0], test_box_[2], test_box_[1], test_box_[3]);
    }
    recovery_check_ = nh.advertiseService("check_recovery",
        &CollabLocalPlanner::checkRecovery, this);
    forward_plan_ = nh.advertiseService("plan_forward_escape",
        &CollabLocalPlanner::planForwardEscape, this);
    forward_check_ = nh.advertiseService("check_forward",
        &CollabLocalPlanner::checkForward, this);
    parking_approach_ = nh.advertiseService("plan_parking_approach",
        &CollabLocalPlanner::planParkingApproach, this);
    parking_detour_ = nh.advertiseService("plan_parking_detour",
        &CollabLocalPlanner::planParkingDetour, this);
  }

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    plan_ = plan;
    reached_ = false;
    return !plan.empty();
  }

  bool isGoalReached() override { return reached_; }

  bool computeVelocityCommands(geometry_msgs::Twist& cmd) override {
    cmd = geometry_msgs::Twist();
    geometry_msgs::PoseStamped robot;
    if (plan_.empty() || !costmap_->isCurrent() || !costmap_->getRobotPose(robot) ||
        plan_.front().header.frame_id != robot.header.frame_id) return false;
    if (testBoxBlocks(robot)) return false;

    const auto& p = robot.pose.position;
    const auto& goal = plan_.back().pose;
    const double yaw = tf2::getYaw(robot.pose.orientation);
    const double goal_yaw = tf2::getYaw(goal.orientation);
    const double error = normalized(goal_yaw - yaw);
    const double goal_dist = std::hypot(p.x - goal.position.x, p.y - goal.position.y);
    auto* grid = costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const CollisionSnapshot collision(costmap_, p.x, p.y, p.x, p.y);
    if (!collision.valid()) return false;
    const double cell_pad = collision.cellPad();
    auto clearance = [&](double x, double y, double angle) {
      return collision.clearance(x, y, angle);
    };
    auto clear = [&](double x, double y, double angle) {
      return clearance(x, y, angle) >= 0;
    };
    auto swept_turn = [&](double angle) {
      const int count = std::max(1, static_cast<int>(std::ceil(std::abs(angle) / 0.045)));
      for (int i = 1; i <= count; ++i) {
        if (!clear(p.x, p.y, yaw + angle * i/count)) return false;
      }
      return true;
    };

    // v76-21-12: the chassis stopped 29-30 mm from the pick spot with that
    // offset directly behind it. The translation branch only accepts forward
    // or lateral steps, so no candidate existed and the planner emitted a
    // 0.01 m/s lateral jitter for 420 s while move_base stayed ACTIVE. Treat a
    // sub-50 mm residual that sits behind the lidar as "at position" so the
    // checked terminal turn runs instead; a residual that still has a valid
    // forward/lateral step keeps the original 22 mm threshold.
    const double goal_ahead = std::cos(yaw) * (goal.position.x - p.x) +
                              std::sin(yaw) * (goal.position.y - p.y);
    const bool at_position = goal_dist < 0.022 || (goal_dist < 0.05 && goal_ahead < -1e-9);
    if (!at_position ||
        std::hypot(goal.position.x - terminal_goal_x_, goal.position.y - terminal_goal_y_) > 0.005 ||
        std::abs(normalized(goal_yaw - terminal_goal_yaw_)) > 0.005) {
      terminal_turn_sign_ = 0;
    }
    if (at_position) {
      if (std::abs(error) < 0.12) {
        terminal_turn_sign_ = 0;
        reached_ = true;
        return true;
      }
      double directed_error = error;
      constexpr double pi = 3.14159265358979323846;
      const auto directed = [&](int sign) {
        return sign * error >= 0 ? error : error + sign * 2 * pi;
      };
      const auto complete_turn_clear = [&](double angle) {
        double margin = 0.15;
        return checkedTurn(collision, p.x, p.y, yaw, angle, margin);
      };
      if (terminal_turn_sign_ != 0) {
        // Keep the selected direction through replans and the ±pi boundary.
        // If new scans block it, do not continue into a closed corridor.
        directed_error = directed(terminal_turn_sign_);
        if (!complete_turn_clear(directed_error)) {
          const double other = directed(-terminal_turn_sign_);
          if (!complete_turn_clear(other)) return false;
          terminal_turn_sign_ = -terminal_turn_sign_;
          directed_error = other;
        }
      } else if (std::abs(error) >= pi/2 && !complete_turn_clear(error)) {
        // A clear final footprint does not imply a clear shortest arc. Try
        // the other direction only if the entire stationary sweep is clear.
        const int alternate_sign = error > 0 ? -1 : 1;
        const double other = directed(alternate_sign);
        if (complete_turn_clear(other)) {
          terminal_turn_sign_ = alternate_sign;
          terminal_goal_x_ = goal.position.x;
          terminal_goal_y_ = goal.position.y;
          terminal_goal_yaw_ = goal_yaw;
          directed_error = other;
          ROS_INFO("CollabLocalPlanner: using checked long terminal turn %.3f rad at (%.3f, %.3f), shortest %.3f rad obstructed",
                   other, p.x, p.y, error);
        }
      }
      // Check the entire turn that a held command can produce in 0.5 s.
      // In tight spots keep the original shorter check available.
      double step = std::copysign(std::min(std::abs(directed_error), 0.48), directed_error);
      bool safe_turn = swept_turn(step);
      if (!safe_turn && std::abs(step) > 0.30) {
        step = std::copysign(0.30, directed_error);
        safe_turn = swept_turn(step);
      }
      if (!safe_turn) {
        // TCP alignment can absorb a small heading error at a tight standoff.
        reached_ = std::abs(error) <= 0.30 && clear(p.x, p.y, yaw);
        if (reached_) terminal_turn_sign_ = 0;
        return reached_;
      }
      cmd.angular.z = 2.0 * step;
      return true;
    }

    auto best = plan_.begin();
    double min_distance = std::numeric_limits<double>::infinity();
    // Restrict matching to the first 0.6 m of this freshly replanned route. This
    // avoids jumping to the opposite side of a divider when paths pass nearby.
    double searched = 0;
    for (auto it = plan_.begin(); it != plan_.end() && searched < 0.6; ++it) {
      const auto& q = it->pose.position;
      const double d = std::hypot(q.x - p.x, q.y - p.y);
      if (d < min_distance) {
        min_distance = d;
        best = it;
      }
      if (std::next(it) != plan_.end()) {
        const auto& next = std::next(it)->pose.position;
        searched += std::hypot(q.x - next.x, q.y - next.y);
      }
    }
    if (min_distance > 0.30) return false;

    auto swept_translation = [&](double tx, double ty, double angle) {
      const int count = std::max(1, static_cast<int>(std::ceil(std::hypot(tx, ty) / cell_pad)));
      double nearest = 0.15;
      for (int i = 1; i <= count; ++i) {
        const double margin = clearance(p.x + tx*i/count, p.y + ty*i/count, angle);
        if (margin < 0) return margin;
        nearest = std::min(nearest, margin);
      }
      return nearest;
    };
    std::vector<const geometry_msgs::Point*> candidates;
    double walked = 0, last_sample = -1;
    for (auto it = best; it != plan_.end() && walked <= 0.36; ++it) {
      const auto& q = it->pose.position;
      const auto next = std::next(it);
      if ((walked - last_sample >= 0.032 || next == plan_.end()) &&
          std::hypot(q.x - p.x, q.y - p.y) > 0.012) {
        candidates.push_back(&q);
        last_sample = walked;
      }
      if (next == plan_.end()) break;
      walked += std::hypot(next->pose.position.x - q.x, next->pose.position.y - q.y);
    }
    struct Target {
      double dx = 0, dy = 0, margin = -1;
      double distance() const { return std::hypot(dx, dy); }
      double bearing(double angle) const { return normalized(std::atan2(dy, dx) - angle); }
      bool valid() const { return margin >= 0; }
    };
    auto select_target = [&](double angle) -> Target {
      const double c = std::cos(angle), s = std::sin(angle);
      for (auto it = candidates.rbegin(); it != candidates.rend(); ++it) {
        const auto& q = **it;
        const double tx = q.x - p.x, ty = q.y - p.y;
        // Keep the front lidar facing the direction of travel. A purely
        // lateral step is available when the rectangular footprint fits.
        if (c * tx + s * ty < -1e-9) continue;
        const double margin = swept_translation(tx, ty, angle);
        if (margin >= 0) return {tx, ty, margin};
      }
      // The route bends around an obstacle while every straight chord to it
      // clips that obstacle: navfn only avoids lethal cells, this planner also
      // reserves the cone ground base. Standing still here costs the whole
      // task, because move_base then reports "no valid control" and aborts.
      // Walk the same candidates from the nearest instead, so a short chord
      // that stays inside the curve is acceptable and the route resumes on
      // the next control cycle.
      for (auto it = candidates.begin(); it != candidates.end(); ++it) {
        const auto& q = **it;
        const double tx = q.x - p.x, ty = q.y - p.y;
        if (c * tx + s * ty < -1e-9) continue;
        const double margin = swept_translation(tx, ty, angle);
        if (margin >= 0) {
          ROS_INFO_THROTTLE(2.0, "CollabLocalPlanner: following the route in a %.3f m chord at (%.3f, %.3f) because every longer chord clips an obstacle",
                            std::hypot(tx, ty), p.x, p.y);
          return {tx, ty, margin};
        }
      }
      return {};
    };

    const Target target = select_target(yaw);
    const bool needs_heading = !target.valid() || target.distance() < 0.10 ||
                               (goal_dist > 0.12 && std::abs(target.bearing(yaw)) > 0.90);
    if (std::hypot(p.x - turn_start_x_, p.y - turn_start_y_) > 0.04 ||
        std::hypot(goal.position.x - turn_goal_x_, goal.position.y - turn_goal_y_) > 0.025) {
      turn_sign_ = 0;
    }
    if (needs_heading && goal_dist > 0.055) {
      double best_turn = 0;
      double best_score = 0;
      for (int sign : {-1, 1}) {
        if (turn_sign_ != 0 && sign != turn_sign_) continue;
        for (int step = 1; step <= 35; ++step) {
          const double turn = sign * step * 0.09;
          // Check the heading between samples, too. Do not command a partial
          // turn into a corner unless it leads to a usable travel heading.
          if (!clear(p.x, p.y, yaw + turn - 0.045 * sign) ||
              !clear(p.x, p.y, yaw + turn)) break;
          const Target rotated = select_target(yaw + turn);
          if (!rotated.valid() || std::abs(rotated.bearing(yaw + turn)) > 0.65) continue;
          const double progress = rotated.distance();
          if (progress < std::max(0.055, target.distance() - 0.03)) continue;
          if (target.distance() < 0.10 && progress < target.distance() + 0.018) continue;
          const double score = progress - 0.025 * std::abs(turn);
          if (score > best_score) {
            best_score = score;
            best_turn = turn;
          }
        }
      }
      if (best_turn != 0) {
        if (turn_sign_ == 0) {
          turn_sign_ = best_turn > 0 ? 1 : -1;
          turn_start_x_ = p.x;
          turn_start_y_ = p.y;
          turn_goal_x_ = goal.position.x;
          turn_goal_y_ = goal.position.y;
        }
        cmd.angular.z = std::copysign(std::min(0.96, 2.0 * std::abs(best_turn)), best_turn);
        return true;
      }
    }

    // In a narrow aisle, a small turn can make a viable lateral target
    // reachable even when the fully aligned turn above is obstructed.
    if (target.distance() < 0.07 && goal_dist > 0.14) {
      double best_turn = 0.0;
      double best_score = -std::numeric_limits<double>::infinity();
      for (int sign : {-1, 1}) {
        for (int step = 1; step <= 6; ++step) {
          const double turn = sign * step * 0.04;
          if (!swept_turn(turn)) break;
          const Target rotated = select_target(yaw + turn);
          if (!rotated.valid() || rotated.distance() < std::max(0.10, target.distance() + 0.06)) {
            continue;
          }
          const double score = rotated.distance() + 2.0 * rotated.margin - 0.20 * std::abs(turn);
          if (score > best_score) {
            best_score = score;
            best_turn = turn;
          }
        }
      }
      if (best_turn != 0.0) {
        // Bound the turn to the checked sweep even if PoseDrive holds this
        // command for its full 0.5 s timeout.
        cmd.angular.z = 2.0 * best_turn;
        ROS_INFO_THROTTLE(2.0, "CollabLocalPlanner: short checked turn toward lateral path at (%.3f, %.3f), %.3f rad",
                          p.x, p.y, best_turn);
        return true;
      }
    }

    if (!target.valid()) {
      // Find a short translation that increases turn clearance. The regular
      // route can resume once there is enough room for the next checked turn.
      auto turn_room = [&](double x, double y) {
        int room = 0;
        for (int sign : {-1, 1}) {
          for (int step = 1; step <= 12; ++step) {
            if (!clear(x, y, yaw + sign * step * 0.045)) break;
            ++room;
          }
        }
        return room;
      };
      const int current_room = turn_room(p.x, p.y);
      double best_score = -std::numeric_limits<double>::infinity();
      double best_direction = 0;
      for (int step = -6; step <= 6; ++step) {
        const double direction = step * M_PI / 12.0;
        const double tx = 0.065 * std::cos(yaw + direction);
        const double ty = 0.065 * std::sin(yaw + direction);
        if (swept_translation(tx, ty, yaw) < 0) continue;
        const int room = turn_room(p.x + tx, p.y + ty);
        // A useful move can reduce total left+right turn room while opening
        // the turn actually needed by this route. Check that whole successor
        // instead of requiring the sum of both turn directions to increase.
        bool opens_route = false;
        const double sx = p.x+tx, sy = p.y+ty;
        for (auto it=candidates.rbegin(); it!=candidates.rend() && !opens_route; ++it) {
          const double ex=(**it).x-sx, ey=(**it).y-sy;
          const double distance=std::hypot(ex,ey);
          if (distance<0.10) continue;
          const double heading=std::atan2(ey,ex), turn=normalized(heading-yaw);
          const int turns=std::max(1,static_cast<int>(std::ceil(std::abs(turn)/0.025)));
          bool safe=true;
          for (int i=0;i<=turns && safe;++i)
            safe=clear(sx,sy,yaw+turn*i/turns);
          const double length=std::min(0.15,distance);
          const int shifts=std::max(1,static_cast<int>(std::ceil(length/cell_pad)));
          for (int i=1;i<=shifts && safe;++i)
            safe=clear(sx+length*ex/distance*i/shifts,sy+length*ey/distance*i/shifts,heading);
          opens_route=safe;
        }
        if (room <= current_room && !opens_route) continue;
        const auto& near = best->pose.position;
        const double score = room + (opens_route?30.0:0.0) -
            15 * std::hypot(p.x + tx - near.x, p.y + ty - near.y);
        if (score > best_score) {
          best_score = score;
          best_direction = direction;
        }
      }
      if (!std::isfinite(best_score)) {
        // Every strictly-clear 0.065 m step was refused. If the current pose
        // already sits inside the reserved band, allow a short step that only
        // increases clearance instead of holding the chassis still until
        // move_base gives up.
        // clearance() returns -1.0 (a marker, not a distance) whenever the
        // chassis centre is inside the inscribed inflation, which is the usual
        // reason a route disappears. Measure the real intrusion instead.
        const double here = collision.escapeClearance(p.x, p.y, yaw);
        if (here >= -0.30 && !collision.centreLethal(p.x, p.y)) {
          double best_gain = 1e-4;
          double escape_reach = 0.0, escape_bearing = 0.0;
          for (double reach : {0.065, 0.045, 0.030}) {
            for (int step = -6; step <= 6; ++step) {
              const double direction = step * M_PI / 12.0;
              const double tx = reach * std::cos(yaw + direction);
              const double ty = reach * std::sin(yaw + direction);
              bool ok = true;
              const int shifts = std::max(1, static_cast<int>(std::ceil(reach / cell_pad)));
              for (int i = 1; i <= shifts && ok; ++i) {
                const double sx = p.x + tx * i / shifts, sy = p.y + ty * i / shifts;
                // Never step further inside, never sit on a real obstacle and
                // never move closer than the previous sample.
                const double next = collision.escapeClearance(sx, sy, yaw);
                const double prev = collision.escapeClearance(
                    p.x + tx * (i-1) / shifts, p.y + ty * (i-1) / shifts, yaw);
                ok = !collision.centreLethal(sx, sy) && next >= 0 && next >= prev - 1e-6;
              }
              if (!ok) continue;
              const double gain = collision.escapeClearance(p.x + tx, p.y + ty, yaw) - here;
              if (gain > best_gain) {
                best_gain = gain;
                escape_reach = reach;
                escape_bearing = direction;
              }
            }
          }
          if (best_gain > 1e-4) {
            ROS_WARN_THROTTLE(2.0, "CollabLocalPlanner: escape step %.3f m at (%.3f, %.3f), yaw %.3f, clearance %.3f -> %.3f",
                              escape_reach, p.x, p.y, yaw, here, here + best_gain);
            // The sweep used yaw + direction in map. Twist uses direction in base_link.
            cmd.linear.x = 0.06 * std::cos(escape_bearing);
            cmd.linear.y = 0.06 * std::sin(escape_bearing);
            return true;
          }
        }
        // f60a-4: no forward-facing chord, but the existing path can be
        // followed sideways after a longer clear turn. Only issue the turn;
        // let the next live plan independently authorize any translation.
        if (goal_dist > 0.14 && !candidates.empty()) {
          const double turn = checkedLateralTurn(
              [&](double delta) { return clear(p.x, p.y, yaw + delta); },
              [&](double delta) {
                const Target next = select_target(yaw + delta);
                return next.valid() && next.distance() >= 0.10 && next.margin >= 0.008;
              });
          if (turn != 0.0) {
            cmd.angular.z = std::copysign(std::min(0.48, 2.0 * std::abs(turn)), turn);
            ROS_INFO_THROTTLE(2.0, "CollabLocalPlanner: checked turn to reopen lateral chord at (%.3f, %.3f), %.3f rad", p.x, p.y, turn);
            return true;
          }
        }
        ROS_WARN_THROTTLE(2.0, "CollabLocalPlanner: no safe forward or lateral route at (%.3f, %.3f), yaw %.3f",
                          p.x, p.y, yaw);
        return false;
      }
      cmd.linear.x = std::max(0.0, 0.06 * std::cos(best_direction));
      cmd.linear.y = 0.06 * std::sin(best_direction);
      return true;
    }

    const double direction = target.bearing(yaw);
    // Speed drops when clearance or verified path length is short. Sideways
    // correction stays slow at tight corners where turning is infeasible.
    const bool forward_tracking = std::abs(direction) <= 0.8;
    const double speed_limit = std::abs(direction) > 1.30 ? 0.06 :
                               forward_tracking ? max_speed_ : 0.13;
    // Below zero margin the chassis is already inside the inflated band that
    // this planner normally avoids. Scaling speed linearly with a negative
    // margin then collapses to ~0.03 m/s, which is slower than the pose noise
    // and lets the controller oscillate until move_base aborts: measured on
    // v68-rand-2, stuck at the east wall with margin -0.039 and vx 0.023-0.041
    // while the passing runs kept margin ~0 and moved at 0.24 m/s. Keep a
    // floor that is still checked by the arc test below, so an intruding pose
    // can always drive itself out instead of creeping.
    const double raw_clearance_speed = (0.135 + 3.0 * target.margin) *
        (forward_tracking ? 1.80 : 1.0);
    const double escape_floor = target.margin < 0.0 ? 0.10 : 0.0;
    const double clearance_speed = std::max(raw_clearance_speed, escape_floor);
    // Over PoseDrive's 0.5 s hold, the unsteered command stays within
    // the checked line to the target. Steering has its own full arc check.
    const double speed = std::min({speed_limit, clearance_speed, 1.8 * target.distance()});
    cmd.linear.x = std::max(0.0, speed * std::cos(direction));
    cmd.linear.y = speed * std::sin(direction);
    if (goal_dist > 0.14 && std::abs(direction) > 0.12 && std::abs(direction) <= 0.90) {
      // PoseDrive can keep the last command for 0.5 s. Check the entire arc
      // before combining a forward translation with a gradual heading change.
      const double turn_rate = std::copysign(std::min(0.45, 1.5 * std::abs(direction)), direction);
      const double steer = direction - 0.25 * turn_rate;
      constexpr double step = 0.025;
      double x = p.x, y = p.y;
      bool safe = true;
      for (int i = 1; i <= 20; ++i) {
        const double angle = yaw + turn_rate * step * i;
        x += step * speed * std::cos(angle + steer);
        y += step * speed * std::sin(angle + steer);
        if (!clear(x, y, angle)) {
          safe = false;
          break;
        }
      }
      if (safe) {
        cmd.linear.x = speed * std::cos(steer);
        cmd.linear.y = speed * std::sin(steer);
        cmd.angular.z = turn_rate;
      }
    }
    return true;
  }

 private:
  static double normalized(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

  // Construct and use only while holding the master costmap mutex.  Normal
  // tracking and the recovery preflight intentionally share these exact rules.
  class CollisionSnapshot {
   public:
    CollisionSnapshot(costmap_2d::Costmap2DROS* costmap,
                      double min_x, double min_y, double max_x, double max_y)
        : grid_(costmap->getCostmap()),
          cell_pad_(0.5 * grid_->getResolution()),
          raster_pad_(0.015 + grid_->getResolution() / std::sqrt(2.0)) {
      const auto& footprint = costmap->getRobotFootprint();
      for (const auto& point : footprint) {
        front_ = std::max(front_, point.x);
        rear_ = std::min(rear_, point.x);
        half_width_ = std::max(half_width_, std::abs(point.y));
        radius_ = std::max(radius_, std::hypot(point.x, point.y));
      }
      costmap_2d::StaticLayer* walls = nullptr;
      for (const auto& layer : *costmap->getLayeredCostmap()->getPlugins()) {
        if (auto* fixed = dynamic_cast<costmap_2d::StaticLayer*>(layer.get())) walls = fixed;
      }
      if (!walls || footprint.empty() || !std::isfinite(cell_pad_) || cell_pad_ <= 0) return;
      // Preserve the normal tracker's original 0.75 m window.  A recovery uses
      // the union of that window along its whole path, so no later sample loses
      // an obstacle merely because it moved away from the initial centre.
      int x0, y0, x1, y1;
      grid_->worldToMapEnforceBounds(min_x - 0.75, min_y - 0.75, x0, y0);
      grid_->worldToMapEnforceBounds(max_x + 0.75, max_y + 0.75, x1, y1);
      const double wall_resolution = walls->getResolution();
      if (!std::isfinite(wall_resolution) || wall_resolution <= 0) return;
      const int match = std::ceil(0.075 / wall_resolution);
      for (int my = y0; my <= y1; ++my) {
        for (int mx = x0; mx <= x1; ++mx) {
          if (grid_->getCost(mx, my) < costmap_2d::LETHAL_OBSTACLE) continue;
          geometry_msgs::Point cell;
          grid_->mapToWorld(mx, my, cell.x, cell.y);
          unsigned int wx, wy;
          bool wall = false;
          // Laser and static grids quantize the same wall to adjacent cells.
          for (int oy = -match; oy <= match && !wall; ++oy) {
            for (int ox = -match; ox <= match && !wall; ++ox) {
              wall = walls->worldToMap(cell.x + ox * wall_resolution,
                                       cell.y + oy * wall_resolution, wx, wy) &&
                     walls->getCost(wx, wy) >= costmap_2d::LETHAL_OBSTACLE;
            }
          }
          // Cone ground bases extend beyond their laser-height surfaces, and
          // the node compensates raster error with cell_margin
          // (0.015 + res/sqrt(2)), which is wider than half a cell. Cones take
          // that same pad so the two modules agree on the effective reserve.
          // Walls keep the half-cell pad: their inflation already carries the
          // corridor clearance, and widening it deadlocked poses 5 cm from a
          // wall (fix37 replay stalled at (2.496,-0.115) with no route at all).
          obstacles_.push_back({cell.x, cell.y, wall ? 0.0 : 0.045});
        }
      }
      valid_ = true;
    }

    bool valid() const { return valid_; }
    double cellPad() const { return cell_pad_; }

    // Same geometry as clearance(), without the per-obstacle cone-base
    // reserve. Used only to recognise that a pose is already inside the
    // strict band (so an escape move may be issued) and never to approve a
    // normal route.
    // True when the chassis centre sits on a real obstacle cell. Inflation is
    // not a real obstacle: leaving it is the whole point of the escape move.
    bool centreLethal(double x, double y) const {
      if (!valid_) return true;
      unsigned int mx, my;
      return !grid_->worldToMap(x, y, mx, my) ||
             grid_->getCost(mx, my) >= costmap_2d::LETHAL_OBSTACLE;
    }

    double escapeClearance(double x, double y, double angle) const {
      if (!valid_ || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(angle)) return -1.0;
      unsigned int mx, my;
      if (!grid_->worldToMap(x, y, mx, my)) return -1.0;
      const double c = std::cos(angle), s = std::sin(angle);
      double nearest = 0.15;
      for (const auto& point : obstacles_) {
        const double ox = point.x - x, oy = point.y - y;
        if (std::abs(ox) > radius_ + nearest + cell_pad_ ||
            std::abs(oy) > radius_ + nearest + cell_pad_) continue;
        const double bx = c * ox + s * oy, by = -s * ox + c * oy;
        const double edge = std::max(std::max(bx - front_, rear_ - bx),
                                     std::abs(by) - half_width_);
        nearest = std::min(nearest, edge - cell_pad_);
        if (nearest < 0) break;
      }
      return nearest;
    }

    double clearance(double x, double y, double angle) const {
      if (!valid_ || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(angle)) return -1.0;
      unsigned int mx, my;
      if (!grid_->worldToMap(x, y, mx, my) ||
          grid_->getCost(mx, my) >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return -1.0;
      const double c = std::cos(angle), s = std::sin(angle);
      double nearest = 0.15;
      for (const auto& point : obstacles_) {
        const double ox = point.x - x, oy = point.y - y;
        const double pad = point.reserve > 0.0 ? raster_pad_ : cell_pad_;
        if (std::abs(ox) > radius_ + nearest + pad + point.reserve ||
            std::abs(oy) > radius_ + nearest + pad + point.reserve) continue;
        const double bx = c * ox + s * oy, by = -s * ox + c * oy;
        const double edge = std::max(std::max(bx - front_, rear_ - bx),
                                     std::abs(by) - half_width_);
        nearest = std::min(nearest, edge - pad - point.reserve);
        if (nearest < 0) break;
      }
      return nearest;
    }

   private:
    struct Obstacle { double x, y, reserve; };
    costmap_2d::Costmap2D* grid_;
    double cell_pad_;
    double raster_pad_ = 0;
    double front_ = 0, rear_ = 0, half_width_ = 0, radius_ = 0;
    std::vector<Obstacle> obstacles_;
    bool valid_ = false;
  };

  static bool finitePose(const geometry_msgs::Pose& pose) {
    const auto& p = pose.position;
    const auto& q = pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
           std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
           std::isfinite(q.w) && std::isfinite(norm) && std::abs(norm - 1.0) <= 0.01;
  }

  bool checkRecovery(nav_msgs::GetPlan::Request& request,
                     nav_msgs::GetPlan::Response& response) {
    response.plan.poses.clear();
    if (!costmap_ || !costmap_->isCurrent() ||
        !finitePose(request.start.pose) || !finitePose(request.goal.pose)) return true;
    auto* grid = costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    geometry_msgs::PoseStamped robot;
    if (!costmap_->isCurrent() || !costmap_->getRobotPose(robot) ||
        !finitePose(robot.pose) || request.start.header.frame_id != robot.header.frame_id ||
        request.goal.header.frame_id != robot.header.frame_id) return true;
    const auto& start = request.start.pose;
    const auto& goal = request.goal.pose;
    const double yaw = tf2::getYaw(start.orientation);
    const double heading = tf2::getYaw(goal.orientation);
    if (std::hypot(start.position.x - robot.pose.position.x,
                   start.position.y - robot.pose.position.y) > 0.02 ||
        std::abs(normalized(yaw - tf2::getYaw(robot.pose.orientation))) > 0.04) return true;
    const double dx = goal.position.x - start.position.x;
    const double dy = goal.position.y - start.position.y;
    const double back = -(std::cos(heading)*dx + std::sin(heading)*dy);
    const double lateral = -std::sin(heading)*dx + std::cos(heading)*dy;
    if (back < -1e-9 || back > 0.41 || std::abs(lateral) > 0.02 ||
        std::abs(goal.position.z - start.position.z) > 0.02) return true;
    const CollisionSnapshot collision(costmap_,
        std::min(start.position.x, goal.position.x), std::min(start.position.y, goal.position.y),
        std::max(start.position.x, goal.position.x), std::max(start.position.y, goal.position.y));
    if (!collision.valid()) return true;
    nav_msgs::Path path;
    path.header.frame_id = robot.header.frame_id;
    path.header.stamp = ros::Time::now();
    const auto append = [&](double x, double y, double angle) {
      if (collision.clearance(x, y, angle) < 0) return false;
      geometry_msgs::PoseStamped sample;
      sample.header = path.header;
      sample.pose.position.x = x;
      sample.pose.position.y = y;
      sample.pose.position.z = start.position.z;
      sample.pose.orientation.z = std::sin(angle/2);
      sample.pose.orientation.w = std::cos(angle/2);
      path.poses.push_back(sample);
      return true;
    };
    // Check the present footprint, every intermediate rotation, then the full
    // straight reverse.  Empty response means rejected; this service never
    // publishes a command, cancels a goal or modifies planner state.
    if (!append(start.position.x, start.position.y, yaw)) return true;
    const double turn = normalized(heading - yaw);
    const int turns = std::max(1, static_cast<int>(std::ceil(std::abs(turn)/0.025)));
    for (int i = 1; i <= turns; ++i) {
      if (!append(start.position.x, start.position.y, yaw + turn*i/turns)) return true;
    }
    const double distance = std::hypot(dx, dy);
    const int translations = std::max(1, static_cast<int>(std::ceil(distance/collision.cellPad())));
    for (int i = 1; i <= translations; ++i) {
      if (!append(start.position.x + dx*i/translations,
                  start.position.y + dy*i/translations, heading)) return true;
    }
    response.plan = path;
    return true;
  }

  // Shared pose/frame guard for non-reversing local escape services.  The
  // default mode binds the start to the actual robot; a check-only future
  // segment may explicitly use tolerance=1.0, bounded to this local search area.
  bool forwardRequest(const nav_msgs::GetPlan::Request& request,
                      geometry_msgs::PoseStamped& robot, bool future_segment) {
    if (!costmap_->isCurrent() || !finitePose(request.start.pose) ||
        !finitePose(request.goal.pose) || !costmap_->getRobotPose(robot) ||
        !finitePose(robot.pose) || request.start.header.frame_id != robot.header.frame_id ||
        request.goal.header.frame_id != robot.header.frame_id) return false;
    const double separation = std::hypot(request.start.pose.position.x - robot.pose.position.x,
                                         request.start.pose.position.y - robot.pose.position.y);
    if (future_segment) return separation <= 0.90;
    return separation <= 0.02 && std::abs(normalized(
        tf2::getYaw(request.start.pose.orientation) - tf2::getYaw(robot.pose.orientation))) <= 0.04;
  }

  static geometry_msgs::PoseStamped localPose(const std_msgs::Header& header,
                                              double x, double y, double z, double yaw) {
    geometry_msgs::PoseStamped sample;
    sample.header = header;
    sample.pose.position.x = x;
    sample.pose.position.y = y;
    sample.pose.position.z = z;
    sample.pose.orientation.z = std::sin(yaw/2);
    sample.pose.orientation.w = std::cos(yaw/2);
    return sample;
  }

  static bool checkedTranslation(const CollisionSnapshot& collision,
                                 double x, double y, double yaw, double dx, double dy,
                                 double& margin) {
    const int samples = std::max(1, static_cast<int>(std::ceil(
        std::hypot(dx, dy)/collision.cellPad())));
    for (int i = 0; i <= samples; ++i) {
      const double clear = collision.clearance(x + dx*i/samples, y + dy*i/samples, yaw);
      if (clear < 0) return false;
      margin = std::min(margin, clear);
    }
    return true;
  }

  static bool checkedTurn(const CollisionSnapshot& collision,
                          double x, double y, double yaw, double turn, double& margin) {
    const int samples = std::max(1, static_cast<int>(std::ceil(std::abs(turn)/0.025)));
    for (int i = 0; i <= samples; ++i) {
      const double clear = collision.clearance(x, y, yaw + turn*i/samples);
      if (clear < 0) return false;
      margin = std::min(margin, clear);
    }
    return true;
  }

  bool checkForward(nav_msgs::GetPlan::Request& request,
                    nav_msgs::GetPlan::Response& response) {
    response.plan.poses.clear();
    if (!costmap_) return true;
    auto* grid = costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    geometry_msgs::PoseStamped robot;
    const bool future = request.tolerance == 1.0;
    if (!forwardRequest(request, robot, future)) return true;
    const auto& start = request.start.pose;
    const auto& goal = request.goal.pose;
    const double yaw = tf2::getYaw(start.orientation);
    const double turn = normalized(tf2::getYaw(goal.orientation) - yaw);
    const double dx = goal.position.x - start.position.x;
    const double dy = goal.position.y - start.position.y;
    const double distance = std::hypot(dx, dy);
    const double forward = std::cos(yaw)*dx + std::sin(yaw)*dy;
    if (distance > 0.80 || std::abs(goal.position.z - start.position.z) > 0.02 ||
        forward < -1e-9 || (distance > 1e-6 && std::abs(turn) > 0.02)) return true;
    const CollisionSnapshot collision(costmap_,
        std::min(start.position.x, goal.position.x), std::min(start.position.y, goal.position.y),
        std::max(start.position.x, goal.position.x), std::max(start.position.y, goal.position.y));
    if (!collision.valid()) return true;
    double margin = 0.15;
    bool safe = distance <= 1e-6 ? checkedTurn(collision, start.position.x,
        start.position.y, yaw, turn, margin) : checkedTranslation(collision,
        start.position.x, start.position.y, yaw, dx, dy, margin);
    // A line stage may carry <=0.02rad heading tracking error.  Check the
    // whole translation at both heading bounds, plus the end rotation, rather
    // than silently treating that small angular difference as zero clearance.
    if (safe && distance > 1e-6 && std::abs(turn) > 1e-9) {
      safe = checkedTranslation(collision, start.position.x, start.position.y,
          yaw + turn, dx, dy, margin) &&
          checkedTurn(collision, goal.position.x, goal.position.y, yaw, turn, margin);
    }
    if (!safe) return true;
    response.plan.header.frame_id = robot.header.frame_id;
    response.plan.header.stamp = ros::Time::now();
    response.plan.poses.push_back(localPose(response.plan.header, start.position.x,
        start.position.y, start.position.z, yaw));
    response.plan.poses.push_back(localPose(response.plan.header, goal.position.x,
        goal.position.y, start.position.z, yaw + turn));
    return true;
  }

  bool planParkingApproach(nav_msgs::GetPlan::Request& request,
                           nav_msgs::GetPlan::Response& response) {
    response.plan.poses.clear();
    if (!costmap_) return true;
    auto* grid = costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    geometry_msgs::PoseStamped robot;
    if (!forwardRequest(request, robot, false)) return true;
    const auto& p = robot.pose.position;
    const auto& goal = request.goal.pose.position;
    const double yaw = tf2::getYaw(request.goal.pose.orientation);
    if (std::hypot(goal.x - p.x, goal.y - p.y) > 1.6) return true;
    constexpr double reach = 0.60;
    const CollisionSnapshot collision(costmap_, goal.x - reach, goal.y - reach,
                                        goal.x + reach, goal.y + reach);
    if (!collision.valid()) return true;
    response.plan.header.frame_id = robot.header.frame_id;
    response.plan.header.stamp = ros::Time::now();

    // Allow the normal tracker to arrive from any heading where its 22 mm
    // arrival tolerance still leaves turn room. Otherwise turn upstream.
    const auto turn_room = [&](double x, double y) {
      double margin = 0.15;
      return checkedTurn(collision, x, y, yaw, 2.0 * M_PI, margin) ? margin : -1.0;
    };
    const auto append = [&](double x, double y) {
      response.plan.poses.push_back(localPose(response.plan.header, x, y, p.z, yaw));
    };
    if (turn_room(goal.x, goal.y) >= 0.024) {
      append(goal.x, goal.y);
      return true;
    }

    // Turning upstream only solves the arrival heading. The stopped dock
    // still has to connect yaw and both side views before it can unload.
    // Any two clear arcs connect all three headings; do not demand a full
    // revolution. Allow for the checked dock's 8 mm stopping tolerance.
    const auto dock_arc = [&](double offset, double sweep) {
      double margin = 0.15;
      return checkedTurn(collision, goal.x, goal.y, yaw + offset, sweep, margin) &&
             margin >= 0.008;
    };
    const bool left = dock_arc(0.0, M_PI/2);
    const bool right = dock_arc(0.0, -M_PI/2);
    if (!(left && right) && !((left || right) && dock_arc(M_PI/2, M_PI))) {
      ROS_DEBUG("Parking approach skipped: survey arcs disconnected at (%.3f, %.3f)",
                goal.x, goal.y);
      return true;
    }

    struct Station { double x, y, score; };
    std::vector<Station> stations;
    for (double distance : {0.24, 0.36, 0.48, reach}) {
      for (double offset : {0.0, 0.35, -0.35, 0.70, -0.70, 1.05, -1.05, 1.31, -1.31}) {
        const double dx = distance * std::cos(yaw + offset);
        const double dy = distance * std::sin(yaw + offset);
        const double x = goal.x - dx, y = goal.y - dy;
        if (std::hypot(x - p.x, y - p.y) > 1.6) continue;
        double margin = 0.15;
        if (!checkedTranslation(collision, x, y, yaw, dx, dy, margin) || margin < 0.024) continue;
        const double rotation = turn_room(x, y);
        if (rotation < 0.024) continue;
        const double score = std::hypot(x - p.x, y - p.y) + distance -
                             2.0 * std::min(rotation, margin);
        stations.push_back({x, y, score});
      }
    }
    std::stable_sort(stations.begin(), stations.end(), [](const Station& a, const Station& b) {
      return a.score < b.score;
    });
    // These are alternatives for global routing, not executable waypoints.
    for (const auto& station : stations) append(station.x, station.y);
    return true;
  }

  // The global path to a valid station can still demand a turn that the
  // loaded chassis cannot make. Search for a bounded turn/forward/turn/
  // forward/turn route to that same station, not for another placement pose.
  bool planParkingDetour(nav_msgs::GetPlan::Request& request,
                         nav_msgs::GetPlan::Response& response) {
    response.plan.poses.clear();
    if (!costmap_) return true;
    auto* grid = costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    geometry_msgs::PoseStamped robot;
    if (!forwardRequest(request, robot, false)) return true;
    const auto& p = request.start.pose.position;
    const auto& g = request.goal.pose.position;
    const double yaw = tf2::getYaw(request.start.pose.orientation);
    const double goal_yaw = tf2::getYaw(request.goal.pose.orientation);
    constexpr double max_leg = 0.80;
    const bool explicit_transit = request.tolerance == 1.0;
    const double max_transit = explicit_transit ? 1.20 : max_leg;
    if (std::hypot(g.x - p.x, g.y - p.y) > max_transit) return true;
    constexpr double reach = 0.42;
    const CollisionSnapshot collision(costmap_, std::min(p.x - reach, g.x),
        std::min(p.y - reach, g.y), std::max(p.x + reach, g.x), std::max(p.y + reach, g.y));
    if (!collision.valid()) return true;
    // Each intermediate stop uses the checked approach's 8 mm position
    // tolerance, not move_base's 22 mm goal tolerance. Keep the same padded
    // footprint, cell checks, wall classification and 60 mm cone reserve.
    constexpr double stop_margin = 0.008;
    const auto line = [&](double x, double y, double h, double dx, double dy, double& margin) {
      for (double angle : {h, h - 0.012, h + 0.012}) {
        if (dx*std::cos(angle) + dy*std::sin(angle) < 0 ||
            !checkedTranslation(collision, x, y, angle, dx, dy, margin) || margin < stop_margin)
          return false;
      }
      return true;
    };
    const auto append_transit = [&](nav_msgs::Path& path, double from_x, double from_y,
                                    double heading) {
      // Keep the same heading through the extra stop. Both commands stay
      // within the live checked-forward service's 0.80 m segment limit.
      if (std::hypot(g.x - from_x, g.y - from_y) > max_leg) {
        path.poses.push_back(localPose(path.header, (from_x + g.x) / 2,
                                       (from_y + g.y) / 2, p.z, heading));
      }
      path.poses.push_back(localPose(path.header, g.x, g.y, p.z, heading));
      path.poses.push_back(localPose(path.header, g.x, g.y, p.z, goal_yaw));
    };
    // Ordinary station requests leave a clear straight transit to move_base.
    const double direct_dx = g.x - p.x, direct_dy = g.y - p.y;
    double direct_margin = 0.15;
    const double direct_yaw = std::atan2(direct_dy, direct_dx);
    if (std::hypot(direct_dx, direct_dy) < 0.08) return true;
    if (checkedTurn(collision, p.x, p.y, yaw, normalized(direct_yaw-yaw), direct_margin) &&
        direct_margin >= stop_margin && line(p.x, p.y, direct_yaw, direct_dx, direct_dy, direct_margin) &&
        checkedTurn(collision, g.x, g.y, direct_yaw, normalized(goal_yaw-direct_yaw), direct_margin) &&
        direct_margin >= stop_margin) {
      if (explicit_transit) {
        auto& path = response.plan;
        path.header.frame_id = robot.header.frame_id;
        path.header.stamp = ros::Time::now();
        path.poses.push_back(localPose(path.header, p.x, p.y, p.z, direct_yaw));
        append_transit(path, p.x, p.y, direct_yaw);
        ROS_INFO("Parking transit with arrival turn, surveyed clearance %.3f m", direct_margin);
      }
      return true;
    }
    double score = std::numeric_limits<double>::infinity();
    double best_x = 0, best_y = 0, best_first = 0, best_second = 0, best_margin = 0;
    for (int step = -27; step <= 27; ++step) {
      const double turn = step * 0.075;
      const double first = yaw + turn;
      double turn_margin = 0.15;
      if (!checkedTurn(collision, p.x, p.y, yaw, turn, turn_margin) || turn_margin < stop_margin)
        continue;
      for (double length : {0.18, 0.22, 0.26, 0.30, 0.34, 0.38, reach}) {
        const double dx = length * std::cos(first), dy = length * std::sin(first);
        const double x = p.x + dx, y = p.y + dy;
        const double gx = g.x - x, gy = g.y - y, second_length = std::hypot(gx, gy);
        if (second_length < 0.08 || second_length > max_transit) continue;
        double first_margin = turn_margin;
        if (!line(p.x, p.y, first, dx, dy, first_margin)) continue;
        const double bearing = std::atan2(gy, gx);
        for (double second : {goal_yaw, bearing, bearing + M_PI/6, bearing - M_PI/6}) {
          const double middle_turn = normalized(second - first);
          const double finish_turn = normalized(goal_yaw - second);
          double margin = first_margin;
          if (!checkedTurn(collision, x, y, first, middle_turn, margin) || margin < stop_margin ||
              !line(x, y, second, gx, gy, margin) ||
              !checkedTurn(collision, g.x, g.y, second, finish_turn, margin) || margin < stop_margin)
            continue;
          const double cost = length + second_length - 2.0*margin +
                              0.04*(std::abs(turn) + std::abs(middle_turn) + std::abs(finish_turn));
          if (cost >= score) continue;
          score = cost;
          best_x = x; best_y = y; best_first = first; best_second = second; best_margin = margin;
        }
      }
    }
    if (!std::isfinite(score)) return true;
    auto& path = response.plan;
    path.header.frame_id = robot.header.frame_id;
    path.header.stamp = ros::Time::now();
    path.poses.push_back(localPose(path.header, best_x, best_y, p.z, best_first));
    append_transit(path, best_x, best_y, best_second);
    ROS_INFO("Parking detour via (%.3f, %.3f), headings %.3f / %.3f, surveyed clearance %.3f m",
             best_x, best_y, best_first, best_second, best_margin);
    return true;
  }

  bool planForwardEscape(nav_msgs::GetPlan::Request& request,
                         nav_msgs::GetPlan::Response& response) {
    response.plan.poses.clear();
    if (!costmap_) return true;
    auto* grid = costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    geometry_msgs::PoseStamped robot;
    if (!forwardRequest(request, robot, false)) return true;
    const auto& start = request.start.pose;
    const auto& goal = request.goal.pose.position;
    const double x = start.position.x, y = start.position.y;
    const double yaw = tf2::getYaw(start.orientation);
    // Every endpoint is <=0.80m from start.  The same original 0.75m
    // obstacle window around their union covers all sampled footprints.
    const CollisionSnapshot collision(costmap_, x - 0.80, y - 0.80, x + 0.80, y + 0.80);
    if (!collision.valid() || collision.clearance(x, y, yaw) < 0) return true;
    double best_score = -std::numeric_limits<double>::infinity();
    double best_sx = x, best_sy = y, best_heading = yaw, best_ex = x, best_ey = y;
    const double goal_distance = std::hypot(goal.x - x, goal.y - y);
    int candidates = 0;
    const ros::WallTime began = ros::WallTime::now();
    for (double shift : {0.0, 0.065, 0.10}) {
      for (int direction = -6; direction <= 6; ++direction) {
        if (shift == 0 && direction != 0) continue;
        const double offset = direction * M_PI/12;
        const double sx = x + shift*std::cos(yaw + offset);
        const double sy = y + shift*std::sin(yaw + offset);
        double shift_margin = 0.15;
        if (!checkedTranslation(collision, x, y, yaw, sx - x, sy - y, shift_margin)) continue;
        for (int angle = -12; angle < 12; ++angle) {
          const double turn = angle*M_PI/12;
          const double heading = yaw + turn;
          double turn_margin = shift_margin;
          if (!checkedTurn(collision, sx, sy, yaw, turn, turn_margin)) continue;
          for (double forward : {0.25, 0.40, 0.55, 0.70}) {
            ++candidates;
            const double ex = sx + forward*std::cos(heading);
            const double ey = sy + forward*std::sin(heading);
            double margin = turn_margin;
            if (!checkedTranslation(collision, sx, sy, heading,
                                    ex - sx, ey - sy, margin)) continue;
            // A route may initially go away from the navigation goal to exit
            // a corner.  Progress is only a small scoring term, never a gate.
            const double progress = goal_distance - std::hypot(goal.x - ex, goal.y - ey);
            const double score = forward + 2*margin - 0.03*std::abs(turn) -
                                 0.15*shift + 0.10*progress;
            if (score > best_score) {
              best_score = score;
              best_sx = sx; best_sy = sy; best_heading = heading;
              best_ex = ex; best_ey = ey;
            }
          }
        }
      }
    }
    if (!std::isfinite(best_score)) return true;
    // Refine the best coarse topology without multiplying every shift by a
    // dense heading lattice.  Recheck shift/turn/line from scratch each time.
    const double refine_sx = best_sx, refine_sy = best_sy;
    const double refine_heading = best_heading;
    const double shift = std::hypot(refine_sx - x, refine_sy - y);
    double shifted_margin = 0.15;
    if (checkedTranslation(collision, x, y, yaw, refine_sx - x,
                           refine_sy - y, shifted_margin)) {
      for (int delta : {-2, -1, 1, 2}) {
        const double turn = normalized(refine_heading + delta*0.05 - yaw);
        const double heading = yaw + turn;
        double turn_margin = shifted_margin;
        if (!checkedTurn(collision, refine_sx, refine_sy, yaw, turn, turn_margin)) continue;
        for (double forward : {0.25, 0.40, 0.55, 0.70}) {
          ++candidates;
          const double ex = refine_sx + forward*std::cos(heading);
          const double ey = refine_sy + forward*std::sin(heading);
          double margin = turn_margin;
          if (!checkedTranslation(collision, refine_sx, refine_sy, heading,
                                  ex - refine_sx, ey - refine_sy, margin)) continue;
          const double progress = goal_distance - std::hypot(goal.x - ex, goal.y - ey);
          const double score = forward + 2*margin - 0.03*std::abs(turn) -
                               0.15*shift + 0.10*progress;
          if (score > best_score) {
            best_score = score;
            best_sx = refine_sx; best_sy = refine_sy; best_heading = heading;
            best_ex = ex; best_ey = ey;
          }
        }
      }
    }
    response.plan.header.frame_id = robot.header.frame_id;
    response.plan.header.stamp = ros::Time::now();
    // Compact endpoints describe three separately checked primitives.  The
    // service checked their whole sweeps, not merely these returned points.
    response.plan.poses.push_back(localPose(response.plan.header, x, y, start.position.z, yaw));
    if (std::hypot(best_sx - x, best_sy - y) > 1e-6)
      response.plan.poses.push_back(localPose(response.plan.header, best_sx, best_sy,
          start.position.z, yaw));
    response.plan.poses.push_back(localPose(response.plan.header, best_sx, best_sy,
        start.position.z, best_heading));
    response.plan.poses.push_back(localPose(response.plan.header, best_ex, best_ey,
        start.position.z, best_heading));
    ROS_INFO("CollabLocalPlanner: checked forward escape %d candidates in %.3f wall s, score %.3f",
             candidates, (ros::WallTime::now() - began).toSec(), best_score);
    return true;
  }

  // Test-only fault injection. While armed, every control cycle with the robot
  // inside the box fails like a base wedged into inflated cells, so the node's
  // checked strafe recovery can be driven on a recorded layout. The box
  // disarms for the rest of the run once the robot leaves it after a 12 s stay,
  // or after 24 s inside in total, so the recovery itself is not blocked.
  bool testBoxBlocks(const geometry_msgs::PoseStamped& robot) {
    if (!test_box_armed_) return false;
    geometry_msgs::PoseStamped pose = robot;
    if (tf_ && robot.header.frame_id != "map") {
      try {
        tf_->transform(robot, pose, "map", ros::Duration(0.2));
      } catch (const tf2::TransformException&) {
        return false;
      }
    }
    const double x = pose.pose.position.x, y = pose.pose.position.y;
    const bool inside = x >= test_box_[0] && x <= test_box_[2] && y >= test_box_[1] && y <= test_box_[3];
    const ros::Time now = ros::Time::now();
    if (inside) {
      if (!test_box_inside_) {
        test_box_inside_ = true;
        test_box_enter_ = now;
      }
      const double spent = test_box_seconds_ + (now - test_box_enter_).toSec();
      if (spent >= 24.0) {
        test_box_armed_ = false;
        ROS_WARN("CollabLocalPlanner: TEST deadlock box disarmed after %.1f s inside", spent);
        return false;
      }
      ROS_WARN_THROTTLE(4.0, "CollabLocalPlanner: TEST deadlock box active at (%.3f, %.3f), %.1f s inside",
                        x, y, spent);
      return true;
    }
    if (test_box_inside_) {
      test_box_inside_ = false;
      const double visit = (now - test_box_enter_).toSec();
      test_box_seconds_ += visit;
      if (visit >= 12.0) {
        test_box_armed_ = false;
        ROS_WARN("CollabLocalPlanner: TEST deadlock box disarmed on leaving after %.1f s", visit);
      }
    }
    return false;
  }

  ros::ServiceServer forward_plan_, forward_check_, parking_approach_, parking_detour_;
  ros::ServiceServer recovery_check_;
  costmap_2d::Costmap2DROS* costmap_ = nullptr;
  std::vector<geometry_msgs::PoseStamped> plan_;
  double max_speed_ = 0.28;
  // move_base refreshes the plan during a turn, so keep the direction until
  // the robot translates again or receives a different destination.
  int turn_sign_ = 0;
  double turn_start_x_ = 0, turn_start_y_ = 0;
  double turn_goal_x_ = 0, turn_goal_y_ = 0;
  int terminal_turn_sign_ = 0;
  double terminal_goal_x_ = 0, terminal_goal_y_ = 0, terminal_goal_yaw_ = 0;
  bool reached_ = false;
  tf2_ros::Buffer* tf_ = nullptr;
  bool test_box_armed_ = false;
  double test_box_[4] = {0.0, 0.0, 0.0, 0.0};
  bool test_box_inside_ = false;
  ros::Time test_box_enter_;
  double test_box_seconds_ = 0.0;
};

}  // namespace sim_collab

PLUGINLIB_EXPORT_CLASS(sim_collab::CollabLocalPlanner, nav_core::BaseLocalPlanner)
