#include <costmap_2d/cost_values.h>
#include <costmap_2d/static_layer.h>
#include <nav_core/base_local_planner.h>
#include <pluginlib/class_list_macros.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace sim_collab {

class CollabLocalPlanner : public nav_core::BaseLocalPlanner {
 public:
  void initialize(std::string name, tf2_ros::Buffer*, costmap_2d::Costmap2DROS* costmap) override {
    costmap_ = costmap;
    ros::NodeHandle nh("~/" + name);
    nh.param("max_speed", max_speed_, 0.28);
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

    const auto& p = robot.pose.position;
    const auto& goal = plan_.back().pose;
    const double yaw = tf2::getYaw(robot.pose.orientation);
    const double error = normalized(tf2::getYaw(goal.orientation) - yaw);
    const double goal_dist = std::hypot(p.x - goal.position.x, p.y - goal.position.y);
    auto* grid = costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const auto& footprint = costmap_->getRobotFootprint();
    double front = 0, rear = 0, half_width = 0, radius = 0;
    for (const auto& point : footprint) {
      front = std::max(front, point.x);
      rear = std::min(rear, point.x);
      half_width = std::max(half_width, std::abs(point.y));
      radius = std::max(radius, std::hypot(point.x, point.y));
    }
    // Only cells near the swept footprint need checking. Test occupied cells
    // against its full area, including isolated cone returns inside the polygon.
    costmap_2d::StaticLayer* walls = nullptr;
    for (const auto& layer : *costmap_->getLayeredCostmap()->getPlugins()) {
      if (auto* fixed = dynamic_cast<costmap_2d::StaticLayer*>(layer.get())) walls = fixed;
    }
    if (!walls) return false;
    struct Obstacle { double x, y, reserve; };
    std::vector<Obstacle> obstacles;
    int x0, y0, x1, y1;
    grid->worldToMapEnforceBounds(p.x - 0.75, p.y - 0.75, x0, y0);
    grid->worldToMapEnforceBounds(p.x + 0.75, p.y + 0.75, x1, y1);
    for (int my = y0; my <= y1; ++my) {
      for (int mx = x0; mx <= x1; ++mx) {
        if (grid->getCost(mx, my) < costmap_2d::LETHAL_OBSTACLE) continue;
        geometry_msgs::Point cell;
        grid->mapToWorld(mx, my, cell.x, cell.y);
        unsigned int wx, wy;
        bool wall = false;
        // Laser and static grids quantize the same wall to adjacent cells.
        const int match = std::ceil(0.075 / walls->getResolution());
        for (int oy = -match; oy <= match && !wall; ++oy) {
          for (int ox = -match; ox <= match && !wall; ++ox) {
            wall = walls->worldToMap(cell.x + ox * walls->getResolution(),
                                     cell.y + oy * walls->getResolution(), wx, wy) &&
                   walls->getCost(wx, wy) >= costmap_2d::LETHAL_OBSTACLE;
          }
        }
        // The cone's low collision base extends beyond its laser-height surface.
        // Static wall cells already describe their ground collision geometry.
        obstacles.push_back({cell.x, cell.y, wall ? 0.0 : 0.060});
      }
    }
    const double cell_pad = 0.5 * grid->getResolution();
    auto clearance = [&](double x, double y, double angle) {
      unsigned int mx, my;
      if (!grid->worldToMap(x, y, mx, my) ||
          grid->getCost(mx, my) >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return -1.0;
      const double c = std::cos(angle), s = std::sin(angle);
      double nearest = 0.15;
      for (const auto& point : obstacles) {
        const double ox = point.x - x, oy = point.y - y;
        if (std::abs(ox) > radius + nearest + cell_pad + point.reserve ||
            std::abs(oy) > radius + nearest + cell_pad + point.reserve) continue;
        const double bx = c * ox + s * oy, by = -s * ox + c * oy;
        const double edge = std::max(std::max(bx - front, rear - bx), std::abs(by) - half_width);
        nearest = std::min(nearest, edge - cell_pad - point.reserve);
        if (nearest < 0) break;
      }
      return nearest;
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

    if (goal_dist < 0.022) {
      if (std::abs(error) < 0.12) {
        reached_ = true;
        return true;
      }
      const double step = std::copysign(std::min(std::abs(error), 0.30), error);
      if (!swept_turn(step)) {
        // TCP alignment can absorb a small heading error at a tight standoff.
        reached_ = std::abs(error) <= 0.30 && clear(p.x, p.y, yaw);
        return reached_;
      }
      cmd.angular.z = std::copysign(std::min(0.68, 2.0 * std::abs(step)), error);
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
        cmd.angular.z = std::copysign(std::min(0.60, 2.0 * std::abs(best_turn)), best_turn);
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
        if (room <= current_room) continue;
        const auto& near = best->pose.position;
        const double score = room - 15 * std::hypot(p.x + tx - near.x, p.y + ty - near.y);
        if (score > best_score) {
          best_score = score;
          best_direction = direction;
        }
      }
      if (!std::isfinite(best_score)) {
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
    const double speed_limit = std::abs(direction) > 1.30 ? 0.06 :
                               std::abs(direction) > 0.8 ? 0.13 : max_speed_;
    const double speed = std::min({speed_limit, 0.135 + 3.0 * target.margin, 1.8 * target.distance()});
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

  costmap_2d::Costmap2DROS* costmap_ = nullptr;
  std::vector<geometry_msgs::PoseStamped> plan_;
  double max_speed_ = 0.28;
  // move_base refreshes the plan during a turn, so keep the direction until
  // the robot translates again or receives a different destination.
  int turn_sign_ = 0;
  double turn_start_x_ = 0, turn_start_y_ = 0;
  double turn_goal_x_ = 0, turn_goal_y_ = 0;
  bool reached_ = false;
};

}  // namespace sim_collab

PLUGINLIB_EXPORT_CLASS(sim_collab::CollabLocalPlanner, nav_core::BaseLocalPlanner)
