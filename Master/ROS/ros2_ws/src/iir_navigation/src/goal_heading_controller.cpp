#include <cmath>
#include <mutex>

#include "angles/angles.h"
#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace iir_goal_heading_controller
{

class GoalHeadingController
  : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  using Base = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    geometry_msgs::msg::PoseStamped goal;
    geometry_msgs::msg::Pose pose_tolerance;
    geometry_msgs::msg::Twist velocity_tolerance;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (global_plan_.poses.empty()) {
        throw nav2_core::PlannerException("Received plan with zero length");
      }
      if (!goal_checker->getTolerances(pose_tolerance, velocity_tolerance)) {
        throw nav2_core::PlannerException("Unable to retrieve goal tolerances");
      }
      goal = global_plan_.poses.back();
      goal.header.frame_id = global_plan_.header.frame_id;
      goal.header.stamp = pose.header.stamp;
      geometry_msgs::msg::PoseStamped transformed_goal;
      if (!transformPose(pose.header.frame_id, goal, transformed_goal)) {
        throw nav2_core::PlannerException("Unable to transform goal pose");
      }

      const double distance = std::hypot(
        transformed_goal.pose.position.x - pose.pose.position.x,
        transformed_goal.pose.position.y - pose.pose.position.y);
      if (distance <= pose_tolerance.position.x) {
        const double angle = angles::shortest_angular_distance(
          tf2::getYaw(pose.pose.orientation), tf2::getYaw(transformed_goal.pose.orientation));
        geometry_msgs::msg::TwistStamped command;
        command.header = pose.header;
        if (std::abs(angle) < std::abs(tf2::getYaw(pose_tolerance.orientation))) {
          return command;
        }

        std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
          *costmap_->getMutex());
        rotateToHeading(command.twist.linear.x, command.twist.angular.z, angle, velocity);
        if (use_collision_detection_ && isCollisionImminent(
            pose, command.twist.linear.x, command.twist.angular.z, distance))
        {
          throw nav2_core::PlannerException("Goal heading rotation detected collision ahead");
        }
        return command;
      }
    }
    return Base::computeVelocityCommands(pose, velocity, goal_checker);
  }
};

}  // namespace iir_goal_heading_controller

PLUGINLIB_EXPORT_CLASS(iir_goal_heading_controller::GoalHeadingController, nav2_core::Controller)
