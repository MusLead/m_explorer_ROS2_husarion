/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Robert Bosch LLC.
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  Copyright (c) 2021, Carlos Alvarez, Juan Galvis.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Jiri Horner nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/
#ifndef NAV_EXPLORE_H_
#define NAV_EXPLORE_H_

#include <explore/costmap_client.h>
#include <explore/frontier_search.h>
#include <geometry_msgs/msg/pose_stamped.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/point.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <sensor_msgs/msg/range.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>



using namespace std::placeholders;
#ifdef ELOQUENT
#define ACTION_NAME "NavigateToPose"
#elif DASHING
#define ACTION_NAME "NavigateToPose"
#else
#define ACTION_NAME "navigate_to_pose"
#endif
namespace explore
{
/**
 * @class Explore
 * @brief A class adhering to the robot_actions::Action interface that moves the
 * robot base to explore its environment.
 */
class Explore : public rclcpp::Node
{
public:
  Explore();
  ~Explore();

  void start();
  void stop(bool finished_exploring = false);
  void resume();

  using NavigationGoalHandle =
      rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;

private:
  /**
   * @brief  Make a global plan
   */
  void makePlan();

  // /**
  //  * @brief  Publish a frontiers as markers
  //  */
  void visualizeFrontiers(
      const std::vector<frontier_exploration::Frontier>& frontiers);

  bool goalOnBlacklist(const geometry_msgs::msg::Point& goal);

  NavigationGoalHandle::SharedPtr navigation_goal_handle_;
  // void
  // goal_response_callback(std::shared_future<NavigationGoalHandle::SharedPtr>
  // future);
  void reachedGoal(const NavigationGoalHandle::WrappedResult& result,
                   const geometry_msgs::msg::Point& frontier_goal);

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_array_publisher_;
  rclcpp::Logger logger_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  Costmap2DClient costmap_client_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr
      move_base_client_;
  frontier_exploration::FrontierSearch search_;
  rclcpp::TimerBase::SharedPtr exploring_timer_;
  // rclcpp::TimerBase::SharedPtr oneshot_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr resume_subscription_;
  void resumeCallback(const std_msgs::msg::Bool::SharedPtr msg);

  std::vector<geometry_msgs::msg::Point> frontier_blacklist_;
  geometry_msgs::msg::Point prev_goal_;
  double prev_distance_;
  rclcpp::Time last_progress_;
  size_t last_markers_count_;

  geometry_msgs::msg::Pose initial_pose_;
  void returnToInitialPose(void);

  // parameters
  double planner_frequency_;
  double potential_scale_, orientation_scale_, gain_scale_;
  double progress_timeout_;
  bool visualize_;
  bool return_to_init_;
  std::string robot_base_frame_;
  bool resuming_ = false;

// === Nav2 pause/resume for avoidance ======================================
  // Last Nav2 goal we sent (to be resent after avoidance clears)
  nav2_msgs::action::NavigateToPose::Goal last_nav_goal_;
  bool have_last_nav_goal_ = false;
  geometry_msgs::msg::Point last_goal_point_; 

  // Whether we paused Nav2 ourselves due to avoidance
  bool nav_paused_due_to_avoid_ = false;

  // Whether a Nav2 goal is currently active (best-effort flag)
  bool nav_goal_active_ = false;

  // Helper: ensure Nav2 is canceled before teleop
  void ensureNavPausedForTeleop_(const char* reason);

  // Helper: re-send last Nav2 goal if we paused it and area is clear
  void maybeResendNavGoal_();

  // Considered "clear enough" to hand control back to Nav2?
  bool areaClearForNav_() const;

  // Hook: call this wherever you send a new Nav2 goal so we remember it
  void rememberLastGoal_(const nav2_msgs::action::NavigateToPose::Goal &g);

  
  // === Reactive avoidance (range-based) =====================================
  // Subscribers for 4 range sensors
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr fl_sub_, fr_sub_, rl_sub_, rr_sub_;
  // CmdVel publisher
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  // Publisher to pause/stop exploration (we already subscribe to this topic)
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr resume_pub_;
  // Timer to run the avoidance state machine
  rclcpp::TimerBase::SharedPtr avoidance_timer_;

  // Latest readings + flags
  sensor_msgs::msg::Range fl_rng_, fr_rng_, rl_rng_, rr_rng_;
  bool got_fl_ = false, got_fr_ = false, got_rl_ = false, got_rr_ = false;

  // Parameters / constants
  double range_thresh_ = 0.15;      // meters
  double yaw_rate_     = 1.0;       // rad/s (turn speed)
  double fwd_speed_    = 0.15;      // m/s
  double back_speed_   = 0.12;      // m/s

  // Turning bookkeeping
  bool   turning_      = false;
  double turned_angle_ = 0.0;
  rclcpp::Time last_avoid_time_;

  // Callbacks & logic
  void flCb(const sensor_msgs::msg::Range::SharedPtr msg);
  void frCb(const sensor_msgs::msg::Range::SharedPtr msg);
  void rlCb(const sensor_msgs::msg::Range::SharedPtr msg);
  void rrCb(const sensor_msgs::msg::Range::SharedPtr msg);
  void avoidanceTick();

  inline bool isClose(const sensor_msgs::msg::Range &r) const {
    return r.range > 0.0 && r.range < range_thresh_;
  }
  inline bool isFree(const sensor_msgs::msg::Range &r) const {
    return r.range >= range_thresh_;
  }
};
}  // namespace explore

#endif
