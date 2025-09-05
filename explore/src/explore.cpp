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

#include <explore/explore.h>

#include <thread>

inline static bool same_point(const geometry_msgs::msg::Point& one,
                              const geometry_msgs::msg::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < 0.01;
}

namespace explore
{
Explore::Explore()
  : Node("explore_node")
  , logger_(this->get_logger())
  , tf_buffer_(this->get_clock())
  , tf_listener_(tf_buffer_)
  , costmap_client_(*this, &tf_buffer_)
  , prev_distance_(0)
  , last_markers_count_(0)
{
  double timeout;
  double min_frontier_size;
  this->declare_parameter<float>("planner_frequency", 1.0);
  this->declare_parameter<float>("progress_timeout", 30.0);
  this->declare_parameter<bool>("visualize", false);
  this->declare_parameter<float>("potential_scale", 1e-3);
  this->declare_parameter<float>("orientation_scale", 0.0);
  this->declare_parameter<float>("gain_scale", 1.0);
  this->declare_parameter<float>("min_frontier_size", 0.5);
  this->declare_parameter<bool>("return_to_init", false);

  this->get_parameter("planner_frequency", planner_frequency_);
  this->get_parameter("progress_timeout", timeout);
  this->get_parameter("visualize", visualize_);
  this->get_parameter("potential_scale", potential_scale_);
  this->get_parameter("orientation_scale", orientation_scale_);
  this->get_parameter("gain_scale", gain_scale_);
  this->get_parameter("min_frontier_size", min_frontier_size);
  this->get_parameter("return_to_init", return_to_init_);
  this->get_parameter("robot_base_frame", robot_base_frame_);

  progress_timeout_ = timeout;
  move_base_client_ =
      rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
          this, ACTION_NAME);

  search_ = frontier_exploration::FrontierSearch(costmap_client_.getCostmap(),
                                                 potential_scale_, gain_scale_,
                                                 min_frontier_size, logger_);

  if (visualize_) {
    marker_array_publisher_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("explore/"
                                                                     "frontier"
                                                                     "s",
                                                                     10);
  }

  // Subscription to resume or stop exploration
  resume_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "explore/resume", 10,
      std::bind(&Explore::resumeCallback, this, std::placeholders::_1));

  // === Auto-avoidance helper (inside Explore) ===============================
  vel_pub_    = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  resume_pub_ = this->create_publisher<std_msgs::msg::Bool>("explore/resume", 10);

  auto sensor_qos = rclcpp::SensorDataQoS(); // BestEffort, volatile, small depth
  fl_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
      "/range/fl", sensor_qos, std::bind(&Explore::flCb, this, std::placeholders::_1));
  fr_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
      "/range/fr", sensor_qos, std::bind(&Explore::frCb, this, std::placeholders::_1));
  rl_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
      "/range/rl", sensor_qos, std::bind(&Explore::rlCb, this, std::placeholders::_1));
  rr_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
      "/range/rr", sensor_qos, std::bind(&Explore::rrCb, this, std::placeholders::_1));

  RCLCPP_INFO(logger_, "Waiting to connect to move_base nav2 server");
  move_base_client_->wait_for_action_server();
  RCLCPP_INFO(logger_, "Connected to move_base nav2 server");

  if (return_to_init_) {
    RCLCPP_INFO(logger_, "Getting initial pose of the robot");
    geometry_msgs::msg::TransformStamped transformStamped;
    std::string map_frame = costmap_client_.getGlobalFrameID();
    try {
      transformStamped = tf_buffer_.lookupTransform(
          map_frame, robot_base_frame_, tf2::TimePointZero);
      initial_pose_.position.x = transformStamped.transform.translation.x;
      initial_pose_.position.y = transformStamped.transform.translation.y;
      initial_pose_.orientation = transformStamped.transform.rotation;
    } catch (tf2::TransformException& ex) {
      RCLCPP_ERROR(logger_, "Couldn't find transform from %s to %s: %s",
                   map_frame.c_str(), robot_base_frame_.c_str(), ex.what());
      return_to_init_ = false;
    }
  }

  exploring_timer_ = this->create_wall_timer(
      std::chrono::milliseconds((uint16_t)(1000.0 / planner_frequency_)),
      [this]() { makePlan(); });

  last_avoid_time_ = this->now();
  // avoidance_timer_ = this->create_wall_timer(
  //     std::chrono::milliseconds(100),
  //     std::bind(&Explore::avoidanceTick, this));
  
  // Start exploration right away
  makePlan();
}

Explore::~Explore()
{
  stop();
}

void Explore::resumeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) {
    resume();
  } else {
    stop();
  }
}

void Explore::visualizeFrontiers(
    const std::vector<frontier_exploration::Frontier>& frontiers)
{
  std_msgs::msg::ColorRGBA blue;
  blue.r = 0;
  blue.g = 0;
  blue.b = 1.0;
  blue.a = 1.0;
  std_msgs::msg::ColorRGBA red;
  red.r = 1.0;
  red.g = 0;
  red.b = 0;
  red.a = 1.0;
  std_msgs::msg::ColorRGBA green;
  green.r = 0;
  green.g = 1.0;
  green.b = 0;
  green.a = 1.0;

  RCLCPP_DEBUG(logger_, "visualising %lu frontiers", frontiers.size());
  visualization_msgs::msg::MarkerArray markers_msg;
  std::vector<visualization_msgs::msg::Marker>& markers = markers_msg.markers;
  visualization_msgs::msg::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = this->now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  // lives forever
#ifdef ELOQUENT
  m.lifetime = rclcpp::Duration(0);  // deprecated in galactic warning
#elif DASHING
  m.lifetime = rclcpp::Duration(0);  // deprecated in galactic warning
#else
  m.lifetime = rclcpp::Duration::from_seconds(0);  // foxy onwards
#endif
  // m.lifetime = rclcpp::Duration::from_nanoseconds(0); // suggested in
  // galactic
  m.frame_locked = true;

  // weighted frontiers are always sorted
  double min_cost = frontiers.empty() ? 0. : frontiers.front().cost;

  m.action = visualization_msgs::msg::Marker::ADD;
  size_t id = 0;
  for (auto& frontier : frontiers) {
    m.type = visualization_msgs::msg::Marker::POINTS;
    m.id = int(id);
    // m.pose.position = {}; // compile warning
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.points = frontier.points;
    if (goalOnBlacklist(frontier.centroid)) {
      m.color = red;
    } else {
      m.color = blue;
    }
    markers.push_back(m);
    ++id;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.id = int(id);
    m.pose.position = frontier.initial;
    // scale frontier according to its cost (costier frontiers will be smaller)
    double scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green;
    markers.push_back(m);
    ++id;
  }
  size_t current_markers_count = markers.size();

  // delete previous markers, which are now unused
  m.action = visualization_msgs::msg::Marker::DELETE;
  for (; id < last_markers_count_; ++id) {
    m.id = int(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_->publish(markers_msg);
}

void Explore::rememberLastGoal_(const nav2_msgs::action::NavigateToPose::Goal &g) {
  last_nav_goal_ = g;
  have_last_nav_goal_ = true;
  RCLCPP_INFO(get_logger(), "[NAV] Remembered last goal (%.2f, %.2f, yaw from quat).",
              g.pose.pose.position.x, g.pose.pose.position.y);
}

void Explore::makePlan()
{
  // find frontiers
  auto pose = costmap_client_.getRobotPose();
  // get frontiers sorted according to cost
  auto frontiers = search_.searchFrom(pose.position);
  RCLCPP_DEBUG(logger_, "found %lu frontiers", frontiers.size());
  for (size_t i = 0; i < frontiers.size(); ++i) {
    RCLCPP_DEBUG(logger_, "frontier %zd cost: %f", i, frontiers[i].cost);
  }

  if (frontiers.empty()) {
    RCLCPP_WARN(logger_, "No frontiers found, stopping.");
    // A function where the map is being saved!
    // Systembefehl zum Speichern der Karte
    std::string save_cmd = "ros2 run nav2_map_server map_saver_cli -f ~/Documents/map";
    int ret = system(save_cmd.c_str());

    if (ret == 0) {
        RCLCPP_INFO(this->get_logger(), "Map saved successfully.");
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to save map.");
    }

    stop(true);
    return;
  }

  // publish frontiers as visualization markers
  if (visualize_) {
    visualizeFrontiers(frontiers);
  }

  // find non blacklisted frontier
  auto frontier =
      std::find_if_not(frontiers.begin(), frontiers.end(),
                       [this](const frontier_exploration::Frontier& f) {
                         return goalOnBlacklist(f.centroid);
                       });
  if (frontier == frontiers.end()) {
    RCLCPP_WARN(logger_, "All frontiers traversed/tried out, stopping.");
    stop(true);
    return;
  }
  geometry_msgs::msg::Point target_position = frontier->centroid;

  // time out if we are not making any progress
  bool same_goal = same_point(prev_goal_, target_position);

  prev_goal_ = target_position;
  if (!same_goal || prev_distance_ > frontier->min_distance) {
    // we have different goal or we made some progress
    last_progress_ = this->now();
    prev_distance_ = frontier->min_distance;
  }
  // black list if we've made no progress for a long time
  if ((this->now() - last_progress_ >
      tf2::durationFromSec(progress_timeout_)) && !resuming_) {
    // frontier_blacklist_.push_back(target_position);
    // RCLCPP_DEBUG(logger_, "Adding current goal to black list");
    makePlan();
    return;
  }

  // ensure only first call of makePlan was set resuming to true
  if (resuming_) {
    resuming_ = false;
  }

  // we don't need to do anything if we still pursuing the same goal
  if (same_goal) {
    return;
  }

  RCLCPP_DEBUG(logger_, "Sending goal to move base nav2");

  // send goal to move_base if we have something new to pursue
  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = target_position;
  goal.pose.pose.orientation.w = 1.;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  last_goal_point_ = goal.pose.pose.position;  // remember for result callback
  rememberLastGoal_(goal);   // <-- add this line

  auto send_goal_options =
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  // send_goal_options.goal_response_callback =
  // std::bind(&Explore::goal_response_callback, this, _1);
  // send_goal_options.feedback_callback =
  //   std::bind(&Explore::feedback_callback, this, _1, _2);
  send_goal_options.result_callback =
      [this,
       target_position](const NavigationGoalHandle::WrappedResult& result) {
        reachedGoal(result, target_position);
      };
  move_base_client_->async_send_goal(goal, send_goal_options);
}

void Explore::returnToInitialPose()
{
  RCLCPP_INFO(logger_, "Returning to initial pose.");
  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = initial_pose_.position;
  goal.pose.pose.orientation = initial_pose_.orientation;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  auto send_goal_options =
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  move_base_client_->async_send_goal(goal, send_goal_options);
}

bool Explore::goalOnBlacklist(const geometry_msgs::msg::Point& goal)
{
  constexpr static size_t tolerace = 5;
  nav2_costmap_2d::Costmap2D* costmap2d = costmap_client_.getCostmap();

  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& frontier_goal : frontier_blacklist_) {
    double x_diff = fabs(goal.x - frontier_goal.x);
    double y_diff = fabs(goal.y - frontier_goal.y);

    if (x_diff < tolerace * costmap2d->getResolution() &&
        y_diff < tolerace * costmap2d->getResolution())
      return true;
  }
  return false;
}

void Explore::reachedGoal(const NavigationGoalHandle::WrappedResult& result,
                          const geometry_msgs::msg::Point& frontier_goal)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_DEBUG(logger_, "Goal was successful");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_DEBUG(logger_, "Goal was aborted");
      
      (void) frontier_goal;
      // avoidanceTick();
      break;

      // frontier_blacklist_.push_back(frontier_goal);
      // RCLCPP_DEBUG(logger_, "Adding current goal to black list");
      // If it was aborted probably because we've found another frontier goal,
      // so just return and don't make plan again
      // return;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_DEBUG(logger_, "Goal was canceled");
      
      // avoidanceTick();
      break;
      
      // // [OLD] If goal canceled might be because exploration stopped from topic. Don't make new plan.
      //return; 
    default:
      RCLCPP_WARN(logger_, "Unknown result code from move base nav2");
      break;
  }
  // find new goal immediately regardless of planning frequency.
  // execute via timer to prevent dead lock in move_base_client (this is
  // callback for sendGoal, which is called in makePlan). the timer must live
  // until callback is executed.
  // oneshot_ = relative_nh_.createTimer(
  //     ros::Duration(0, 0), [this](const ros::TimerEvent&) { makePlan(); },
  //     true);

  // Because of the 1-thread-executor nature of ros2 I think timer is not
  // needed.
  makePlan();
}

void Explore::start()
{
  RCLCPP_INFO(logger_, "Exploration started.");
}

void Explore::stop(bool finished_exploring)
{
  RCLCPP_INFO(logger_, "Exploration stopped.");
  move_base_client_->async_cancel_all_goals();
  exploring_timer_->cancel();

  if (return_to_init_ && finished_exploring) {
    returnToInitialPose();
  }
}

void Explore::resume()
{
  resuming_ = true;
  RCLCPP_INFO(logger_, "Exploration resuming.");
  // Reactivate the timer
  exploring_timer_->reset();
  // Resume immediately
  makePlan();
}

void Explore::ensureNavPausedForTeleop_(const char* reason)
{
  if (!nav_paused_due_to_avoid_) {
    if (move_base_client_ && move_base_client_->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "[AVOID] Pausing Nav2 (reason: %s) before publishing /cmd_vel.", reason);
      move_base_client_->async_cancel_all_goals();
      nav_paused_due_to_avoid_ = true;
      nav_goal_active_ = false;

      // Also tell explorer to pause
      std_msgs::msg::Bool b; b.data = false;
      resume_pub_->publish(b);
    } else {
      RCLCPP_WARN(get_logger(), "[AVOID] Wanted to pause Nav2 but action server not ready.");
    }
  }
}

bool Explore::areaClearForNav_() const
{
  // "Clear" means no sensor is below threshold (i.e., not too close anywhere).
  return !(isClose(fl_rng_) || isClose(fr_rng_) || isClose(rl_rng_) || isClose(rr_rng_));
}

void Explore::maybeResendNavGoal_()
{
  if (nav_paused_due_to_avoid_ && have_last_nav_goal_ && areaClearForNav_()) {
    if (move_base_client_ && move_base_client_->action_server_is_ready()) {
      RCLCPP_INFO(get_logger(), "[AVOID] Area clear again. Re-sending previous Nav2 goal.");
      auto send_opts = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
      send_opts.result_callback = [this](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult &res) {
        this->reachedGoal(res, this->last_goal_point_);
      };
      move_base_client_->async_send_goal(last_nav_goal_, send_opts);
      nav_goal_active_ = true;

      // Allow exploration again
      std_msgs::msg::Bool b; b.data = true;
      resume_pub_->publish(b);

      nav_paused_due_to_avoid_ = false;
    } else {
      RCLCPP_WARN(get_logger(), "[AVOID] Tried to resend goal, but Nav2 action server not ready.");
    }
  }
}

// === Auto-avoidance helper node ============================================
// Listens to 4 range sensors and applies a simple reactive obstacle avoidance.
// Cancels Nav2 goals and pauses exploration when boxed in.
//
// Topics in:  /range/fl, /range/fr, /range/rl, /range/rr   (sensor_msgs/Range)
// Topic out:  /cmd_vel                                     (geometry_msgs/Twist)
// Control:    publish std_msgs/Bool on "explore/resume" (false to pause)

void Explore::flCb(const sensor_msgs::msg::Range::SharedPtr msg) { fl_rng_ = *msg; got_fl_ = true; }
void Explore::frCb(const sensor_msgs::msg::Range::SharedPtr msg) { fr_rng_ = *msg; got_fr_ = true; }
void Explore::rlCb(const sensor_msgs::msg::Range::SharedPtr msg) { rl_rng_ = *msg; got_rl_ = true; }
void Explore::rrCb(const sensor_msgs::msg::Range::SharedPtr msg) { rr_rng_ = *msg; got_rr_ = true; }

void Explore::avoidanceTick()
{
  // Need all 4 sensors
  if (!(got_fl_ && got_fr_ && got_rl_ && got_rr_)) {
    RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000,
      "[AVOID] Waiting sensors: fl=%d fr=%d rl=%d rr=%d", got_fl_, got_fr_, got_rl_, got_rr_);
    return;
  }

  const bool front_blocked = isClose(fl_rng_) || isClose(fr_rng_);
  const bool rear_blocked  = isClose(rl_rng_) || isClose(rr_rng_);
  const bool left_blocked  = isClose(fl_rng_) || isClose(rl_rng_);
  const bool right_blocked = isClose(fr_rng_) || isClose(rr_rng_);
  const bool all_blocked   = isClose(fl_rng_) && isClose(fr_rng_) && isClose(rl_rng_) && isClose(rr_rng_);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
    "[AVOID] Ranges m: fl=%.2f fr=%.2f rl=%.2f rr=%.2f | T=%.2f",
    fl_rng_.range, fr_rng_.range, rl_rng_.range, rr_rng_.range, range_thresh_);
  RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
    "[AVOID] blocked? front=%d rear=%d left=%d right=%d all=%d turning=%d angle=%.1f deg paused=%d",
    front_blocked, rear_blocked, left_blocked, right_blocked, all_blocked, turning_,
    turned_angle_ * 180.0 / M_PI, nav_paused_due_to_avoid_);

  geometry_msgs::msg::Twist cmd;

  // (0) If we previously paused Nav2, try to resume it when clear
  maybeResendNavGoal_();

  // (1) Fully boxed in -> stop, cancel Nav2, pause exploration
  if (all_blocked) {
    ensureNavPausedForTeleop_("boxed_in");
    cmd.linear.x = 0.0; cmd.angular.z = 0.0;
    vel_pub_->publish(cmd);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1500, "[AVOID] Boxed in. Stopping and pausing exploration.");
    turning_ = false; turned_angle_ = 0.0;
    return;
  }

  // Integrate rotation
  const rclcpp::Time now_t = this->now();
  double dt = (now_t - last_avoid_time_).seconds();
  if (dt < 0.0) dt = 0.0;
  last_avoid_time_ = now_t;

  // (2) Rotation search if front AND rear blocked, or if we're already turning
  if ((front_blocked && rear_blocked) || turning_) {
    ensureNavPausedForTeleop_("rotation_search");
    turning_ = true;
    const double yaw = yaw_rate_; // rad/s
    cmd.angular.z = (left_blocked && !right_blocked) ? -yaw : yaw; // turn away from more blocked side
    cmd.linear.x  = 0.0;
    turned_angle_ += std::abs(cmd.angular.z) * dt;
    vel_pub_->publish(cmd);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[AVOID] Rotating in place: wz=%.2f rad/s (accum=%.0f deg).", cmd.angular.z, turned_angle_*180.0/M_PI);

    // Full 360° with no exit -> stop exploration
    if (turned_angle_ >= 2.0 * M_PI) {
      cmd.angular.z = 0.0; vel_pub_->publish(cmd);
      RCLCPP_WARN(get_logger(), "[AVOID] 360° search failed. Cancel Nav2 & pause exploration.");
      ensureNavPausedForTeleop_("360_no_exit");
    }
    return;
  }

  // (3) Both sides blocked -> back up if rear free, else rotate in place
  if (left_blocked && right_blocked) {
    if (!rear_blocked) {
      ensureNavPausedForTeleop_("side_blocked_back_up");
      cmd.linear.x = -back_speed_; cmd.angular.z = 0.0; vel_pub_->publish(cmd);
      RCLCPP_INFO(get_logger(), "[AVOID] Sides blocked -> backing up (%.2f m/s).", -back_speed_);
    } else {
      ensureNavPausedForTeleop_("side_blocked_rotate");
      cmd.linear.x = 0.0; cmd.angular.z = yaw_rate_; turning_ = true; vel_pub_->publish(cmd);
      RCLCPP_INFO(get_logger(), "[AVOID] Sides+rear blocked -> rotating.");
    }
    return;
  }

  // (4) One front sensor blocked -> pure angular turn away (no linear)
  if (isClose(fr_rng_) && !isClose(fl_rng_)) {
    ensureNavPausedForTeleop_("fr_blocked_turn_left");
    cmd.angular.z = +yaw_rate_; cmd.linear.x = 0.0; turning_ = true; vel_pub_->publish(cmd);
    RCLCPP_INFO(get_logger(), "[AVOID] FR blocked -> turning LEFT (wz=%.2f).", cmd.angular.z);
    return;
  }
  if (isClose(fl_rng_) && !isClose(fr_rng_)) {
    ensureNavPausedForTeleop_("fl_blocked_turn_right");
    cmd.angular.z = -yaw_rate_; cmd.linear.x = 0.0; turning_ = true; vel_pub_->publish(cmd);
    RCLCPP_INFO(get_logger(), "[AVOID] FL blocked -> turning RIGHT (wz=%.2f).", cmd.angular.z);
    return;
  }

  // (5) Move forward only if front is free
  if (!front_blocked && (isFree(fl_rng_) || isFree(fr_rng_))) {
    ensureNavPausedForTeleop_("forward_through_gap");
    cmd.linear.x =  fwd_speed_; cmd.angular.z = 0.0; vel_pub_->publish(cmd);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "[AVOID] Forward (%.2f m/s).", fwd_speed_);
    return;
  }

  // (6) Move backward only if rear is free
  if (!rear_blocked && (isFree(rl_rng_) || isFree(rr_rng_))) {
    ensureNavPausedForTeleop_("backward_through_gap");
    cmd.linear.x = -back_speed_; cmd.angular.z = 0.0; vel_pub_->publish(cmd);
    RCLCPP_INFO(get_logger(), "[AVOID] Backward (%.2f m/s).", -back_speed_);
    return;
  }

  // (7) Otherwise stop (and if clear, maybe hand back to Nav2)
  cmd.linear.x = 0.0; cmd.angular.z = 0.0; vel_pub_->publish(cmd);
  RCLCPP_DEBUG(get_logger(), "[AVOID] No safe motion -> stop.");

  // Try to resume Nav2 if we can
  maybeResendNavGoal_();
}

}  // namespace explore

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // ROS1 code
  /*
  if (ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME,
                                     ros::console::levels::Debug)) {
    ros::console::notifyLoggerLevelsChanged();
  } */
  rclcpp::spin(
      std::make_shared<explore::Explore>());  // std::move(std::make_unique)?
  rclcpp::shutdown();
  return 0;
}
