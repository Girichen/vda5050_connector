/*
 * Copyright 2022 Technical University of Munich, Chair of Materials Handling,
 * Material Flow, Logistics – All Rights Reserved
 *
 * You may use, distribute and modify this code under the terms of the 3-clause
 * BSD license. You should have received a copy of that license with this file.
 * If not, please write to {kontakt.fml@ed.tum.de}.
 */

#ifndef VDA5050_CONNECTOR_H
#define VDA5050_CONNECTOR_H

#include <ros/ros.h>
#include <std_msgs/UInt32.h>
#include <chrono>
#include <iostream>
#include <string>
#include <vector>
#include "models/models.h"
#include "sensor_msgs/BatteryState.h"
#include "std_msgs/Bool.h"
#include "std_msgs/Float64.h"
#include "std_msgs/Int32.h"
#include "std_msgs/String.h"
#include "vda5050_msgs/AGVPosition.h"
#include "vda5050_msgs/Action.h"
#include "vda5050_msgs/ActionState.h"
#include "vda5050_msgs/Connection.h"
#include "vda5050_msgs/Edge.h"
#include "vda5050_msgs/EdgeState.h"
#include "vda5050_msgs/Errors.h"
#include "vda5050_msgs/Information.h"
#include "vda5050_msgs/InstantAction.h"
#include "vda5050_msgs/InteractionZoneStates.h"
#include "vda5050_msgs/Loads.h"
#include "vda5050_msgs/Node.h"
#include "vda5050_msgs/NodeState.h"
#include "vda5050_msgs/Order.h"
#include "vda5050_msgs/State.h"
#include "vda5050_msgs/Visualization.h"
#include "vda5050node.h"

/**
 * Struct used to store information about when an error has occurred.
 */
struct ErrorStamped {
  vda5050_msgs::Error error;
  std::chrono::system_clock::time_point timestamp;
};

/**
 * Node for processing VDA 5050 orders, instant actions, state, visualization,
 * and connection messages compatible with opentcs-commadapter-vda5050 (v2.0).
 */
class VDA5050Connector : public VDA5050Node {
 private:
  Order order; /**< Current order being executed. */

  State state; /**< State of the vehicle. */

  ros::Publisher orderPublisher;      /**< Order message publisher. */
  ros::Publisher iaPublisher;         /**< InstantAction message publisher. */
  ros::Publisher statePublisher;      /**< Publisher for state messages to the fleet controller. */
  ros::Publisher visPublisher;        /**< Publisher for visualization messages to the fleet controller. */
  ros::Publisher connectionPublisher; /**< Publisher for connection messages. */

  ros::Timer stateTimer; /**< Timer used to publish state messages regularly. */
  ros::Timer visTimer;   /**< Timer used to publish visualization messages regularly. */
  ros::Timer connTimer;  /**< Timer used to publish connection state messages regularly. */

  int stateHeaderId{0}; /**< Header Id used for state messages. */
  int visHeaderId{0};   /**< Header Id used for visualization messages. */
  int connHeaderId{0};  /**< Header Id used for connection state messages. */

  std::vector<std::shared_ptr<ros::Subscriber>>
      subscribers; /**< List of subscribers used by the connector to build the robot state. */

  bool newPublishTrigger{
      false}; /**< Trigger used to publish state messages on significant updates. */

  std::vector<ErrorStamped> internal_errors_stamped; /**< Internal errors with expiration timestamps. */

  // Order tracking & protocol configuration.
  bool auto_update_nodes_edges_{true};
  bool auto_request_new_base_{true};
  int new_base_request_threshold_{1};
  double default_allowed_deviation_xy_{0.5};
  double default_allowed_deviation_theta_{M_PI};
  bool check_map_id_{true};
  bool require_position_initialized_{false};
  double internal_error_ttl_sec_{10.0};

  // Runtime tracking flags.
  bool external_order_state_received_for_order_{false};
  bool external_new_base_request_received_{false};
  bool external_distance_received_{false};
  bool has_last_pose_{false};
  double last_pose_x_{0.0};
  double last_pose_y_{0.0};

  // In-flight instant action tracking.
  std::string active_cancel_action_id_;
  std::string pending_pause_action_id_;
  std::string pending_resume_action_id_;

  /**
   * Removes order-rejection errors (validationError, noRouteError, orderError, orderUpdateError)
   * from both internal error tracking and the published state.
   */
  void ClearOrderRejectionErrors();

  /**
   * Cancels the currently active order locally by clearing order/nodeStates/edgeStates and
   * failing all pending non-terminal order actions.
   */
  void CancelCurrentOrder(const std::string& exclude_action_id, const std::string& reason);

 public:
  /**
   * Constructor for VDA5050Connector objects. Links all ROS topics and timers.
   */
  VDA5050Connector();

  /**
   * Links all external publishing topics.
   */
  void LinkPublishTopics(ros::NodeHandle* nh);

  /**
   * Links all external subscribing topics.
   */
  void LinkSubscriptionTopics(ros::NodeHandle* nh);

  /**
   * Accepts a new order by updating state and order models and resetting tracking flags.
   */
  void AcceptNewOrder(const Order& new_order);

  /**
   * Updates the existing order (state first, then order model).
   */
  void UpdateExistingOrder(const Order& order_update);

  /**
   * Monitors order execution progress, completes pending cancelOrder when stopped,
   * auto-advances nodeStates/edgeStates when external order_state is not provided,
   * and updates newBaseRequest automatically.
   */
  void MonitorOrder();

  /**
   * Adds or refreshes an internal error and triggers an immediate state publish.
   */
  void AddInternalError(const vda5050_msgs::Error& error);

  /**
   * Removes all expired internal errors from the state message.
   */
  void ClearExpiredInternalErrors();

  /**
   * Sets the header timestamp and publishes the state message.
   */
  void PublishState();

  /**
   * Sets the header timestamp and publishes the visualization message.
   */
  void PublishVisualization();

  /**
   * Sets the header timestamp and publishes the connection state message.
   */
  void PublishConnection(const bool connected);

  /**
   * Publishes a state message immediately if newPublishTrigger is set.
   */
  void PublishStateOnTrigger();

  // -------- Order & InstantAction callbacks --------

  void OrderCallback(const vda5050_msgs::Order::ConstPtr& msg);

  void OrderStateCallback(const vda5050_msgs::State::ConstPtr& msg);

  void OrderCancelRequestCallback(const std_msgs::String::ConstPtr& msg);

  void InstantActionCallback(const vda5050_msgs::InstantAction::ConstPtr& msg);

  // -------- State callbacks --------

  void ZoneSetIdCallback(const std_msgs::String::ConstPtr& msg);

  void LastNodeIdCallback(const std_msgs::String::ConstPtr& msg);

  void LastNodeSequenceIdCallback(const std_msgs::UInt32::ConstPtr& msg);

  void AGVPositionInitializedCallback(const std_msgs::Bool::ConstPtr& msg);

  void AGVPositionMapIdCallback(const std_msgs::String::ConstPtr& msg);

  void AGVPositionCallback(const geometry_msgs::Pose& msg);

  void LocScoreCallback(const std_msgs::Float64::ConstPtr& msg);

  void AGVVelocityCallback(const geometry_msgs::Twist& msg);

  void LoadsCallback(const vda5050_msgs::Loads::ConstPtr& msg);

  void PausedCallback(const std_msgs::Bool::ConstPtr& msg);

  void NewBaseRequestCallback(const std_msgs::Bool::ConstPtr& msg);

  void DistanceSinceLastNodeCallback(const std_msgs::Float64::ConstPtr& msg);

  void BatteryStateCallback(const sensor_msgs::BatteryState::ConstPtr& msg);

  void OperatingModeCallback(const std_msgs::String::ConstPtr& msg);

  void ErrorsCallback(const vda5050_msgs::Errors::ConstPtr& msg);

  void InformationCallback(const vda5050_msgs::Information::ConstPtr& msg);

  void SafetyStateCallback(const vda5050_msgs::SafetyState::ConstPtr& msg);

  void InteractionZoneCallback(const vda5050_msgs::InteractionZoneStates::ConstPtr& msg);

  void ActionStateCallback(const vda5050_msgs::ActionState::ConstPtr& msg);
};

#endif
