/*
 * Copyright 2022 Technical University of Munich, Chair of Materials Handling,
 * Material Flow, Logistics – All Rights Reserved
 *
 * You may use, distribute and modify this code under the terms of the 3-clause
 * BSD license. You should have received a copy of that license with this file.
 * If not, please write to {kontakt.fml@ed.tum.de}.
 */

#include "vda5050_connector/vda5050_connector.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <functional>

using namespace connector_utils;

namespace {

constexpr char VERSION_PARAM[] = "/header/version";
constexpr char MANUFACTURER_PARAM[] = "/header/manufacturer";
constexpr char SN_PARAM[] = "/header/serial_number";

volatile sig_atomic_t g_shutdown_requested = 0;

void ShutdownSignalHandler(int /*sig*/) { g_shutdown_requested = 1; }

bool IsOrderRejectionErrorType(const std::string& error_type) {
  return error_type == "validationError" || error_type == "noRouteError" ||
         error_type == "orderError" || error_type == "orderUpdateError";
}

bool ParseStrictDouble(const std::string& raw, double* out) {
  if (raw.empty() || out == nullptr) {
    return false;
  }
  char* end = nullptr;
  errno = 0;
  double val = std::strtod(raw.c_str(), &end);
  if (errno != 0 || end != raw.c_str() + raw.size() || !std::isfinite(val)) {
    return false;
  }
  *out = val;
  return true;
}

bool FindActionParam(const vda5050_msgs::Action& action, const std::string& key, std::string* out) {
  for (size_t i = 0; i < action.actionParameters.size(); ++i) {
    if (action.actionParameters[i].key == key) {
      if (out != nullptr) {
        *out = action.actionParameters[i].value;
      }
      return true;
    }
  }
  return false;
}

}  // namespace

/*-------------------------------------VDA5050Connector--------------------------------------------*/

VDA5050Connector::VDA5050Connector() : order(Order()), state(State()) {
  // Link publish and subscription ROS topics.
  LinkPublishTopics(&(this->nh));
  LinkSubscriptionTopics(&(this->nh));

  // Read header version.
  if (ros::param::has(VERSION_PARAM)) {
    std::string version;
    ros::param::get(VERSION_PARAM, version);
    state.SetVersion(version);
  } else {
    ROS_ERROR("%s not found in the configuration!", VERSION_PARAM);
  }

  // Read header manufacturer.
  if (ros::param::has(MANUFACTURER_PARAM)) {
    std::string manufacturer;
    ros::param::get(MANUFACTURER_PARAM, manufacturer);
    state.SetManufacturer(manufacturer);
  } else {
    ROS_ERROR("%s not found in the configuration!", MANUFACTURER_PARAM);
  }

  // Read header serialNumber.
  if (ros::param::has(SN_PARAM)) {
    std::string sn;
    ros::param::get(SN_PARAM, sn);
    state.SetSerialNumber(sn);
  } else {
    ROS_ERROR("%s not found in the configuration!", SN_PARAM);
  }

  ros::NodeHandle private_nh("~");
  double stateMsgPeriod, visMsgPeriod, connMsgPeriod;
  private_nh.param<double>("publish_periods/state_msg", stateMsgPeriod, 0.8);
  private_nh.param<double>("publish_periods/visualization_msg", visMsgPeriod, 0.3);
  private_nh.param<double>("publish_periods/conn_msg", connMsgPeriod, 15.0);

  private_nh.param<bool>("order_tracking/auto_update_nodes_edges", auto_update_nodes_edges_, true);
  private_nh.param<bool>("order_tracking/auto_request_new_base", auto_request_new_base_, true);
  private_nh.param<int>(
      "order_tracking/new_base_request_threshold", new_base_request_threshold_, 1);
  private_nh.param<double>(
      "order_tracking/default_allowed_deviation_xy", default_allowed_deviation_xy_, 0.5);
  private_nh.param<double>(
      "order_tracking/default_allowed_deviation_theta", default_allowed_deviation_theta_, M_PI);
  private_nh.param<bool>("order_tracking/check_map_id", check_map_id_, true);
  private_nh.param<bool>(
      "order_tracking/require_position_initialized", require_position_initialized_, false);
  private_nh.param<double>("internal_error_ttl_sec", internal_error_ttl_sec_, 10.0);

  std::string default_operating_mode;
  if (private_nh.getParam("default_operating_mode", default_operating_mode)) {
    if (!state.SetOperatingMode(default_operating_mode)) {
      ROS_WARN("Invalid default_operating_mode '%s'; keeping MANUAL.",
          default_operating_mode.c_str());
    }
  }

  stateTimer = nh.createTimer(
      ros::Duration(stateMsgPeriod), std::bind(&VDA5050Connector::PublishState, this));
  visTimer = nh.createTimer(
      ros::Duration(visMsgPeriod), std::bind(&VDA5050Connector::PublishVisualization, this));
  connTimer = nh.createTimer(
      ros::Duration(connMsgPeriod), std::bind(&VDA5050Connector::PublishConnection, this, true));

  // Immediately announce ONLINE so master control (e.g. openTCS) accepts state/visualization.
  PublishConnection(true);
  newPublishTrigger = true;
}

void VDA5050Connector::LinkPublishTopics(ros::NodeHandle* nh) {
  std::map<std::string, std::string> topicList =
      GetTopicList(ros::this_node::getName() + "/publish_topics");

  for (const auto& elem : topicList) {
    if (CheckParamIncludes(elem.first, "order")) {
      orderPublisher = nh->advertise<vda5050_msgs::Order>(elem.second, 100);
    } else if (CheckParamIncludes(elem.first, "instant_action")) {
      iaPublisher = nh->advertise<vda5050_msgs::InstantAction>(elem.second, 100);
    } else if (CheckParamIncludes(elem.first, "state")) {
      statePublisher = nh->advertise<vda5050_msgs::State>(elem.second, 100);
    } else if (CheckParamIncludes(elem.first, "visualization")) {
      visPublisher = nh->advertise<vda5050_msgs::Visualization>(elem.second, 100);
    } else if (CheckParamIncludes(elem.first, "connection")) {
      connectionPublisher = nh->advertise<vda5050_msgs::Connection>(elem.second, 100);
    }
  }
}

void VDA5050Connector::LinkSubscriptionTopics(ros::NodeHandle* nh) {
  std::map<std::string, std::string> topic_list =
      GetTopicList(ros::this_node::getName() + "/subscribe_topics");
  for (const auto& elem : topic_list) {
    if (CheckParamIncludes(elem.first, "order_from_mc")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::OrderCallback, this)));
    } else if (CheckParamIncludes(elem.first, "ia_from_mc")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::InstantActionCallback, this)));
    } else if (CheckParamIncludes(elem.first, "order_state")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::OrderStateCallback, this)));
    } else if (CheckParamIncludes(elem.first, "order_cancel_request")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::OrderCancelRequestCallback, this)));
    } else if (CheckParamIncludes(elem.first, "zone_set_id")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::ZoneSetIdCallback, this)));
    } else if (CheckParamIncludes(elem.first, "last_node_id")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::LastNodeIdCallback, this)));
    } else if (CheckParamIncludes(elem.first, "last_node_sequence_id")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::LastNodeSequenceIdCallback, this)));
    } else if (CheckParamIncludes(elem.first, "pose")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::AGVPositionCallback, this)));
    } else if (CheckParamIncludes(elem.first, "localization_score")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::LocScoreCallback, this)));
    } else if (CheckParamIncludes(elem.first, "map_id")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::AGVPositionMapIdCallback, this)));
    } else if (CheckParamIncludes(elem.first, "position_initialized")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(nh->subscribe(
          elem.second, 100, &VDA5050Connector::AGVPositionInitializedCallback, this)));
    } else if (CheckParamIncludes(elem.first, "velocity")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::AGVVelocityCallback, this)));
    } else if (CheckParamIncludes(elem.first, "loads")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::LoadsCallback, this)));
    } else if (CheckParamIncludes(elem.first, "paused")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::PausedCallback, this)));
    } else if (CheckParamIncludes(elem.first, "new_base_request")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::NewBaseRequestCallback, this)));
    } else if (CheckParamIncludes(elem.first, "distance_since_last_node")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::DistanceSinceLastNodeCallback, this)));
    } else if (CheckParamIncludes(elem.first, "battery_state")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::BatteryStateCallback, this)));
    } else if (CheckParamIncludes(elem.first, "operating_mode")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::OperatingModeCallback, this)));
    } else if (CheckParamIncludes(elem.first, "errors")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::ErrorsCallback, this)));
    } else if (CheckParamIncludes(elem.first, "information")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::InformationCallback, this)));
    } else if (CheckParamIncludes(elem.first, "safety_state")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::SafetyStateCallback, this)));
    } else if (CheckParamIncludes(elem.first, "interaction_zones")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::InteractionZoneCallback, this)));
    } else if (CheckParamIncludes(elem.first, "action_state")) {
      this->subscribers.push_back(std::make_shared<ros::Subscriber>(
          nh->subscribe(elem.second, 100, &VDA5050Connector::ActionStateCallback, this)));
    }
  }
}

void VDA5050Connector::ClearOrderRejectionErrors() {
  bool removed = false;
  for (size_t i = 0; i < internal_errors_stamped.size(); ++i) {
    const std::string& type = internal_errors_stamped[i].error.errorType;
    if (IsOrderRejectionErrorType(type)) {
      state.ClearErrorWithType(type);
      removed = true;
    }
  }
  internal_errors_stamped.erase(
      std::remove_if(internal_errors_stamped.begin(), internal_errors_stamped.end(),
          [](const ErrorStamped& e) { return IsOrderRejectionErrorType(e.error.errorType); }),
      internal_errors_stamped.end());

  // Also clear directly from state in case an error originated externally.
  state.ClearErrorWithType("validationError");
  state.ClearErrorWithType("noRouteError");
  state.ClearErrorWithType("orderError");
  state.ClearErrorWithType("orderUpdateError");

  if (removed) {
    newPublishTrigger = true;
  }
}

void VDA5050Connector::CancelCurrentOrder(
    const std::string& exclude_action_id, const std::string& reason) {
  ClearOrderRejectionErrors();
  order.Clear();
  state.ClearOrderNodesAndEdges();
  state.FailPendingOrderActions(exclude_action_id, reason);
  external_order_state_received_for_order_ = false;
  has_last_pose_ = false;
}

void VDA5050Connector::OrderCallback(const vda5050_msgs::Order::ConstPtr& msg) {
  if (!msg) {
    auto error = CreateWarningError("validationError", "Received null order message.");
    AddInternalError(error);
    return;
  }

  ROS_INFO("New order received.");
  ROS_DEBUG("  Order id : %s", msg->orderId.c_str());
  ROS_DEBUG("  Order update id : %u", msg->orderUpdateId);

  Order new_order(msg);

  try {
    new_order.Validate();
    ROS_INFO("New order validated.");
  } catch (const std::runtime_error& e) {
    ROS_ERROR("Validation error occurred : %s", e.what());
    auto error = CreateWarningError("validationError", e.what(),
        {{std::string("orderId"), new_order.GetOrderId()},
            {std::string("orderUpdateId"), std::to_string(new_order.GetOrderUpdateId())}});
    AddInternalError(error);
    return;
  } catch (const std::exception& e) {
    ROS_ERROR("Order error occurred : %s", e.what());
    auto error = CreateWarningError("orderError", e.what(),
        {{std::string("orderId"), new_order.GetOrderId()},
            {std::string("orderUpdateId"), std::to_string(new_order.GetOrderUpdateId())}});
    AddInternalError(error);
    return;
  }

  // Same orderId -> order update path.
  if (state.GetOrderId() == new_order.GetOrderId()) {
    if (!active_cancel_action_id_.empty()) {
      std::string error_msg = "Cannot update order while cancellation is in progress.";
      ROS_ERROR("%s", error_msg.c_str());
      auto error = CreateWarningError("orderUpdateError", error_msg,
          {{std::string("orderId"), new_order.GetOrderId()},
              {std::string("orderUpdateId"), std::to_string(new_order.GetOrderUpdateId())}});
      AddInternalError(error);
      return;
    }

    if (state.GetOrderUpdateId() > new_order.GetOrderUpdateId()) {
      std::string error_msg = "Received order update with a lower order update ID.";
      ROS_ERROR("Error has occurred : %s", error_msg.c_str());
      auto error = CreateWarningError("orderUpdateError", error_msg,
          {{std::string("orderId"), new_order.GetOrderId()},
              {std::string("orderUpdateId"), std::to_string(new_order.GetOrderUpdateId())}});
      AddInternalError(error);
      return;
    } else if (state.GetOrderUpdateId() == new_order.GetOrderUpdateId()) {
      ROS_WARN_STREAM("Order discarded. Message already received! "
                      << new_order.GetOrderId() << ", " << new_order.GetOrderUpdateId());
      // Trigger immediate state publish so master control gets an ack if the prior one was lost.
      newPublishTrigger = true;
      return;
    } else {
      try {
        state.ValidateUpdateBase(new_order);
      } catch (const std::runtime_error& e) {
        ROS_ERROR("Update base validation failed. %s", e.what());
        auto error = CreateWarningError("orderUpdateError", e.what(),
            {{std::string("orderId"), new_order.GetOrderId()},
                {std::string("orderUpdateId"), std::to_string(new_order.GetOrderUpdateId())}});
        AddInternalError(error);
        return;
      }

      ClearOrderRejectionErrors();
      UpdateExistingOrder(new_order);
      ROS_INFO("Sending order update");
      orderPublisher.publish(*msg);
    }
  } else {
    // New order path.
    if (!active_cancel_action_id_.empty() || state.HasActiveOrder(order)) {
      std::string error_msg = "Vehicle received a new order while executing an order!";
      ROS_ERROR("%s", error_msg.c_str());
      auto error = CreateWarningError("orderError", error_msg,
          {{std::string("orderId"), new_order.GetOrderId()},
              {std::string("orderUpdateId"), std::to_string(new_order.GetOrderUpdateId())}});
      AddInternalError(error);
      return;
    }

    const vda5050_msgs::Node& first_node = new_order.GetNodes().front();
    if (state.InDeviationRange(first_node, default_allowed_deviation_xy_,
            default_allowed_deviation_theta_, check_map_id_, require_position_initialized_)) {
      ClearOrderRejectionErrors();
      AcceptNewOrder(new_order);
      ROS_INFO("Sending new order");
      orderPublisher.publish(*msg);
    } else {
      std::string error_msg =
          "Vehicle not inside the deviation range of the first node in the order.";
      ROS_ERROR("%s", error_msg.c_str());
      auto error = CreateWarningError("noRouteError", error_msg,
          {{std::string("orderId"), new_order.GetOrderId()},
              {std::string("orderUpdateId"), std::to_string(new_order.GetOrderUpdateId())},
              {std::string("nodeId"), first_node.nodeId}});
      AddInternalError(error);
      return;
    }
  }

  // Send a new state message on accepted orders and order updates.
  newPublishTrigger = true;
}

void VDA5050Connector::InstantActionCallback(const vda5050_msgs::InstantAction::ConstPtr& msg) {
  if (!msg) {
    return;
  }

  vda5050_msgs::InstantAction forward_msg;
  forward_msg.headerId = msg->headerId;
  forward_msg.timestamp = msg->timestamp;
  forward_msg.version = msg->version;
  forward_msg.manufacturer = msg->manufacturer;
  forward_msg.serialNumber = msg->serialNumber;

  for (size_t i = 0; i < msg->actions.size(); ++i) {
    const vda5050_msgs::Action& action = msg->actions[i];
    if (action.actionId.empty()) {
      ROS_WARN("Ignoring instantAction with empty actionId.");
      continue;
    }

    // Deduplicate already received instant actions, still triggering a state ack for openTCS.
    if (state.HasActionState(action.actionId)) {
      newPublishTrigger = true;
      continue;
    }

    // Always reflect invalid actions as FAILED in actionStates so openTCS does not resend forever.
    if (action.actionType.empty() || !IsValidBlockingType(action.blockingType)) {
      state.AddOrUpdateActionState(
          action, vda5050_msgs::ActionState::FAILED, "Invalid instant action type or blockingType");
      newPublishTrigger = true;
      continue;
    }

    if (action.actionType == "stateRequest") {
      ROS_INFO("InstantAction: stateRequest (%s)", action.actionId.c_str());
      state.AddOrUpdateActionState(
          action, vda5050_msgs::ActionState::FINISHED, "State published");
    } else if (action.actionType == "cancelOrder") {
      ROS_INFO("InstantAction: cancelOrder (%s)", action.actionId.c_str());
      CancelCurrentOrder(action.actionId, "Order cancelled");
      if (state.GetDriving()) {
        state.AddOrUpdateActionState(
            action, vda5050_msgs::ActionState::RUNNING, "Cancelling order");
        active_cancel_action_id_ = action.actionId;
      } else {
        state.AddOrUpdateActionState(
            action, vda5050_msgs::ActionState::FINISHED, "Order cancelled");
        active_cancel_action_id_.clear();
      }
      forward_msg.actions.push_back(action);
    } else if (action.actionType == "startPause") {
      ROS_INFO("InstantAction: startPause (%s)", action.actionId.c_str());
      if (state.GetPaused()) {
        state.AddOrUpdateActionState(
            action, vda5050_msgs::ActionState::FINISHED, "Vehicle already paused");
      } else {
        state.AddOrUpdateActionState(
            action, vda5050_msgs::ActionState::RUNNING, "Pausing vehicle");
        pending_pause_action_id_ = action.actionId;
        pending_resume_action_id_.clear();
      }
      forward_msg.actions.push_back(action);
    } else if (action.actionType == "stopPause") {
      ROS_INFO("InstantAction: stopPause (%s)", action.actionId.c_str());
      if (!state.GetPaused()) {
        state.AddOrUpdateActionState(
            action, vda5050_msgs::ActionState::FINISHED, "Vehicle already unpaused");
      } else {
        state.AddOrUpdateActionState(
            action, vda5050_msgs::ActionState::RUNNING, "Resuming vehicle");
        pending_resume_action_id_ = action.actionId;
        pending_pause_action_id_.clear();
      }
      forward_msg.actions.push_back(action);
    } else if (action.actionType == "initPosition") {
      ROS_INFO("InstantAction: initPosition (%s)", action.actionId.c_str());
      std::string raw_x, raw_y, raw_theta, map_id, last_node_id;
      double x = 0.0, y = 0.0, theta = 0.0;
      bool has_x = FindActionParam(action, "x", &raw_x);
      bool has_y = FindActionParam(action, "y", &raw_y);
      bool has_theta = FindActionParam(action, "theta", &raw_theta);
      bool has_map_id = FindActionParam(action, "mapId", &map_id);
      bool has_last_node_id = FindActionParam(action, "lastNodeId", &last_node_id);

      if (!has_x || !has_y || !has_theta || !has_map_id || !ParseStrictDouble(raw_x, &x) ||
          !ParseStrictDouble(raw_y, &y) || !ParseStrictDouble(raw_theta, &theta) || map_id.empty()) {
        state.AddOrUpdateActionState(action, vda5050_msgs::ActionState::FAILED,
            "Invalid or missing initPosition parameters (require x, y, theta, mapId)");
      } else {
        state.SetAGVPosition(x, y, theta);
        state.SetMapId(map_id);
        state.SetPositionInitialized(true);
        if (has_last_node_id) {
          state.SetLastNodeId(last_node_id);
          state.SetLastNodeSequenceId(0);
        }
        has_last_pose_ = true;
        last_pose_x_ = x;
        last_pose_y_ = y;
        state.AddOrUpdateActionState(
            action, vda5050_msgs::ActionState::FINISHED, "Position initialized");
        forward_msg.actions.push_back(action);
      }
    } else {
      ROS_INFO("InstantAction: forwarding %s (%s)", action.actionType.c_str(),
          action.actionId.c_str());
      state.AddOrUpdateActionState(action, vda5050_msgs::ActionState::WAITING, "");
      forward_msg.actions.push_back(action);
    }
  }

  if (!forward_msg.actions.empty()) {
    iaPublisher.publish(forward_msg);
  }

  newPublishTrigger = true;
}

void VDA5050Connector::OrderStateCallback(const vda5050_msgs::State::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  external_order_state_received_for_order_ = true;
  state.SetOrderState(*msg);
  newPublishTrigger = true;
}

void VDA5050Connector::OrderCancelRequestCallback(const std_msgs::String::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  if (!msg->data.empty() && !state.GetOrderId().empty() && msg->data != state.GetOrderId()) {
    ROS_WARN("Ignoring order cancel request for '%s' (active order is '%s').",
        msg->data.c_str(), state.GetOrderId().c_str());
    return;
  }
  CancelCurrentOrder("", "Order cancelled by AGV");
  newPublishTrigger = true;
}

void VDA5050Connector::AcceptNewOrder(const Order& new_order) {
  external_order_state_received_for_order_ = false;
  has_last_pose_ = false;
  state.AcceptNewOrder(new_order);
  order.AcceptNewOrder(new_order);
}

void VDA5050Connector::UpdateExistingOrder(const Order& order_update) {
  // Update state BEFORE order because state needs the old order to clear old horizon actions.
  state.UpdateOrder(order, order_update);
  order.UpdateOrder(order_update);
}

void VDA5050Connector::MonitorOrder() {
  // 1. Complete pending cancelOrder once vehicle stops driving.
  if (!active_cancel_action_id_.empty()) {
    if (!state.GetDriving()) {
      state.SetActionState(active_cancel_action_id_, "cancelOrder",
          vda5050_msgs::ActionState::FINISHED, "Order cancelled");
      active_cancel_action_id_.clear();
      newPublishTrigger = true;
    }
    return;
  }

  // 2. Auto-update nodeStates and edgeStates when AGV does not publish /vda5050_order_state.
  if (auto_update_nodes_edges_ && !external_order_state_received_for_order_ &&
      !state.GetNodeStates().empty()) {
    const vda5050_msgs::NodeState next_node = state.GetNodeStates().front();
    if (next_node.released &&
        state.InDeviationRange(next_node.nodePosition, default_allowed_deviation_xy_,
            default_allowed_deviation_theta_, check_map_id_, require_position_initialized_)) {
      bool edge_actions_done = true;
      const std::vector<vda5050_msgs::Edge>& order_edges = order.GetEdges();
      for (size_t i = 0; i < order_edges.size(); ++i) {
        if (!order_edges[i].released || order_edges[i].sequenceId >= next_node.sequenceId) {
          continue;
        }
        if (state.AreActionsTerminal(order_edges[i].actions)) {
          if (state.EraseEdgeState(order_edges[i].edgeId, order_edges[i].sequenceId)) {
            newPublishTrigger = true;
          }
        } else {
          edge_actions_done = false;
        }
      }

      bool node_actions_done = true;
      const std::vector<vda5050_msgs::Node>& order_nodes = order.GetNodes();
      for (size_t i = 0; i < order_nodes.size(); ++i) {
        if (order_nodes[i].nodeId == next_node.nodeId &&
            order_nodes[i].sequenceId == next_node.sequenceId) {
          if (!state.AreActionsTerminal(order_nodes[i].actions)) {
            node_actions_done = false;
          }
          break;
        }
      }

      if (edge_actions_done && node_actions_done) {
        state.EraseReleasedEdgesBefore(next_node.sequenceId);
        state.SetLastNodeId(next_node.nodeId);
        state.SetLastNodeSequenceId(next_node.sequenceId);
        state.SetDistanceSinceLastNode(0.0);
        const vda5050_msgs::AGVPosition& pos = state.GetAGVPosition();
        last_pose_x_ = pos.x;
        last_pose_y_ = pos.y;
        has_last_pose_ = true;
        state.PopFrontNodeState();
        newPublishTrigger = true;
      }
    }
  }

  // 3. Automatically update newBaseRequest when approaching end of base and horizon exists.
  if (auto_request_new_base_ && !external_new_base_request_received_) {
    int base_count = 0;
    int horizon_count = 0;
    const std::vector<vda5050_msgs::NodeState>& nodes = state.GetNodeStates();
    for (size_t i = 0; i < nodes.size(); ++i) {
      if (nodes[i].released) {
        ++base_count;
      } else {
        ++horizon_count;
      }
    }
    const bool need_base = (horizon_count > 0 && base_count <= new_base_request_threshold_);
    if (need_base != state.GetNewBaseRequest()) {
      state.SetNewBaseRequest(need_base);
      newPublishTrigger = true;
    }
  }
}

// State related callbacks

void VDA5050Connector::ZoneSetIdCallback(const std_msgs::String::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  state.SetZoneSetId(msg->data);
}

void VDA5050Connector::LastNodeIdCallback(const std_msgs::String::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  if (state.GetLastNodeId() != msg->data) {
    state.SetLastNodeId(msg->data);
    newPublishTrigger = true;
  }
}

void VDA5050Connector::LastNodeSequenceIdCallback(const std_msgs::UInt32::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  if (state.GetLastNodeSequenceId() != msg->data) {
    state.SetLastNodeSequenceId(msg->data);
    newPublishTrigger = true;
  }
}

void VDA5050Connector::AGVPositionCallback(const geometry_msgs::Pose& msg) {
  tf::Quaternion quaternion;
  tf::quaternionMsgToTF(msg.orientation, quaternion);
  double roll, pitch, yaw;
  tf::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

  if (has_last_pose_ && !external_distance_received_ && !state.GetOrderId().empty()) {
    const double dx = msg.position.x - last_pose_x_;
    const double dy = msg.position.y - last_pose_y_;
    state.SetDistanceSinceLastNode(state.GetDistanceSinceLastNode() + std::hypot(dx, dy));
  }
  last_pose_x_ = msg.position.x;
  last_pose_y_ = msg.position.y;
  has_last_pose_ = true;

  state.SetAGVPosition(msg.position.x, msg.position.y, yaw);
}

void VDA5050Connector::LocScoreCallback(const std_msgs::Float64::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  if (!state.SetLocalizationScore(msg->data)) {
    ROS_WARN("Ignoring out-of-range localization score: %f", msg->data);
  }
}

void VDA5050Connector::AGVPositionInitializedCallback(const std_msgs::Bool::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  state.SetPositionInitialized(msg->data);
}

void VDA5050Connector::AGVPositionMapIdCallback(const std_msgs::String::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  state.SetMapId(msg->data);
}

void VDA5050Connector::AGVVelocityCallback(const geometry_msgs::Twist& msg) {
  vda5050_msgs::Velocity vel;
  vel.vx = msg.linear.x;
  vel.vy = msg.linear.y;
  vel.omega = msg.angular.z;

  state.SetVelocity(vel);

  // Set the driving field using magnitude so reverse driving/rotation is detected properly.
  bool is_driving = (std::abs(msg.linear.x) > 0.01 || std::abs(msg.linear.y) > 0.01 ||
                     std::abs(msg.angular.z) > 0.01);

  if (state.GetDriving() != is_driving) {
    newPublishTrigger = true;
  }

  state.SetDriving(is_driving);
}

void VDA5050Connector::LoadsCallback(const vda5050_msgs::Loads::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  state.SetLoads(msg->loads);
  newPublishTrigger = true;
}

void VDA5050Connector::PausedCallback(const std_msgs::Bool::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  if (state.GetPaused() != msg->data) {
    state.SetPaused(msg->data);
    newPublishTrigger = true;
  }

  if (msg->data && !pending_pause_action_id_.empty()) {
    state.SetActionState(
        pending_pause_action_id_, "startPause", vda5050_msgs::ActionState::FINISHED, "Paused");
    pending_pause_action_id_.clear();
    newPublishTrigger = true;
  } else if (!msg->data && !pending_resume_action_id_.empty()) {
    state.SetActionState(
        pending_resume_action_id_, "stopPause", vda5050_msgs::ActionState::FINISHED, "Resumed");
    pending_resume_action_id_.clear();
    newPublishTrigger = true;
  }
}

void VDA5050Connector::NewBaseRequestCallback(const std_msgs::Bool::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  external_new_base_request_received_ = true;
  if (state.GetNewBaseRequest() != msg->data) {
    state.SetNewBaseRequest(msg->data);
    newPublishTrigger = true;
  }
}

void VDA5050Connector::DistanceSinceLastNodeCallback(const std_msgs::Float64::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  external_distance_received_ = true;
  state.SetDistanceSinceLastNode(msg->data);
}

void VDA5050Connector::BatteryStateCallback(const sensor_msgs::BatteryState::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  if (!std::isnan(msg->percentage)) {
    state.SetBatteryCharge(msg->percentage * 100.0);
  }
  state.SetBatteryVoltage(msg->voltage);
  state.SetBatteryCharging(
      msg->power_supply_status == sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_CHARGING);
}

void VDA5050Connector::OperatingModeCallback(const std_msgs::String::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  if (!state.SetOperatingMode(msg->data)) {
    std::pair<std::string, std::string> error_ref{"operating_mode", msg->data};
    auto error =
        CreateWarningError("Operating Mode", "Invalid operating mode provided.", {error_ref});
    AddInternalError(error);
  }
  newPublishTrigger = true;
}

void VDA5050Connector::ErrorsCallback(const vda5050_msgs::Errors::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  // Remove errors received from the 3rd party while keeping active internal errors.
  state.ClearAllErrors();

  for (size_t i = 0; i < internal_errors_stamped.size(); ++i) {
    state.AppendError(internal_errors_stamped[i].error);
  }

  for (size_t i = 0; i < msg->errors.size(); ++i) {
    state.AppendError(msg->errors[i]);
  }
  newPublishTrigger = true;
}

void VDA5050Connector::InformationCallback(const vda5050_msgs::Information::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  state.SetInformation(msg->information);
}

void VDA5050Connector::SafetyStateCallback(const vda5050_msgs::SafetyState::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  const vda5050_msgs::SafetyState prev = state.GetSafetyState();
  if (!state.SetSafetyState(*msg)) {
    ROS_WARN("Ignoring SafetyState with invalid eStop value: %s", msg->eStop.c_str());
    return;
  }
  if (prev.eStop != msg->eStop || prev.fieldViolation != msg->fieldViolation) {
    newPublishTrigger = true;
  }
}

void VDA5050Connector::InteractionZoneCallback(
    const vda5050_msgs::InteractionZoneStates::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  state.SetInteractionZones(*msg);
}

void VDA5050Connector::ActionStateCallback(const vda5050_msgs::ActionState::ConstPtr& msg) {
  if (!msg || msg->actionId.empty() || msg->actionStatus.empty()) {
    ROS_ERROR_STREAM("(vda5050_connector) Invalid or empty ActionState message.");
    return;
  }
  if (state.SetActionState(msg->actionId, msg->actionType, msg->actionStatus,
          msg->resultDescription, msg->actionDescription)) {
    ROS_INFO_STREAM("(vda5050_connector) Action State Updated >> ID: " << msg->actionId
                      << " | Type: " << msg->actionType
                      << " | New Status: " << msg->actionStatus);
    if (IsTerminalActionStatus(msg->actionStatus)) {
      if (msg->actionId == active_cancel_action_id_) {
        active_cancel_action_id_.clear();
      }
      if (msg->actionId == pending_pause_action_id_) {
        pending_pause_action_id_.clear();
      }
      if (msg->actionId == pending_resume_action_id_) {
        pending_resume_action_id_.clear();
      }
    }
    newPublishTrigger = true;
  } else {
    ROS_ERROR_STREAM("(vda5050_connector) Failed to set ActionState! ID: " << msg->actionId
                    << " not found in current state or invalid status.");
  }
}

void VDA5050Connector::PublishState() {
  state.SetTimestamp(connector_utils::GetISOCurrentTimestamp());
  state.SetHeaderId(stateHeaderId);

  statePublisher.publish(state.GetState());
  stateHeaderId++;
  newPublishTrigger = false;
}

void VDA5050Connector::PublishVisualization() {
  vda5050_msgs::Visualization vis = state.CreateVisualizationMsg();
  vis.timestamp = connector_utils::GetISOCurrentTimestamp();
  vis.headerId = visHeaderId;

  visPublisher.publish(vis);
  visHeaderId++;
}

void VDA5050Connector::PublishConnection(const bool connected) {
  vda5050_msgs::Connection connection;
  connection.headerId = connHeaderId;
  connection.timestamp = connector_utils::GetISOCurrentTimestamp();
  connection.version = state.GetVersion();
  connection.manufacturer = state.GetManufacturer();
  connection.serialNumber = state.GetSerialNumber();
  connection.connectionState =
      connected ? vda5050_msgs::Connection::ONLINE : vda5050_msgs::Connection::OFFLINE;

  connectionPublisher.publish(connection);
  connHeaderId++;
}

void VDA5050Connector::PublishStateOnTrigger() {
  if (!newPublishTrigger) {
    return;
  }

  PublishState();

  stateTimer.stop();
  stateTimer.start();

  newPublishTrigger = false;
}

void VDA5050Connector::AddInternalError(const vda5050_msgs::Error& error) {
  auto it = std::find_if(internal_errors_stamped.begin(), internal_errors_stamped.end(),
      [&](const ErrorStamped& e) { return e.error.errorType == error.errorType; });

  if (it != internal_errors_stamped.end()) {
    it->error = error;
    it->timestamp = std::chrono::system_clock::now();
  } else {
    this->internal_errors_stamped.push_back({error, std::chrono::system_clock::now()});
  }

  this->state.AppendError(error);
  newPublishTrigger = true;
}

void VDA5050Connector::ClearExpiredInternalErrors() {
  auto now = std::chrono::system_clock::now();
  bool removed_any = false;

  for (size_t i = 0; i < internal_errors_stamped.size(); ++i) {
    std::chrono::duration<double> elapsed_time = now - internal_errors_stamped[i].timestamp;
    if (elapsed_time.count() > internal_error_ttl_sec_) {
      state.ClearErrorWithType(internal_errors_stamped[i].error.errorType);
      removed_any = true;
    }
  }

  internal_errors_stamped.erase(
      std::remove_if(internal_errors_stamped.begin(), internal_errors_stamped.end(),
          [&](const ErrorStamped& e) {
            std::chrono::duration<double> elapsed_time = now - e.timestamp;
            return elapsed_time.count() > internal_error_ttl_sec_;
          }),
      internal_errors_stamped.end());

  if (removed_any) {
    newPublishTrigger = true;
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "vda5050_connector", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, ShutdownSignalHandler);
  std::signal(SIGTERM, ShutdownSignalHandler);

  VDA5050Connector connector;

  ros::Rate rate(10.0);

  while (ros::ok() && !g_shutdown_requested) {
    connector.MonitorOrder();
    connector.ClearExpiredInternalErrors();
    connector.PublishStateOnTrigger();

    ros::spinOnce();
    rate.sleep();
  }

  // Send OFFLINE message before shutting down ROS so the message is transmitted cleanly.
  if (ros::ok()) {
    connector.PublishConnection(false);
    ros::spinOnce();
  }
  ros::shutdown();

  return 0;
}
