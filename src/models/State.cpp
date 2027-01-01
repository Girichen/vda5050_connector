#include "models/State.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "utils/utils.h"

State::State() {
  this->state = vda5050_msgs::State();
  this->state.operatingMode = vda5050_msgs::State::MANUAL;
  this->state.safetyState.eStop = vda5050_msgs::SafetyState::NONE;
}

vda5050_msgs::NodeState State::NodeToNodeState(const vda5050_msgs::Node& n) const {
  vda5050_msgs::NodeState ns;
  ns.nodeId = n.nodeId;
  ns.sequenceId = n.sequenceId;
  ns.nodeDescription = n.nodeDescription;
  ns.released = n.released;
  ns.nodePosition = n.nodePosition;
  return ns;
}

vda5050_msgs::EdgeState State::EdgeToEdgeState(const vda5050_msgs::Edge& e) const {
  vda5050_msgs::EdgeState es;
  es.edgeId = e.edgeId;
  es.sequenceId = e.sequenceId;
  es.edgeDescription = e.edgeDescription;
  es.trajectory = e.trajectory;
  es.released = e.released;
  return es;
}

vda5050_msgs::ActionState State::ActionToActionState(const vda5050_msgs::Action& a) const {
  vda5050_msgs::ActionState as;
  as.actionId = a.actionId;
  as.actionDescription = a.actionDescription;
  as.actionStatus = vda5050_msgs::ActionState::WAITING;
  as.actionType = a.actionType;
  as.resultDescription = "";
  return as;
}

bool State::HasActiveOrder(const Order& current_order) const {
  // Check if there are any released base nodes or edges left in the state.
  for (size_t i = 0; i < state.nodeStates.size(); ++i) {
    if (state.nodeStates[i].released) {
      return true;
    }
  }
  for (size_t i = 0; i < state.edgeStates.size(); ++i) {
    if (state.edgeStates[i].released) {
      return true;
    }
  }

  // Check if there are any non-terminal actions on released nodes or edges.
  const std::vector<vda5050_msgs::Node>& nodes = current_order.GetNodes();
  for (size_t i = 0; i < nodes.size(); ++i) {
    if (!nodes[i].released) {
      continue;
    }
    if (!AreActionsTerminal(nodes[i].actions)) {
      return true;
    }
  }

  const std::vector<vda5050_msgs::Edge>& edges = current_order.GetEdges();
  for (size_t i = 0; i < edges.size(); ++i) {
    if (!edges[i].released) {
      continue;
    }
    if (!AreActionsTerminal(edges[i].actions)) {
      return true;
    }
  }

  return false;
}

void State::ClearOrderNodesAndEdges() {
  state.nodeStates.clear();
  state.edgeStates.clear();
  state.newBaseRequest = false;
  state.distanceSinceLastNode = 0.0;
}

void State::FailPendingOrderActions(
    const std::string& exclude_action_id, const std::string& reason) {
  for (size_t i = 0; i < state.actionStates.size(); ++i) {
    vda5050_msgs::ActionState& action_state = state.actionStates[i];
    if (action_state.actionId == exclude_action_id) {
      continue;
    }
    if (!connector_utils::IsTerminalActionStatus(action_state.actionStatus)) {
      action_state.actionStatus = vda5050_msgs::ActionState::FAILED;
      action_state.resultDescription = reason;
    }
  }
}

bool State::HasActionState(const std::string& action_id) const {
  for (size_t i = 0; i < state.actionStates.size(); ++i) {
    if (state.actionStates[i].actionId == action_id) {
      return true;
    }
  }
  return false;
}

bool State::AddOrUpdateActionState(const vda5050_msgs::Action& action, const std::string& status,
    const std::string& result_description) {
  if (action.actionId.empty() || !connector_utils::IsValidActionStatus(status)) {
    return false;
  }

  for (size_t i = 0; i < state.actionStates.size(); ++i) {
    if (state.actionStates[i].actionId == action.actionId) {
      state.actionStates[i].actionStatus = status;
      if (!action.actionType.empty()) {
        state.actionStates[i].actionType = action.actionType;
      }
      if (!action.actionDescription.empty()) {
        state.actionStates[i].actionDescription = action.actionDescription;
      }
      if (!result_description.empty()) {
        state.actionStates[i].resultDescription = result_description;
      }
      return true;
    }
  }

  vda5050_msgs::ActionState as = ActionToActionState(action);
  as.actionStatus = status;
  as.resultDescription = result_description;
  state.actionStates.push_back(as);
  return true;
}

bool State::AreActionsTerminal(const std::vector<vda5050_msgs::Action>& actions) const {
  for (size_t i = 0; i < actions.size(); ++i) {
    const std::string& action_id = actions[i].actionId;
    for (size_t j = 0; j < state.actionStates.size(); ++j) {
      if (state.actionStates[j].actionId == action_id) {
        if (!connector_utils::IsTerminalActionStatus(state.actionStates[j].actionStatus)) {
          return false;
        }
        break;
      }
    }
  }
  return true;
}

bool State::SetActionState(const std::string& actionId, const std::string& actionType,
    const std::string& actionStatus, const std::string& resultDescription,
    const std::string& actionDescription) {
  if (actionId.empty() || !connector_utils::IsValidActionStatus(actionStatus)) {
    return false;
  }

  for (size_t i = 0; i < state.actionStates.size(); ++i) {
    vda5050_msgs::ActionState& actionState = state.actionStates[i];
    if (actionState.actionId != actionId) {
      continue;
    }
    if (!actionType.empty() && !actionState.actionType.empty() &&
        actionState.actionType != actionType) {
      return false;
    }
    actionState.actionStatus = actionStatus;
    if (!actionType.empty() && actionState.actionType.empty()) {
      actionState.actionType = actionType;
    }
    if (!resultDescription.empty()) {
      actionState.resultDescription = resultDescription;
    }
    if (!actionDescription.empty()) {
      actionState.actionDescription = actionDescription;
    }
    return true;
  }

  return false;
}

bool State::SetSafetyState(const vda5050_msgs::SafetyState& safety_state) {
  if (!connector_utils::IsValidEStop(safety_state.eStop)) {
    return false;
  }
  state.safetyState = safety_state;
  return true;
}

void State::SetOrderState(const vda5050_msgs::State& order_state) {
  state.orderId = order_state.orderId;
  state.orderUpdateId = order_state.orderUpdateId;
  state.lastNodeId = order_state.lastNodeId;
  state.lastNodeSequenceId = order_state.lastNodeSequenceId;
  state.nodeStates = order_state.nodeStates;
  state.edgeStates = order_state.edgeStates;

  if (!order_state.actionStates.empty()) {
    for (size_t i = 0; i < order_state.actionStates.size(); ++i) {
      const vda5050_msgs::ActionState& incoming = order_state.actionStates[i];
      if (incoming.actionId.empty() ||
          !connector_utils::IsValidActionStatus(incoming.actionStatus)) {
        continue;
      }
      bool updated = false;
      for (size_t j = 0; j < state.actionStates.size(); ++j) {
        if (state.actionStates[j].actionId == incoming.actionId) {
          state.actionStates[j].actionStatus = incoming.actionStatus;
          if (!incoming.actionType.empty()) {
            state.actionStates[j].actionType = incoming.actionType;
          }
          if (!incoming.actionDescription.empty()) {
            state.actionStates[j].actionDescription = incoming.actionDescription;
          }
          if (!incoming.resultDescription.empty()) {
            state.actionStates[j].resultDescription = incoming.resultDescription;
          }
          updated = true;
          break;
        }
      }
      if (!updated) {
        state.actionStates.push_back(incoming);
      }
    }
  }
}

void State::AppendError(const vda5050_msgs::Error& error) {
  // Remove already existing error with the same type.
  ClearErrorWithType(error.errorType);
  state.errors.push_back(error);
}

void State::ClearErrorWithType(const std::string& error_type) {
  state.errors.erase(std::remove_if(state.errors.begin(), state.errors.end(),
                         [&](const vda5050_msgs::Error& e) { return e.errorType == error_type; }),
      state.errors.end());
}

vda5050_msgs::Visualization State::CreateVisualizationMsg() const {
  vda5050_msgs::Visualization vis;

  vis.version = state.version;
  vis.serialNumber = state.serialNumber;
  vis.manufacturer = state.manufacturer;
  vis.agvPosition = state.agvPosition;
  vis.velocity = state.velocity;

  return vis;
}

boost::optional<vda5050_msgs::NodeState> State::GetLastNodeInBase() const {
  // Find last element which is released to find end of base.
  std::vector<vda5050_msgs::NodeState>::const_reverse_iterator it =
      std::find_if(state.nodeStates.rbegin(), state.nodeStates.rend(),
          [](const vda5050_msgs::NodeState& ns) { return ns.released; });
  if (it != state.nodeStates.rend()) {
    return *it;
  }
  return boost::none;
}

bool State::InDeviationRange(const vda5050_msgs::Node& node, double default_dev_xy,
    double default_dev_theta, bool check_map_id, bool require_pos_init) const {
  return InDeviationRange(
      node.nodePosition, default_dev_xy, default_dev_theta, check_map_id, require_pos_init);
}

bool State::InDeviationRange(const vda5050_msgs::NodePosition& node_pos, double default_dev_xy,
    double default_dev_theta, bool check_map_id, bool require_pos_init) const {
  if (require_pos_init && !state.agvPosition.positionInitialized) {
    return false;
  }

  if (check_map_id && !node_pos.mapId.empty() && !state.agvPosition.mapId.empty() &&
      node_pos.mapId != state.agvPosition.mapId) {
    return false;
  }

  const double limit_xy =
      (node_pos.allowedDeviationXY > 0.0) ? node_pos.allowedDeviationXY : default_dev_xy;
  const double limit_theta =
      (node_pos.allowedDeviationTheta > 0.0) ? node_pos.allowedDeviationTheta : default_dev_theta;

  const double dx = state.agvPosition.x - node_pos.x;
  const double dy = state.agvPosition.y - node_pos.y;
  const double vehicle_to_node_dist = std::sqrt(dx * dx + dy * dy);
  const double angle_diff = std::abs(NormalizeAngle(state.agvPosition.theta - node_pos.theta));

  return (vehicle_to_node_dist <= limit_xy) && (angle_diff <= limit_theta);
}

void State::PopFrontNodeState() {
  if (!state.nodeStates.empty()) {
    state.nodeStates.erase(state.nodeStates.begin());
  }
}

bool State::EraseReleasedEdgesBefore(uint32_t seq_id) {
  const size_t before = state.edgeStates.size();
  state.edgeStates.erase(std::remove_if(state.edgeStates.begin(), state.edgeStates.end(),
                             [&](const vda5050_msgs::EdgeState& es) {
                               return es.released && es.sequenceId < seq_id;
                             }),
      state.edgeStates.end());
  return state.edgeStates.size() != before;
}

bool State::EraseEdgeState(const std::string& edge_id, uint32_t seq_id) {
  const size_t before = state.edgeStates.size();
  state.edgeStates.erase(std::remove_if(state.edgeStates.begin(), state.edgeStates.end(),
                             [&](const vda5050_msgs::EdgeState& es) {
                               return es.edgeId == edge_id && es.sequenceId == seq_id;
                             }),
      state.edgeStates.end());
  return state.edgeStates.size() != before;
}

void State::AcceptNewOrder(const Order& new_order) {
  state.orderId = new_order.GetOrderId();
  state.orderUpdateId = new_order.GetOrderUpdateId();
  if (!new_order.GetZoneSetId().empty()) {
    state.zoneSetId = new_order.GetZoneSetId();
  }

  state.nodeStates.clear();
  state.edgeStates.clear();
  state.actionStates.clear();
  state.newBaseRequest = false;
  state.distanceSinceLastNode = 0.0;

  const std::vector<vda5050_msgs::Node>& new_nodes = new_order.GetNodes();
  const std::vector<vda5050_msgs::Edge>& new_edges = new_order.GetEdges();

  for (size_t i = 0; i < new_nodes.size(); ++i) {
    state.nodeStates.push_back(NodeToNodeState(new_nodes[i]));

    for (size_t j = 0; j < new_nodes[i].actions.size(); ++j) {
      state.actionStates.push_back(ActionToActionState(new_nodes[i].actions[j]));
    }

    if (i < new_edges.size()) {
      state.edgeStates.push_back(EdgeToEdgeState(new_edges[i]));
      for (size_t j = 0; j < new_edges[i].actions.size(); ++j) {
        state.actionStates.push_back(ActionToActionState(new_edges[i].actions[j]));
      }
    }
  }
}

void State::ValidateUpdateBase(const Order& order_update) const {
  if (order_update.GetNodes().empty()) {
    throw std::runtime_error("Order update contains no nodes.");
  }

  boost::optional<vda5050_msgs::NodeState> last_base_node = GetLastNodeInBase();
  const vda5050_msgs::Node& update_first_node = order_update.GetNodes().front();

  if (!last_base_node) {
    if (update_first_node.nodeId != state.lastNodeId) {
      throw std::runtime_error(
          "The ID of the first node of the update does not match the last node ID in the state.");
    }
    if (update_first_node.sequenceId != state.lastNodeSequenceId) {
      throw std::runtime_error(
          "The sequence ID of the first node of the update does not match the last node sequence "
          "ID in the state.");
    }
  } else {
    if (update_first_node.nodeId != last_base_node->nodeId) {
      throw std::runtime_error(
          "The ID of the first node of the update does not match the last node ID in the state.");
    }
    if (update_first_node.sequenceId != last_base_node->sequenceId) {
      throw std::runtime_error(
          "The sequence ID of the first node of the update does not match the last node sequence "
          "ID in the state.");
    }
  }
}

void State::UpdateOrder(const Order& current_order, const Order& order_update) {
  // Clear horizon edges and nodes.
  state.edgeStates.erase(std::remove_if(state.edgeStates.begin(), state.edgeStates.end(),
                             [](const vda5050_msgs::EdgeState& es) { return !es.released; }),
      state.edgeStates.end());
  state.nodeStates.erase(std::remove_if(state.nodeStates.begin(), state.nodeStates.end(),
                             [](const vda5050_msgs::NodeState& ns) { return !ns.released; }),
      state.nodeStates.end());

  // Remove action states from the old horizon nodes.
  const std::vector<vda5050_msgs::Node>& old_nodes = current_order.GetNodes();
  for (size_t i = 0; i < old_nodes.size(); ++i) {
    if (old_nodes[i].released) {
      continue;
    }
    for (size_t j = 0; j < old_nodes[i].actions.size(); ++j) {
      const std::string& action_id = old_nodes[i].actions[j].actionId;
      state.actionStates.erase(std::remove_if(state.actionStates.begin(), state.actionStates.end(),
                                   [&](const vda5050_msgs::ActionState& as) {
                                     return as.actionId == action_id;
                                   }),
          state.actionStates.end());
    }
  }

  // Remove action states from the old horizon edges.
  const std::vector<vda5050_msgs::Edge>& old_edges = current_order.GetEdges();
  for (size_t i = 0; i < old_edges.size(); ++i) {
    if (old_edges[i].released) {
      continue;
    }
    for (size_t j = 0; j < old_edges[i].actions.size(); ++j) {
      const std::string& action_id = old_edges[i].actions[j].actionId;
      state.actionStates.erase(std::remove_if(state.actionStates.begin(), state.actionStates.end(),
                                   [&](const vda5050_msgs::ActionState& as) {
                                     return as.actionId == action_id;
                                   }),
          state.actionStates.end());
    }
  }

  std::vector<vda5050_msgs::Node> updated_nodes = order_update.GetNodes();

  // Merge any new actions on the stitching node, then remove the stitching node itself.
  if (!updated_nodes.empty()) {
    const vda5050_msgs::Node& stitching_node = updated_nodes.front();
    for (size_t j = 0; j < stitching_node.actions.size(); ++j) {
      if (!HasActionState(stitching_node.actions[j].actionId)) {
        state.actionStates.push_back(ActionToActionState(stitching_node.actions[j]));
      }
    }
    updated_nodes.erase(updated_nodes.begin());
  }

  // Append new updated nodes and their actions.
  for (size_t i = 0; i < updated_nodes.size(); ++i) {
    state.nodeStates.push_back(NodeToNodeState(updated_nodes[i]));
    for (size_t j = 0; j < updated_nodes[i].actions.size(); ++j) {
      if (!HasActionState(updated_nodes[i].actions[j].actionId)) {
        state.actionStates.push_back(ActionToActionState(updated_nodes[i].actions[j]));
      }
    }
  }

  // Append new updated edges and their actions.
  const std::vector<vda5050_msgs::Edge>& updated_edges = order_update.GetEdges();
  for (size_t i = 0; i < updated_edges.size(); ++i) {
    state.edgeStates.push_back(EdgeToEdgeState(updated_edges[i]));
    for (size_t j = 0; j < updated_edges[i].actions.size(); ++j) {
      if (!HasActionState(updated_edges[i].actions[j].actionId)) {
        state.actionStates.push_back(ActionToActionState(updated_edges[i].actions[j]));
      }
    }
  }

  state.orderUpdateId = order_update.GetOrderUpdateId();
  if (!order_update.GetZoneSetId().empty()) {
    state.zoneSetId = order_update.GetZoneSetId();
  }
}
