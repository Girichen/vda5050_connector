#include "models/Order.h"

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <unordered_set>
#include "utils/utils.h"

namespace {

void ValidateActionList(const std::vector<vda5050_msgs::Action>& actions,
    std::unordered_set<std::string>* seen_action_ids) {
  for (size_t i = 0; i < actions.size(); ++i) {
    const vda5050_msgs::Action& action = actions[i];
    if (action.actionId.empty()) {
      throw std::runtime_error("Action ID must not be empty");
    }
    if (action.actionType.empty()) {
      throw std::runtime_error("Action type must not be empty");
    }
    if (!connector_utils::IsValidBlockingType(action.blockingType)) {
      throw std::runtime_error("Invalid action blockingType: " + action.blockingType);
    }
    if (!seen_action_ids->insert(action.actionId).second) {
      throw std::runtime_error("Duplicate action ID in order: " + action.actionId);
    }
  }
}

void AppendUniqueActions(std::vector<vda5050_msgs::Action>* target,
    const std::vector<vda5050_msgs::Action>& incoming) {
  for (size_t i = 0; i < incoming.size(); ++i) {
    const vda5050_msgs::Action& action = incoming[i];
    bool exists = false;
    for (size_t j = 0; j < target->size(); ++j) {
      if ((*target)[j].actionId == action.actionId) {
        exists = true;
        break;
      }
    }
    if (!exists) {
      target->push_back(action);
    }
  }
}

}  // namespace

Order::Order() { this->order = vda5050_msgs::Order(); }
Order::Order(const vda5050_msgs::Order::ConstPtr& order) {
  if (!order) {
    this->order = vda5050_msgs::Order();
  } else {
    this->order = *order;
  }
}

void Order::Clear() { this->order = vda5050_msgs::Order(); }

void Order::Validate() {
  if (this->order.orderId.empty()) {
    throw std::runtime_error("Order ID must not be empty");
  }

  if (this->order.nodes.empty()) {
    throw std::runtime_error("Order must contain at least one node");
  }

  if (this->order.edges.size() != this->order.nodes.size() - 1) {
    throw std::runtime_error("Number of edges not equal to number of nodes - 1!");
  }

  if (!this->order.nodes.front().released) {
    throw std::runtime_error("First node in order must be released");
  }

  std::unordered_set<std::string> seen_action_ids;
  for (size_t i = 0; i < this->order.nodes.size(); ++i) {
    ValidateActionList(this->order.nodes[i].actions, &seen_action_ids);
  }
  for (size_t i = 0; i < this->order.edges.size(); ++i) {
    ValidateActionList(this->order.edges[i].actions, &seen_action_ids);
  }

  // Loop over the edges, and validate that the order has a valid sequence and release ordering.
  for (size_t i = 0; i < this->order.edges.size(); ++i) {
    const vda5050_msgs::Edge& edge = this->order.edges[i];
    const vda5050_msgs::Node& prev_node = this->order.nodes[i];
    const vda5050_msgs::Node& next_node = this->order.nodes[i + 1];

    if (edge.startNodeId != prev_node.nodeId) {
      throw std::runtime_error("Edge start node id does not match the previous node");
    }

    if (edge.endNodeId != next_node.nodeId) {
      throw std::runtime_error("Edge end node id does not match the next node");
    }

    const uint64_t prev_seq = static_cast<uint64_t>(prev_node.sequenceId);
    const uint64_t edge_seq = static_cast<uint64_t>(edge.sequenceId);
    const uint64_t next_seq = static_cast<uint64_t>(next_node.sequenceId);
    if (edge_seq != prev_seq + 1 || next_seq != edge_seq + 1) {
      throw std::runtime_error(
          "The sequence numbers of the edge and its connected nodes do not match");
    }

    if ((edge.released && !prev_node.released) || (edge.released && !next_node.released)) {
      throw std::runtime_error("Released edge is connected to an unreleased node");
    }

    if (!edge.released && next_node.released) {
      throw std::runtime_error("Order contains a released node after an unreleased edge");
    }
  }
}

void Order::AcceptNewOrder(const Order& new_order) {
  order.orderId = new_order.GetOrderId();
  order.orderUpdateId = new_order.GetOrderUpdateId();
  order.nodes = new_order.GetNodes();
  order.edges = new_order.GetEdges();
  order.zoneSetId = new_order.GetZoneSetId();
}

void Order::UpdateOrder(const Order& order_update) {
  // Clear horizon.
  order.edges.erase(std::remove_if(order.edges.begin(), order.edges.end(),
                        [](const vda5050_msgs::Edge& edge) { return !edge.released; }),
      order.edges.end());
  order.nodes.erase(std::remove_if(order.nodes.begin(), order.nodes.end(),
                        [](const vda5050_msgs::Node& node) { return !node.released; }),
      order.nodes.end());

  std::vector<vda5050_msgs::Node> updated_nodes = order_update.GetNodes();

  // Remove the stitching node (first node in the update) after merging any new actions on it.
  if (!updated_nodes.empty()) {
    if (!order.nodes.empty() && order.nodes.back().nodeId == updated_nodes.front().nodeId &&
        order.nodes.back().sequenceId == updated_nodes.front().sequenceId) {
      AppendUniqueActions(&order.nodes.back().actions, updated_nodes.front().actions);
    }
    updated_nodes.erase(updated_nodes.begin());
  }

  // Append new nodes and edges to the order.
  for (size_t i = 0; i < updated_nodes.size(); ++i) {
    order.nodes.push_back(updated_nodes[i]);
  }
  const std::vector<vda5050_msgs::Edge>& updated_edges = order_update.GetEdges();
  for (size_t i = 0; i < updated_edges.size(); ++i) {
    order.edges.push_back(updated_edges[i]);
  }

  order.orderUpdateId = order_update.GetOrderUpdateId();
  if (!order_update.GetZoneSetId().empty()) {
    order.zoneSetId = order_update.GetZoneSetId();
  }
}