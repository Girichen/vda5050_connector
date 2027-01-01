/*
 * Copyright 2022 Technical University of Munich, Chair of Materials Handling,
 * Material Flow, Logistics – All Rights Reserved
 *
 * You may use, distribute and modify this code under the terms of the 3-clause
 * BSD license. You should have received a copy of that license with this file.
 * If not, please write to {kontakt.fml@ed.tum.de}.
 */

#ifndef ACTION_CLIENT_H
#define ACTION_CLIENT_H

#include <ros/ros.h>
#include <deque>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/Bool.h"
#include "std_msgs/String.h"
#include "vda5050_msgs/Action.h"
#include "vda5050_msgs/ActionState.h"
#include "vda5050_msgs/InstantAction.h"
#include "vda5050_msgs/Order.h"
#include "vda5050node.h"

/**
 * Stores information about a single action.
 */
struct ActionElement {
  std::string orderId;           /**< Unique ID to identify the related order. */
  std::string actionId;          /**< Unique ID to identify the action. */
  std::string actionType;        /**< Identifies the function of the action. */
  std::string actionDescription; /**< Additional information on the action. */
  std::vector<vda5050_msgs::ActionParameter> actionParameters; /**< Action parameters. */
  std::string state;             /**< State of the action. */
  std::string blockingType;      /**< Blocking type of the action, Enum {NONE, SOFT, HARD}. */
  bool sentToAgv{false};         /**< True if the action was sent to the AGV. */
  bool pausedByInstantAction{false}; /**< True if paused due to an instant action. */

  bool operator==(const ActionElement& s) const { return actionId == s.actionId; }
  bool operator!=(const ActionElement& s) const { return !operator==(s); }

  ActionElement(const vda5050_msgs::Action* incomingAction, const std::string& incomingOrderId,
      const std::string& state);

  bool compareActionId(const std::string& actionId2comp) const;

  std::string getActionId() const;

  std::string getActionType() const;

  vda5050_msgs::Action packAction() const;
};

/**
 * Struct to connect actions to cancel with their respective order ID.
 */
struct orderToCancel {
  std::string orderIdToCancel; /**< Order ID to cancel (empty means cancel all active orders). */
  std::string iActionId;       /**< ID of the instant action that triggered the cancellation. */
  std::vector<std::weak_ptr<ActionElement>> actionsToCancel; /**< Active actions being cancelled. */
  bool allActionsCancelledSent{false}; /**< Ensures allActionsCancelled is sent only once. */
};

/**
 * Daemon for processing of VDA 5050 action messages.
 */
class ActionClient : public VDA5050Node {
 private:
  std::map<std::string, std::shared_ptr<ros::Publisher>>
      messagePublisher; /**< Publishers keyed by short topic key. */

  std::vector<ros::Subscriber>
      subscribers; /**< Keeps all ROS subscribers alive for the lifetime of the node. */

  std::vector<std::shared_ptr<ActionElement>>
      activeActionsList; /**< Tracks all active actions. */

  std::vector<orderToCancel>
      orderCancellations; /**< Tracks orders currently being cancelled. */

  ros::Subscriber orderActionSub;
  ros::Subscriber orderTriggerSub;
  ros::Subscriber orderCancelSub;

  ros::Publisher actionStatesPub;
  ros::Publisher orderCancelPub;
  ros::Publisher allActionsCancelledPub;

  bool isDriving{false};
  bool pausedByInstantAction{false};
  bool pausedByAgv{false};

  template <typename MsgT>
  bool PublishIfReady(const std::string& key, const MsgT& msg) const {
    std::map<std::string, std::shared_ptr<ros::Publisher>>::const_iterator it =
        messagePublisher.find(key);
    if (it == messagePublisher.end() || !it->second) {
      return false;
    }
    it->second->publish(msg);
    return true;
  }

  void PublishActionState(const std::string& action_id, const std::string& action_type,
      const std::string& status, const std::string& result_desc);

  bool DispatchFrontAction(std::deque<vda5050_msgs::Action>* queue);

  bool HasRunningOrInitializingAction() const;

  bool HasHardBlockingRunningAction() const;

  bool RemoveActiveActionById(const std::string& action_id);

 protected:
  std::deque<vda5050_msgs::Action> orderActionQueue;
  std::deque<vda5050_msgs::Action> instantActionQueue;
  std::vector<std::string> ordersSucCancelled;

 public:
  ActionClient();

  void LinkPublishTopics(ros::NodeHandle* nh);

  void LinkSubscriptionTopics(ros::NodeHandle* nh);

  void OrderActionCallback(const vda5050_msgs::Order::ConstPtr& msg);

  void OrderTriggerCallback(const std_msgs::String& msg);

  void OrderCancelCallback(const std_msgs::String& msg);

  void InstantActionsCallback(const vda5050_msgs::InstantAction::ConstPtr& msg);

  void AgvActionStateCallback(const vda5050_msgs::ActionState::ConstPtr& msg);

  void DrivingCallback(const std_msgs::Bool::ConstPtr& msg);

  void AddActionToList(
      const vda5050_msgs::Action* incomingAction, const std::string& orderId,
      const std::string& state);

  bool CheckDriving();

  std::vector<std::shared_ptr<ActionElement>> GetRunningActions() const;

  std::vector<std::shared_ptr<ActionElement>> GetRunningPausedActions() const;

  std::vector<std::shared_ptr<ActionElement>> GetActionsToCancel(
      const std::string& orderIdToCancel) const;

  std::shared_ptr<ActionElement> FindAction(const std::string& actionId) const;

  void UpdateActions();
};

#endif
