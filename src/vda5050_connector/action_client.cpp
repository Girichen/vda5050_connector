/*
 * Copyright 2022 Technical University of Munich, Chair of Materials Handling,
 * Material Flow, Logistics – All Rights Reserved
 *
 * You may use, distribute and modify this code under the terms of the 3-clause
 * BSD license. You should have received a copy of that license with this file.
 * If not, please write to {kontakt.fml@ed.tum.de}.
 */

#include "vda5050_connector/action_client.h"

#include <algorithm>
#include "utils/utils.h"

using namespace connector_utils;

/*--------------------------------ActionElement---------------------------------------------------*/

ActionElement::ActionElement(const vda5050_msgs::Action* incomingAction,
    const std::string& incomingOrderId, const std::string& newState)
    : orderId(incomingOrderId),
      actionId(incomingAction->actionId),
      actionType(incomingAction->actionType),
      actionDescription(incomingAction->actionDescription),
      actionParameters(incomingAction->actionParameters),
      state(newState),
      blockingType(incomingAction->blockingType),
      sentToAgv(false),
      pausedByInstantAction(false) {}

bool ActionElement::compareActionId(const std::string& actionId2comp) const {
  return actionId == actionId2comp;
}

std::string ActionElement::getActionId() const { return actionId; }

std::string ActionElement::getActionType() const { return actionType; }

vda5050_msgs::Action ActionElement::packAction() const {
  vda5050_msgs::Action msg;
  msg.actionId = actionId;
  msg.blockingType = blockingType;
  msg.actionType = actionType;
  msg.actionDescription = actionDescription;
  msg.actionParameters = actionParameters;
  return msg;
}

/*--------------------------------ActionClient----------------------------------------------------*/

ActionClient::ActionClient()
    : isDriving(false), pausedByInstantAction(false), pausedByAgv(false) {
  LinkPublishTopics(&(this->nh));
  LinkSubscriptionTopics(&(this->nh));
}

void ActionClient::LinkPublishTopics(ros::NodeHandle* nh) {
  std::map<std::string, std::string> topicList =
      GetTopicList(ros::this_node::getName() + "/publish_topics");

  for (const auto& elem : topicList) {
    if (CheckParamIncludes(elem.first, "actionToAgv")) {
      messagePublisher["actionToAgv"] =
          std::make_shared<ros::Publisher>(nh->advertise<vda5050_msgs::Action>(elem.second, 1000));
    } else if (CheckParamIncludes(elem.first, "agvActionCancel")) {
      messagePublisher["agvActionCancel"] =
          std::make_shared<ros::Publisher>(nh->advertise<std_msgs::String>(elem.second, 1000));
    } else if (CheckParamIncludes(elem.first, "prActions")) {
      messagePublisher["prActions"] =
          std::make_shared<ros::Publisher>(nh->advertise<std_msgs::String>(elem.second, 1000));
    } else if (CheckParamIncludes(elem.first, "prDriving")) {
      messagePublisher["prDriving"] =
          std::make_shared<ros::Publisher>(nh->advertise<std_msgs::String>(elem.second, 1000));
    } else if (CheckParamIncludes(elem.first, "actionStates")) {
      actionStatesPub = nh->advertise<vda5050_msgs::ActionState>(elem.second, 1000);
      messagePublisher["actionStates"] = std::make_shared<ros::Publisher>(actionStatesPub);
    } else if (CheckParamIncludes(elem.first, "orderCancel")) {
      orderCancelPub = nh->advertise<std_msgs::String>(elem.second, 1000);
      messagePublisher["orderCancel"] = std::make_shared<ros::Publisher>(orderCancelPub);
    } else if (CheckParamIncludes(elem.first, "allActionsCancelled")) {
      allActionsCancelledPub = nh->advertise<std_msgs::String>(elem.second, 1000);
      messagePublisher["allActionsCancelled"] =
          std::make_shared<ros::Publisher>(allActionsCancelledPub);
    }
  }
}

void ActionClient::LinkSubscriptionTopics(ros::NodeHandle* nh) {
  std::map<std::string, std::string> topicList =
      GetTopicList(ros::this_node::getName() + "/subscribe_topics");

  for (const auto& elem : topicList) {
    if (CheckParamIncludes(elem.first, "instantAction") ||
        CheckParamIncludes(elem.first, "instant_action")) {
      subscribers.push_back(
          nh->subscribe(elem.second, 1000, &ActionClient::InstantActionsCallback, this));
    } else if (CheckParamIncludes(elem.first, "agvActionState")) {
      subscribers.push_back(
          nh->subscribe(elem.second, 1000, &ActionClient::AgvActionStateCallback, this));
    } else if (CheckParamIncludes(elem.first, "driving")) {
      subscribers.push_back(nh->subscribe(elem.second, 1000, &ActionClient::DrivingCallback, this));
    } else if (CheckParamIncludes(elem.first, "order")) {
      orderActionSub = nh->subscribe(elem.second, 1000, &ActionClient::OrderActionCallback, this);
    } else if (CheckParamIncludes(elem.first, "orderTrigger")) {
      orderTriggerSub =
          nh->subscribe(elem.second, 1000, &ActionClient::OrderTriggerCallback, this);
    } else if (CheckParamIncludes(elem.first, "orderCancelResponse")) {
      orderCancelSub = nh->subscribe(elem.second, 1000, &ActionClient::OrderCancelCallback, this);
    }
  }
}

void ActionClient::PublishActionState(const std::string& action_id, const std::string& action_type,
    const std::string& status, const std::string& result_desc) {
  vda5050_msgs::ActionState state_msg;
  state_msg.actionId = action_id;
  state_msg.actionType = action_type;
  state_msg.actionStatus = status;
  state_msg.resultDescription = result_desc;
  PublishIfReady("actionStates", state_msg);
}

bool ActionClient::RemoveActiveActionById(const std::string& action_id) {
  const size_t before = activeActionsList.size();
  activeActionsList.erase(std::remove_if(activeActionsList.begin(), activeActionsList.end(),
                              [&](const std::shared_ptr<ActionElement>& elem) {
                                return elem && elem->compareActionId(action_id);
                              }),
      activeActionsList.end());
  return activeActionsList.size() != before;
}

bool ActionClient::HasRunningOrInitializingAction() const {
  for (size_t i = 0; i < activeActionsList.size(); ++i) {
    const std::shared_ptr<ActionElement>& elem = activeActionsList[i];
    if (!elem) {
      continue;
    }
    if (elem->state == "RUNNING" || elem->state == "INITIALIZING") {
      return true;
    }
  }
  return false;
}

bool ActionClient::HasHardBlockingRunningAction() const {
  for (size_t i = 0; i < activeActionsList.size(); ++i) {
    const std::shared_ptr<ActionElement>& elem = activeActionsList[i];
    if (!elem) {
      continue;
    }
    if ((elem->state == "RUNNING" || elem->state == "INITIALIZING") &&
        elem->blockingType == "HARD") {
      return true;
    }
  }
  return false;
}

bool ActionClient::DispatchFrontAction(std::deque<vda5050_msgs::Action>* queue) {
  if (queue == nullptr || queue->empty()) {
    return false;
  }

  vda5050_msgs::Action action_msg = queue->front();
  std::shared_ptr<ActionElement> elem = FindAction(action_msg.actionId);
  if (!elem) {
    ROS_WARN("Dropping queued action '%s' not found in activeActionsList.",
        action_msg.actionId.c_str());
    queue->pop_front();
    return false;
  }

  elem->sentToAgv = true;
  PublishIfReady("actionToAgv", action_msg);
  queue->pop_front();
  return true;
}

void ActionClient::OrderActionCallback(const vda5050_msgs::Order::ConstPtr& msg) {
  if (!msg) {
    return;
  }

  for (size_t i = 0; i < msg->nodes.size(); ++i) {
    const std::vector<vda5050_msgs::Action>& actions = msg->nodes[i].actions;
    for (size_t j = 0; j < actions.size(); ++j) {
      if (!actions[j].actionId.empty() && !FindAction(actions[j].actionId)) {
        AddActionToList(&actions[j], msg->orderId, "WAITING");
      }
    }
  }
  for (size_t i = 0; i < msg->edges.size(); ++i) {
    const std::vector<vda5050_msgs::Action>& actions = msg->edges[i].actions;
    for (size_t j = 0; j < actions.size(); ++j) {
      if (!actions[j].actionId.empty() && !FindAction(actions[j].actionId)) {
        AddActionToList(&actions[j], msg->orderId, "WAITING");
      }
    }
  }
}

void ActionClient::OrderTriggerCallback(const std_msgs::String& msg) {
  std::shared_ptr<ActionElement> activeAction = FindAction(msg.data);
  if (!activeAction) {
    ROS_WARN("Action to trigger not found: %s", msg.data.c_str());
    return;
  }

  for (size_t i = 0; i < orderActionQueue.size(); ++i) {
    if (orderActionQueue[i].actionId == msg.data) {
      ROS_WARN("Duplicate trigger ignored for action: %s", msg.data.c_str());
      return;
    }
  }

  orderActionQueue.push_back(activeAction->packAction());
  ROS_INFO("Found Action to trigger: %s", msg.data.c_str());
}

void ActionClient::OrderCancelCallback(const std_msgs::String& msg) {
  ordersSucCancelled.push_back(msg.data);
}

void ActionClient::InstantActionsCallback(const vda5050_msgs::InstantAction::ConstPtr& msg) {
  if (!msg) {
    return;
  }

  for (size_t i = 0; i < msg->actions.size(); ++i) {
    const vda5050_msgs::Action& iaction = msg->actions[i];
    if (iaction.actionId.empty()) {
      ROS_WARN("Ignoring instantAction with empty actionId.");
      continue;
    }
    if (FindAction(iaction.actionId)) {
      continue;
    }
    if (iaction.actionType.empty() || !IsValidBlockingType(iaction.blockingType)) {
      PublishActionState(
          iaction.actionId, iaction.actionType, "FAILED", "Invalid action type or blockingType");
      continue;
    }

    if (iaction.actionType == "stateRequest") {
      PublishActionState(iaction.actionId, iaction.actionType, "FINISHED", "State published");
      continue;
    }

    AddActionToList(&iaction, "Instant", "WAITING");

    if (iaction.actionType == "cancelOrder") {
      // VDA5050 v2.0 / openTCS cancelOrder carries no required orderId parameter.
      std::string orderIdToCancel;
      for (size_t p = 0; p < iaction.actionParameters.size(); ++p) {
        if (iaction.actionParameters[p].key == "orderId") {
          orderIdToCancel = iaction.actionParameters[p].value;
          break;
        }
      }

      std::vector<std::shared_ptr<ActionElement>> actionsToCancel =
          GetActionsToCancel(orderIdToCancel);
      std::vector<std::weak_ptr<ActionElement>> remainingToCancel;

      for (size_t c = 0; c < actionsToCancel.size(); ++c) {
        std::shared_ptr<ActionElement> cAction = actionsToCancel[c];
        if (!cAction) {
          continue;
        }
        const std::string target_id = cAction->getActionId();
        const std::string target_type = cAction->getActionType();

        if (cAction->state == "WAITING" && !cAction->sentToAgv) {
          orderActionQueue.erase(
              std::remove_if(orderActionQueue.begin(), orderActionQueue.end(),
                  [&](const vda5050_msgs::Action& orderAction) {
                    return orderAction.actionId == target_id;
                  }),
              orderActionQueue.end());

          PublishActionState(target_id, target_type, "FAILED", "order cancelled");
          RemoveActiveActionById(target_id);
        } else {
          std_msgs::String cancel_msg;
          cancel_msg.data = target_id;
          PublishIfReady("agvActionCancel", cancel_msg);
          remainingToCancel.push_back(cAction);
        }
      }

      orderToCancel newOrderToCancel;
      newOrderToCancel.orderIdToCancel = orderIdToCancel;
      newOrderToCancel.iActionId = iaction.actionId;
      newOrderToCancel.allActionsCancelledSent = false;
      newOrderToCancel.actionsToCancel = remainingToCancel;
      orderCancellations.push_back(newOrderToCancel);

      std_msgs::String cancelOrderMsg;
      cancelOrderMsg.data = orderIdToCancel;
      PublishIfReady("orderCancel", cancelOrderMsg);
    } else if (iaction.actionType == "startPause") {
      pausedByInstantAction = true;
      for (size_t a = 0; a < activeActionsList.size(); ++a) {
        if (activeActionsList[a] && activeActionsList[a]->state == "RUNNING") {
          activeActionsList[a]->pausedByInstantAction = true;
        }
      }
      std_msgs::String pause_msg;
      pause_msg.data = "PAUSE";
      PublishIfReady("prActions", pause_msg);
      PublishIfReady("prDriving", pause_msg);
      instantActionQueue.push_back(iaction);
      PublishActionState(iaction.actionId, iaction.actionType, "WAITING", "");
    } else if (iaction.actionType == "stopPause") {
      pausedByInstantAction = false;
      for (size_t a = 0; a < activeActionsList.size(); ++a) {
        if (activeActionsList[a]) {
          activeActionsList[a]->pausedByInstantAction = false;
        }
      }
      if (!pausedByAgv) {
        std_msgs::String resume_msg;
        resume_msg.data = "RESUME";
        PublishIfReady("prActions", resume_msg);
        PublishIfReady("prDriving", resume_msg);
      }
      instantActionQueue.push_back(iaction);
      PublishActionState(iaction.actionId, iaction.actionType, "WAITING", "");
    } else {
      instantActionQueue.push_back(iaction);
      PublishActionState(iaction.actionId, iaction.actionType, "WAITING", "");
    }
  }
}

void ActionClient::AgvActionStateCallback(const vda5050_msgs::ActionState::ConstPtr& msg) {
  if (!msg || msg->actionId.empty() || !IsValidActionStatus(msg->actionStatus)) {
    return;
  }

  PublishIfReady("actionStates", *msg);

  std::shared_ptr<ActionElement> actionToUpdate = FindAction(msg->actionId);
  if (!actionToUpdate) {
    ROS_WARN("Action to update not found: %s", msg->actionId.c_str());
    return;
  }

  if (msg->actionStatus == "WAITING" || msg->actionStatus == "INITIALIZING" ||
      msg->actionStatus == "RUNNING" || msg->actionStatus == "PAUSED") {
    actionToUpdate->state = msg->actionStatus;
    if (msg->actionStatus == "PAUSED" && !pausedByInstantAction) {
      pausedByAgv = true;
    } else if (msg->actionStatus == "RUNNING" && !pausedByInstantAction) {
      pausedByAgv = false;
    }
  } else if (msg->actionStatus == "FINISHED") {
    if (actionToUpdate->blockingType != "NONE" && !pausedByInstantAction && !pausedByAgv) {
      std_msgs::String resumeMsg;
      resumeMsg.data = "RESUME";
      PublishIfReady("prDriving", resumeMsg);
    }
    RemoveActiveActionById(msg->actionId);
  } else if (msg->actionStatus == "FAILED") {
    if (actionToUpdate->blockingType != "NONE" && !pausedByInstantAction && !pausedByAgv) {
      std_msgs::String resumeMsg;
      resumeMsg.data = "RESUME";
      PublishIfReady("prDriving", resumeMsg);
    }
    const std::string failed_order_id = actionToUpdate->orderId;
    RemoveActiveActionById(msg->actionId);

    if (failed_order_id != "Instant") {
      std_msgs::String cancelMsg;
      cancelMsg.data = failed_order_id;
      PublishIfReady("orderCancel", cancelMsg);
    }
  }
}

void ActionClient::DrivingCallback(const std_msgs::Bool::ConstPtr& msg) {
  if (!msg) {
    return;
  }
  isDriving = msg->data;
}

void ActionClient::AddActionToList(const vda5050_msgs::Action* incomingAction,
    const std::string& orderId, const std::string& state) {
  if (!incomingAction) {
    return;
  }
  std::shared_ptr<ActionElement> newAction =
      std::make_shared<ActionElement>(incomingAction, orderId, state);
  activeActionsList.push_back(newAction);
}

bool ActionClient::CheckDriving() {
  if (isDriving) {
    std_msgs::String pauseMsg;
    pauseMsg.data = "PAUSE";
    PublishIfReady("prDriving", pauseMsg);
    return false;
  }
  return true;
}

std::vector<std::shared_ptr<ActionElement>> ActionClient::GetRunningActions() const {
  std::vector<std::shared_ptr<ActionElement>> runningActions;
  for (size_t i = 0; i < activeActionsList.size(); ++i) {
    if (activeActionsList[i] && activeActionsList[i]->state == "RUNNING") {
      runningActions.push_back(activeActionsList[i]);
    }
  }
  return runningActions;
}

std::vector<std::shared_ptr<ActionElement>> ActionClient::GetRunningPausedActions() const {
  std::vector<std::shared_ptr<ActionElement>> runningPausedActions;
  for (size_t i = 0; i < activeActionsList.size(); ++i) {
    if (activeActionsList[i] &&
        (activeActionsList[i]->state == "RUNNING" || activeActionsList[i]->state == "PAUSED")) {
      runningPausedActions.push_back(activeActionsList[i]);
    }
  }
  return runningPausedActions;
}

std::vector<std::shared_ptr<ActionElement>> ActionClient::GetActionsToCancel(
    const std::string& orderIdToCancel) const {
  std::vector<std::shared_ptr<ActionElement>> actionsToCancel;
  for (size_t i = 0; i < activeActionsList.size(); ++i) {
    const std::shared_ptr<ActionElement>& elem = activeActionsList[i];
    if (!elem || elem->orderId == "Instant") {
      continue;
    }
    if (orderIdToCancel.empty() || elem->orderId == orderIdToCancel) {
      actionsToCancel.push_back(elem);
    }
  }
  return actionsToCancel;
}

std::shared_ptr<ActionElement> ActionClient::FindAction(const std::string& actionId) const {
  for (size_t i = 0; i < activeActionsList.size(); ++i) {
    if (activeActionsList[i] && activeActionsList[i]->compareActionId(actionId)) {
      return activeActionsList[i];
    }
  }
  return nullptr;
}

void ActionClient::UpdateActions() {
  // 1. Order cancellations take highest priority and block new actions.
  if (!orderCancellations.empty()) {
    std::vector<std::string> finished_cancel_action_ids;

    for (size_t i = 0; i < orderCancellations.size(); ++i) {
      orderToCancel& orderCan = orderCancellations[i];

      orderCan.actionsToCancel.erase(
          std::remove_if(orderCan.actionsToCancel.begin(), orderCan.actionsToCancel.end(),
              [](const std::weak_ptr<ActionElement>& p) { return p.expired(); }),
          orderCan.actionsToCancel.end());

      if (!orderCan.actionsToCancel.empty()) {
        continue;
      }

      if (!orderCan.allActionsCancelledSent) {
        std_msgs::String allActionsCancelledMsg;
        allActionsCancelledMsg.data = orderCan.orderIdToCancel;
        PublishIfReady("allActionsCancelled", allActionsCancelledMsg);
        orderCan.allActionsCancelledSent = true;
      }

      std::vector<std::string>::iterator orderCancelled =
          std::find_if(ordersSucCancelled.begin(), ordersSucCancelled.end(),
              [&](const std::string& orderCanc) {
                return orderCan.orderIdToCancel.empty() || orderCan.orderIdToCancel == orderCanc;
              });

      if (orderCancelled != ordersSucCancelled.end()) {
        std::shared_ptr<ActionElement> cancelAction = FindAction(orderCan.iActionId);
        if (cancelAction) {
          PublishActionState(
              cancelAction->getActionId(), cancelAction->getActionType(), "FINISHED", "");
          RemoveActiveActionById(cancelAction->getActionId());
        } else {
          ROS_ERROR_STREAM("Cancel instant action not found in activeActionsList: "
                           << orderCan.iActionId);
        }

        ordersSucCancelled.erase(orderCancelled);
        finished_cancel_action_ids.push_back(orderCan.iActionId);
      }
    }

    for (size_t i = 0; i < finished_cancel_action_ids.size(); ++i) {
      const std::string& done_id = finished_cancel_action_ids[i];
      orderCancellations.erase(std::remove_if(orderCancellations.begin(), orderCancellations.end(),
                                   [&](const orderToCancel& oc) { return oc.iActionId == done_id; }),
          orderCancellations.end());
    }
    return;
  }

  // 2. Instant action queue.
  if (!instantActionQueue.empty()) {
    const std::string& nextBlockType = instantActionQueue.front().blockingType;
    const bool hard_running = HasHardBlockingRunningAction();
    const bool any_running = HasRunningOrInitializingAction();

    if (nextBlockType == "NONE") {
      if (!hard_running) {
        DispatchFrontAction(&instantActionQueue);
      }
    } else if (nextBlockType == "SOFT") {
      if (!hard_running && CheckDriving()) {
        DispatchFrontAction(&instantActionQueue);
      }
    } else if (nextBlockType == "HARD") {
      if (any_running) {
        std_msgs::String pause_msg;
        pause_msg.data = "PAUSE";
        PublishIfReady("prActions", pause_msg);
      }
      if (!any_running && CheckDriving()) {
        DispatchFrontAction(&instantActionQueue);
      }
    } else {
      DispatchFrontAction(&instantActionQueue);
    }
    return;
  }

  // 3. Order action queue.
  if (!orderActionQueue.empty()) {
    if (pausedByInstantAction || pausedByAgv) {
      return;
    }

    std::vector<std::shared_ptr<ActionElement>> runningPausedActions = GetRunningPausedActions();
    bool resumed_any = false;
    for (size_t i = 0; i < runningPausedActions.size(); ++i) {
      if (runningPausedActions[i]->state == "PAUSED" &&
          !runningPausedActions[i]->pausedByInstantAction) {
        std_msgs::String resume_msg;
        resume_msg.data = "RESUME";
        PublishIfReady("prActions", resume_msg);
        resumed_any = true;
      }
    }
    if (resumed_any) {
      return;
    }

    const std::string& nextBlockType = orderActionQueue.front().blockingType;
    const bool hard_running = HasHardBlockingRunningAction();
    const bool any_running = HasRunningOrInitializingAction();

    if (nextBlockType == "NONE") {
      if (!hard_running) {
        DispatchFrontAction(&orderActionQueue);
      }
    } else if (nextBlockType == "SOFT") {
      if (!hard_running && CheckDriving()) {
        DispatchFrontAction(&orderActionQueue);
      }
    } else if (nextBlockType == "HARD") {
      if (!any_running && CheckDriving()) {
        DispatchFrontAction(&orderActionQueue);
      }
    }
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "action_client");

  ActionClient action_client;
  ros::Rate rate(10.0);

  while (ros::ok()) {
    action_client.UpdateActions();
    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}
