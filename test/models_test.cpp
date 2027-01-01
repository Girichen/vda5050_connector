#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "models/Order.h"
#include "models/State.h"

namespace {

vda5050_msgs::Action MakeAction(const std::string& id, const std::string& type,
    const std::string& blocking = "NONE") {
  vda5050_msgs::Action a;
  a.actionId = id;
  a.actionType = type;
  a.blockingType = blocking;
  return a;
}

vda5050_msgs::Node MakeNode(const std::string& id, uint32_t seq, bool released, double x = 0.0,
    double y = 0.0, double theta = 0.0, double dev_xy = 0.5, double dev_theta = 0.5,
    const std::string& map_id = "map1") {
  vda5050_msgs::Node n;
  n.nodeId = id;
  n.sequenceId = seq;
  n.released = released;
  n.nodePosition.x = x;
  n.nodePosition.y = y;
  n.nodePosition.theta = theta;
  n.nodePosition.allowedDeviationXY = dev_xy;
  n.nodePosition.allowedDeviationTheta = dev_theta;
  n.nodePosition.mapId = map_id;
  return n;
}

vda5050_msgs::Edge MakeEdge(const std::string& id, uint32_t seq, const std::string& start_id,
    const std::string& end_id, bool released) {
  vda5050_msgs::Edge e;
  e.edgeId = id;
  e.sequenceId = seq;
  e.startNodeId = start_id;
  e.endNodeId = end_id;
  e.released = released;
  return e;
}

vda5050_msgs::Order::ConstPtr MakeOrderPtr(const vda5050_msgs::Order& o) {
  return vda5050_msgs::Order::ConstPtr(new vda5050_msgs::Order(o));
}

}  // namespace

TEST(OrderModel, ValidateSingleNodeOrder) {
  vda5050_msgs::Order msg;
  msg.orderId = "order-single";
  msg.orderUpdateId = 0;
  vda5050_msgs::Node n0 = MakeNode("N0", 0, true);
  n0.actions.push_back(MakeAction("act-0", "startCharging", "SOFT"));
  msg.nodes.push_back(n0);

  Order order(MakeOrderPtr(msg));
  EXPECT_NO_THROW(order.Validate());
  EXPECT_FALSE(order.IsEmpty());
}

TEST(OrderModel, ValidateRejectsMalformedOrders) {
  // Empty orderId
  {
    vda5050_msgs::Order msg;
    msg.nodes.push_back(MakeNode("N0", 0, true));
    Order order(MakeOrderPtr(msg));
    EXPECT_THROW(order.Validate(), std::runtime_error);
  }
  // Empty nodes (must not underflow size_t)
  {
    vda5050_msgs::Order msg;
    msg.orderId = "order-empty";
    Order order(MakeOrderPtr(msg));
    EXPECT_THROW(order.Validate(), std::runtime_error);
  }
  // Unreleased first node
  {
    vda5050_msgs::Order msg;
    msg.orderId = "order-unrel";
    msg.nodes.push_back(MakeNode("N0", 0, false));
    Order order(MakeOrderPtr(msg));
    EXPECT_THROW(order.Validate(), std::runtime_error);
  }
  // Invalid blockingType
  {
    vda5050_msgs::Order msg;
    msg.orderId = "order-block";
    vda5050_msgs::Node n0 = MakeNode("N0", 0, true);
    n0.actions.push_back(MakeAction("a1", "pick", "INVALID"));
    msg.nodes.push_back(n0);
    Order order(MakeOrderPtr(msg));
    EXPECT_THROW(order.Validate(), std::runtime_error);
  }
  // Duplicate actionId
  {
    vda5050_msgs::Order msg;
    msg.orderId = "order-dup";
    vda5050_msgs::Node n0 = MakeNode("N0", 0, true);
    n0.actions.push_back(MakeAction("dup", "beep", "NONE"));
    vda5050_msgs::Node n1 = MakeNode("N1", 2, true);
    n1.actions.push_back(MakeAction("dup", "pick", "HARD"));
    msg.nodes.push_back(n0);
    msg.nodes.push_back(n1);
    msg.edges.push_back(MakeEdge("E0", 1, "N0", "N1", true));
    Order order(MakeOrderPtr(msg));
    EXPECT_THROW(order.Validate(), std::runtime_error);
  }
}

TEST(OrderAndState, AcceptAndUpdateWithHorizon) {
  vda5050_msgs::Order base_msg;
  base_msg.orderId = "ord-1";
  base_msg.orderUpdateId = 0;
  base_msg.zoneSetId = "z1";
  vda5050_msgs::Node n0 = MakeNode("N0", 0, true, 0.0, 0.0);
  vda5050_msgs::Node n1 = MakeNode("N1", 2, true, 1.0, 0.0);
  n1.actions.push_back(MakeAction("act-n1", "pick", "SOFT"));
  vda5050_msgs::Node n2 = MakeNode("N2", 4, false, 2.0, 0.0);
  n2.actions.push_back(MakeAction("act-old-h", "beep", "NONE"));
  vda5050_msgs::Edge e0 = MakeEdge("E0", 1, "N0", "N1", true);
  e0.actions.push_back(MakeAction("act-e0", "lights", "NONE"));
  vda5050_msgs::Edge e1 = MakeEdge("E1", 3, "N1", "N2", false);
  e1.actions.push_back(MakeAction("act-old-eh", "horn", "NONE"));
  base_msg.nodes = {n0, n1, n2};
  base_msg.edges = {e0, e1};

  Order current(MakeOrderPtr(base_msg));
  ASSERT_NO_THROW(current.Validate());

  State state;
  state.AcceptNewOrder(current);
  EXPECT_EQ(state.GetNodeStates().size(), 3u);
  EXPECT_EQ(state.GetEdgeStates().size(), 2u);
  EXPECT_EQ(state.GetActionStates().size(), 4u);
  EXPECT_TRUE(state.HasActiveOrder(current));

  // Order update stitching at N1 (seq 2), releasing E1b -> N2b
  vda5050_msgs::Order upd_msg;
  upd_msg.orderId = "ord-1";
  upd_msg.orderUpdateId = 1;
  vda5050_msgs::Node un1 = MakeNode("N1", 2, true, 1.0, 0.0);
  un1.actions.push_back(MakeAction("act-stitch", "beep", "NONE"));
  vda5050_msgs::Node un2 = MakeNode("N2b", 4, true, 2.5, 0.0);
  un2.actions.push_back(MakeAction("act-n2b", "drop", "HARD"));
  vda5050_msgs::Edge ue1 = MakeEdge("E1b", 3, "N1", "N2b", true);
  upd_msg.nodes = {un1, un2};
  upd_msg.edges = {ue1};

  Order update(MakeOrderPtr(upd_msg));
  ASSERT_NO_THROW(update.Validate());
  ASSERT_NO_THROW(state.ValidateUpdateBase(update));

  state.UpdateOrder(current, update);
  current.UpdateOrder(update);

  // Stitching node N1 must not be duplicated.
  ASSERT_EQ(current.GetNodes().size(), 3u);
  EXPECT_EQ(current.GetNodes()[0].nodeId, "N0");
  EXPECT_EQ(current.GetNodes()[1].nodeId, "N1");
  EXPECT_EQ(current.GetNodes()[2].nodeId, "N2b");
  EXPECT_EQ(current.GetOrderUpdateId(), 1u);

  ASSERT_EQ(state.GetNodeStates().size(), 3u);
  EXPECT_EQ(state.GetEdgeStates().size(), 2u);
  // Old horizon actions removed, new stitching + N2b actions added.
  EXPECT_FALSE(state.HasActionState("act-old-h"));
  EXPECT_FALSE(state.HasActionState("act-old-eh"));
  EXPECT_TRUE(state.HasActionState("act-n1"));
  EXPECT_TRUE(state.HasActionState("act-e0"));
  EXPECT_TRUE(state.HasActionState("act-stitch"));
  EXPECT_TRUE(state.HasActionState("act-n2b"));
}

TEST(StateModel, RangeChecksAndOrderStateMerge) {
  State state;
  EXPECT_FALSE(state.SetBatteryCharge(-1.0));
  EXPECT_FALSE(state.SetBatteryCharge(101.0));
  EXPECT_FALSE(state.SetBatteryCharge(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_TRUE(state.SetBatteryCharge(75.5));

  EXPECT_FALSE(state.SetLocalizationScore(-0.1));
  EXPECT_FALSE(state.SetLocalizationScore(1.5));
  EXPECT_TRUE(state.SetLocalizationScore(0.9));

  vda5050_msgs::SafetyState bad_safety;
  bad_safety.eStop = "BOGUS";
  EXPECT_FALSE(state.SetSafetyState(bad_safety));

  vda5050_msgs::Action a = MakeAction("a-1", "pick", "SOFT");
  EXPECT_TRUE(state.AddOrUpdateActionState(a, "RUNNING", "lifting"));
  EXPECT_TRUE(state.SetActionState("a-1", "pick", "FINISHED", "done"));
  EXPECT_FALSE(state.SetActionState("a-1", "pick", "INVALID_STATUS"));

  // OrderState omitting actionStates must not wipe existing actionStates.
  vda5050_msgs::State partial_order_state;
  partial_order_state.orderId = "ord-x";
  partial_order_state.orderUpdateId = 2;
  partial_order_state.lastNodeId = "N5";
  partial_order_state.lastNodeSequenceId = 10;
  state.SetOrderState(partial_order_state);
  EXPECT_EQ(state.GetActionStates().size(), 1u);
  EXPECT_EQ(state.GetActionStates()[0].actionStatus, "FINISHED");
  EXPECT_EQ(state.GetActionStates()[0].resultDescription, "done");
}

TEST(StateModel, HasActiveOrderChecksEdgeActions) {
  vda5050_msgs::Order msg;
  msg.orderId = "ord-edge";
  msg.nodes = {MakeNode("N0", 0, true), MakeNode("N1", 2, true)};
  vda5050_msgs::Edge e0 = MakeEdge("E0", 1, "N0", "N1", true);
  e0.actions.push_back(MakeAction("ea-1", "horn", "NONE"));
  msg.edges = {e0};

  Order order(MakeOrderPtr(msg));
  State state;
  state.AcceptNewOrder(order);
  state.ClearOrderNodesAndEdges();

  EXPECT_TRUE(state.HasActiveOrder(order));
  state.FailPendingOrderActions("", "cancelled");
  EXPECT_FALSE(state.HasActiveOrder(order));
}

TEST(StateModel, DeviationRangeRespectsDefaultsAndMapId) {
  State state;
  state.SetAGVPosition(1.0, 2.0, 0.0);
  state.SetMapId("mapA");
  state.SetPositionInitialized(true);

  // Unset allowedDeviationXY/Theta (0.0) should use defaults.
  vda5050_msgs::Node n_unset = MakeNode("N0", 0, true, 1.3, 2.0, 0.1, 0.0, 0.0, "mapA");
  EXPECT_TRUE(state.InDeviationRange(n_unset, 0.5, 0.5, true, true));

  // Mismatched mapId rejected when check_map_id is true.
  vda5050_msgs::Node n_wrong_map = MakeNode("N1", 0, true, 1.0, 2.0, 0.0, 1.0, 1.0, "mapB");
  EXPECT_FALSE(state.InDeviationRange(n_wrong_map, 0.5, 0.5, true, true));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
