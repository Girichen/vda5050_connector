#ifndef STATE_H
#define STATE_H

#include <boost/optional.hpp>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>
#include "models/Order.h"
#include "vda5050_msgs/InteractionZoneStates.h"
#include "vda5050_msgs/Node.h"
#include "vda5050_msgs/State.h"
#include "vda5050_msgs/Visualization.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/**
 * @brief Wrapper class to add functionalities to the VDA 5050 State messages.
 *
 */
class State {
 public:
  /**
   * @brief Default constructor for the State.
   *
   */
  State();

  /**
   * @brief Accepts an order by clearing all state arrays, setting the nodeStates, edgeStates and
   * actionStates (for both nodes and edges).
   *
   * The orderId and orderUpdateId are also updated.
   *
   * @param new_order
   */
  void AcceptNewOrder(const Order& new_order);

  /**
   * @brief Checks if the state has an order that is currently being executed.
   *
   * @return true
   * @return false
   */
  bool HasActiveOrder(const Order& current_order) const;

  /**
   * @brief Checks if the order update correctly continues on the previous order by comparing the
   * last node in the base (or lastNodeId if base is empty) against the received update.
   *
   * @param order_update
   */
  void ValidateUpdateBase(const Order& order_update) const;

  /**
   * @brief Adds the new nodes, edges and actions from an order update to the state message.
   *
   * Clears horizon before appending the update.
   *
   * @param current_order
   * @param order_update
   */
  void UpdateOrder(const Order& current_order, const Order& order_update);

  /**
   * @brief Clears remaining nodeStates and edgeStates and resets newBaseRequest and distance.
   */
  void ClearOrderNodesAndEdges();

  /**
   * @brief Marks all non-terminal actionStates (except exclude_action_id) as FAILED.
   */
  void FailPendingOrderActions(
      const std::string& exclude_action_id, const std::string& reason);

  /**
   * @brief Checks if an actionState with the given actionId already exists.
   */
  bool HasActionState(const std::string& action_id) const;

  /**
   * @brief Adds a new ActionState if absent, or updates status/description if already present.
   */
  bool AddOrUpdateActionState(const vda5050_msgs::Action& action, const std::string& status,
      const std::string& result_description = "");

  /**
   * @brief Checks if all provided actions are either absent or in a terminal state (FINISHED/FAILED).
   */
  bool AreActionsTerminal(const std::vector<vda5050_msgs::Action>& actions) const;

  /**
   * @brief Updates an existing ActionState matched by actionId (and actionType when both are non-empty).
   */
  bool SetActionState(const std::string& actionId, const std::string& actionType,
      const std::string& actionStatus, const std::string& resultDescription = "",
      const std::string& actionDescription = "");

  /**
   * @brief Searches in the current state for the last released node in the order.
   *
   * @return Optional value that contains the last node in the base if it was found.
   */
  boost::optional<vda5050_msgs::NodeState> GetLastNodeInBase() const;

  /**
   * @brief Appends the provided error to the list of errors in the state message. If an error type
   * already exists, it is replaced with the provided error.
   *
   * @param error
   */
  void AppendError(const vda5050_msgs::Error& error);

  /**
   * @brief Removes all errors from the errors list matching the given error type.
   *
   * @param error_type
   */
  void ClearErrorWithType(const std::string& error_type);

  /**
   * @brief Removes all errors from the state message.
   */
  inline void ClearAllErrors() { state.errors.clear(); }

  /**
   * @brief Create a Visualization message from the current state message.
   *
   * @return vda5050_msgs::Visualization
   */
  vda5050_msgs::Visualization CreateVisualizationMsg() const;

  /**
   * @brief Tests if the robot's position is within the deviation range of the provided node.
   */
  bool InDeviationRange(const vda5050_msgs::Node& node, double default_dev_xy = 0.5,
      double default_dev_theta = M_PI, bool check_map_id = true,
      bool require_pos_init = false) const;

  /**
   * @brief Tests if the robot's position is within the deviation range of the provided node position.
   */
  bool InDeviationRange(const vda5050_msgs::NodePosition& node_pos, double default_dev_xy = 0.5,
      double default_dev_theta = M_PI, bool check_map_id = true,
      bool require_pos_init = false) const;

  /**
   * @brief Removes the front nodeState if non-empty.
   */
  void PopFrontNodeState();

  /**
   * @brief Removes released edgeStates whose sequenceId is strictly less than seq_id.
   *
   * @return true if any edgeState was removed.
   */
  bool EraseReleasedEdgesBefore(uint32_t seq_id);

  /**
   * @brief Removes a specific edgeState by edgeId and sequenceId.
   *
   * @return true if removed.
   */
  bool EraseEdgeState(const std::string& edge_id, uint32_t seq_id);

  // ----- Getters and Setters -----

  /**
   * @brief Get the State object.
   */
  inline vda5050_msgs::State GetState() const { return state; }

  // Header information.

  inline void SetHeaderId(const int header_id) { state.headerId = header_id; }

  inline void SetTimestamp(const std::string& timestamp) { state.timestamp = timestamp; }

  inline void SetManufacturer(const std::string& manufacturer) {
    state.manufacturer = manufacturer;
  }

  inline std::string GetManufacturer() const { return state.manufacturer; }

  inline void SetVersion(const std::string& version) { state.version = version; }

  inline std::string GetVersion() const { return state.version; }

  inline void SetSerialNumber(const std::string& sn) { state.serialNumber = sn; }

  inline std::string GetSerialNumber() const { return state.serialNumber; }

  inline void SetZoneSetId(const std::string& zone_set_id) { state.zoneSetId = zone_set_id; }

  // Order related information.

  inline const std::string& GetOrderId() const { return state.orderId; }

  inline uint32_t GetOrderUpdateId() const { return state.orderUpdateId; }

  inline const std::string& GetLastNodeId() const { return state.lastNodeId; }

  inline void SetLastNodeId(const std::string& last_node_id) { state.lastNodeId = last_node_id; }

  inline uint32_t GetLastNodeSequenceId() const { return state.lastNodeSequenceId; }

  inline void SetLastNodeSequenceId(const uint32_t seq_id) { state.lastNodeSequenceId = seq_id; }

  inline const std::vector<vda5050_msgs::NodeState>& GetNodeStates() const {
    return state.nodeStates;
  }

  inline const std::vector<vda5050_msgs::EdgeState>& GetEdgeStates() const {
    return state.edgeStates;
  }

  inline const std::vector<vda5050_msgs::ActionState>& GetActionStates() const {
    return state.actionStates;
  }

  // Battery information.

  /**
   * @brief Set the battery charge (percentage in [0.0, 100.0]).
   */
  inline bool SetBatteryCharge(const double battery_charge) {
    if (battery_charge >= 0.0 && battery_charge <= 100.0) {
      state.batteryState.batteryCharge = battery_charge;
      return true;
    }
    return false;
  }

  inline void SetBatteryVoltage(const double battery_voltage) {
    state.batteryState.batteryVoltage = battery_voltage;
  }

  inline void SetBatteryCharging(const bool charging) { state.batteryState.charging = charging; }

  // Other State message fields.

  inline bool SetOperatingMode(const std::string& operating_mode) {
    if (operating_mode != vda5050_msgs::State::AUTOMATIC &&
        operating_mode != vda5050_msgs::State::SEMIAUTOMATIC &&
        operating_mode != vda5050_msgs::State::MANUAL &&
        operating_mode != vda5050_msgs::State::SERVICE &&
        operating_mode != vda5050_msgs::State::TEACHIN) {
      return false;
    }
    state.operatingMode = operating_mode;
    return true;
  }

  inline const std::string& GetOperatingMode() const { return state.operatingMode; }

  inline void SetErrors(const std::vector<vda5050_msgs::Error>& errors) { state.errors = errors; }

  inline void SetInformation(const std::vector<vda5050_msgs::Info>& information) {
    state.information = information;
  }

  inline bool GetDriving() const { return state.driving; }

  inline void SetDriving(const bool driving) { state.driving = driving; }

  // AGV Position field.

  inline const vda5050_msgs::AGVPosition& GetAGVPosition() const { return state.agvPosition; }

  inline void SetAGVPosition(const double x, const double y, const double theta) {
    state.agvPosition.x = x;
    state.agvPosition.y = y;
    state.agvPosition.theta = theta;
  }

  /**
   * @brief Set the localization score (in [0.0, 1.0]).
   */
  inline bool SetLocalizationScore(const double score) {
    if (score >= 0.0 && score <= 1.0) {
      state.agvPosition.localizationScore = score;
      return true;
    }
    return false;
  }

  inline void SetPositionInitialized(const bool initialized) {
    state.agvPosition.positionInitialized = initialized;
  }

  inline void SetMapId(const std::string& map_id) { state.agvPosition.mapId = map_id; }

  inline void SetVelocity(const vda5050_msgs::Velocity& vel) { state.velocity = vel; }

  inline void SetLoads(const std::vector<vda5050_msgs::Load>& loads) { state.loads = loads; }

  inline bool GetPaused() const { return state.paused; }

  inline void SetPaused(const bool paused) { state.paused = paused; }

  inline bool GetNewBaseRequest() const { return state.newBaseRequest; }

  inline void SetNewBaseRequest(const bool new_base_req) { state.newBaseRequest = new_base_req; }

  inline double GetDistanceSinceLastNode() const { return state.distanceSinceLastNode; }

  inline void SetDistanceSinceLastNode(const double distance) {
    state.distanceSinceLastNode = distance;
  }

  /**
   * @brief Validate and set the safety state of the vehicle.
   *
   * @return true if safety_state.eStop is valid and state was updated.
   */
  bool SetSafetyState(const vda5050_msgs::SafetyState& safety_state);

  inline const vda5050_msgs::SafetyState& GetSafetyState() const { return state.safetyState; }

  /**
   * @brief Set the interaction zones of the vehicle.
   *
   * If the provided zoneStatus is different than 0, then it's forced to 1 to be understood by MC.
   */
  inline void SetInteractionZones(const vda5050_msgs::InteractionZoneStates& interaction_zones) {
    vda5050_msgs::InteractionZoneStates zones = interaction_zones;

    for (size_t i = 0; i < zones.interactionZones.size(); ++i) {
      if (zones.interactionZones[i].zoneStatus != 0) {
        zones.interactionZones[i].zoneStatus = 1;
      }
    }

    state.interactionZones = zones.interactionZones;
  }

  /**
   * @brief Fill order-related fields from a pre-filled state message without wiping existing
   * actionStates when the incoming message omits them.
   */
  void SetOrderState(const vda5050_msgs::State& order_state);

  inline double NormalizeAngle(const double angle) const {
    double a = std::fmod(angle + M_PI, 2.0 * M_PI);
    if (a < 0.0) {
      a += (2.0 * M_PI);
    }
    return a - M_PI;
  }

 private:
  vda5050_msgs::State state; /**< State message */

  vda5050_msgs::NodeState NodeToNodeState(const vda5050_msgs::Node& n) const;

  vda5050_msgs::EdgeState EdgeToEdgeState(const vda5050_msgs::Edge& e) const;

  vda5050_msgs::ActionState ActionToActionState(const vda5050_msgs::Action& a) const;
};

#endif
