# VDA5050 Connector

## Current Status

`vda5050_connector` bridges ROS topics from the vehicle with VDA 5050 v2.0 messages compatible with `opentcs-commadapter-vda5050`. It publishes `State`, `Visualization`, and `Connection` messages and processes incoming `Order` and `InstantAction` messages.

Key protocol behaviors aligned with `opentcs-commadapter-vda5050`:
- Announces `connectionState: ONLINE` on startup and `OFFLINE` on graceful `SIGINT`/`SIGTERM` shutdown.
- Validates orders (including single-node orders, action ID uniqueness, `blockingType`, sequence IDs, and base/horizon ordering) and emits standard rejection error types: `validationError`, `noRouteError`, `orderError`, `orderUpdateError`.
- Clears rejection errors on order acceptance or cancellation, and sends immediate state acknowledgements for duplicate `orderUpdateId` and repeated `instantAction` IDs.
- Handles VDA 5050 v2.0 instant actions: `stateRequest`, `cancelOrder` (with optional `orderId`), `startPause`, `stopPause`, `initPosition`, and forwards custom actions while tracking every `actionId` in `state.actionStates`.
- Automatically advances `nodeStates`/`edgeStates` and maintains `newBaseRequest` when the AGV does not publish `/vda5050_order_state` or `/new_base_request`.
- Merges `/vda5050_order_state` updates without wiping locally tracked `actionStates` when omitted.

## Config Overview (`config/vda5050_connector.yaml`)

### Subscribed Topics

* `order_from_mc` `[vda5050_msgs::Order]` : Order message from master control.
* `ia_from_mc` `[vda5050_msgs::InstantAction]` : InstantAction message from master control.
* `order_state` `[vda5050_msgs::State]` : Optional external order state override (`orderId`, `orderUpdateId`, `lastNodeId`, `lastNodeSequenceId`, `nodeStates`, `edgeStates`, optional `actionStates`).
* `action_state` `[vda5050_msgs::ActionState]` : Individual action state updates from the vehicle.
* `last_node_id` `[std_msgs::String]` *(optional)* : Direct update of `lastNodeId`.
* `last_node_sequence_id` `[std_msgs::UInt32]` *(optional)* : Direct update of `lastNodeSequenceId`.
* `order_cancel_request` `[std_msgs::String]` *(optional)* : Internal order cancel request from `action_client` or vehicle.
* `zone_set_id` `[std_msgs::String]` : ID of the active zone set.
* `map_id` `[std_msgs::String]` : ID of the active map.
* `pose` `[geometry_msgs::Pose]` : Current pose of the AGV.
* `position_initialized` `[std_msgs::Bool]` : Whether vehicle localization is initialized.
* `localization_score` `[std_msgs::Float64]` : Localization score in `[0.0, 1.0]`.
* `velocity` `[geometry_msgs::Twist]` : Current velocity of the AGV.
* `loads` `[vda5050_msgs::Loads]` : Current load state of the AGV.
* `paused` `[std_msgs::Bool]` : Paused flag of the AGV.
* `new_base_request` `[std_msgs::Bool]` : External `newBaseRequest` override.
* `distance_since_last_node` `[std_msgs::Float64]` : External distance-since-last-node override.
* `battery_state` `[sensor_msgs::BatteryState]` : Battery state of the AGV.
* `operating_mode` `[std_msgs::String]` : Operating mode (`AUTOMATIC`, `SEMIAUTOMATIC`, `MANUAL`, `SERVICE`, `TEACHIN`).
* `errors` `[vda5050_msgs::Errors]` : Active errors from the AGV.
* `information` `[vda5050_msgs::Information]` : Informational messages from the AGV.
* `safety_state` `[vda5050_msgs::SafetyState]` : Current safety state (`eStop`, `fieldViolation`).
* `interaction_zones` `[vda5050_msgs::InteractionZoneStates]` : State of interaction zones.

### Published Topics

* `order` `[vda5050_msgs::Order]` : Validated and accepted order/order update forwarded to the vehicle.
* `instant_action` `[vda5050_msgs::InstantAction]` : Forwarded instant action message for the vehicle.
* `state` `[vda5050_msgs::State]` : Aggregated VDA 5050 state message published to master control.
* `visualization` `[vda5050_msgs::Visualization]` : Periodic visualization message published to master control.
* `connection` `[vda5050_msgs::Connection]` : Connection state (`ONLINE` / `OFFLINE`) published to master control.

### Order Tracking Parameters

* `default_operating_mode` *(optional)* : Initial operating mode (defaults to `MANUAL`).
* `order_tracking/auto_update_nodes_edges` (`true`) : Auto-pop released `nodeStates` and `edgeStates` when within deviation range and actions are terminal.
* `order_tracking/auto_request_new_base` (`true`) : Automatically set `newBaseRequest` when horizon exists and released nodes fall at or below `new_base_request_threshold`.
* `order_tracking/new_base_request_threshold` (`1`) : Remaining released node threshold.
* `order_tracking/default_allowed_deviation_xy` (`0.5`) : Fallback XY deviation limit in meters when order omits or sets `0.0`.
* `order_tracking/default_allowed_deviation_theta` (`3.14159265359`) : Fallback angular deviation limit in radians when order omits or sets `0.0`.
* `order_tracking/check_map_id` (`true`) : Check `mapId` equality when both AGV and node provide it.
* `order_tracking/require_position_initialized` (`false`) : Require `positionInitialized == true` during deviation checks.
* `internal_error_ttl_sec` (`10.0`) : Automatic expiry duration for internal errors.
