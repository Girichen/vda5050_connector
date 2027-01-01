# Action Client

The `action_client` node coordinates order actions and instant actions on the vehicle side when an AGV uses separated action dispatch.

## Topics (`config/action_client.yaml`)

### Subscribed Topics
* `order` `[vda5050_msgs::Order]` : Accepted orders from `vda5050_connector` (registers node and edge actions).
* `instantAction` `[vda5050_msgs::InstantAction]` : Forwarded instant actions from `vda5050_connector`.
* `agvActionState` `[vda5050_msgs::ActionState]` : Execution status feedback from the vehicle.
* `driving` `[std_msgs::Bool]` : Vehicle driving status used for `SOFT`/`HARD` blocking checks.
* `orderTrigger` `[std_msgs::String]` : Triggers execution of a registered order action by `actionId`.
* `orderCancelResponse` `[std_msgs::String]` : Confirms order cancellation completion from the order manager.

### Published Topics
* `actionToAgv` `[vda5050_msgs::Action]` : Dispatched action ready for execution on the AGV.
* `agvActionCancel` `[std_msgs::String]` : Action ID cancellation request sent to the AGV.
* `prActions` `[std_msgs::String]` : `"PAUSE"` / `"RESUME"` commands for running actions.
* `prDriving` `[std_msgs::String]` : `"PAUSE"` / `"RESUME"` commands for vehicle driving.
* `actionStates` `[vda5050_msgs::ActionState]` : Action state updates forwarded to `vda5050_connector` (`/action_state`).
* `orderCancel` `[std_msgs::String]` : Order cancel request sent to `vda5050_connector` (`/order_cancel_request`).
* `allActionsCancelled` `[std_msgs::String]` : Signal emitted once all actions for a cancelled order have terminated.

## Behavior
- Supports VDA 5050 v2.0 `cancelOrder` with or without an `orderId` parameter (empty cancels all active order actions).
- Distinguishes pause state triggered by `startPause`/`stopPause` instant actions from AGV-initiated pauses.
- Enforces `NONE`, `SOFT`, and `HARD` blocking rules before dispatching queued actions.
