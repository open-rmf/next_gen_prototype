# Action.msg
#
# Published on ~/plan/action by the plan executor to trigger a waypoint's
# arrival_action or departure_action on a process executor node.

# Unique identifier for this action invocation.
ActionId action_id

# The process specification from the Waypoint's arrival_action or departure_action.
Process process
