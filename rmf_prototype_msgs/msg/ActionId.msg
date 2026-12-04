# ActionId.msg
#
# Uniquely identifies a waypoint action invocation within a plan.

uint8 PHASE_ARRIVAL = 1
uint8 PHASE_DEPARTURE = 2

# The plan that this action belongs to.
PlanId plan_id

# The index of the waypoint within the plan where this action occurs.
uint64 waypoint_id

# Whether this is an arrival_action (PHASE_ARRIVAL) or departure_action (PHASE_DEPARTURE).
uint8 phase

# Version number for this action invocation (starts at 0 and increments on retries).
uint64 action_version
