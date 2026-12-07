# ProcessId.msg
#
# Uniquely identifies a waypoint process invocation within a plan.

uint8 PHASE_ARRIVAL = 1
uint8 PHASE_DEPARTURE = 2

# The plan that this process belongs to.
PlanId plan_id

# The index of the waypoint within the plan where this process occurs.
uint64 waypoint_id

# Whether this is an arrival_process (PHASE_ARRIVAL) or departure_process (PHASE_DEPARTURE).
uint8 phase

# Version number for this process invocation (starts at 0 and increments on retries).
uint64 process_version
