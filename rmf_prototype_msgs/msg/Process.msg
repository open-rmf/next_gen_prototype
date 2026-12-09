# Process.msg
#
# Published on ~/plan/process by the plan executor to trigger a waypoint's
# arrival_process or departure_process on a process executor node.

# Unique identifier for this process invocation.
ProcessId process_id

# The process specification from the Waypoint's arrival_process or departure_process.
ProcessSpec spec
