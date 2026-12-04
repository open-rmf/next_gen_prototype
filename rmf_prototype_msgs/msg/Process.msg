# Process.msg
#
# Describes an executable process or workflow attached to a waypoint's
# arrival_action or departure_action and dispatched on ~/plan/action.

# Error recovery policies for on_error:
# Abort the remainder of the current trajectory for this agent and report
# PlanError so the agent waits safely for a new Destination. Higher-level
# listeners (e.g. to stall other robots or divert to a parking spot) can react
# to ~/plan/action/error or ~/plan/error.
uint8 ON_ERROR_CANCEL_TRAJECTORY = 0

# Log/publish ActionError on ~/plan/action/error, bypass the failed action, and
# continue executing the rest of the plan.
uint8 ON_ERROR_CONTINUE = 1

# Identifier for the process executor formalism or engine expected to run this
# process (e.g. "crossflow", "bt_cpp", "state_machine").
# An empty string indicates the deployment's default executor (e.g. "crossflow").
string executor_type

# The process definition payload (e.g. a Crossflow JSON diagram, structured
# JSON action specification, or action identifier). An empty body indicates no
# process is attached.
string body

# Whether this process may be safely interrupted or preempted (e.g. during a
# replan). Currently unsupported by the reference executor; setting this to
# true will result in an ActionError.CODE_UNSUPPORTED error.
bool interruptible

# Error recovery policy applied by the Plan Executor if this process fails
# (one of the ON_ERROR_* constants above; defaults to ON_ERROR_CANCEL_TRAJECTORY).
uint8 on_error

# Maximum duration the Plan Executor will wait without receiving ActionProgress
# feedback (e.g. if no process executor is listening or the executor crashes)
# before triggering an ActionError.CODE_PROGRESS_TIMEOUT and applying on_error.
# A zero duration disables the timeout (or falls back to the executor's default).
builtin_interfaces/Duration progress_timeout
