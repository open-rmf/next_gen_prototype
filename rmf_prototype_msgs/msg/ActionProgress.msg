# ActionProgress.msg
#
# Published on ~/plan/action/progress by a process executor node to report the
# execution status of an Action requested on ~/plan/action.

uint8 STATUS_RUNNING = 1
uint8 STATUS_SUCCEEDED = 2
uint8 STATUS_FAILED = 3

# Unique identifier of the action this progress update belongs to.
ActionId action_id

# Current execution status (one of the STATUS_* constants above).
uint8 status
