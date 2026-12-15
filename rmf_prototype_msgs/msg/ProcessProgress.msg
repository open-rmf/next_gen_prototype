# ProcessProgress.msg
#
# Published on ~/plan/process/progress by a process executor node to report the
# execution status of a Process requested on ~/plan/process.

uint8 STATUS_RUNNING = 1
uint8 STATUS_SUCCEEDED = 2
uint8 STATUS_FAILED = 3

# Unique identifier of the process this progress update belongs to.
ProcessId process_id

# Current execution status (one of the STATUS_* constants above).
uint8 status
