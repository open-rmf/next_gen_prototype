# ActionError.msg
#
# Published on ~/plan/action/error by a process executor node when an Action
# requested on ~/plan/action fails or cannot be executed.

# The requested process uses a feature (such as interruptible=true) that is not
# supported by this process executor.
uint32 CODE_UNSUPPORTED = 3001

# The process body could not be parsed (e.g. malformed JSON or invalid Crossflow diagram).
uint32 CODE_PARSE_ERROR = 3002

# The process failed during execution.
uint32 CODE_EXECUTION_FAILED = 3003

# No ActionProgress feedback was received within Process.progress_timeout
# (e.g. no matching executor is listening or the process executor crashed).
uint32 CODE_PROGRESS_TIMEOUT = 3004

# Description of the error.
Error error

# Which action invocation this error is associated with.
ActionId action_id
