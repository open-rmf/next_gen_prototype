# ProcessError.msg
#
# Published on ~/plan/process/error by a process executor node when a Process
# requested on ~/plan/process fails or cannot be executed.

# The requested process uses a feature (such as interruptible=true) that is not
# supported by this process executor.
uint32 CODE_UNSUPPORTED = 3001

# The process body could not be parsed (e.g. malformed JSON or invalid Crossflow diagram).
uint32 CODE_PARSE_ERROR = 3002

# The process failed during execution.
uint32 CODE_EXECUTION_FAILED = 3003

# No ProcessProgress feedback was received within ProcessSpec.progress_timeout
# (e.g. no matching executor is listening or the process executor crashed).
uint32 CODE_PROGRESS_TIMEOUT = 3004

# Description of the error.
Error error

# Which process invocation this error is associated with.
ProcessId process_id
