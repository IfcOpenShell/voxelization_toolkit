#include "operation_progress.h"

namespace voxel_progress {
context& current() {
    static thread_local context value;
    return value;
}
}
