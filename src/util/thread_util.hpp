// Small per-thread helpers that have no portable standard-library equivalent.
#pragma once

namespace spectro {

// Names the calling thread for debuggers and `top -H` (at most 15 characters).
void set_current_thread_name(const char* name);

// CPU time consumed so far by the calling thread, in seconds (0 if unsupported).
double current_thread_cpu_seconds();

}  // namespace spectro
