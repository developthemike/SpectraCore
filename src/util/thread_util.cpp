#include "util/thread_util.hpp"

#if defined(_WIN32)
#include <windows.h>

#include <cstdint>
#if defined(_M_X64) || defined(_M_IX86)
#include <intrin.h>
#endif
#elif defined(__linux__) || defined(__APPLE__)
#include <pthread.h>
#include <time.h>
#endif

namespace spectro {

#if defined(_WIN32) && (defined(_M_X64) || defined(_M_IX86))
namespace {

// GetThreadTimes() only charges a thread at each scheduler tick (about 15.6 ms), so a
// thread that wakes, works for a millisecond and sleeps again can look idle.
// QueryThreadCycleTime() counts its time-stamp-counter cycles exactly. With an invariant
// TSC (every x86 CPU of the last fifteen years) those tick at a fixed rate, measured
// here once against QueryPerformanceCounter(). Virtual machines often hide that CPUID
// bit (a live migration could change the rate) but still give a steady TSC.
// 0 when the counter's rate cannot be relied on.
double seconds_per_tsc_cycle()
{
    static const double value = [] {
        int regs[4];
        __cpuid(regs, 1);
        bool steady = (static_cast<unsigned>(regs[2]) & (1u << 31)) != 0;  // under a hypervisor
        __cpuid(regs, static_cast<int>(0x80000000u));
        if (static_cast<unsigned>(regs[0]) >= 0x80000007u) {
            __cpuid(regs, static_cast<int>(0x80000007u));
            steady = steady || (static_cast<unsigned>(regs[3]) & (1u << 8)) != 0;  // invariant TSC
        }
        if (!steady)
            return 0.0;

        LARGE_INTEGER frequency, start, now;
        QueryPerformanceFrequency(&frequency);
        QueryPerformanceCounter(&start);
        const unsigned long long first = __rdtsc();
        do {
            QueryPerformanceCounter(&now);
        } while (now.QuadPart - start.QuadPart < frequency.QuadPart / 500);  // 2 ms
        const unsigned long long last = __rdtsc();

        const double seconds = static_cast<double>(now.QuadPart - start.QuadPart) / static_cast<double>(frequency.QuadPart);
        return last > first ? seconds / static_cast<double>(last - first) : 0.0;
    }();
    return value;
}

}  // namespace
#endif

void set_current_thread_name(const char* name)
{
#if defined(__linux__)
    pthread_setname_np(pthread_self(), name);
#elif defined(__APPLE__)
    pthread_setname_np(name);
#elif defined(_WIN32)
    wchar_t wide[64];
    if (MultiByteToWideChar(CP_UTF8, 0, name, -1, wide, 64) > 0)
        SetThreadDescription(GetCurrentThread(), wide);
#else
    (void)name;
#endif
}

double current_thread_cpu_seconds()
{
#if defined(__linux__) || defined(__APPLE__)
    timespec ts{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
        return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
#elif defined(_WIN32)
#if defined(_M_X64) || defined(_M_IX86)
    if (const double scale = seconds_per_tsc_cycle(); scale > 0.0) {
        ULONG64 cycles = 0;
        if (QueryThreadCycleTime(GetCurrentThread(), &cycles))
            return static_cast<double>(cycles) * scale;
    }
#endif
    // Kernel plus user time, in units of 100 ns (counted at each scheduler tick).
    FILETIME created, exited, kernel, user;
    if (GetThreadTimes(GetCurrentThread(), &created, &exited, &kernel, &user)) {
        const auto ticks = [](const FILETIME& t) {
            return (static_cast<std::uint64_t>(t.dwHighDateTime) << 32) | t.dwLowDateTime;
        };
        return static_cast<double>(ticks(kernel) + ticks(user)) * 1e-7;
    }
#endif
    return 0.0;
}

}  // namespace spectro
