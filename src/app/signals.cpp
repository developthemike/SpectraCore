#include "app/signals.hpp"

#include <atomic>
#include <csignal>
#include <cstdlib>

namespace spectro {

namespace {
std::atomic<bool> g_quit{false};

void on_signal(int sig)
{
#if defined(_WIN32)
    // Windows resets the handler before calling it: catch the next one too.
    std::signal(sig, on_signal);
#else
    (void)sig;
#endif
    // First signal: ask for an orderly shutdown.  A second one means that did
    // not get anywhere (e.g. the display is blocking): leave immediately.
    if (g_quit.exchange(true, std::memory_order_relaxed))
        std::_Exit(130);
}
}  // namespace

void install_signal_handlers()
{
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
#if defined(SIGBREAK)
    std::signal(SIGBREAK, on_signal);  // Ctrl+Break in a Windows console
#endif
}

bool quit_requested()
{
    return g_quit.load(std::memory_order_relaxed);
}

void request_quit()
{
    g_quit.store(true, std::memory_order_relaxed);
}

}  // namespace spectro
