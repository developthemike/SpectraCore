// Small helpers for platform-specific conventions (keyboard modifiers,
// windowing options, and user-facing install/troubleshooting hints).
#pragma once

#include <ctime>
#include <string>

namespace spectro {

enum class HostPlatform { Linux, MacOS, Windows, Other };

constexpr HostPlatform current_platform()
{
#if defined(__APPLE__)
    return HostPlatform::MacOS;
#elif defined(__linux__)
    return HostPlatform::Linux;
#elif defined(_WIN32)
    return HostPlatform::Windows;
#else
    return HostPlatform::Other;
#endif
}

// Primary shortcut modifier: Cmd on macOS (also accepting Ctrl for familiarity
// and cross-platform docs), Ctrl elsewhere.
constexpr bool primary_modifier_held(bool ctrl, bool super, HostPlatform platform = current_platform())
{
    return platform == HostPlatform::MacOS ? (super || ctrl) : ctrl;
}

constexpr const char* primary_modifier_name(HostPlatform platform = current_platform())
{
    return platform == HostPlatform::MacOS ? "Cmd" : "Ctrl";
}

// Validates a --x11 / --wayland windowing override for `platform`.
// Returns an empty string when valid, or an error description otherwise.
inline std::string validate_window_platform(const std::string& requested, HostPlatform platform = current_platform())
{
    if (requested.empty())
        return {};
    if (requested == "x11" || requested == "wayland") {
        if (platform == HostPlatform::MacOS)
            return "--" + requested + " is only available on Linux (macOS uses Cocoa)";
        if (platform == HostPlatform::Windows)
            return "--" + requested + " is only available on Linux (Windows uses Win32)";
    }
    return {};
}

// The local calendar time of `t` (localtime_r() / localtime_s()).
inline std::tm local_time(std::time_t t)
{
    std::tm local{};
#if defined(_WIN32)
    localtime_s(&local, &t);
#else
    localtime_r(&t, &local);
#endif
    return local;
}

}  // namespace spectro
