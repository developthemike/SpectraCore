// Command-line options.
#pragma once

#include <limits>
#include <string>
#include <vector>

#include "audio/tuning_schedule.hpp"
#include "dsp/spectrum_engine.hpp"
#include "radio/iq_source.hpp"

namespace spectro {

struct Options {
    SourceConfig   source;
    SpectrumParams spectrum;

    int columns = 2048;  // spectrogram width in bins (power of two)
    int history = 512;   // spectrogram depth in rows

    // Display
    int         width      = 1600;
    int         height     = 900;
    bool        fullscreen = false;
    int         msaa       = 4;
    bool        vsync      = true;
    std::string gpu;       // index or part of the device name; empty = automatic
    std::string platform;  // "", "x11" or "wayland"
    std::string colormap = "turbo";
    std::string view     = "3d";  // "3d", "top" or "front"
    double      db_min   = std::numeric_limits<double>::quiet_NaN();  // NaN = automatic
    double      db_max   = std::numeric_limits<double>::quiet_NaN();
    bool        hide_ui  = false;

    // Listening: FM audio of one channel
    double listen_frequency = std::numeric_limits<double>::quiet_NaN();  // Hz; NaN = not at start
    double listen_bandwidth = 12.5e3;  // Hz; up to 25 kHz narrowband FM, from 100 kHz wideband FM
    double deemphasis_us    = 75.0;    // wideband FM: 75 (the Americas, South Korea) or 50 (elsewhere)
    double volume           = std::numeric_limits<double>::quiet_NaN();  // percent; NaN = default
    double boost_db         = 0.0;     // amplify the audio beyond full volume
    double squelch          = std::numeric_limits<double>::quiet_NaN();  // dBFS; NaN = off
    bool   scan             = false;   // listen by scanning for signals
    double scan_threshold   = std::numeric_limits<double>::quiet_NaN();  // dBFS; NaN = from the noise floor
    double scan_hang        = 2.0;     // seconds
    bool   dmr_only         = false;   // play only DMR voice; scanning, stay only for it
    bool   p25_only         = false;   // likewise P25, Phase 1 and 2 (with both: both)
    bool   follow_calls     = false;   // on a P25 control channel, follow the calls it grants
    double dmr_hold         = 5.0;     // seconds a scan waits on a DMR channel for a call
    // P25 control channels (Hz) from --control-channels: with P25 only,
    // scanning tries them in turn and follows the calls of the one heard.
    std::vector<double> control_channels;
    // Frequencies to listen on at given times, from --schedule, by time.
    std::vector<SchedulePoint> schedule;

    // Speech to text of the voice decoded (DMR, P25)
    std::string transcribe_model;               // a Whisper model, ggml .bin; empty = no speech to text
    std::string transcribe_language = "en";     // "auto": found out each time
    std::string transcript_file;                // also append the transcripts here

    // Diagnostics and automation
    bool        list_gpus        = false;
    bool        validation       = false;  // enable the Vulkan validation layers
    bool        headless         = false;  // no window: stream, process and print statistics
    double      duration         = 0.0;    // seconds to run, 0 = until closed / interrupted
    std::string screenshot_path;           // save a PNG of the window ...
    double      screenshot_after = 3.0;    // ... this many seconds after start
    std::string spectrum_csv;              // headless: write the time-averaged spectrum here
    bool        verbose          = false;
    bool        self_test        = false;  // run a scripted tour of the interface and exit

    bool show_help    = false;
    bool show_version = false;
};

// What the RTL-SDR starts with when --freq / --rate are not given: the bladeRF's
// defaults (2.437 GHz, 20 MS/s) are out of its reach.
inline constexpr double kRtlSdrDefaultFrequency  = 100e6;
inline constexpr double kRtlSdrDefaultSampleRate = 2.4e6;

// The channel width with --schedule when --listen-bw is not given: analog FM
// with +/-5 kHz of deviation, as satellites and amateur radio use it.
inline constexpr double kScheduleBandwidth = 25e3;

inline constexpr double kDefaultVolume = 50.0;  // percent

// Parses argv into `options`.  On failure returns false and describes the
// problem in `error`.
bool parse_options(int argc, char** argv, Options& options, std::string& error);

std::string usage_text(const char* program);

}  // namespace spectro
