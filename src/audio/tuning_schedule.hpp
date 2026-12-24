// A schedule of frequencies to listen on, read from a JSON file (--schedule):
// the Doppler-corrected receive frequencies of a pass of the ISS, for one, as
// ISSCore exports them.
//
//   {"points": [{"time": "2026-12-24T05:20:26Z", "receive_mhz": 145.8013},
//               {"time": "2026-12-24T05:21:00Z", "receive_mhz": 145.8010}]}
//
// - "time" is in UTC, to the second, and "receive_mhz" a number.
// - Whatever else is in the file (directions, transmit frequencies, ...) is
//   passed over.
// - The points may be in any order.  Of two with the same time, which a peak
//   rounded to the second can bring about, the later in the file counts.
//
// At each point's time its frequency is tuned to, and kept until the next
// one's: nothing is made up in between, so a schedule may also jump from band
// to band.  TuningSchedule only says when to tune where; its caller does it.
//
// Not thread safe: one thread (the user interface's) calls everything.
#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace spectro {

struct SchedulePoint {
    double time      = 0.0;  // seconds since 1970, UTC
    double frequency = 0.0;  // Hz
};

// Reads a schedule from a JSON text, into the order of its times.  On failure
// returns false and says why in `error`.
bool parse_schedule(std::string_view json, std::vector<SchedulePoint>& points, std::string& error);

// The same from a file; the error names it.
bool read_schedule(const std::string& path, std::vector<SchedulePoint>& points, std::string& error);

class TuningSchedule {
public:
    TuningSchedule() = default;
    explicit TuningSchedule(std::vector<SchedulePoint> points) : points_(std::move(points)) {}  // by time

    const std::vector<SchedulePoint>& points() const { return points_; }

    // Follows the schedule from `now` (seconds since 1970) on: first the point
    // in force then, if the first one's time has come.  Does nothing if all
    // the times have passed.
    void start(double now);
    void stop() { on_ = false; }

    // Being followed, with points still to come: the last one ends it.
    bool on() const { return on_; }
    // Points whose time has come since start(); 0 while waiting for the first.
    size_t reached() const { return reached_; }
    // The point to come; nullptr if there is none, or the schedule is not on.
    const SchedulePoint* next() const { return on_ ? &points_[reached_] : nullptr; }

    // To be called all the time while on: the frequency to tune to now (Hz),
    // when the time for another one has come.
    std::optional<double> update(double now);

private:
    std::vector<SchedulePoint> points_;
    size_t                     reached_ = 0;
    bool                       on_      = false;
};

}  // namespace spectro
