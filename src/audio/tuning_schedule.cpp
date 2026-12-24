#include "audio/tuning_schedule.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>

#include "util/json.hpp"

namespace spectro {

namespace {

constexpr double kLowestMhz  = 1.0;  // what a radio here could receive, at the very most
constexpr double kHighestMhz = 10e3;

std::string at(const JsonValue& value)
{
    return "line " + std::to_string(value.line) + ": ";
}

// "2026-12-24T05:20:26Z", in seconds since 1970.
bool parse_utc(const std::string& text, double& time)
{
    int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0, length = 0;
    if (std::sscanf(text.c_str(), "%4d-%2d-%2dT%2d:%2d:%2dZ%n", &year, &month, &day, &hour, &minute, &second,
                    &length) != 6 ||
        static_cast<size_t>(length) != text.size())
        return false;
    const std::chrono::year_month_day date{std::chrono::year{year}, std::chrono::month{static_cast<unsigned>(month)},
                                           std::chrono::day{static_cast<unsigned>(day)}};
    if (!date.ok() || hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59)
        return false;
    const auto since_1970 = std::chrono::sys_days{date}.time_since_epoch() + std::chrono::hours{hour} +
                            std::chrono::minutes{minute} + std::chrono::seconds{second};
    time = std::chrono::duration<double>(since_1970).count();
    return true;
}

bool parse_point(const JsonValue& entry, SchedulePoint& point, std::string& error)
{
    const JsonValue* time = entry.find("time");
    const JsonValue* mhz  = entry.find("receive_mhz");
    if (!time || !mhz) {
        error = at(entry) + "expected an object with \"time\" and \"receive_mhz\"";
        return false;
    }
    if (time->type != JsonValue::Type::String || !parse_utc(time->string, point.time)) {
        error = at(*time) + "\"time\" must be in UTC, as in \"2026-12-24T05:20:26Z\"";
        return false;
    }
    if (mhz->type != JsonValue::Type::Number || !(mhz->number >= kLowestMhz && mhz->number <= kHighestMhz)) {
        error = at(*mhz) + "\"receive_mhz\" must be a number of MHz, as in 145.8013";
        return false;
    }
    point.frequency = mhz->number * 1e6;
    return true;
}

}  // namespace

bool parse_schedule(std::string_view json, std::vector<SchedulePoint>& points, std::string& error)
{
    JsonValue root;
    if (!parse_json(json, root, error))
        return false;
    const JsonValue* list = root.find("points");
    if (!list || list->type != JsonValue::Type::Array) {
        error = "expected an object with \"points\": an array of times and frequencies";
        return false;
    }
    std::vector<SchedulePoint> found(list->items.size());
    for (size_t i = 0; i < found.size(); ++i) {
        if (!parse_point(list->items[i], found[i], error))
            return false;
    }
    if (found.empty()) {
        error = "no points in it";
        return false;
    }
    std::stable_sort(found.begin(), found.end(),
                     [](const SchedulePoint& a, const SchedulePoint& b) { return a.time < b.time; });
    points = std::move(found);
    return true;
}

bool read_schedule(const std::string& path, std::vector<SchedulePoint>& points, std::string& error)
{
    std::string text;
    if (!read_settings_file(path, text, error))
        return false;
    if (!parse_schedule(text, points, error)) {
        error = path + ": " + error;
        return false;
    }
    return true;
}

void TuningSchedule::start(double now)
{
    reached_ = 0;
    on_      = !points_.empty() && now <= points_.back().time;
}

std::optional<double> TuningSchedule::update(double now)
{
    if (!on_)
        return std::nullopt;
    const auto   later = std::upper_bound(points_.begin(), points_.end(), now,
                                          [](double t, const SchedulePoint& p) { return t < p.time; });
    const size_t due   = static_cast<size_t>(later - points_.begin());
    if (due == 0 || due == reached_)
        return std::nullopt;
    const double frequency = points_[due - 1].frequency;
    const bool   there     = reached_ > 0 && points_[reached_ - 1].frequency == frequency;
    reached_               = due;
    on_                    = due < points_.size();
    return there ? std::nullopt : std::optional<double>(frequency);
}

}  // namespace spectro
