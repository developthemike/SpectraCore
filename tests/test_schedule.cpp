#include <chrono>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "app/options.hpp"
#include "audio/tuning_schedule.hpp"
#include "test_framework.hpp"

using namespace spectro;

namespace {

// The start and the end of a pass as ISSCore exports it.
constexpr const char* kPass = R"({
  "latitude_deg": 29.559300,
  "longitude_deg": -95.090000,
  "altitude_m": 14.0,
  "uplink_mhz": 144.4900,
  "downlink_mhz": 145.8000,
  "points": [
    {"time": "2026-12-24T05:20:26Z", "az_deg": 144.9, "el_deg": 0.0, "transmit_mhz": 144.4887, "receive_mhz": 145.8013},
    {"time": "2026-12-24T05:20:30Z", "az_deg": 144.2, "el_deg": 0.1, "transmit_mhz": 144.4888, "receive_mhz": 145.8013},
    {"time": "2026-12-24T05:21:00Z", "az_deg": 139.0, "el_deg": 0.7, "transmit_mhz": 144.4890, "receive_mhz": 145.8010},
    {"time": "2026-12-24T05:24:45Z", "az_deg": 97.3, "el_deg": 0.0, "transmit_mhz": 144.4913, "receive_mhz": 145.7987}
  ]
}
)";
constexpr double kRise = 1798089626.0;  // 2026-12-24T05:20:26Z

// What is wrong with a schedule; empty if nothing.
std::string schedule_error(std::string_view json)
{
    std::vector<SchedulePoint> points;
    std::string                error;
    return parse_schedule(json, points, error) ? std::string() : error;
}

// The same of one point's "time".
bool time_is_valid(const std::string& time)
{
    return schedule_error("{\"points\": [{\"time\": \"" + time + "\", \"receive_mhz\": 145.8}]}").empty();
}

struct TempFile {
    std::filesystem::path path;

    explicit TempFile(std::string_view text)
    {
        path = std::filesystem::temp_directory_path() /
               ("spectro_schedule_" +
                std::to_string(static_cast<long long>(std::chrono::steady_clock::now().time_since_epoch().count())) +
                ".json");
        std::ofstream out(path, std::ios::binary);
        out.write(text.data(), static_cast<std::streamsize>(text.size()));
    }
    ~TempFile()
    {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
};

bool parse_args(std::vector<std::string> args, Options& options, std::string& error)
{
    args.insert(args.begin(), "spectrogram");
    std::vector<char*> argv;
    for (auto& a : args)
        argv.push_back(a.data());
    return parse_options(static_cast<int>(argv.size()), argv.data(), options, error);
}

}  // namespace

TEST(schedule_is_read_from_an_exported_pass)
{
    std::vector<SchedulePoint> points;
    std::string                error;
    CHECK(parse_schedule(kPass, points, error));
    CHECK_EQ(points.size(), size_t{4});
    if (points.size() != 4)
        return;
    CHECK_NEAR(points[0].time, kRise, 0.0);
    CHECK_NEAR(points[0].frequency, 145.8013e6, 1e-3);  // where it is received, not sent
    CHECK_NEAR(points[1].time, kRise + 4.0, 0.0);
    CHECK_NEAR(points[2].time, kRise + 34.0, 0.0);
    CHECK_NEAR(points[2].frequency, 145.8010e6, 1e-3);
    CHECK_NEAR(points[3].time, kRise + 259.0, 0.0);
    CHECK_NEAR(points[3].frequency, 145.7987e6, 1e-3);
}

TEST(schedule_times_are_calendar_times_in_utc)
{
    CHECK(time_is_valid("2028-02-29T23:59:59Z"));
    CHECK(!time_is_valid("2027-02-29T00:00:00Z"));  // no leap year
    CHECK(!time_is_valid("2026-13-01T00:00:00Z"));
    CHECK(!time_is_valid("2026-12-24T24:00:00Z"));
    CHECK(!time_is_valid("2026-12-24T05:60:00Z"));
    CHECK(!time_is_valid("2026-12-24T05:20:60Z"));
    CHECK(!time_is_valid("2026-12-24T05:20:26"));  // UTC or local time?
    CHECK(!time_is_valid("2026-12-24T05:20:26-05:00"));
    CHECK(!time_is_valid("2026-12-24T05:20:26Z+1"));
    CHECK(!time_is_valid("2026-12-24"));
    CHECK(!time_is_valid(""));
}

TEST(schedule_says_what_is_wrong)
{
    const std::string shape = "expected an object with \"points\": an array of times and frequencies";
    CHECK(schedule_error("[]") == shape);
    CHECK(schedule_error("{}") == shape);
    CHECK(schedule_error("{\"points\": 145.8}") == shape);
    CHECK(schedule_error("{\"points\": []}") == "no points in it");
    CHECK(schedule_error("{\"points\": [,]}") == "line 1: expected a value");

    const std::string point = "expected an object with \"time\" and \"receive_mhz\"";
    CHECK(schedule_error("{\"points\": [\n145.8]}") == "line 2: " + point);
    CHECK(schedule_error("{\"points\": [\n{\"time\": \"2026-12-24T05:20:26Z\"}]}") == "line 2: " + point);

    const std::string time = "\"time\" must be in UTC, as in \"2026-12-24T05:20:26Z\"";
    CHECK(schedule_error("{\"points\": [{\"receive_mhz\": 145.8,\n\"time\": 1798089626}]}") == "line 2: " + time);
    CHECK(schedule_error("{\"points\": [{\"receive_mhz\": 145.8,\n\"time\": \"05:20:26Z\"}]}") == "line 2: " + time);

    // Hz where MHz should be, a unit, nothing at all.
    const std::string mhz = "line 2: \"receive_mhz\" must be a number of MHz, as in 145.8013";
    for (const char* value : {"145801300", "\"145.8013 MHz\"", "0", "-145.8", "null"})
        CHECK(schedule_error(std::string("{\"points\": [{\"time\": \"2026-12-24T05:20:26Z\",\n\"receive_mhz\": ") +
                             value + "}]}") == mhz);
}

TEST(schedule_goes_by_time_whatever_the_order_in_the_file)
{
    std::vector<SchedulePoint> points;
    std::string                error;
    CHECK(parse_schedule(R"({"points": [{"time": "2026-12-24T05:22:30Z", "receive_mhz": 145.3},
                                        {"time": "2026-12-24T05:22:00Z", "receive_mhz": 145.1},
                                        {"time": "2026-12-24T05:22:30Z", "receive_mhz": 145.4}]})",
                         points, error));
    CHECK_EQ(points.size(), size_t{3});
    if (points.size() != 3)
        return;
    CHECK_NEAR(points[0].frequency, 145.1e6, 1e-3);

    // Two at once: the later one in the file.
    TuningSchedule schedule(points);
    schedule.start(points[0].time - 1.0);
    CHECK_NEAR(schedule.update(points[0].time).value_or(0.0), 145.1e6, 1e-3);
    CHECK_NEAR(schedule.update(points[1].time).value_or(0.0), 145.4e6, 1e-3);
    CHECK(!schedule.on());
}

TEST(schedule_tunes_when_each_time_comes)
{
    TuningSchedule schedule({{100.0, 1e6}, {110.0, 2e6}, {120.0, 2e6}, {130.0, 3e6}});
    CHECK(!schedule.on());
    CHECK(!schedule.next());
    CHECK(!schedule.update(115.0));  // not before it is started

    schedule.start(90.0);
    CHECK(schedule.on());
    CHECK_EQ(schedule.reached(), size_t{0});
    CHECK(schedule.next() && schedule.next()->time == 100.0);
    CHECK(!schedule.update(99.99));

    CHECK_NEAR(schedule.update(100.0).value_or(0.0), 1e6, 0.0);
    CHECK_EQ(schedule.reached(), size_t{1});
    CHECK(!schedule.update(100.02));  // once only
    CHECK(schedule.next() && schedule.next()->time == 110.0);
    CHECK_NEAR(schedule.update(110.01).value_or(0.0), 2e6, 0.0);
    CHECK(!schedule.update(120.0));  // there already
    CHECK_EQ(schedule.reached(), size_t{3});

    // The clock is set back a little, and catches up.
    CHECK(!schedule.update(112.0));
    CHECK_NEAR(schedule.update(105.0).value_or(0.0), 1e6, 0.0);
    CHECK_NEAR(schedule.update(121.0).value_or(0.0), 2e6, 0.0);

    // The last one ends it.
    CHECK(schedule.on());
    CHECK_NEAR(schedule.update(130.0).value_or(0.0), 3e6, 0.0);
    CHECK(!schedule.on());
    CHECK(!schedule.next());
    CHECK(!schedule.update(140.0));
}

TEST(schedule_can_be_joined_left_and_missed)
{
    TuningSchedule schedule({{100.0, 1e6}, {110.0, 2e6}, {120.0, 3e6}});

    // Started in the middle: the point in force then, at once.
    schedule.start(115.0);
    CHECK_NEAR(schedule.update(115.0).value_or(0.0), 2e6, 0.0);
    CHECK_EQ(schedule.reached(), size_t{2});

    // Left, nothing more is tuned to; taken up again, it is where it should be by then.
    schedule.stop();
    CHECK(!schedule.on());
    CHECK(!schedule.next());
    CHECK(!schedule.update(120.0));
    schedule.start(117.0);
    CHECK_NEAR(schedule.update(117.0).value_or(0.0), 2e6, 0.0);

    // All over: nothing to tune to.
    schedule.start(120.5);
    CHECK(!schedule.on());
    CHECK(!schedule.update(120.5));

    // After a long gap (the computer slept), one step to where it should be.
    schedule.start(90.0);
    CHECK_NEAR(schedule.update(111.0).value_or(0.0), 2e6, 0.0);

    TuningSchedule none;
    none.start(0.0);
    CHECK(!none.on());
}

TEST(schedule_from_the_command_line)
{
    const TempFile pass(kPass);
    Options        o;
    std::string    error;
    CHECK(parse_args({"--source", "rtlsdr", "--schedule", pass.path.string()}, o, error));
    CHECK_EQ(o.schedule.size(), size_t{4});
    // Wide analog FM channels, and the radio on their band: the first a
    // quarter of the band above the centre.
    CHECK_NEAR(o.listen_bandwidth, 25e3, 0.0);
    CHECK_NEAR(o.source.sample_rate, 2.4e6, 0.0);
    CHECK_NEAR(o.source.frequency, 145.8013e6 - 0.6e6, 1e-3);

    // What is given counts, whatever the order.
    Options given;
    CHECK(parse_args({"--listen-bw", "16k", "--freq", "145M", "--schedule", pass.path.string()}, given, error));
    CHECK_NEAR(given.listen_bandwidth, 16e3, 0.0);
    CHECK_NEAR(given.source.frequency, 145e6, 0.0);

    // A recording stays on the band it was made on.
    Options recording;
    CHECK(parse_args({"--schedule", pass.path.string(), "--file", "pass.cu8"}, recording, error));
    CHECK_NEAR(recording.source.frequency, SourceConfig{}.frequency, 0.0);

    // Without a schedule nothing changes.
    Options none;
    CHECK(parse_args({}, none, error));
    CHECK(none.schedule.empty());
    CHECK_NEAR(none.listen_bandwidth, 12.5e3, 0.0);

    Options           bad;
    const std::string missing = pass.path.string() + ".missing";
    CHECK(!parse_args({"--schedule", missing}, bad, error));
    CHECK(error == "--schedule: cannot open " + missing);
    const TempFile empty("{\"points\": []}");
    CHECK(!parse_args({"--schedule", empty.path.string()}, bad, error));
    CHECK(error == "--schedule: " + empty.path.string() + ": no points in it");
}
