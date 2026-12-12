#include "gfx/camera.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

namespace spectro {

namespace {
constexpr float kHalfPi   = static_cast<float>(std::numbers::pi / 2.0);
constexpr float kMinPitch = -0.45f;  // allow a peek from below the floor
constexpr float kMaxPitch = kHalfPi;
// The orthographic eye sits this far out so the plot never crosses the near plane.
constexpr float kOrthoEyeDistance = 30.0f;
}  // namespace

Vec3 Camera::to_eye() const
{
    return {std::cos(pitch) * std::sin(yaw), std::sin(pitch), std::cos(pitch) * std::cos(yaw)};
}

Vec3 Camera::right() const
{
    return {std::cos(yaw), 0.0f, -std::sin(yaw)};
}

Vec3 Camera::up() const
{
    // right x forward, with forward = -to_eye(); well defined even looking straight down.
    return cross(right(), -to_eye());
}

Vec3 Camera::eye() const
{
    return target + to_eye() * (orthographic ? kOrthoEyeDistance : distance);
}

float Camera::half_height() const
{
    return distance * std::tan(fov_y * 0.5f);
}

Mat4 Camera::view() const
{
    return view_matrix(eye(), right(), up(), -to_eye());
}

Mat4 Camera::projection(float aspect) const
{
    if (orthographic) {
        const float hh = half_height();
        return spectro::orthographic(hh * aspect, hh / ortho_stretch, 0.1f, 2.0f * kOrthoEyeDistance);
    }
    const float z_near = std::max(0.01f, distance * 0.02f);
    return perspective(fov_y, aspect, z_near, distance + 40.0f);
}

void Camera::ray(float ndc_x, float ndc_y, float aspect, Vec3& origin, Vec3& direction) const
{
    const Vec3  forward = -to_eye();
    const float hh      = half_height();
    if (orthographic) {
        origin    = eye() + right() * (ndc_x * hh * aspect) + up() * (-ndc_y * hh / ortho_stretch);
        direction = forward;
    } else {
        const float tan_half = std::tan(fov_y * 0.5f);
        origin    = eye();
        direction = normalize(forward + right() * (ndc_x * tan_half * aspect) + up() * (-ndc_y * tan_half));
    }
}

void Camera::orbit(float dx, float dy)
{
    constexpr float kRadiansPerPixel = 0.005f;
    yaw -= dx * kRadiansPerPixel;
    pitch = std::clamp(pitch + dy * kRadiansPerPixel, kMinPitch, kMaxPitch);
    // Keep yaw in (-pi, pi] so it never loses precision.
    const float pi = static_cast<float>(std::numbers::pi);
    if (yaw > pi)
        yaw -= 2.0f * pi;
    else if (yaw <= -pi)
        yaw += 2.0f * pi;
}

void Camera::pan(float dx, float dy, float viewport_height)
{
    if (viewport_height <= 0.0f)
        return;
    // Move the target so that the point under the cursor follows the cursor.
    const float units_per_pixel = 2.0f * half_height() / viewport_height;
    const float vertical        = orthographic ? units_per_pixel / ortho_stretch : units_per_pixel;
    target = target - right() * (dx * units_per_pixel) + up() * (dy * vertical);
}

void Camera::zoom(float steps)
{
    distance = std::clamp(distance * std::pow(0.88f, steps), 0.15f, 60.0f);
}

namespace {

// At most this much of the view goes to the margins, each way: in a small view
// the labels may not fit, but the plot still has room.
constexpr float kMostMargin = 0.6f;
// How far the 3D plot keeps clear of the edges of the view where it has no
// labels: a fraction of the view's width.
constexpr float kClear = 0.01f;

ViewMargins limited(ViewMargins m)
{
    const auto share = [](float& a, float& b) {
        a = std::max(a, 0.0f);
        b = std::max(b, 0.0f);
        if (a + b > kMostMargin) {
            const float k = kMostMargin / (a + b);
            a *= k;
            b *= k;
        }
    };
    share(m.left, m.right);
    // The title goes under the middle of the front edge, the labels under all
    // of it: what is under the plot is the more of the two.
    float below = std::max(m.bottom, m.title);
    const float before = below;
    share(m.top, below);
    if (before > 0.0f) {
        m.bottom *= below / before;
        m.title *= below / before;
    }
    m.tick = std::max(m.tick, 0.0f);
    return m;
}

// A point to keep in view, with room beyond it each way (for labels next to
// it), in normalised device units: left, top, right, bottom.
struct Keep {
    Vec3  at;
    float left, top, right, bottom;
};

// Moves a perspective camera, still looking the same way, so that the points
// and the room beyond them just fill the view: across its line of sight to
// centre them, and along it to make them as big as fits.  What is seen
// shrinks about as the distance to it grows (the room beyond does not), so a
// few rounds settle it.
void fit_perspective(Camera& c, const std::vector<Keep>& keep, float aspect)
{
    const float tan_half = std::tan(c.fov_y * 0.5f);
    const Vec3  right = c.right(), up = c.up(), back = c.to_eye();

    for (int pass = 0; pass < 40; ++pass) {
        // The extent of the points with the room beyond them (y up), and how
        // much of it is room: that of the points at its ends.
        const Vec3 eye = c.eye();
        float      x0 = std::numeric_limits<float>::max(), x1 = -x0, y0 = x0, y1 = -x0;
        float      room_x0 = 0.0f, room_x1 = 0.0f, room_y0 = 0.0f, room_y1 = 0.0f;
        for (const Keep& k : keep) {
            const Vec3  v     = k.at - eye;
            const float depth = std::max(-dot(v, back), 1e-4f);
            const float x     = dot(v, right) / (depth * tan_half * aspect);
            const float y     = dot(v, up) / (depth * tan_half);
            if (x - k.left < x0) {
                x0      = x - k.left;
                room_x0 = k.left;
            }
            if (x + k.right > x1) {
                x1      = x + k.right;
                room_x1 = k.right;
            }
            if (y - k.bottom < y0) {
                y0      = y - k.bottom;
                room_y0 = k.bottom;
            }
            if (y + k.top > y1) {
                y1      = y + k.top;
                room_y1 = k.top;
            }
        }
        const float shift_x = 0.5f * (x0 + x1);
        const float shift_y = 0.5f * (y0 + y1);
        const float room_x  = room_x0 + room_x1, room_y = room_y0 + room_y1;
        const float grow    = std::max((x1 - x0 - room_x) / std::max(2.0f - room_x, 0.1f),
                                       (y1 - y0 - room_y) / std::max(2.0f - room_y, 0.1f));
        c.target = c.target + right * (shift_x * c.distance * tan_half * aspect) + up * (shift_y * c.distance * tan_half);
        c.distance *= std::clamp(grow, 0.5f, 2.0f);
        if (std::fabs(grow - 1.0f) < 1e-4f && std::fabs(shift_x) < 1e-4f && std::fabs(shift_y) < 1e-4f)
            break;
    }
}

}  // namespace

Camera make_view(ViewPreset preset, float plot_width, float plot_height, float plot_depth, float aspect,
                 const ViewMargins& margins)
{
    Camera c;
    c.fov_y = radians(38.0f);
    const float       tan_half = std::tan(c.fov_y * 0.5f);
    const ViewMargins m        = limited(margins);
    aspect                     = std::max(aspect, 0.2f);

    switch (preset) {
    case ViewPreset::Perspective: {
        c.orthographic = false;
        c.yaw          = radians(-20.0f);
        c.pitch        = radians(29.0f);
        c.target       = {0.0f, plot_height * 0.2f, 0.0f};
        // From far enough to see the whole footprint, whichever way the window
        // is shaped, in to where the plot fills the view.
        const float radius = 0.5f * std::sqrt(plot_width * plot_width + plot_depth * plot_depth);
        c.distance = std::max(radius * 0.93f / tan_half, radius * 1.12f / (tan_half * aspect));
        // The whole plot stays in view, a little clear of the edges, and the
        // ends of the tick marks with the room for labels beyond them: the
        // time labels along the left edge of the floor, the frequency labels
        // and their title along the front edge, the level labels up the front
        // right edge.
        const float x0 = -0.5f * plot_width, x1 = 0.5f * plot_width;
        const float z0 = -0.5f * plot_depth, z1 = 0.5f * plot_depth, h = plot_height, t = m.tick;
        const float clear_x = 2.0f * kClear, clear_y = 2.0f * kClear * aspect;
        const float left = 2.0f * m.left, top = 2.0f * m.top, right = 2.0f * m.right;
        const float bottom = 2.0f * m.bottom, title = 2.0f * m.title;
        const std::vector<Keep> keep = {
            {{x0, 0.0f, z0}, clear_x, clear_y, clear_x, clear_y},
            {{x0, 0.0f, z1}, clear_x, clear_y, clear_x, clear_y},
            {{x1, 0.0f, z1}, clear_x, clear_y, clear_x, clear_y},
            {{x1, 0.0f, z0}, clear_x, clear_y, clear_x, clear_y},
            {{x0, h, z0}, clear_x, top, clear_x, clear_y},
            {{x0, h, z1}, clear_x, top, clear_x, clear_y},
            {{x1, h, z1}, clear_x, top, clear_x, clear_y},
            {{x1, h, z0}, clear_x, top, clear_x, clear_y},
            {{x0 - t, 0.0f, z0}, left, 0.0f, 0.0f, 0.0f},
            {{x0 - t, 0.0f, z1}, left, 0.0f, 0.0f, 0.0f},
            {{x0, 0.0f, z1 + t}, 0.0f, 0.0f, 0.0f, bottom},
            {{0.0f, 0.0f, z1 + t}, 0.0f, 0.0f, 0.0f, title},
            {{x1, 0.0f, z1 + t}, 0.0f, 0.0f, 0.0f, bottom},
            {{x1 + t, 0.0f, z1}, 0.0f, 0.0f, right, 0.0f},
            {{x1 + t, h, z1}, 0.0f, 0.0f, right, 0.0f},
        };
        fit_perspective(c, keep, aspect);
        break;
    }
    case ViewPreset::Top:
    case ViewPreset::Front: {
        // Flat views without perspective: straight down for the classic 2D
        // waterfall, straight on for the classic spectrum analyser display.
        // The plot is scaled independently in both directions to fill the
        // view inside the margins.
        const bool top = preset == ViewPreset::Top;
        c.orthographic = true;
        c.yaw          = 0.0f;
        c.pitch        = top ? kHalfPi : 0.0f;

        // What is to be seen, across the view and up it (in world units): the
        // plot and the tick marks at its left - and at its bottom in the top
        // view.  (In the front view, the frequency ticks point at the eye.)
        const float across0 = -0.5f * plot_width - m.tick, across1 = 0.5f * plot_width;
        const float up0     = top ? -0.5f * plot_depth - m.tick : 0.0f;
        const float up1     = top ? 0.5f * plot_depth : plot_height;
        const float below   = std::max(m.bottom, m.title);

        // How much is seen, each way from the middle, to leave the margins
        // free, and where the middle is for that.
        const float half_w = 0.5f * (across1 - across0) / (1.0f - m.left - m.right);
        const float half_v = 0.5f * (up1 - up0) / (1.0f - m.top - below);
        const float mid_w  = 0.5f * (across0 + across1) + half_w * (m.right - m.left);
        const float mid_v  = 0.5f * (up0 + up1) + half_v * (m.top - below);
        c.target           = c.right() * mid_w + c.up() * mid_v;

        const float hh  = half_w / aspect;  // vertical half extent of an unstretched view this wide
        c.ortho_stretch = std::clamp(hh / half_v, 0.1f, 10.0f);
        c.distance      = hh / tan_half;
        break;
    }
    }
    return c;
}

}  // namespace spectro
