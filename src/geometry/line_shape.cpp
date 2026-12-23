#include "lili2d/geometry/line_shape.hpp"

#include <cmath>
#include <utility>

#include "lili2d/geometry/circle_shape.hpp"
#include "lili2d/geometry/rect_shape.hpp"

namespace lili {

namespace {

constexpr float line_epsilon = 1e-5f;

} // namespace

bool
intersect(LineShape a, LineShape b) noexcept
{
    Vec2 r = a.end - a.start;
    Vec2 s = b.end - b.start;
    float r_len_sq = r.dot(r);
    float s_len_sq = s.dot(s);

    if (r_len_sq == 0.0f)
        return contains(b, a.start);
    if (s_len_sq == 0.0f)
        return contains(a, b.start);

    Vec2 qp = b.start - a.start;
    float rxs = r.cross(s);
    float qpxr = qp.cross(r);

    if (std::abs(rxs) <= line_epsilon * std::sqrt(r_len_sq * s_len_sq)) {
        if (qpxr * qpxr > line_epsilon * line_epsilon * r_len_sq)
            return false;

        float t0 = qp.dot(r) / r_len_sq;
        float t1 = (b.end - a.start).dot(r) / r_len_sq;
        if (t0 > t1)
            std::swap(t0, t1);
        return t0 <= 1.0f && t1 >= 0.0f;
    }

    float t = qp.cross(s) / rxs;
    float u = qpxr / rxs;
    return t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f;
}

bool
intersect(LineShape line, RectShape rect) noexcept
{
    return intersect(rect, line);
}

bool
intersect(LineShape line, CircleShape circle) noexcept
{
    return intersect(circle, line);
}

bool
intersect(LineShape line, Vec2 point) noexcept
{
    return contains(line, point);
}

bool
overlaps(LineShape a, LineShape b) noexcept
{
    Vec2 r = a.end - a.start;
    Vec2 s = b.end - b.start;
    float r_len_sq = r.dot(r);
    float s_len_sq = s.dot(s);

    if (r_len_sq == 0.0f)
        return overlaps(b, a.start);
    if (s_len_sq == 0.0f)
        return overlaps(a, b.start);

    Vec2 qp = b.start - a.start;
    float rxs = r.cross(s);
    float qpxr = qp.cross(r);

    if (std::abs(rxs) <= line_epsilon * std::sqrt(r_len_sq * s_len_sq)) {
        if (qpxr * qpxr > line_epsilon * line_epsilon * r_len_sq)
            return false;

        float t0 = qp.dot(r) / r_len_sq;
        float t1 = (b.end - a.start).dot(r) / r_len_sq;
        if (t0 > t1)
            std::swap(t0, t1);
        return t0 < 1.0f && t1 > 0.0f;
    }

    float t = qp.cross(s) / rxs;
    float u = qpxr / rxs;
    return t > 0.0f && t < 1.0f && u > 0.0f && u < 1.0f;
}

bool
overlaps(LineShape line, RectShape rect) noexcept
{
    return overlaps(rect, line);
}

bool
overlaps(LineShape line, CircleShape circle) noexcept
{
    return overlaps(circle, line);
}

bool
overlaps(LineShape line, Vec2 point) noexcept
{
    Vec2 seg = line.end - line.start;
    float seg_len_sq = seg.dot(seg);
    if (seg_len_sq == 0.0f)
        return false;

    Vec2 to_pt = point - line.start;
    float cross = seg.cross(to_pt);
    if (cross * cross > line_epsilon * line_epsilon * seg_len_sq)
        return false;

    float margin = line_epsilon * std::sqrt(seg_len_sq);
    float proj = to_pt.dot(seg);
    return proj > margin && proj < seg_len_sq - margin;
}

bool
contains(LineShape line, Vec2 point) noexcept
{
    Vec2 seg = line.end - line.start;
    Vec2 to_pt = point - line.start;
    float seg_len_sq = seg.dot(seg);
    if (seg_len_sq == 0.0f)
        return to_pt.dot(to_pt) <= line_epsilon * line_epsilon;

    float cross = seg.cross(to_pt);
    if (cross * cross > line_epsilon * line_epsilon * seg_len_sq)
        return false;

    float margin = line_epsilon * std::sqrt(seg_len_sq);
    float proj = to_pt.dot(seg);
    return proj >= -margin && proj <= seg_len_sq + margin;
}

bool
contains(LineShape outer, LineShape inner) noexcept
{
    return contains(outer, inner.start) && contains(outer, inner.end);
}

} // namespace lili
