#include "lili2d/geometry/circle_shape.hpp"

#include <algorithm>
#include <cmath>

#include "lili2d/geometry/line_shape.hpp"
#include "lili2d/geometry/rect_shape.hpp"

namespace lili {

CircleShape
getCircleShape(RectShape rect) noexcept
{
    Vec2 size = rect.max - rect.min;
    return CircleShape{
        (rect.min + rect.max) * 0.5f,
        std::min(size.x, size.y) * 0.5f,
    };
}

CircleShape
getCircleShape(LineShape line) noexcept
{
    return CircleShape{
        (line.start + line.end) * 0.5f,
        (line.end - line.start).length() * 0.5f,
    };
}

bool
intersect(CircleShape a, CircleShape b) noexcept
{
    Vec2 diff = a.center - b.center;
    float r_sum = a.radius + b.radius;
    return diff.dot(diff) <= r_sum * r_sum;
}

bool
intersect(CircleShape circle, RectShape rect) noexcept
{
    return intersect(rect, circle);
}

bool
intersect(CircleShape circle, LineShape line) noexcept
{
    Vec2 start = line.start;
    Vec2 end = line.end;
    Vec2 seg = end - start;
    float seg_len_sq = seg.dot(seg);
    if (seg_len_sq == 0.0f)
        return contains(circle, start);
    float t = ((circle.center.x - start.x) * seg.x +
               (circle.center.y - start.y) * seg.y) /
              seg_len_sq;
    t = std::clamp(t, 0.0f, 1.0f);
    Vec2 closest = start + seg * t;
    Vec2 diff = circle.center - closest;
    return diff.dot(diff) <= circle.radius * circle.radius;
}

bool
intersect(CircleShape circle, Vec2 point) noexcept
{
    return contains(circle, point);
}

bool
overlaps(CircleShape a, CircleShape b) noexcept
{
    Vec2 diff = a.center - b.center;
    float r_sum = a.radius + b.radius;
    return diff.dot(diff) < r_sum * r_sum;
}

bool
overlaps(CircleShape circle, RectShape rect) noexcept
{
    return overlaps(rect, circle);
}

bool
overlaps(CircleShape circle, LineShape line) noexcept
{
    Vec2 start = line.start;
    Vec2 end = line.end;
    Vec2 seg = end - start;
    float seg_len_sq = seg.dot(seg);
    if (seg_len_sq == 0.0f) {
        Vec2 diff = start - circle.center;
        return diff.dot(diff) < circle.radius * circle.radius;
    }
    float t = ((circle.center.x - start.x) * seg.x +
               (circle.center.y - start.y) * seg.y) /
              seg_len_sq;
    t = std::clamp(t, 0.0f, 1.0f);
    Vec2 closest = start + seg * t;
    Vec2 diff = circle.center - closest;
    return diff.dot(diff) < circle.radius * circle.radius;
}

bool
overlaps(CircleShape circle, Vec2 point) noexcept
{
    Vec2 diff = point - circle.center;
    return diff.dot(diff) < circle.radius * circle.radius;
}

bool
contains(CircleShape circle, Vec2 point) noexcept
{
    Vec2 diff = point - circle.center;
    return diff.dot(diff) <= circle.radius * circle.radius;
}

bool
contains(CircleShape outer, CircleShape inner) noexcept
{
    if (inner.radius > outer.radius)
        return false;
    Vec2 diff = outer.center - inner.center;
    float max_dist = outer.radius - inner.radius;
    return diff.dot(diff) <= max_dist * max_dist;
}

bool
contains(CircleShape circle, RectShape rect) noexcept
{
    float dx = std::max(
        std::abs(circle.center.x - rect.min.x),
        std::abs(rect.max.x - circle.center.x)
    );
    float dy = std::max(
        std::abs(circle.center.y - rect.min.y),
        std::abs(rect.max.y - circle.center.y)
    );
    return dx * dx + dy * dy <= circle.radius * circle.radius;
}

bool
contains(CircleShape circle, LineShape line) noexcept
{
    return contains(circle, line.start) && contains(circle, line.end);
}

} // namespace lili
