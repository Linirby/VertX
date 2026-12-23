#include "lili2d/geometry/rect_shape.hpp"

#include <algorithm>
#include <utility>

#include "lili2d/geometry/circle_shape.hpp"
#include "lili2d/geometry/line_shape.hpp"

namespace lili {

RectShape
getRectShape(Vec2 pos, Vec2 size) noexcept
{
    return RectShape{ pos, pos + size };
}

RectShape
getRectShape(CircleShape circle) noexcept
{
    Vec2 offset(circle.radius, circle.radius);
    return RectShape{ circle.center - offset, circle.center + offset };
}

RectShape
getRectShape(LineShape line) noexcept
{
    return RectShape{
        Vec2(
            std::min(line.start.x, line.end.x),
            std::min(line.start.y, line.end.y)
        ),
        Vec2(
            std::max(line.start.x, line.end.x),
            std::max(line.start.y, line.end.y)
        ),
    };
}

bool
intersect(RectShape a, RectShape b) noexcept
{
    return (a.min.x <= b.max.x && a.max.x >= b.min.x) &&
           (a.min.y <= b.max.y && a.max.y >= b.min.y);
}

bool
intersect(RectShape rect, CircleShape circle) noexcept
{
    float closest_x = std::clamp(circle.center.x, rect.min.x, rect.max.x);
    float closest_y = std::clamp(circle.center.y, rect.min.y, rect.max.y);
    Vec2 closest(closest_x, closest_y);
    Vec2 diff = circle.center - closest;
    return diff.dot(diff) <= circle.radius * circle.radius;
}

bool
intersect(RectShape rect, LineShape line) noexcept
{
    float dx = line.end.x - line.start.x;
    float dy = line.end.y - line.start.y;

    float t_enter = 0.0f;
    float t_exit = 1.0f;

    if (dx == 0.0f) {
        if (line.start.x < rect.min.x || line.start.x > rect.max.x)
            return false;
    } else {
        float t1 = (rect.min.x - line.start.x) / dx;
        float t2 = (rect.max.x - line.start.x) / dx;
        if (t1 > t2)
            std::swap(t1, t2);
        t_enter = std::max(t_enter, t1);
        t_exit = std::min(t_exit, t2);
        if (t_enter > t_exit)
            return false;
    }

    if (dy == 0.0f) {
        if (line.start.y < rect.min.y || line.start.y > rect.max.y)
            return false;
    } else {
        float t1 = (rect.min.y - line.start.y) / dy;
        float t2 = (rect.max.y - line.start.y) / dy;
        if (t1 > t2)
            std::swap(t1, t2);
        t_enter = std::max(t_enter, t1);
        t_exit = std::min(t_exit, t2);
        if (t_enter > t_exit)
            return false;
    }

    return t_enter <= t_exit;
}

bool
intersect(RectShape rect, Vec2 point) noexcept
{
    return contains(rect, point);
}

bool
overlaps(RectShape a, RectShape b) noexcept
{
    return (a.min.x < b.max.x && a.max.x > b.min.x) &&
           (a.min.y < b.max.y && a.max.y > b.min.y);
}

bool
overlaps(RectShape rect, CircleShape circle) noexcept
{
    float closest_x = std::clamp(circle.center.x, rect.min.x, rect.max.x);
    float closest_y = std::clamp(circle.center.y, rect.min.y, rect.max.y);
    Vec2 closest(closest_x, closest_y);
    Vec2 diff = circle.center - closest;
    return diff.dot(diff) < circle.radius * circle.radius;
}

bool
overlaps(RectShape rect, LineShape line) noexcept
{
    float dx = line.end.x - line.start.x;
    float dy = line.end.y - line.start.y;

    float t_enter = 0.0f;
    float t_exit = 1.0f;

    if (dx == 0.0f) {
        if (line.start.x <= rect.min.x || line.start.x >= rect.max.x)
            return false;
    } else {
        float t1 = (rect.min.x - line.start.x) / dx;
        float t2 = (rect.max.x - line.start.x) / dx;
        if (t1 > t2)
            std::swap(t1, t2);
        t_enter = std::max(t_enter, t1);
        t_exit = std::min(t_exit, t2);
        if (t_enter >= t_exit)
            return false;
    }

    if (dy == 0.0f) {
        if (line.start.y <= rect.min.y || line.start.y >= rect.max.y)
            return false;
    } else {
        float t1 = (rect.min.y - line.start.y) / dy;
        float t2 = (rect.max.y - line.start.y) / dy;
        if (t1 > t2)
            std::swap(t1, t2);
        t_enter = std::max(t_enter, t1);
        t_exit = std::min(t_exit, t2);
        if (t_enter >= t_exit)
            return false;
    }

    return t_enter < t_exit;
}

bool
overlaps(RectShape rect, Vec2 point) noexcept
{
    return (point.x > rect.min.x && point.x < rect.max.x) &&
           (point.y > rect.min.y && point.y < rect.max.y);
}

bool
contains(RectShape rect, Vec2 point) noexcept
{
    return (point.x >= rect.min.x && point.x <= rect.max.x) &&
           (point.y >= rect.min.y && point.y <= rect.max.y);
}

bool
contains(RectShape outer, RectShape inner) noexcept
{
    return (outer.min.x <= inner.min.x && outer.max.x >= inner.max.x) &&
           (outer.min.y <= inner.min.y && outer.max.y >= inner.max.y);
}

bool
contains(RectShape rect, CircleShape circle) noexcept
{
    return contains(rect, getRectShape(circle));
}

bool
contains(RectShape rect, LineShape line) noexcept
{
    return contains(rect, getRectShape(line));
}

} // namespace lili
