#pragma once

#include <type_traits>

#include "lili2d/geometry/vec2.hpp"

namespace lili {

struct RectShape;
struct CircleShape;

/// @brief Defines the geometry of a 2D line segment.
struct LineShape
{
    Vec2 start{}; ///< The start position.
    Vec2 end{};   ///< The end position.
};

static_assert(
    std::is_trivially_copyable_v<LineShape>,
    "LineShape must be trivially copyable"
);

/// @brief Checks if two LineShape segments intersect (inclusive).
/// @param a The first line segment.
/// @param b The second line segment.
/// @return True if the segments intersect, false otherwise.
[[nodiscard]] bool
intersect(LineShape a, LineShape b) noexcept;

/// @brief Checks if a LineShape segment intersects with a RectShape
/// (inclusive).
/// @param line The line segment to test.
/// @param rect The rectangle to test against.
/// @return True if there is an intersection, false otherwise.
[[nodiscard]] bool
intersect(LineShape line, RectShape rect) noexcept;

/// @brief Checks if a LineShape segment intersects with a CircleShape
/// (inclusive).
/// @param line The line segment to test.
/// @param circle The circle to test against.
/// @return True if there is an intersection, false otherwise.
[[nodiscard]] bool
intersect(LineShape line, CircleShape circle) noexcept;

/// @brief Checks if a LineShape segment intersects with a point (inclusive).
/// @param line The line segment to test.
/// @param point The 2D point to test against.
/// @return True if the point lies on the segment, false otherwise.
[[nodiscard]] bool
intersect(LineShape line, Vec2 point) noexcept;

/// @brief Checks if two LineShape segments overlap (non-inclusive).
/// @param a The first line segment.
/// @param b The second line segment.
/// @return True if the segments cross in their open interiors or share a
/// positive-length collinear sub-segment, false otherwise.
[[nodiscard]] bool
overlaps(LineShape a, LineShape b) noexcept;

/// @brief Checks if a LineShape segment overlaps with a RectShape
/// (non-inclusive).
/// @param line The line segment to test.
/// @param rect The rectangle to test against.
/// @return True if there is a strict overlap, false otherwise.
[[nodiscard]] bool
overlaps(LineShape line, RectShape rect) noexcept;

/// @brief Checks if a LineShape segment overlaps with a CircleShape
/// (non-inclusive).
/// @param line The line segment to test.
/// @param circle The circle to test against.
/// @return True if there is a strict overlap, false otherwise.
[[nodiscard]] bool
overlaps(LineShape line, CircleShape circle) noexcept;

/// @brief Checks if a point lies strictly in the interior of a LineShape
/// segment (non-inclusive of endpoints).
/// @param line The line segment to test.
/// @param point The 2D point to test against.
/// @return True if the point lies strictly between start and end, false
/// otherwise.
[[nodiscard]] bool
overlaps(LineShape line, Vec2 point) noexcept;

/// @brief Checks if a point lies on a LineShape segment (inclusive).
/// @param line The line segment to test.
/// @param point The 2D point to test.
/// @return True if the point lies on the segment, false otherwise.
[[nodiscard]] bool
contains(LineShape line, Vec2 point) noexcept;

/// @brief Checks if an outer LineShape segment completely contains an inner
/// LineShape segment.
/// @param outer The outer line segment.
/// @param inner The inner line segment to test.
/// @return True if outer completely contains inner, false otherwise.
[[nodiscard]] bool
contains(LineShape outer, LineShape inner) noexcept;

} // namespace lili
