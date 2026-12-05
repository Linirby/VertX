#pragma once

#include <type_traits>

#include "lili2d/geometry/vec2.hpp"

namespace lili {

struct RectShape;
struct LineShape;

/// @brief Defines the geometry of a 2D circle.
struct CircleShape
{
    Vec2 center{};       ///< The center position.
    float radius = 0.0f; ///< The radius.
};

static_assert(
    std::is_trivially_copyable_v<CircleShape>,
    "CircleShape must be trivially copyable"
);

/// @brief Creates an inscribed CircleShape from a RectShape.
/// @param rect The rectangle to inscribe the circle in.
/// @return The inscribed CircleShape.
[[nodiscard]] CircleShape
getCircleShape(RectShape rect) noexcept;

/// @brief Creates the minimal enclosing CircleShape for a LineShape.
/// @param line The line segment defining the circle's diameter.
/// @return The enclosing CircleShape.
[[nodiscard]] CircleShape
getCircleShape(LineShape line) noexcept;

/// @brief Checks if two CircleShapes intersect (inclusive).
/// @param a The first circle.
/// @param b The second circle.
/// @return True if the circles intersect, false otherwise.
[[nodiscard]] bool
intersect(CircleShape a, CircleShape b) noexcept;

/// @brief Checks if a CircleShape intersects with a RectShape (inclusive).
/// @param circle The circle to test.
/// @param rect The rectangle to test against.
/// @return True if there is an intersection, false otherwise.
[[nodiscard]] bool
intersect(CircleShape circle, RectShape rect) noexcept;

/// @brief Checks if a CircleShape intersects with a LineShape segment
/// (inclusive).
/// @param circle The circle to test.
/// @param line The line segment to test against.
/// @return True if there is an intersection, false otherwise.
[[nodiscard]] bool
intersect(CircleShape circle, LineShape line) noexcept;

/// @brief Checks if a CircleShape intersects with a point (inclusive).
/// @param circle The circle to test.
/// @param point The 2D point to test against.
/// @return True if the point is inside or on the boundary, false otherwise.
[[nodiscard]] bool
intersect(CircleShape circle, Vec2 point) noexcept;

/// @brief Checks if two CircleShapes overlap (non-inclusive).
/// @param a The first circle.
/// @param b The second circle.
/// @return True if the circles strictly overlap, false otherwise.
[[nodiscard]] bool
overlaps(CircleShape a, CircleShape b) noexcept;

/// @brief Checks if a CircleShape overlaps with a RectShape (non-inclusive).
/// @param circle The circle to test.
/// @param rect The rectangle to test against.
/// @return True if there is a strict overlap, false otherwise.
[[nodiscard]] bool
overlaps(CircleShape circle, RectShape rect) noexcept;

/// @brief Checks if a CircleShape overlaps with a LineShape segment
/// (non-inclusive).
/// @param circle The circle to test.
/// @param line The line segment to test against.
/// @return True if there is a strict overlap, false otherwise.
[[nodiscard]] bool
overlaps(CircleShape circle, LineShape line) noexcept;

/// @brief Checks if a CircleShape overlaps with a point (non-inclusive).
/// @param circle The circle to test.
/// @param point The 2D point to test against.
/// @return True if the point is strictly inside the circle, false otherwise.
[[nodiscard]] bool
overlaps(CircleShape circle, Vec2 point) noexcept;

/// @brief Checks if a point is contained inside a CircleShape (inclusive).
/// @param circle The circle to test.
/// @param point The 2D point to test.
/// @return True if the point is inside or on the boundary, false otherwise.
[[nodiscard]] bool
contains(CircleShape circle, Vec2 point) noexcept;

/// @brief Checks if an outer CircleShape completely contains an inner
/// CircleShape.
/// @param outer The outer circle.
/// @param inner The inner circle to test.
/// @return True if outer completely contains inner, false otherwise.
[[nodiscard]] bool
contains(CircleShape outer, CircleShape inner) noexcept;

/// @brief Checks if a CircleShape completely contains a RectShape.
/// @param circle The circle to test.
/// @param rect The rectangle to test.
/// @return True if the circle completely contains the rectangle, false
/// otherwise.
[[nodiscard]] bool
contains(CircleShape circle, RectShape rect) noexcept;

/// @brief Checks if a CircleShape completely contains a LineShape.
/// @param circle The circle to test.
/// @param line The line segment to test.
/// @return True if the circle completely contains the line segment, false
/// otherwise.
[[nodiscard]] bool
contains(CircleShape circle, LineShape line) noexcept;

} // namespace lili
