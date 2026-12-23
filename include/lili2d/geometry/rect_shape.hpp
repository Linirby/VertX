#pragma once

#include <type_traits>

#include "lili2d/geometry/vec2.hpp"

namespace lili {

struct CircleShape;
struct LineShape;

/// @brief Defines the geometry of a 2D axis-aligned rectangle.
struct RectShape
{
    Vec2 min{}; ///< The minimum coordinates (top-left).
    Vec2 max{}; ///< The maximum coordinates (bottom-right).
};

static_assert(
    std::is_trivially_copyable_v<RectShape>,
    "RectShape must be trivially copyable"
);

/// @brief Creates a RectShape from a top-left position and size.
/// @param pos The top-left position.
/// @param size The width and height.
/// @return The resulting RectShape.
[[nodiscard]] RectShape
getRectShape(Vec2 pos, Vec2 size) noexcept;

/// @brief Creates the bounding RectShape enclosing a CircleShape.
/// @param circle The circle to bound.
/// @return The bounding RectShape.
[[nodiscard]] RectShape
getRectShape(CircleShape circle) noexcept;

/// @brief Creates the bounding RectShape enclosing a LineShape.
/// @param line The line segment to bound.
/// @return The bounding RectShape.
[[nodiscard]] RectShape
getRectShape(LineShape line) noexcept;

/// @brief Checks if two RectShapes intersect (inclusive).
/// @param a The first rectangle.
/// @param b The second rectangle.
/// @return True if the rectangles intersect, false otherwise.
[[nodiscard]] bool
intersect(RectShape a, RectShape b) noexcept;

/// @brief Checks if a RectShape intersects with a CircleShape (inclusive).
/// @param rect The rectangle to test.
/// @param circle The circle to test against.
/// @return True if there is an intersection, false otherwise.
[[nodiscard]] bool
intersect(RectShape rect, CircleShape circle) noexcept;

/// @brief Checks if a RectShape intersects with a LineShape segment
/// (inclusive).
/// @param rect The rectangle to test.
/// @param line The line segment to test against.
/// @return True if there is an intersection, false otherwise.
[[nodiscard]] bool
intersect(RectShape rect, LineShape line) noexcept;

/// @brief Checks if a RectShape intersects with a point (inclusive).
/// @param rect The rectangle to test.
/// @param point The 2D point to test against.
/// @return True if the point is inside or on the boundary, false otherwise.
[[nodiscard]] bool
intersect(RectShape rect, Vec2 point) noexcept;

/// @brief Checks if two RectShapes overlap (non-inclusive).
/// @param a The first rectangle.
/// @param b The second rectangle.
/// @return True if the rectangles strictly overlap, false otherwise.
[[nodiscard]] bool
overlaps(RectShape a, RectShape b) noexcept;

/// @brief Checks if a RectShape overlaps with a CircleShape (non-inclusive).
/// @param rect The rectangle to test.
/// @param circle The circle to test against.
/// @return True if there is a strict overlap, false otherwise.
[[nodiscard]] bool
overlaps(RectShape rect, CircleShape circle) noexcept;

/// @brief Checks if a RectShape overlaps with a LineShape segment
/// (non-inclusive).
/// @param rect The rectangle to test.
/// @param line The line segment to test against.
/// @return True if there is a strict overlap, false otherwise.
[[nodiscard]] bool
overlaps(RectShape rect, LineShape line) noexcept;

/// @brief Checks if a RectShape overlaps with a point (non-inclusive).
/// @param rect The rectangle to test.
/// @param point The 2D point to test against.
/// @return True if the point is strictly inside the rectangle, false otherwise.
[[nodiscard]] bool
overlaps(RectShape rect, Vec2 point) noexcept;

/// @brief Checks if a point is contained inside a RectShape (inclusive).
/// @param rect The rectangle to test.
/// @param point The 2D point to test.
/// @return True if the point is inside or on the boundary, false otherwise.
[[nodiscard]] bool
contains(RectShape rect, Vec2 point) noexcept;

/// @brief Checks if an outer RectShape completely contains an inner RectShape.
/// @param outer The outer rectangle.
/// @param inner The inner rectangle to test.
/// @return True if outer completely contains inner, false otherwise.
[[nodiscard]] bool
contains(RectShape outer, RectShape inner) noexcept;

/// @brief Checks if a RectShape completely contains a CircleShape.
/// @param rect The rectangle to test.
/// @param circle The circle to test.
/// @return True if the rectangle completely contains the circle, false
/// otherwise.
[[nodiscard]] bool
contains(RectShape rect, CircleShape circle) noexcept;

/// @brief Checks if a RectShape completely contains a LineShape.
/// @param rect The rectangle to test.
/// @param line The line segment to test.
/// @return True if the rectangle completely contains the line segment, false
/// otherwise.
[[nodiscard]] bool
contains(RectShape rect, LineShape line) noexcept;

} // namespace lili
