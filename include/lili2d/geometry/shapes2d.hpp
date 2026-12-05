#pragma once

#include "lili2d/geometry/vec2.hpp"

namespace lili {

/// @brief Defines the geometry of a 2D line.
struct LineShape
{
    Vec2 start = { 0.0f, 0.0f }; ///< The start position.
    Vec2 end = { 0.0f, 0.0f };   ///< The end position.
    float thickness = 1.0f;      ///< The thickness of the line.

    /// @brief Default constructor.
    constexpr LineShape() noexcept = default;
    /// @brief Constructs a line shape.
    /// @param start The start position.
    /// @param end The end position.
    /// @param thickness The thickness.
    constexpr LineShape(Vec2 start, Vec2 end, float thickness = 1.0f) noexcept
      : start(start)
      , end(end)
      , thickness(thickness)
    {
    }
};

} // namespace lili
