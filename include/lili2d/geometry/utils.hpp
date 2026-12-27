#pragma once

namespace lili {

[[nodiscard]] constexpr inline float
abs(float value) noexcept
{
    return (value < 0) ? -value : value;
}

/// @brief Converts degrees to radians.
/// @param degrees The angle in degrees.
/// @return The angle in radians.
[[nodiscard]] constexpr inline float
degToRad(float degrees) noexcept
{
    return degrees * 3.14159265358979323846f / 180.0f;
}

/// @brief Converts radians to degrees.
/// @param radians The angle in radians.
/// @return The angle in degrees.
[[nodiscard]] constexpr inline float
radToDeg(float radians) noexcept
{
    return radians * 180.0f / 3.14159265358979323846f;
}

} // namespace lili
