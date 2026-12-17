#pragma once

// Single-precision constants for motor-control calculations; no runtime sqrt/division.
// Keep these constants available to C++17 consumers without <numbers>.
// NOLINTBEGIN(modernize-use-std-numbers)
inline constexpr float SQRT2 = 1.4142135623730951F;      // sqrt(2)
inline constexpr float INV_SQRT2 = 0.7071067811865475F;  // 1 / sqrt(2)
inline constexpr float SQRT3 = 1.7320508075688773F;      // sqrt(3)
inline constexpr float INV_SQRT3 = 0.5773502691896258F;  // 1 / sqrt(3)
inline constexpr float HALF_SQRT3 = SQRT3 * 0.5F;        // sqrt(3) / 2
inline constexpr float TWO_THIRDS = 2.0F / 3.0F;

// PI_F avoids the PI macro provided by CMSIS-DSP.
inline constexpr float PI_F = 3.1415926535897932F;
inline constexpr float TWO_PI = 2.0F * PI_F;
inline constexpr float HALF_PI = 0.5F * PI_F;
inline constexpr float INV_PI = 0.3183098861837907F;
// NOLINTEND(modernize-use-std-numbers)
