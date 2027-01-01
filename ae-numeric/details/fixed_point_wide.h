/*
 * Copyright 2026 Aethernet Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef AE_NUMERIC_DETAILS_FIXED_POINT_WIDE_H_
#define AE_NUMERIC_DETAILS_FIXED_POINT_WIDE_H_

#include <bit>
#include <compare>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "ae-numeric/integer_math.h"

namespace ae::fixed_point_internal {

// Two limbs keep constant evaluation and runtime arithmetic identical on
// compilers with and without a native 128-bit integer.
struct WideUInt {
  std::uint64_t hi;
  std::uint64_t lo;

  constexpr auto operator<=>(const WideUInt&) const = default;
};

constexpr int BitWidth(WideUInt value) {
  return value.hi ? 64 + std::bit_width(value.hi) : std::bit_width(value.lo);
}

// Internal shifts take counts in [0, 128]. Bits outside the limbs are lost.
constexpr WideUInt ShiftLeft(WideUInt value, int bits) {
  if (bits == 0) return value;
  if (bits == 128) return {};
  if (bits >= 64) return {value.lo << (bits - 64), 0};
  return {(value.hi << bits) | (value.lo >> (64 - bits)), value.lo << bits};
}

constexpr WideUInt ShiftRight(WideUInt value, int bits) {
  if (bits == 0) return value;
  if (bits == 128) return {};
  if (bits >= 64) return {0, value.hi >> (bits - 64)};
  return {value.hi >> bits, (value.lo >> bits) | (value.hi << (64 - bits))};
}

constexpr WideUInt WideMul(std::uint64_t a, std::uint64_t b) {
  constexpr auto mask = std::uint64_t{0xffffffff};
  const auto low = (a & mask) * (b & mask);
  const auto middle = (a >> 32) * (b & mask) + (low >> 32);
  const auto carry = (a & mask) * (b >> 32) + (middle & mask);
  return {(a >> 32) * (b >> 32) + (middle >> 32) + (carry >> 32),
          (carry << 32) | (low & mask)};
}

constexpr WideUInt WideAdd(WideUInt a, WideUInt b) {
  const auto low = a.lo + b.lo;
  return {a.hi + b.hi + (low < a.lo), low};
}

// Requires a >= b.
constexpr WideUInt WideSub(WideUInt a, WideUInt b) {
  return {a.hi - b.hi - (a.lo < b.lo), a.lo - b.lo};
}

constexpr int CompareScaled(WideUInt a, int shift, WideUInt b) {
  const int a_width = BitWidth(a);
  const int b_width = BitWidth(b);
  if (a_width == 0 || b_width == 0) return (a_width > 0) - (b_width > 0);
  if (a_width + shift != b_width) return a_width + shift < b_width ? -1 : 1;
  if (shift < 0) {
    b = ShiftLeft(b, -shift);
  } else {
    a = ShiftLeft(a, shift);
  }
  return (a > b) - (a < b);
}

template <typename T>
constexpr bool IsNegative(T value) {
  if constexpr (std::is_signed_v<T>) return value < 0;
  return false;
}

template <typename T>
constexpr std::uint64_t Magnitude64(T value) {
  auto bits = static_cast<std::uint64_t>(value);
  return IsNegative(value) ? std::uint64_t{0} - bits : bits;
}

template <typename T>
constexpr T ClampMagnitude(WideUInt magnitude, bool negative, T min, T max) {
  const auto limit = Magnitude64(negative ? min : max);
  if (magnitude.hi != 0 || magnitude.lo >= limit) return negative ? min : max;
  if constexpr (std::is_signed_v<T>) {
    if (negative)
      return static_cast<T>(-static_cast<std::int64_t>(magnitude.lo));
  }
  return static_cast<T>(magnitude.lo);
}

template <typename T>
constexpr T ScaleMagnitude(WideUInt value, int shift, bool negative, T min,
                           T max) {
  if (BitWidth(value) == 0 || shift < -128) return T{0};
  if (shift >= 0) {
    if (BitWidth(value) + shift > 64) return negative ? min : max;
    return ClampMagnitude(ShiftLeft(value, shift), negative, min, max);
  }
  const auto half = ShiftRight(value, -shift - 1).lo & 1U;
  return ClampMagnitude(WideAdd(ShiftRight(value, -shift), {0, half}), negative,
                        min, max);
}

template <typename T>
constexpr T AddScaled(std::uint64_t a, int a_exp, bool a_negative,
                      std::uint64_t b, int b_exp, bool b_negative,
                      int result_exp, T min, T max) {
  if (a == 0) {
    return ScaleMagnitude({0, b}, b_exp - result_exp, b_negative, min, max);
  }
  if (b == 0) {
    return ScaleMagnitude({0, a}, a_exp - result_exp, a_negative, min, max);
  }
  if (a_exp < b_exp) {
    return AddScaled(b, b_exp, b_negative, a, a_exp, a_negative, result_exp,
                     min, max);
  }

  const int difference = a_exp - b_exp;
  const int room = 127 - BitWidth({0, a});
  const int aligned = difference < room ? difference : room;
  const int discarded = difference - aligned;
  const auto left = ShiftLeft({0, a}, aligned);
  const WideUInt right = {0, discarded < 64 ? b >> discarded : 0};
  const int shift = a_exp - aligned - result_exp;
  if (a_negative == b_negative) {
    return ScaleMagnitude(WideAdd(left, right), shift, a_negative, min, max);
  }
  if (left < right) {
    return ScaleMagnitude(WideSub(right, left), shift, b_negative, min, max);
  }

  auto magnitude = WideSub(left, right);
  // If alignment discarded a nonzero part of the subtrahend, the exact
  // difference lies just below this integer. At this width any result
  // that can fit is rounded after a right shift by at least one bit.
  if (discarded >= 64 || (discarded > 0 && (right.lo << discarded) != b)) {
    magnitude = WideSub(magnitude, {0, 1});
  }
  return ScaleMagnitude(magnitude, shift, a_negative, min, max);
}

template <typename T>
constexpr T ScaleRatio(std::uint64_t num, std::uint64_t den, int shift,
                       bool negative, T min, T max) {
  std::uint64_t rounded = 0;
  const bool fits =
      shift >= 0 ? integer_math::RoundMulPow2DivU64(num, den, shift, rounded)
                 : integer_math::RoundDivPow2U64(num, den, -shift, rounded);
  if (!fits) return negative ? min : max;
  return ClampMagnitude({0, rounded}, negative, min, max);
}

// An exact binary bound for integral and floating inputs. Derived operator
// bounds may be rounded upward when they need more than 64 significant bits.
struct BinaryBound {
  std::uint64_t significand;
  int exponent;
};

template <typename Float>
consteval BinaryBound FloatAsBinary(Float value) {
  static_assert(std::numeric_limits<Float>::radix == 2 &&
                std::numeric_limits<Float>::digits <= 64);
  if (value == 0) return {0, 0};
  int exponent = 0;
  while (value >= 2) {
    value *= Float{0.5};
    ++exponent;
  }
  while (value < 1) {
    value *= 2;
    --exponent;
  }
  constexpr int digits = std::numeric_limits<Float>::digits - 1;
  return {static_cast<std::uint64_t>(value * (std::uint64_t{1} << digits)),
          exponent - digits};
}

template <auto Max>
consteval BinaryBound WideBound() {
  if constexpr (std::is_same_v<decltype(Max), BinaryBound>) {
    static_assert(Max.significand > 0, "FixedPoint Max must be positive");
    return Max;
  } else if constexpr (std::is_integral_v<decltype(Max)>) {
    static_assert(Max > 0, "FixedPoint Max must be positive");
    return {static_cast<std::uint64_t>(Max), 0};
  } else {
    static_assert(std::is_floating_point_v<decltype(Max)>);
    static_assert(Max > 0 && Max <= std::numeric_limits<decltype(Max)>::max(),
                  "FixedPoint Max must be positive and finite");
    return FloatAsBinary(Max);
  }
}

constexpr int WideScaleExp(std::uint64_t raw_max, BinaryBound bound) {
  const int shift = BitWidth({0, bound.significand}) - BitWidth({0, raw_max});
  return bound.exponent + shift +
         (CompareScaled({0, raw_max}, shift, {0, bound.significand}) < 0);
}

constexpr bool WithinBound(std::uint64_t num, std::uint64_t den,
                           BinaryBound bound) {
  return CompareScaled(WideMul(den, bound.significand), bound.exponent,
                       {0, num}) >= 0;
}

constexpr BinaryBound RoundBoundUp(WideUInt value, int exponent) {
  const int excess = BitWidth(value) - 64;
  if (excess <= 0) return {value.lo, exponent};
  const auto high = ShiftRight(value, excess).lo;
  if (ShiftLeft({0, high}, excess) == value) return {high, exponent + excess};
  if (high == UINT64_MAX)
    return {std::uint64_t{1} << 63, exponent + excess + 1};
  return {high + 1, exponent + excess};
}

constexpr BinaryBound AddBounds(BinaryBound a, BinaryBound b) {
  if (a.exponent < b.exponent) return AddBounds(b, a);
  const int shift = a.exponent - b.exponent;
  // Leave a spare high bit for the sum. Round any discarded low
  // part of the smaller term up before forming the covering bound.
  const int room = 127 - BitWidth({0, a.significand});
  const int align = room < shift ? room : shift;
  const int discarded = shift - align;
  std::uint64_t small = b.significand;
  if (discarded >= 64) {
    small = 1;
  } else if (discarded > 0) {
    small = (small >> discarded) + ((small << (64 - discarded)) != 0);
  }
  return RoundBoundUp(WideAdd(ShiftLeft({0, a.significand}, align), {0, small}),
                      a.exponent - align);
}

template <bool Multiply, bool Wide, auto A, auto B>
consteval auto OperatorBound() {
  constexpr bool integral_bounds =
      std::is_integral_v<decltype(A)> && std::is_integral_v<decltype(B)>;
  if constexpr (!Wide) {
    if constexpr (Multiply) {
      return A * B;
    } else {
      return A + B;
    }
  } else if constexpr (integral_bounds) {
    constexpr auto a = static_cast<std::uint64_t>(A);
    constexpr auto b = static_cast<std::uint64_t>(B);
    constexpr auto result = Multiply ? WideMul(a, b) : WideAdd({0, a}, {0, b});
    if constexpr (result.hi == 0) {
      return result.lo;
    } else {
      return RoundBoundUp(result, 0);
    }
  } else {
    constexpr auto a = WideBound<A>();
    constexpr auto b = WideBound<B>();
    if constexpr (Multiply) {
      return RoundBoundUp(WideMul(a.significand, b.significand),
                          a.exponent + b.exponent);
    } else {
      return AddBounds(a, b);
    }
  }
}

}  // namespace ae::fixed_point_internal

#endif  // AE_NUMERIC_DETAILS_FIXED_POINT_WIDE_H_
