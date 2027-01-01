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

#ifndef AE_NUMERIC_TEXT_IO_H_
#define AE_NUMERIC_TEXT_IO_H_

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>

#include "ae-numeric/exponential.h"
#include "ae-numeric/fixed_point.h"
#include "ae-numeric/integer_math.h"
#include "ae-numeric/numeric_traits.h"
#include "ae-numeric/tiered_int.h"

namespace ae {
namespace text_io_internal {

constexpr std::size_t CountDigits10(std::uint64_t value) {
  std::size_t digits = 1;
  while (value >= 10) {
    value /= 10;
    ++digits;
  }
  return digits;
}

constexpr std::size_t CountDigits10Signed(std::int64_t value) {
  if (value == 0) {
    return 1;
  }
  if (value < 0) {
    return 1 + CountDigits10(static_cast<std::uint64_t>(-(value + 1)) + 1);
  }
  return CountDigits10(static_cast<std::uint64_t>(value));
}

constexpr std::uint64_t Pow2u(unsigned bits) {
  return bits >= 64 ? 0 : (std::uint64_t{1} << bits);
}

struct DecimalParseResult {
  bool ok = false;
  bool negative = false;
  std::int64_t num = 0;
  std::int64_t den = 1;
};

constexpr bool IsDigit(char c) {
  return c >= '0' && c <= '9';
}

constexpr DecimalParseResult ParseDecimal(std::string_view text) {
  DecimalParseResult result;
  if (text.empty()) {
    return result;
  }

  std::size_t index = 0;
  if (text[index] == '+' || text[index] == '-') {
    result.negative = (text[index] == '-');
    ++index;
    if (index >= text.size()) {
      return result;
    }
  }

  std::int64_t integer_part = 0;
  bool has_integer = false;
  while (index < text.size() && IsDigit(text[index])) {
    has_integer = true;
    integer_part = integer_part * 10 + (text[index] - '0');
    if (integer_part > std::numeric_limits<std::int64_t>::max() / 10) {
      return result;
    }
    ++index;
  }

  std::int64_t fraction_num = 0;
  std::int64_t fraction_den = 1;
  if (index < text.size()) {
    if (text[index] != '.') {
      return result;
    }
    ++index;
    if (index >= text.size()) {
      return result;
    }
    std::size_t fraction_digits = 0;
    while (index < text.size() && IsDigit(text[index])) {
      if (fraction_digits >= 19) {
        return result;
      }
      ++fraction_digits;
      if (fraction_den > std::numeric_limits<std::int64_t>::max() / 10) {
        return result;
      }
      fraction_den *= 10;
      fraction_num = fraction_num * 10 + (text[index] - '0');
      if (fraction_num > std::numeric_limits<std::int64_t>::max() / 10) {
        return result;
      }
      ++index;
    }
    if (index != text.size()) {
      return result;
    }
  } else if (!has_integer) {
    return result;
  }

  if (fraction_den == 1) {
    result.num = integer_part;
    result.den = 1;
    result.ok = true;
    return result;
  }

  result.num = integer_part * fraction_den + fraction_num;
  result.den = fraction_den;
  result.ok = true;
  return result;
}

constexpr DecimalParseResult NormalizeDecimal(DecimalParseResult value) {
  if (!value.ok) {
    return value;
  }
  if (value.num == 0) {
    value.negative = false;
    value.den = 1;
    return value;
  }
  auto const g = static_cast<std::int64_t>(integer_math::GcdU64(
      static_cast<std::uint64_t>(value.num),
      static_cast<std::uint64_t>(value.den)));
  value.num /= g;
  value.den /= g;
  if (value.den < 0) {
    value.num = -value.num;
    value.den = -value.den;
  }
  return value;
}

template <typename RepValue>
constexpr bool RawFromRatioInRange(std::int64_t num, std::int64_t den,
                                   int scale_exp, RepValue raw_min,
                                   RepValue raw_max, RepValue& raw_out) {
  if (den == 0) {
    return false;
  }

  bool const negative = (num < 0) ^ (den < 0);
  std::uint64_t abs_num = integer_math::AbsI64ToU64(num);
  std::uint64_t abs_den = integer_math::AbsI64ToU64(den);

  if constexpr (!std::is_signed_v<RepValue>) {
    if (negative) {
      return false;
    }
  }

  std::uint64_t magnitude = 0;
  if (scale_exp < 0) {
    unsigned const shift = static_cast<unsigned>(-scale_exp);
    if (!integer_math::RoundMulPow2DivU64(abs_num, abs_den, shift, magnitude)) {
      return false;
    }
  } else if (scale_exp > 0) {
    unsigned const shift = static_cast<unsigned>(scale_exp);
    if (!integer_math::RoundDivPow2U64(abs_num, abs_den, shift, magnitude)) {
      return false;
    }
  } else if (!integer_math::RoundDivU64(abs_num, abs_den, magnitude)) {
    return false;
  }

  std::int64_t signed_rounded = 0;
  if (negative) {
    if (magnitude >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) +
            1U) {
      return false;
    }
    if (magnitude ==
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) +
            1U) {
      signed_rounded = std::numeric_limits<std::int64_t>::min();
    } else {
      signed_rounded = -static_cast<std::int64_t>(magnitude);
    }
  } else {
    if (magnitude >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
      return false;
    }
    signed_rounded = static_cast<std::int64_t>(magnitude);
  }

  auto const min64 = static_cast<std::int64_t>(raw_min);
  auto const max64 = static_cast<std::int64_t>(raw_max);
  if (signed_rounded < min64 || signed_rounded > max64) {
    return false;
  }

  raw_out = static_cast<RepValue>(signed_rounded);
  return true;
}

inline std::to_chars_result WriteChar(char* first, char* last, char c) {
  if (first == last) {
    return {first, std::errc::value_too_large};
  }
  *first = c;
  return {first + 1, std::errc()};
}

inline std::to_chars_result WriteChars(char* first, char* last,
                                       std::string_view text) {
  if (static_cast<std::size_t>(last - first) < text.size()) {
    return {first, std::errc::value_too_large};
  }
  for (char c : text) {
    *first++ = c;
  }
  return {first, std::errc()};
}

template <typename Int>
inline std::to_chars_result WriteInteger(char* first, char* last, Int value) {
  return std::to_chars(first, last, value);
}

inline std::to_chars_result WriteUnsignedDecimal(char* first, char* last,
                                                 std::uint64_t value) {
  char buffer[32];
  auto const result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  if (result.ec != std::errc()) {
    return {first, result.ec};
  }
  return WriteChars(
      first, last,
      std::string_view(buffer, static_cast<std::size_t>(result.ptr - buffer)));
}

inline std::to_chars_result WriteSignedDecimal(char* first, char* last,
                                               std::int64_t value) {
  char buffer[32];
  auto const result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  if (result.ec != std::errc()) {
    return {first, result.ec};
  }
  return WriteChars(
      first, last,
      std::string_view(buffer, static_cast<std::size_t>(result.ptr - buffer)));
}

inline std::from_chars_result ParseInteger(std::string_view text,
                                           std::int64_t& value) {
  return std::from_chars(text.data(), text.data() + text.size(), value);
}

template <typename RepValue>
inline std::to_chars_result FormatFixedPointScaled(char* first, char* last,
                                                   RepValue raw, int scale_exp,
                                                   bool is_signed) {
  if (scale_exp >= 0) {
    if (is_signed) {
      const std::int64_t logical = static_cast<std::int64_t>(raw)
                                   << static_cast<unsigned>(scale_exp);
      return WriteSignedDecimal(first, last, logical);
    }
    const std::uint64_t logical = static_cast<std::uint64_t>(raw)
                                  << static_cast<unsigned>(scale_exp);
    return WriteUnsignedDecimal(first, last, logical);
  }

  const unsigned fraction_bits = static_cast<unsigned>(-scale_exp);
  const std::uint64_t denominator = Pow2u(fraction_bits);

  bool negative = false;
  std::uint64_t magnitude = 0;
  if (is_signed) {
    auto const signed_raw = static_cast<std::int64_t>(raw);
    negative = signed_raw < 0;
    magnitude = static_cast<std::uint64_t>(negative ? -signed_raw : signed_raw);
  } else {
    magnitude = static_cast<std::uint64_t>(raw);
  }

  const std::uint64_t integer_part = magnitude / denominator;
  std::uint64_t fraction_part = magnitude % denominator;

  char fraction_digits[64]{};
  std::size_t fraction_len = 0;
  constexpr std::size_t kMaxFractionDigits = 18;
  while (fraction_part != 0 && fraction_len < kMaxFractionDigits &&
         fraction_len + 1 < sizeof(fraction_digits)) {
    fraction_part *= 10;
    const std::uint64_t digit = fraction_part / denominator;
    fraction_part %= denominator;
    fraction_digits[fraction_len++] =
        static_cast<char>('0' + static_cast<char>(digit));
  }
  if (fraction_part != 0 && fraction_len > 0) {
    if (fraction_digits[fraction_len - 1] < '9') {
      ++fraction_digits[fraction_len - 1];
    }
  }
  while (fraction_len > 0 && fraction_digits[fraction_len - 1] == '0') {
    --fraction_len;
  }

  char* cursor = first;
  if (negative) {
    auto const sign_result = WriteChar(cursor, last, '-');
    if (sign_result.ec != std::errc()) {
      return sign_result;
    }
    cursor = sign_result.ptr;
  }

  auto const integer_result = WriteUnsignedDecimal(cursor, last, integer_part);
  if (integer_result.ec != std::errc()) {
    return integer_result;
  }
  cursor = integer_result.ptr;

  if (fraction_len == 0) {
    return {cursor, std::errc()};
  }

  auto const dot_result = WriteChar(cursor, last, '.');
  if (dot_result.ec != std::errc()) {
    return dot_result;
  }
  cursor = dot_result.ptr;

  return WriteChars(cursor, last,
                    std::string_view(fraction_digits, fraction_len));
}

}  // namespace text_io_internal

template <typename T>
struct TextIO;

template <typename T>
constexpr std::size_t MaxTextSize() {
  return TextIO<T>::kMaxTextSize;
}

template <typename T>
std::to_chars_result ToChars(char* first, char* last, T value) {
  return TextIO<T>::ToChars(first, last, value);
}

template <typename T>
std::from_chars_result FromChars(char const* first, char const* last,
                                 T& value) {
  return TextIO<T>::FromChars(first, last, value);
}

template <typename T>
std::string ToString(T value) {
  char buffer[TextIO<T>::kMaxTextSize];
  auto const result = ToChars(buffer, buffer + sizeof(buffer), value);
  if (result.ec != std::errc()) {
    return {};
  }
  return std::string(buffer, static_cast<std::size_t>(result.ptr - buffer));
}

template <typename T>
bool FromString(std::string_view text, T& value) {
  auto const result = FromChars(text.data(), text.data() + text.size(), value);
  return result.ec == std::errc() && result.ptr == text.data() + text.size();
}

template <typename WireCell, std::uint32_t... TierMaxVals>
struct TextIO<TieredInt<WireCell, TierMaxVals...>> {
  using T = TieredInt<WireCell, TierMaxVals...>;
  using ValueType = typename T::ValueType;

  static constexpr std::size_t kMaxTextSize =
      text_io_internal::CountDigits10Signed(
          static_cast<std::int64_t>(T::kUpper)) +
      (T::kIsSigned ? 1 : 0);

  static std::to_chars_result ToChars(char* first, char* last, T value) {
    if constexpr (T::kIsSigned) {
      return text_io_internal::WriteSignedDecimal(
          first, last, static_cast<std::int64_t>(value.value_));
    }
    return text_io_internal::WriteUnsignedDecimal(
        first, last, static_cast<std::uint64_t>(value.value_));
  }

  static std::from_chars_result FromChars(char const* first, char const* last,
                                          T& value) {
    std::string_view const text(first, static_cast<std::size_t>(last - first));
    if constexpr (T::kIsSigned) {
      std::int64_t parsed = 0;
      auto const result = text_io_internal::ParseInteger(text, parsed);
      if (result.ec != std::errc() || result.ptr != text.data() + text.size()) {
        return {first, std::errc::invalid_argument};
      }
      if (parsed < static_cast<std::int64_t>(T::kLower) ||
          parsed > static_cast<std::int64_t>(T::kUpper)) {
        return {first, std::errc::result_out_of_range};
      }
      value = T{static_cast<ValueType>(parsed)};
      return {last, std::errc()};
    }

    std::int64_t parsed = 0;
    auto const result = text_io_internal::ParseInteger(text, parsed);
    if (result.ec != std::errc() || result.ptr != text.data() + text.size() ||
        parsed < 0) {
      return {first, std::errc::invalid_argument};
    }
    if (parsed > static_cast<std::int64_t>(T::kUpper)) {
      return {first, std::errc::result_out_of_range};
    }
    value = T{static_cast<ValueType>(parsed)};
    return {last, std::errc()};
  }
};

namespace text_io_internal {

// Little-endian decimal digits. Scaling a 64-bit raw magnitude by 2^e
// is equivalent to multiplying by 5^-e and placing the decimal point
// -e places from the right when e is negative.
template <typename T>
inline constexpr std::size_t kWideTextSize =
    23 + T::kFractionBits + T::kLeftShift;

template <typename T>
std::to_chars_result FormatWideFixed(char* first, char* last, T value) {
  char digits[kWideTextSize<T>]{};
  const auto raw = value.RawValue();
  auto magnitude = fixed_point_internal::Magnitude64(raw);
  std::size_t size = 0;
  do {
    digits[size++] = static_cast<char>(magnitude % 10);
    magnitude /= 10;
  } while (magnitude != 0);

  constexpr int fraction = T::kFractionBits;
  constexpr int factor = fraction > 0 ? 5 : 2;
  if (raw != 0) {
    for (int i = 0; i < fraction + T::kLeftShift; ++i) {
      int carry = 0;
      for (std::size_t j = 0; j < size; ++j) {
        const int digit = digits[j] * factor + carry;
        digits[j] = static_cast<char>(digit % 10);
        carry = digit / 10;
      }
      if (carry != 0) digits[size++] = static_cast<char>(carry);
    }
  }
  const auto places = static_cast<std::size_t>(fraction);
  const std::size_t top = std::max(size, places + 1);
  std::size_t bottom = 0;
  while (bottom < places && digits[bottom] == 0) ++bottom;
  const bool negative = fixed_point_internal::IsNegative(raw);
  const std::size_t needed = top - bottom + (bottom < places) + negative;
  if (static_cast<std::size_t>(last - first) < needed) {
    return {last, std::errc::value_too_large};
  }
  if (negative) *first++ = '-';
  for (std::size_t i = top; i > bottom; --i) {
    *first++ = static_cast<char>('0' + digits[i - 1]);
    if (i - 1 == places && bottom < places) *first++ = '.';
  }
  return {first, {}};
}

template <typename T>
std::from_chars_result ParseWideFixed(const char* first, const char* last,
                                      T& value) {
  using fixed_point_internal::Magnitude64;
  constexpr auto invalid = std::errc::invalid_argument;
  constexpr auto overflow = std::errc::result_out_of_range;
  const char* cursor = first;
  const bool negative = cursor != last && *cursor == '-';
  if (cursor != last && (*cursor == '-' || *cursor == '+')) ++cursor;
  const char* whole = cursor;
  while (cursor != last && IsDigit(*cursor)) ++cursor;
  const char* whole_end = cursor;
  const char* fraction = last;
  if (cursor != last && *cursor == '.') {
    fraction = ++cursor;
    while (cursor != last && IsDigit(*cursor)) ++cursor;
    if (cursor == fraction) return {first, invalid};
  }
  if (cursor != last || (whole == whole_end && fraction == last)) {
    return {first, invalid};
  }
  if constexpr (!T::kIsSigned) {
    if (negative &&
        std::any_of(whole, last, [](char c) { return c >= '1' && c <= '9'; })) {
      return {first, overflow};
    }
  }
  while (whole != whole_end && *whole == '0') ++whole;

  // Divide the whole portion by 2^e in decimal for coarse scales. The
  // highest discarded binary bit alone determines nearest rounding.
  char digits[20 + T::kLeftShift]{};
  const auto count = static_cast<std::size_t>(whole_end - whole);
  if (count > sizeof(digits)) return {first, overflow};
  for (std::size_t i = 0; i < count; ++i) {
    digits[i] = static_cast<char>(whole[i] - '0');
  }
  unsigned round_up = 0;
  for (int step = 0; step < T::kLeftShift; ++step) {
    round_up = 0;
    for (std::size_t i = 0; i < count; ++i) {
      const unsigned digit = 10 * round_up + digits[i];
      digits[i] = static_cast<char>(digit / 2);
      round_up = digit % 2;
    }
  }
  const auto limit = Magnitude64(negative ? T::kRawMin : T::kRawMax);
  std::uint64_t raw = 0;
  for (std::size_t i = 0; i < count; ++i) {
    if (!integer_math::MulU64Checked(raw, 10, raw) ||
        !integer_math::AddU64Checked(raw, digits[i], raw)) {
      return {first, overflow};
    }
  }

  if constexpr (T::kLeftShift == 0) {
    // The rounding thresholds have at most fraction_bits + 1 decimal
    // places. Further digits cannot move a truncated prefix across one.
    char decimal[T::kFractionBits + 1]{};
    const auto used = std::min<std::size_t>(sizeof(decimal), last - fraction);
    for (std::size_t i = 0; i < used; ++i) {
      decimal[i] = static_cast<char>(fraction[i] - '0');
    }
    for (int bit = 0; bit <= T::kFractionBits; ++bit) {
      unsigned carry = 0;
      for (std::size_t i = used; i != 0; --i) {
        const unsigned doubled = 2 * decimal[i - 1] + carry;
        decimal[i - 1] = static_cast<char>(doubled % 10);
        carry = doubled / 10;
      }
      if (bit == T::kFractionBits) {
        round_up = carry;
      } else {
        if (raw > UINT64_MAX / 2) return {first, overflow};
        raw = 2 * raw + carry;
      }
    }
  }
  if (raw > limit || round_up > limit - raw) {
    return {first, overflow};
  }
  value = T::FromRaw(fixed_point_internal::ClampMagnitude(
      {0, raw + round_up}, negative, T::kRawMin, T::kRawMax));
  return {last, {}};
}

}  // namespace text_io_internal

template <typename Rep, auto Max>
struct TextIO<FixedPoint<Rep, Max>> {
  using T = FixedPoint<Rep, Max>;
  using RepValue = typename T::rep_value_type;

  static constexpr std::size_t kMaxTextSize = [] {
    if constexpr (T::kIsWide) {
      return text_io_internal::kWideTextSize<T>;
    } else {
      return text_io_internal::CountDigits10Signed(
                 static_cast<std::int64_t>(T::kRawMax)) +
             static_cast<std::size_t>(T::kFractionBits) + 4;
    }
  }();

  static std::to_chars_result ToChars(char* first, char* last, T value) {
    if constexpr (T::kIsWide) {
      return text_io_internal::FormatWideFixed(first, last, value);
    } else {
      return text_io_internal::FormatFixedPointScaled(
          first, last, value.RawValue(), T::kScaleExp, T::kIsSigned);
    }
  }

  static std::from_chars_result FromChars(char const* first, char const* last,
                                          T& value) {
    if constexpr (T::kIsWide) {
      return text_io_internal::ParseWideFixed(first, last, value);
    } else {
      std::string_view const text(first,
                                  static_cast<std::size_t>(last - first));
      auto parsed = text_io_internal::NormalizeDecimal(
          text_io_internal::ParseDecimal(text));
      if (!parsed.ok) {
        return {first, std::errc::invalid_argument};
      }
      if (parsed.negative) {
        parsed.num = -parsed.num;
      }

      RepValue raw = 0;
      if (!text_io_internal::RawFromRatioInRange(parsed.num, parsed.den,
                                                 T::kScaleExp, T::kRawMin,
                                                 T::kRawMax, raw)) {
        return {first, std::errc::result_out_of_range};
      }

      value = T::FromRaw(raw);
      return {last, std::errc()};
    }
  }
};

template <typename RuntimeT, typename WireT, auto MinMagnitude,
          auto BoundaryMagnitude, auto BoundaryCode>
struct TextIO<Exponential<RuntimeT, WireT, MinMagnitude, BoundaryMagnitude,
                          BoundaryCode>> {
  using T = Exponential<RuntimeT, WireT, MinMagnitude, BoundaryMagnitude,
                        BoundaryCode>;

  static constexpr std::size_t kMaxTextSize = TextIO<RuntimeT>::kMaxTextSize;

  static std::to_chars_result ToChars(char* first, char* last, T value) {
    return TextIO<RuntimeT>::ToChars(first, last, value.ToRuntime());
  }

  static std::from_chars_result FromChars(char const* first, char const* last,
                                          T& value) {
    RuntimeT runtime = RuntimeT::FromInteger(0);
    auto const runtime_result =
        TextIO<RuntimeT>::FromChars(first, last, runtime);
    if (runtime_result.ec != std::errc()) {
      return runtime_result;
    }
    value = T::FromRuntime(runtime);
    return {last, std::errc()};
  }
};

}  // namespace ae

#endif  // AE_NUMERIC_TEXT_IO_H_
