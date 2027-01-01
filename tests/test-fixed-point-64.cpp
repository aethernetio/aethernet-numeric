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

#include <unity.h>

#include <array>
#include <cstdint>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>

#include "ae-numeric/fixed_point.h"
#include "ae-numeric/ostream_io.h"
#include "ae-numeric/wire_io.h"

namespace {

using Q32 = ae::FixedPoint<std::int64_t, 2147483647>;
using I64 = ae::FixedPoint<std::int64_t, INT64_MAX>;
using U64 = ae::FixedPoint<std::uint64_t, UINT64_MAX>;
using Coarse = ae::FixedPoint<std::int64_t, UINT64_MAX>;
using UQ64 = ae::FixedPoint<std::uint64_t, 1>;
using Small = ae::FixedPoint<std::int16_t, 127>;
using SmallUnsigned = ae::FixedPoint<std::uint32_t, UINT32_MAX>;
constexpr auto kOne = std::int64_t{1} << 32;

static_assert(sizeof(Q32) == 8 && sizeof(U64) == 8);
static_assert(Q32::kScaleExp == -32);
static_assert(ae::FixedPoint<std::int64_t, 2147483648LL>::kScaleExp == -31);
static_assert(U64::kScaleExp == 0 && I64::kScaleExp == 0);
static_assert(Coarse::kScaleExp == 2);
static_assert(UQ64::kScaleExp == -63);
using Tiny = ae::FixedPoint<std::uint64_t, 0x1p-80>;
static_assert(Tiny::kScaleExp == -143);
using FractionalBound = ae::FixedPoint<std::int64_t, 0.125>;
static_assert(FractionalBound::kScaleExp == -65);
static_assert(FractionalBound::FromRatio(1, 4).RawValue() ==
              FractionalBound{0.125}.RawValue());
static_assert(FractionalBound::FromRatio(1, UINT64_MAX).RawValue() == 2);
constexpr auto kFractionalSum =
    FractionalBound{0.0625} + FractionalBound{0.0625};
static_assert(decltype(kFractionalSum)::Cast<FractionalBound>(kFractionalSum) ==
              FractionalBound{0.125});

static_assert(Q32{123}.RawValue() == 123 * kOne);
static_assert(Q32{-0.125}.RawValue() == -kOne / 8);
static_assert(Q32::FromRatio(INT64_MIN, UINT64_MAX).RawValue() == -kOne / 2);
static_assert(Q32::FromRatio(-1, std::uint64_t{1} << 33).RawValue() == -1);
static_assert(Q32::FromRatio(1, (std::uint64_t{1} << 33) + 1).RawValue() == 0);
static_assert(Q32::FromRatio(5, 0) == Q32{5});
static_assert(Q32::FromRatio(5, -2) == Q32{5});
static_assert(Q32::FromInteger(INT64_MIN) == Q32{-2147483647});
static_assert(Q32::FromDouble(2147483648.0) == Q32{2147483647});
static_assert(!Q32::TryFromRuntimeInteger(INT64_MIN));
static_assert(!I64::TryFromRuntimeInteger(INT64_MIN));
static_assert(U64{UINT64_MAX}.RawValue() == UINT64_MAX);
static_assert(U64::TryFromRuntimeInteger(UINT64_MAX) == U64{UINT64_MAX});
static_assert(U64::FromInteger(-1) == U64{0});

static_assert(Q32::FromRaw(INT64_MIN).RawValue() == INT64_MIN);
static_assert(Q32::FromRaw(INT64_MIN) < Q32{-2147483647});
static_assert(ae::AddTo<Q32>(Q32::FromRaw(INT64_MAX), Q32{1}).RawValue() ==
              INT64_MAX);
static_assert(ae::AddTo<Q32>(Q32::FromRaw(INT64_MIN), Q32{-1}).RawValue() ==
              INT64_MIN);
static_assert(ae::SubTo<Q32>(Q32{0}, Q32::FromRaw(INT64_MIN)).RawValue() ==
              INT64_MAX);
static_assert(ae::SubTo<Q32>(Q32::FromRaw(INT64_MIN), Q32{1}).RawValue() ==
              INT64_MIN);
static_assert(ae::AddTo<Q32>(Q32::FromRaw(INT64_MIN), Q32::FromRaw(INT64_MAX))
                  .RawValue() == -1);
static_assert(ae::AddTo<Small>(Q32{1000}, Q32{-999}) == Small{1});
static_assert(ae::SubTo<Small>(Q32{1000}, Small{1}).RawValue() ==
              Small::kRawMax);
static_assert(ae::SubTo<U64>(U64{0}, U64{1}) == U64{0});
static_assert(ae::AddTo<U64>(U64{UINT64_MAX}, U64{1}) == U64{UINT64_MAX});
static_assert(ae::AddTo<I64>(I64{-1}, Tiny::FromRaw(1)) == I64{-1});
static_assert(ae::AddTo<I64>(Q32{-0.5}, Tiny::FromRaw(1)) == I64{0});
static_assert(ae::SubTo<I64>(Q32{-0.5}, Tiny::FromRaw(1)) == I64{-1});

static_assert(ae::MulTo<Q32>(Q32{123456789}, Q32{2}) == Q32{246913578});
static_assert(ae::MulTo<Q32>(Q32::FromRaw(INT64_MIN), Q32{-1}).RawValue() ==
              INT64_MAX);
static_assert(ae::MulTo<Q32>(Q32::FromRaw(-1), Q32{0.5}).RawValue() == -1);
static_assert(ae::MulTo<U64>(U64{UINT64_MAX}, U64{UINT64_MAX}) ==
              U64{UINT64_MAX});
static_assert(ae::MulTo<UQ64>(UQ64::FromRaw(UINT64_MAX), UQ64::FromRaw(kOne))
                  .RawValue() == std::uint64_t{2} * kOne);

static_assert(ae::DivTo<Q32>(Q32{1000000000}, Q32{3}).RawValue() ==
              1431655765333333333LL);
static_assert(ae::DivTo<Q32>(Q32::FromRaw(1), Q32{-2}).RawValue() == -1);
static_assert(ae::DivTo<Q32>(Q32::FromRaw(INT64_MIN), Q32{-1}).RawValue() ==
              INT64_MAX);
static_assert(ae::DivTo<Q32>(Q32{-1}, Q32{0}).RawValue() == INT64_MIN);
static_assert(ae::DivTo<U64>(U64{UINT64_MAX}, U64{1}) == U64{UINT64_MAX});
static_assert(ae::DivTo<U64>(U64{UINT64_MAX}, Tiny::FromRaw(1)) ==
              U64{UINT64_MAX});
static_assert(ae::DivTo<U64>(Tiny::FromRaw(1), U64{UINT64_MAX}) == U64{0});

static_assert(Q32::Cast<Small>(Q32{1.5}) == Small{1.5});
static_assert(Small::Cast<Q32>(Small{-1.5}) == Q32{-1.5});
static_assert(Q32::Cast<I64>(Q32{-1.5}) == I64{-2});
static_assert(Q32::Cast<U64>(Q32{-1}) == U64{0});
static_assert(U64::Cast<Q32>(U64{UINT64_MAX}).RawValue() == INT64_MAX);
static_assert(I64::Cast<SmallUnsigned>(I64{1}).RawValue() == 1);
static_assert(Q32::AlignRawFromScale(1, INT32_MAX) == INT64_MAX);
static_assert(Q32::AlignRawFromScale(-1, INT32_MIN) == 0);
static_assert(Small::AlignRawFrom(Q32{1.5}) == Small{1.5}.RawValue());

constexpr auto kSum = Q32{3} + Small{2};
constexpr auto kDifference = Q32{3} - Small{2};
constexpr auto kProduct = Q32{3} * Q32{4};
static_assert(std::is_same_v<typename decltype(kSum)::rep_type, std::int64_t>);
static_assert(decltype(kSum)::kDeclaredMax == 2147483774ULL);
static_assert(decltype(kSum)::Cast<Q32>(kSum) == Q32{5});
static_assert(decltype(kDifference)::Cast<Q32>(kDifference) == Q32{1});
static_assert(decltype(kProduct)::Cast<Q32>(kProduct) == Q32{12});
constexpr Q32 kTwo{2};
constexpr auto kIntegerSum = kTwo + 1;
static_assert(decltype(kIntegerSum)::kDeclaredMax == 4294967294ULL);
static_assert(decltype(kIntegerSum)::Cast<Q32>(kIntegerSum) == Q32{3});
constexpr auto kHugeSum = U64{UINT64_MAX} + U64{UINT64_MAX};
constexpr auto kHugeProduct = U64{UINT64_MAX} * U64{UINT64_MAX};
static_assert(decltype(kHugeSum)::kScaleExp == 1);
static_assert(kHugeSum.RawValue() == UINT64_MAX);
static_assert(decltype(kHugeProduct)::kScaleExp == 64);
static_assert(kHugeProduct.RawValue() == (UINT64_MAX - 1));
static_assert(std::is_same_v<ae::PromoteRep<std::int64_t, std::uint32_t>::type,
                             std::int64_t>);
static_assert(std::is_same_v<ae::PromoteRep<std::uint64_t, std::uint32_t>::type,
                             std::uint64_t>);

template <typename T>
void CheckText(T expected, std::string_view text) {
  std::array<char, ae::MaxTextSize<T>()> buffer{};
  auto formatted =
      ae::ToChars(buffer.data(), buffer.data() + buffer.size(), expected);
  TEST_ASSERT(formatted.ec == std::errc{});
  TEST_ASSERT(text == std::string_view(buffer.data(), formatted.ptr));
  std::ostringstream out;
  out << expected;
  TEST_ASSERT(text == out.str());

  T parsed{};
  const auto result =
      ae::FromChars(text.data(), text.data() + text.size(), parsed);
  TEST_ASSERT(result.ec == std::errc{});
  TEST_ASSERT(result.ptr == text.data() + text.size());
  TEST_ASSERT(expected == parsed);
}

void TextRoundTrips() {
  CheckText(Q32::FromRaw(INT64_MIN), "-2147483648");
  CheckText(Q32::FromRaw(INT64_MAX),
            "2147483647.99999999976716935634613037109375");
  CheckText(Q32::FromRaw(1), "0.00000000023283064365386962890625");
  CheckText(U64{UINT64_MAX}, "18446744073709551615");
  CheckText(Coarse::FromRaw(INT64_MAX), "36893488147419103228");
  CheckText(Coarse::FromRaw(INT64_MIN), "-36893488147419103232");
  CheckText(
      UQ64::FromRaw(1),
      "0.000000000000000000108420217248550443400745280086994171142578125");
  CheckText(Tiny{}, "0");
  CheckText(Tiny{0x1p-80},
            "0."
            "000000000000000000000000827180612553027674871408692069962853565812"
            "11090087890625");
}

template <typename T>
void CheckParse(std::string_view text, std::errc ec, T expected, T before) {
  const auto result =
      ae::FromChars(text.data(), text.data() + text.size(), before);
  TEST_ASSERT(result.ec == ec);
  TEST_ASSERT(before == expected);
}

void TextRoundingAndErrors() {
  CheckParse("-0.000000000116415321826934814453125", {}, Q32::FromRaw(-1),
             Q32{});
  CheckParse("0.000000000116415321826934814453124999", {}, Q32{}, Q32{1});
  CheckParse("2147483648", std::errc::result_out_of_range, Q32{1}, Q32{1});
  CheckParse("18446744073709551616", std::errc::result_out_of_range, U64{1},
             U64{1});
  CheckParse("-1", std::errc::result_out_of_range, U64{1}, U64{1});
  CheckParse("-0.000", {}, U64{0}, U64{1});
  CheckParse("1.9999", {}, Coarse::FromRaw(0), Coarse::FromRaw(1));
  CheckParse("2.0", {}, Coarse::FromRaw(1), Coarse::FromRaw(0));
  CheckParse("1.2.3", std::errc::invalid_argument, Q32{1}, Q32{1});
  CheckParse(".", std::errc::invalid_argument, Q32{1}, Q32{1});
  char small[1]{};
  TEST_ASSERT(ae::ToChars(small, small + 1, U64{10}).ec ==
              std::errc::value_too_large);
}

void BinaryWire() {
  static_assert(ae::MaxWireBytes<Q32>() == 8 && ae::MaxWireBytes<U64>() == 8);
  std::array<std::uint8_t, 8> buffer{};
  const std::array<std::uint8_t, 8> expected{8, 7, 6, 5, 4, 3, 2, 0x81};
  const auto raw = static_cast<std::int64_t>(0x8102030405060708ULL);
  TEST_ASSERT_EQUAL_UINT(8, ae::Serialize(Q32::FromRaw(raw), buffer.data()));
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected.data(), buffer.data(), buffer.size());
  auto signed_value = ae::Deserialize<Q32>(buffer.data(), buffer.size());
  TEST_ASSERT_EQUAL_UINT(8, signed_value.bytes_read);
  TEST_ASSERT_EQUAL_INT64(raw, signed_value.value.RawValue());
  TEST_ASSERT_EQUAL_UINT(0, ae::Deserialize<Q32>(buffer.data(), 7).bytes_read);

  TEST_ASSERT_EQUAL_UINT(8,
                         ae::Serialize(Q32::FromRaw(INT64_MIN), buffer.data()));
  signed_value = ae::Deserialize<Q32>(buffer.data(), buffer.size());
  TEST_ASSERT_EQUAL_INT64(INT64_MIN, signed_value.value.RawValue());
  TEST_ASSERT_EQUAL_UINT(8, ae::Serialize(U64{UINT64_MAX}, buffer.data()));
  const auto unsigned_value =
      ae::Deserialize<U64>(buffer.data(), buffer.size());
  TEST_ASSERT_EQUAL_UINT(8, unsigned_value.bytes_read);
  TEST_ASSERT_EQUAL_UINT64(UINT64_MAX, unsigned_value.value.RawValue());
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(TextRoundTrips);
  RUN_TEST(TextRoundingAndErrors);
  RUN_TEST(BinaryWire);
  return UNITY_END();
}
