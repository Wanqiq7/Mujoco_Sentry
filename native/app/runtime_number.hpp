#pragma once

#include <charconv>
#include <cmath>
#include <optional>
#include <string_view>

namespace sentry {
// Do not accept a numeric prefix of a malformed setting (e.g. "2x").
template <typename T>
std::optional<T> finite_number(std::string_view text) {
  T value;
  const auto end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(value)) return std::nullopt;
  return value;
}
}  // namespace sentry
