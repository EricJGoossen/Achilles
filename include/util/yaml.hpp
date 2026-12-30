// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// YAML reading helpers.

#pragma once

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>

namespace achilles::util {

// Parses `node` as a number without throwing: as<T>(NaN) never throws, so a
// NaN result means the parse failed. A throw per scalar would make a large
// .arow parse noticeably slow.
//
// T: the number type, such as float or double.
// node: the YAML scalar.
// out: (out) the parsed number, untouched on failure.
// Returns: whether `node` held a number.
// Example: if (!util::TryParseNumber(node, value)) { ... }
template <typename T>
bool TryParseNumber(const YAML::Node& node, T& out) {
  T value = node.as<T>(std::numeric_limits<T>::quiet_NaN());
  if (std::isnan(value)) {
    return false;
  }
  out = value;
  return true;
}

}  // namespace achilles::util
