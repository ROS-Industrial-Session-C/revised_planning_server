#pragma once

// Helpers for the optional fields of the profile messages.
//
// A message field that may be left out is a bounded sequence of at most one element (a rosidl
// BoundedVector), for example `float64[<=1] planning_time`. Empty means "not set": the converter then
// keeps the value the Tesseract object already has, which for a default-constructed object is the
// Tesseract default. A sequence with one element overrides that value.

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>

namespace tesseract_planning_conversions::detail
{
/// The element of an optional scalar, or an empty optional when the field is empty. Returned by value:
/// a vector<bool> has no addressable elements.
template <typename Field>
std::optional<typename Field::value_type> optionalElement(const Field& field, const std::string& name)
{
  if (field.size() > 1)
    throw std::invalid_argument(name + " must contain at most one value");
  if (field.empty())
    return std::nullopt;
  return field.front();
}

/// The element of an optional nested message, or nullptr when the field is empty.
template <typename Field>
const typename Field::value_type* optionalMessage(const Field& field, const std::string& name)
{
  if (field.size() > 1)
    throw std::invalid_argument(name + " must contain at most one value");
  return field.empty() ? nullptr : &field.front();
}

/// Overwrite `target` with the field's value when it has one. Returns whether it did.
template <typename Target, typename Field>
bool assignIfPresent(Target& target, const Field& field, const std::string& name)
{
  if (const auto value = optionalElement(field, name))
  {
    target = static_cast<Target>(*value);
    return true;
  }
  return false;
}

/// An optional array is an unbounded sequence: empty keeps the default, otherwise it must hold exactly
/// `size` values (or, when `allow_single` is set, one value that stands for all of them).
template <typename Field>
bool hasArray(const Field& field, std::size_t size, const std::string& name, bool allow_single = false)
{
  if (field.empty())
    return false;
  if (field.size() != size && !(allow_single && field.size() == 1))
  {
    throw std::invalid_argument(name + " must contain " + (allow_single ? "one or " : "") + std::to_string(size) +
                                " values, or be left out");
  }
  return true;
}
}  // namespace tesseract_planning_conversions::detail
