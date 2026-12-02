// Software version parsing and command whitelist (baseline firmware 3.8.4).
#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace fr_client_library
{
struct SoftwareVersion
{
  int major = 0;
  int minor = 0;
  int patch = 0;
};

constexpr bool operator==(const SoftwareVersion & a, const SoftwareVersion & b)
{
  return a.major == b.major && a.minor == b.minor && a.patch == b.patch;
}

constexpr bool operator!=(const SoftwareVersion & a, const SoftwareVersion & b)
{
  return !(a == b);
}

constexpr bool operator<(const SoftwareVersion & a, const SoftwareVersion & b)
{
  if (a.major != b.major) { return a.major < b.major; }
  if (a.minor != b.minor) { return a.minor < b.minor; }
  return a.patch < b.patch;
}

constexpr bool operator<=(const SoftwareVersion & a, const SoftwareVersion & b)
{
  return !(b < a);
}

// Accepts "v3.8.4", "V3.8.4", "3.8.4", and 4+ part bug-fix builds like "v3.8.4.2"
// (trailing numeric components are ignored).
std::optional<SoftwareVersion> parseSoftwareVersion(std::string_view text);
std::string toString(const SoftwareVersion & v);

inline constexpr SoftwareVersion kTargetVersion{3, 8, 4};
inline constexpr SoftwareVersion kVerifiedVersions[] = {{3, 8, 3}, {3, 8, 4}};

constexpr bool isVerifiedVersion(const SoftwareVersion & v)
{
  for (const auto & k : kVerifiedVersions) {
    if (k == v) {
      return true;
    }
  }
  return false;
}

}  // namespace fr_client_library
