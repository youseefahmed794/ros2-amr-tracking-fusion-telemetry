#pragma once

#include <cstdint>
#include <optional>

namespace amr_control
{
// Call only after existing valid-state and dt guards have passed.
// The trajectory epoch is initialized once and is never reset by a stop.
class ReferenceEpoch
{
public:
  std::optional<int64_t> elapsed_ns(int64_t now_ns) noexcept
  {
    if (now_ns < 0) {return std::nullopt;}
    if (!origin_ns_) {origin_ns_ = now_ns;}
    if (now_ns < *origin_ns_) {return std::nullopt;}
    return now_ns - *origin_ns_;
  }

  std::optional<int64_t> origin_ns() const noexcept {return origin_ns_;}

private:
  std::optional<int64_t> origin_ns_;
};
}  // namespace amr_control
