#pragma once

#include <cstdint>
#include <type_traits>

#include "vbi/iox2_meta.hpp"

namespace vbi::meta_test {

struct alignas(8) BallPod256 {
    uint64_t frame_id{0U};
    double xyz[3]{0.0, 0.0, 0.0};
    uint8_t reserved[224]{};
};

static_assert(sizeof(BallPod256) == 256U, "BallPod256 must be 256 bytes");
static_assert(alignof(BallPod256) == 8U, "BallPod256 must be 8-byte aligned");
static_assert(std::is_trivially_copyable<BallPod256>::value,
              "BallPod256 must be trivially copyable");
static_assert(std::is_standard_layout<BallPod256>::value, "BallPod256 must have standard layout");

inline constexpr uint64_t kStereoImageBytes = 1280ULL * 720ULL * 3ULL;

inline constexpr uint8_t image_pattern(uint64_t seq, uint64_t idx) noexcept {
    return static_cast<uint8_t>((seq * 13U + idx * 7U) & 0xFFU);
}

inline auto ball_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{"pod", "vbi.ipc.BallPod256.v1", "ball_v1"};
}

inline auto image_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{"rgb8", "vbi.ipc.Image1280x720x3.v1", "rgb8_v1"};
}

} // namespace vbi::meta_test
