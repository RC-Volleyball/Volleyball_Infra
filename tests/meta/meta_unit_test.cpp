#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"

namespace {

struct alignas(8) BallPod256 {
    uint64_t frame_id{0U};
    double pos[3]{0.0, 0.0, 0.0};
    uint8_t padding[224]{};
};

static_assert(sizeof(BallPod256) == 256U, "BallPod256 must be 256 bytes");

class ScopedTempDir {
  public:
    explicit ScopedTempDir(const char* prefix) {
        const auto base = std::filesystem::temp_directory_path();
        std::string pattern = (base / (std::string(prefix) + "_XXXXXX")).string();
        std::vector<char> buf(pattern.begin(), pattern.end());
        buf.push_back('\0');
        char* created = ::mkdtemp(buf.data());
        if (created != nullptr) {
            path_ = created;
        }
    }

    ~ScopedTempDir() {
        if (!path_.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
        }
    }

    ScopedTempDir(const ScopedTempDir&) = delete;
    ScopedTempDir& operator=(const ScopedTempDir&) = delete;

    const std::string& path() const noexcept { return path_; }

  private:
    std::string path_;
};

iox2::Config isolated_config(const std::string& root_dir) {
    auto cfg = iox2::Config::global_config().to_owned();
    auto path = iox2::bb::Path::create(root_dir.c_str()).value();
    cfg.global().set_root_path(path);
    return cfg;
}

TEST(MetaHeaderTest, LayoutAndSizeInvariants) {
    EXPECT_EQ(sizeof(vbi::MsgHeader), 64U);
    EXPECT_EQ(alignof(vbi::MsgHeader), 8U);
    EXPECT_TRUE(std::is_trivially_copyable<vbi::MsgHeader>::value);
    EXPECT_TRUE(std::is_standard_layout<vbi::MsgHeader>::value);
    EXPECT_STREQ(vbi::MsgHeader::IOX2_TYPE_NAME, "vbi.MsgHeader.v1");

    EXPECT_EQ(offsetof(vbi::MsgHeader, magic), 0U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, version), 4U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, flags), 6U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, seq), 8U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, sensor_ts_ns), 16U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, pub_ts_ns), 24U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, trace_id), 32U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, source_hash), 40U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, payload_bytes), 48U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, reserved0), 52U);
    EXPECT_EQ(offsetof(vbi::MsgHeader, reserved1), 56U);
}

TEST(MetaHeaderTest, ValidityAndWireBytes) {
    vbi::MsgHeader hdr;
    EXPECT_TRUE(vbi::valid_header(hdr));
    EXPECT_EQ(hdr.magic, vbi::kMsgMagic);
    EXPECT_EQ(hdr.version, vbi::kMsgVersion);

    hdr.flags = 0x0003U;
    hdr.seq = 42U;
    hdr.sensor_ts_ns = 1000000007ULL;
    hdr.pub_ts_ns = 2000000011ULL;
    hdr.trace_id = 0x1122334455667788ULL;
    hdr.source_hash = vbi::fnv1a_64("cam0");
    hdr.payload_bytes = 256U;
    hdr.reserved0 = 0xAABBCCDDU;
    hdr.reserved1 = 0xCAFEBABEDEADBEEFULL;

    std::array<uint8_t, 64> raw{};
    std::memcpy(raw.data(), &hdr, sizeof(hdr));
    EXPECT_EQ(raw[0], 0x32U);
    EXPECT_EQ(raw[1], 0x49U);
    EXPECT_EQ(raw[2], 0x42U);
    EXPECT_EQ(raw[3], 0x56U);
    EXPECT_EQ(raw[4], 0x01U);
    EXPECT_EQ(raw[5], 0x00U);

    vbi::MsgHeader bad_magic = hdr;
    bad_magic.magic = 0x12345678U;
    EXPECT_FALSE(vbi::valid_header(bad_magic));

    vbi::MsgHeader bad_ver = hdr;
    bad_ver.version = 2U;
    EXPECT_FALSE(vbi::valid_header(bad_ver));
}

TEST(MetaUtilTest, Fnv1aAndBoottimeClock) {
    constexpr uint64_t kEmpty = vbi::fnv1a_64("");
    constexpr uint64_t kFoobar = vbi::fnv1a_64("foobar");
    EXPECT_EQ(kEmpty, 0xcbf29ce484222325ULL);
    EXPECT_EQ(kFoobar, 0x85944171f73967e8ULL);

    const uint8_t bytes[] = {'f', 'o', 'o', 'b', 'a', 'r'};
    EXPECT_EQ(vbi::fnv1a_64(bytes, sizeof(bytes)), kFoobar);

    const uint64_t t1 = vbi::now_boottime_ns();
    const uint64_t t2 = vbi::now_boottime_ns();
    EXPECT_GT(t1, 0U);
    EXPECT_GE(t2, t1);
}

TEST(Iox2MetaTest, OpenOrCreateAttributesAndPodHelpers) {
    ScopedTempDir tmp("vbi_meta_unit");
    ASSERT_FALSE(tmp.path().empty());

    auto node = iox2::NodeBuilder()
                    .config(isolated_config(tmp.path()))
                    .create<iox2::ServiceType::Local>()
                    .value();

    const vbi::ServiceDescriptor desc{"pod", "vbi.test.BallPod256.v1", "deadbeef"};
    const std::string topic = "/vbi/unit/ball_obs";
    auto svc = vbi::open_or_create_pub_sub(node, topic, desc).value();

    EXPECT_EQ(std::string(svc.name().to_string().unchecked_access().c_str()), topic);
    EXPECT_EQ(vbi::read_descriptor(svc.attributes()), desc);

    const vbi::ServiceDescriptor wrong_desc{"cdr", "vbi.test.BallPod256.v1", "deadbeef"};
    auto mismatch = vbi::open_or_create_pub_sub(node, topic, wrong_desc);
    ASSERT_FALSE(mismatch.has_value());
    EXPECT_EQ(mismatch.error(),
              iox2::PublishSubscribeOpenOrCreateError::OpenIncompatibleAttributes);

    auto pub = svc.publisher_builder().initial_max_slice_len(sizeof(BallPod256)).create().value();
    auto sub = svc.subscriber_builder().create().value();

    auto sample_uninit = vbi::loan_pod_uninit<BallPod256>(pub).value();
    EXPECT_EQ(sample_uninit.user_header().payload_bytes, sizeof(BallPod256));
    auto* pod = vbi::pod_ptr_mut<BallPod256>(sample_uninit);
    ASSERT_NE(pod, nullptr);
    new (pod) BallPod256{};
    pod->frame_id = 99U;
    pod->pos[0] = 1.25;
    pod->pos[1] = -2.5;
    pod->pos[2] = 3.75;
    sample_uninit.user_header_mut().seq = 99U;

    ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample_uninit))).has_value());

    auto rx = sub.receive().value();
    ASSERT_TRUE(rx.has_value());
    EXPECT_TRUE(vbi::valid_header(rx->user_header()));
    EXPECT_EQ(rx->user_header().seq, 99U);
    EXPECT_EQ(rx->user_header().payload_bytes, sizeof(BallPod256));

    const auto* rx_pod = vbi::as_pod<BallPod256>(*rx);
    ASSERT_NE(rx_pod, nullptr);
    EXPECT_EQ(rx_pod->frame_id, 99U);
    EXPECT_DOUBLE_EQ(rx_pod->pos[0], 1.25);
    EXPECT_DOUBLE_EQ(rx_pod->pos[1], -2.5);
    EXPECT_DOUBLE_EQ(rx_pod->pos[2], 3.75);

    std::array<uint8_t, 32> tiny{};
    EXPECT_EQ(vbi::as_pod<BallPod256>(iox2::bb::ImmutableSlice<uint8_t>(tiny.data(), tiny.size())),
              nullptr);

    alignas(8) std::array<uint8_t, sizeof(BallPod256) + 8> buf{};
    EXPECT_EQ(vbi::as_pod<BallPod256>(
                  iox2::bb::ImmutableSlice<uint8_t>(buf.data() + 1U, sizeof(BallPod256))),
              nullptr);
}

} // namespace
