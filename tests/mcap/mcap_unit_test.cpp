#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "vbi/mcap.hpp"

namespace {

class TempDir {
  public:
    TempDir() {
        const auto base = std::filesystem::temp_directory_path();
        std::string pattern = (base / "vbi_mcap_unit_XXXXXX").string();
        std::vector<char> buf(pattern.begin(), pattern.end());
        buf.push_back('\0');
        char* created = ::mkdtemp(buf.data());
        if (created != nullptr) {
            path_ = created;
        }
    }

    ~TempDir() {
        if (!path_.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
        }
    }

    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

  private:
    std::filesystem::path path_;
};

std::vector<uint8_t> read_all_bytes(const std::filesystem::path& path) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs) {
        return {};
    }
    const auto sz = static_cast<std::size_t>(ifs.tellg());
    ifs.seekg(0);
    std::vector<uint8_t> data(sz);
    if (sz > 0U) {
        ifs.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(sz));
    }
    return data;
}

void write_all_bytes(const std::filesystem::path& path, const std::vector<uint8_t>& data) {
    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(ofs.good());
    if (!data.empty()) {
        ofs.write(reinterpret_cast<const char*>(data.data()),
                  static_cast<std::streamsize>(data.size()));
    }
    ASSERT_TRUE(ofs.good());
}

TEST(McapUnitTest, Crc32MatchesStandardVector) {
    const char* s = "123456789";
    const uint32_t c = vbi::mcap::crc32(reinterpret_cast<const uint8_t*>(s), 9U);
    EXPECT_EQ(c, 0xCBF43926U);

    vbi::mcap::Crc32 inc;
    inc.update(reinterpret_cast<const uint8_t*>(s), 4U);
    inc.update(reinterpret_cast<const uint8_t*>(s + 4), 5U);
    EXPECT_EQ(inc.finalize(), 0xCBF43926U);
}

TEST(McapUnitTest, RoundtripRecordsStatisticsMagicAndCrcs) {
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto mcap_path = tmp.path() / "roundtrip.mcap";

    vbi::mcap::Writer writer;
    vbi::mcap::WriterOptions wopts;
    wopts.profile = "vbi";
    wopts.library = "vbi-mcap";
    wopts.compute_data_crc = true;
    wopts.compute_summary_crc = true;
    wopts.atomic_partial = true;
    wopts.verify_on_close = true;
    wopts.use_chunks = false;

    ASSERT_TRUE(writer.open(mcap_path, wopts).ok);
    EXPECT_FALSE(std::filesystem::exists(mcap_path));
    EXPECT_TRUE(std::filesystem::exists(writer.partial_path()));

    vbi::mcap::Schema s1;
    s1.name = "vbi.control.BallObservation3D";
    s1.encoding = "pod";
    s1.data = {'p', 'o', 'd'};
    ASSERT_TRUE(writer.add_schema(s1).ok);
    EXPECT_EQ(s1.id, 1U);

    vbi::mcap::Schema s2;
    s2.name = "raw_image";
    s2.encoding = "rgb8";
    ASSERT_TRUE(writer.add_schema(s2).ok);
    EXPECT_EQ(s2.id, 2U);

    vbi::mcap::Channel ch1;
    ch1.schema_id = s1.id;
    ch1.topic = "/vbi/ball";
    ch1.message_encoding = "pod";
    ch1.metadata["vbi.schema_hash"] = "152b_v1";
    ASSERT_TRUE(writer.add_channel(ch1).ok);

    vbi::mcap::Channel ch2;
    ch2.schema_id = s2.id;
    ch2.topic = "/vbi/cam";
    ch2.message_encoding = "rgb8";
    ch2.metadata["vbi.schema_hash"] = "rgb_v1";
    ASSERT_TRUE(writer.add_channel(ch2).ok);

    for (uint32_t i = 1U; i <= 5U; ++i) {
        const std::vector<uint8_t> payload = {static_cast<uint8_t>(i), 0xAAU, 0x55U};
        ASSERT_TRUE(writer
                        .write_message(ch1.id, i, 1000ULL + i * 100ULL, 900ULL + i * 100ULL,
                                       payload.data(), payload.size())
                        .ok);
    }
    for (uint32_t i = 1U; i <= 3U; ++i) {
        const std::vector<uint8_t> payload(64U, static_cast<uint8_t>(i + 10U));
        ASSERT_TRUE(writer
                        .write_message(ch2.id, i, 2000ULL + i * 100ULL, 1900ULL + i * 100ULL,
                                       payload.data(), payload.size())
                        .ok);
    }

    ASSERT_TRUE(writer.close().ok);
    EXPECT_TRUE(std::filesystem::exists(mcap_path));
    EXPECT_FALSE(std::filesystem::exists(mcap_path.string() + ".partial"));

    const auto raw = read_all_bytes(mcap_path);
    ASSERT_GE(raw.size(), 64U);
    EXPECT_EQ(std::memcmp(raw.data(), vbi::mcap::kMagic.data(), 8U), 0);
    EXPECT_EQ(std::memcmp(raw.data() + raw.size() - 8U, vbi::mcap::kMagic.data(), 8U), 0);

    vbi::mcap::Reader reader;
    ASSERT_TRUE(reader.open(mcap_path).ok);
    EXPECT_EQ(reader.header().profile, "vbi");
    EXPECT_EQ(reader.header().library, "vbi-mcap");
    EXPECT_NE(reader.data_end().data_section_crc, 0U);
    EXPECT_NE(reader.footer().summary_crc, 0U);
    EXPECT_GT(reader.footer().summary_start, 0U);
    EXPECT_GT(reader.footer().summary_offset_start, reader.footer().summary_start);
    EXPECT_EQ(reader.summary_offsets().size(), 3U);

    // Verify DataEnd CRC covers [0, data_end_offset) (including leading magic) and Summary CRC
    // covers [summary_start, footer_offset + 25).
    const uint32_t expected_data_crc =
        vbi::mcap::crc32(raw.data(), static_cast<std::size_t>(reader.data_end_offset()));
    EXPECT_EQ(reader.data_end().data_section_crc, expected_data_crc);
    const std::size_t footer_offset = raw.size() - 37U;
    const uint32_t expected_summary_crc =
        vbi::mcap::crc32(raw.data() + reader.footer().summary_start,
                         (footer_offset + 25U) - reader.footer().summary_start);
    EXPECT_EQ(reader.footer().summary_crc, expected_summary_crc);

    ASSERT_TRUE(reader.statistics().has_value());
    const auto& st = *reader.statistics();
    EXPECT_EQ(st.message_count, 8U);
    EXPECT_EQ(st.schema_count, 2U);
    EXPECT_EQ(st.channel_count, 2U);
    EXPECT_EQ(st.attachment_count, 0U);
    EXPECT_EQ(st.metadata_count, 0U);
    EXPECT_EQ(st.chunk_count, 0U);
    EXPECT_EQ(st.message_start_time, 1100ULL);
    EXPECT_EQ(st.message_end_time, 2300ULL);
    EXPECT_EQ(st.channel_message_counts.at(ch1.id), 5U);
    EXPECT_EQ(st.channel_message_counts.at(ch2.id), 3U);

    ASSERT_EQ(reader.channels().at(ch1.id).metadata.at("vbi.schema_hash"), "152b_v1");

    std::vector<vbi::mcap::Message> read_all;
    ASSERT_TRUE(reader
                    .read_messages([&](const vbi::mcap::Message& msg, const vbi::mcap::Channel&,
                                       const vbi::mcap::Schema*) -> bool {
                        read_all.push_back(msg);
                        return true;
                    })
                    .ok);
    EXPECT_EQ(read_all.size(), 8U);
    EXPECT_EQ(read_all.front().sequence, 1U);
    EXPECT_EQ(read_all.back().data.size(), 64U);

    // Filtered read by topic and log_time window.
    vbi::mcap::ReadFilter filter;
    filter.topics.insert("/vbi/ball");
    filter.start_time_ns = 1200ULL;
    filter.end_time_ns = 1400ULL;
    std::vector<uint32_t> filtered_seqs;
    ASSERT_TRUE(reader
                    .read_messages(
                        [&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
                            const vbi::mcap::Schema* schema) -> bool {
                            EXPECT_EQ(ch.topic, "/vbi/ball");
                            EXPECT_NE(schema, nullptr);
                            filtered_seqs.push_back(msg.sequence);
                            return true;
                        },
                        filter)
                    .ok);
    ASSERT_EQ(filtered_seqs.size(), 3U);
    EXPECT_EQ(filtered_seqs[0], 2U);
    EXPECT_EQ(filtered_seqs[1], 3U);
    EXPECT_EQ(filtered_seqs[2], 4U);
}

TEST(McapUnitTest, RejectsCorruptedBytesEverywhere) {
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto valid_path = tmp.path() / "valid.mcap";

    vbi::mcap::Writer writer;
    ASSERT_TRUE(writer.open(valid_path).ok);
    vbi::mcap::Schema s{0U, "Test", "pod", {1, 2, 3}};
    ASSERT_TRUE(writer.add_schema(s).ok);
    vbi::mcap::Channel ch{0U, s.id, "/test", "pod", {{"vbi.schema_hash", "abc"}}};
    ASSERT_TRUE(writer.add_channel(ch).ok);
    const std::vector<uint8_t> payload(32U, 0x42U);
    ASSERT_TRUE(writer.write_message(ch.id, 1U, 100U, 90U, payload.data(), payload.size()).ok);
    ASSERT_TRUE(writer.close().ok);

    const auto orig = read_all_bytes(valid_path);
    ASSERT_GT(orig.size(), 100U);

    vbi::mcap::Reader base_reader;
    ASSERT_TRUE(base_reader.open(valid_path).ok);
    const std::size_t data_mid = base_reader.data_end_offset() / 2U;
    const std::size_t summary_mid = base_reader.footer().summary_start + 12U;
    const std::size_t footer_crc_pos = orig.size() - 10U;
    base_reader.close();

    const std::vector<std::size_t> corrupt_offsets = {
        0U,                                 // leading magic
        12U,                                // header body
        data_mid,                           // message payload / data section
        base_reader.data_end_offset() + 9U, // data_section_crc
        summary_mid,                        // summary section
        footer_crc_pos,                     // footer summary_crc
        orig.size() - 1U,                   // trailing magic
    };

    for (std::size_t idx = 0U; idx < corrupt_offsets.size(); ++idx) {
        auto mutated = orig;
        const std::size_t off = corrupt_offsets[idx];
        mutated[off] ^= 0x01U;
        const auto bad_path = tmp.path() / ("bad_" + std::to_string(idx) + ".mcap");
        write_all_bytes(bad_path, mutated);

        vbi::mcap::Reader r;
        const auto st = r.open(bad_path);
        EXPECT_FALSE(st.ok) << "Expected corruption rejection at offset " << off;
    }

    // Truncated file rejection.
    auto truncated = orig;
    truncated.resize(orig.size() - 15U);
    const auto trunc_path = tmp.path() / "trunc.mcap";
    write_all_bytes(trunc_path, truncated);
    vbi::mcap::Reader tr;
    EXPECT_FALSE(tr.open(trunc_path).ok);
}

TEST(McapUnitTest, EmptyMcapAndAbortRemovePartial) {
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());

    const auto empty_path = tmp.path() / "empty.mcap";
    vbi::mcap::Writer w1;
    ASSERT_TRUE(w1.open(empty_path).ok);
    ASSERT_TRUE(w1.close().ok);

    vbi::mcap::Reader r1;
    ASSERT_TRUE(r1.open(empty_path).ok);
    ASSERT_TRUE(r1.statistics().has_value());
    EXPECT_EQ(r1.statistics()->message_count, 0U);
    EXPECT_EQ(r1.statistics()->message_start_time, 0U);
    EXPECT_EQ(r1.statistics()->message_end_time, 0U);

    const auto aborted_path = tmp.path() / "aborted.mcap";
    {
        vbi::mcap::Writer w2;
        ASSERT_TRUE(w2.open(aborted_path).ok);
        EXPECT_TRUE(std::filesystem::exists(w2.partial_path()));
        w2.abort();
    }
    EXPECT_FALSE(std::filesystem::exists(aborted_path));
    EXPECT_FALSE(std::filesystem::exists(aborted_path.string() + ".partial"));
}

TEST(McapUnitTest, ParsesStrictYamlProfileAndRejectsMalformed) {
    const std::string valid_yaml = R"(
# Recording profile
max_queue_bytes: 33554432
split_bytes: 1048576
event_before_sec: 1.5
event_after_sec: 2.25
trigger_topic: /vbi/trigger
topics:
  - name: "/vbi/ball_obs"
    required: true
    schema: vbi.control.BallObservation3D
    encoding: pod
  - {name: /vbi/stereo_rgb, required: false, schema: raw_image, encoding: rgb8}
)";
    vbi::mcap::RecordProfile prof;
    const auto st = vbi::mcap::parse_record_profile_yaml(valid_yaml, prof);
    ASSERT_TRUE(st.ok) << st.message;
    ASSERT_TRUE(prof.max_queue_bytes.has_value());
    EXPECT_EQ(*prof.max_queue_bytes, 33554432ULL);
    ASSERT_TRUE(prof.split_bytes.has_value());
    EXPECT_EQ(*prof.split_bytes, 1048576ULL);
    ASSERT_TRUE(prof.event_before_sec.has_value());
    EXPECT_DOUBLE_EQ(*prof.event_before_sec, 1.5);
    ASSERT_TRUE(prof.event_after_sec.has_value());
    EXPECT_DOUBLE_EQ(*prof.event_after_sec, 2.25);
    ASSERT_TRUE(prof.trigger_topic.has_value());
    EXPECT_EQ(*prof.trigger_topic, "/vbi/trigger");

    ASSERT_EQ(prof.topics.size(), 2U);
    EXPECT_EQ(prof.topics[0].name, "/vbi/ball_obs");
    EXPECT_TRUE(prof.topics[0].required);
    EXPECT_EQ(prof.topics[0].schema, "vbi.control.BallObservation3D");
    EXPECT_EQ(prof.topics[0].encoding, "pod");
    EXPECT_EQ(prof.topics[1].name, "/vbi/stereo_rgb");
    EXPECT_FALSE(prof.topics[1].required);
    EXPECT_EQ(prof.topics[1].schema, "raw_image");
    EXPECT_EQ(prof.topics[1].encoding, "rgb8");

    const std::vector<std::string> bad_yamls = {
        "unknown_key: 123\n",
        "topics:\n\t- name: /a\n",
        "topics:\n  - required: true\n",
        "topics:\n  - name: /a\n    unknown_field: 1\n",
        "max_queue_bytes: not_a_number\n",
        "event_before_sec: -1.0\n",
        "topics:\n  - name: /a\n    required: maybe\n",
    };
    for (const auto& bad : bad_yamls) {
        vbi::mcap::RecordProfile out;
        EXPECT_FALSE(vbi::mcap::parse_record_profile_yaml(bad, out).ok) << "Input:\n" << bad;
    }
}

TEST(McapUnitTest, ChunkedZstdIndexesAndStreamingRoundtrip) {
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto mcap_path = tmp.path() / "chunked_zstd.mcap";

    vbi::mcap::Writer writer;
    vbi::mcap::WriterOptions wopts;
    wopts.profile = "ros2";
    wopts.library = "vbi-mcap";
    wopts.compute_data_crc = true;
    wopts.compute_summary_crc = true;
    wopts.verify_on_close = true;
    wopts.use_chunks = true;
    wopts.chunk_size_bytes = 512U;
    wopts.compression = "auto";

    ASSERT_TRUE(writer.open(mcap_path, wopts).ok);

    vbi::mcap::Schema s1{0U, "std_msgs/msg/Header", "ros2msg", {'h', 'd', 'r'}};
    ASSERT_TRUE(writer.add_schema(s1).ok);
    vbi::mcap::Channel ch1{0U, s1.id, "/vbi/ch1", "cdr", {}};
    ASSERT_TRUE(writer.add_channel(ch1).ok);
    vbi::mcap::Channel ch2{0U, s1.id, "/vbi/ch2", "cdr", {}};
    ASSERT_TRUE(writer.add_channel(ch2).ok);

    const std::vector<uint8_t> rep_payload(256U, 0x5AU);
    for (uint32_t i = 1U; i <= 12U; ++i) {
        const uint16_t cid = ((i % 2U) == 1U) ? ch1.id : ch2.id;
        ASSERT_TRUE(writer
                        .write_message(cid, i, 10000ULL + i * 100ULL, 9000ULL + i * 100ULL,
                                       rep_payload.data(), rep_payload.size())
                        .ok);
    }
    ASSERT_TRUE(writer.close().ok);

    const auto raw = read_all_bytes(mcap_path);
    vbi::mcap::Reader reader;
    ASSERT_TRUE(reader.open(mcap_path).ok);
    ASSERT_TRUE(reader.statistics().has_value());
    EXPECT_EQ(reader.statistics()->message_count, 12U);
    EXPECT_EQ(reader.statistics()->channel_count, 2U);
    EXPECT_GE(reader.statistics()->chunk_count, 2U);
    EXPECT_EQ(reader.chunk_indexes().size(), reader.statistics()->chunk_count);
    EXPECT_EQ(reader.summary_offsets().size(), 4U);

    const uint32_t expected_data_crc =
        vbi::mcap::crc32(raw.data(), static_cast<std::size_t>(reader.data_end_offset()));
    EXPECT_EQ(reader.data_end().data_section_crc, expected_data_crc);

    for (const auto& ci : reader.chunk_indexes()) {
        EXPECT_GT(ci.chunk_length, 0U);
        EXPECT_GT(ci.message_index_length, 0U);
        EXPECT_FALSE(ci.message_index_offsets.empty());
        EXPECT_LT(ci.compressed_size, ci.uncompressed_size);
    }

    vbi::mcap::MessageStream stream;
    ASSERT_TRUE(reader.open_stream(stream).ok);
    std::vector<uint32_t> streamed_seqs;
    while (true) {
        vbi::mcap::Message msg;
        const vbi::mcap::Channel* ch = nullptr;
        const vbi::mcap::Schema* schema = nullptr;
        bool has_more = false;
        ASSERT_TRUE(reader.next(stream, msg, ch, schema, has_more).ok);
        if (!has_more) {
            break;
        }
        ASSERT_NE(ch, nullptr);
        ASSERT_NE(schema, nullptr);
        EXPECT_EQ(msg.data.size(), 256U);
        streamed_seqs.push_back(msg.sequence);
    }
    ASSERT_EQ(streamed_seqs.size(), 12U);
    EXPECT_EQ(streamed_seqs.front(), 1U);
    EXPECT_EQ(streamed_seqs.back(), 12U);
}

TEST(McapUnitTest, MetadataAndAttachmentRoundtripAndCrcRejection) {
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto mcap_path = tmp.path() / "meta_att.mcap";

    vbi::mcap::Writer writer;
    vbi::mcap::WriterOptions wopts;
    wopts.compute_data_crc = true;
    wopts.compute_summary_crc = true;
    wopts.verify_on_close = true;
    wopts.use_chunks = true;
    ASSERT_TRUE(writer.open(mcap_path, wopts).ok);

    vbi::mcap::Metadata meta;
    meta.name = "vbi.bag.format";
    meta.metadata["format_version"] = "2";
    meta.metadata["publish_time_source"] = "pub_ts_ns";
    ASSERT_TRUE(writer.add_metadata(meta).ok);

    vbi::mcap::Schema s{0U, "Test", "pod", {1, 2}};
    ASSERT_TRUE(writer.add_schema(s).ok);
    vbi::mcap::Channel ch{0U, s.id, "/test", "pod", {}};
    ASSERT_TRUE(writer.add_channel(ch).ok);
    const std::vector<uint8_t> payload(16U, 0x33U);
    ASSERT_TRUE(writer.write_message(ch.id, 1U, 1000ULL, 900ULL, payload.data(), payload.size()).ok);

    vbi::mcap::Attachment att;
    att.log_time = 1000ULL;
    att.create_time = 1000ULL;
    att.name = "vbi.msg_meta.v1";
    att.media_type = "application/octet-stream";
    att.data = {0x01U, 0x02U, 0x03U, 0x04U, 0xAAU, 0xBBU, 0xCCU, 0xDDU};
    ASSERT_TRUE(writer.add_attachment(att).ok);
    ASSERT_TRUE(writer.close().ok);

    vbi::mcap::Reader reader;
    ASSERT_TRUE(reader.open(mcap_path).ok);
    ASSERT_TRUE(reader.statistics().has_value());
    EXPECT_EQ(reader.statistics()->metadata_count, 1U);
    EXPECT_EQ(reader.statistics()->attachment_count, 1U);
    ASSERT_EQ(reader.metadata().size(), 1U);
    EXPECT_EQ(reader.metadata()[0].name, "vbi.bag.format");
    EXPECT_EQ(reader.metadata()[0].metadata.at("format_version"), "2");
    EXPECT_EQ(reader.metadata()[0].metadata.at("publish_time_source"), "pub_ts_ns");
    ASSERT_EQ(reader.attachments().size(), 1U);
    EXPECT_EQ(reader.attachments()[0].name, "vbi.msg_meta.v1");
    EXPECT_EQ(reader.attachments()[0].media_type, "application/octet-stream");
    EXPECT_EQ(reader.attachments()[0].data, att.data);
    EXPECT_NE(reader.attachments()[0].crc, 0U);
    ASSERT_EQ(reader.attachment_indexes().size(), 1U);
    ASSERT_EQ(reader.metadata_indexes().size(), 1U);

    // Corrupt a byte inside the attachment payload and ensure CRC validation rejects it.
    auto raw = read_all_bytes(mcap_path);
    const auto& aidx = reader.attachment_indexes()[0];
    ASSERT_LT(aidx.offset + aidx.length - 8U, raw.size());
    raw[static_cast<std::size_t>(aidx.offset + aidx.length - 6U)] ^= 0x55U;
    const auto bad_att_path = tmp.path() / "bad_att.mcap";
    write_all_bytes(bad_att_path, raw);
    vbi::mcap::Reader bad_reader;
    EXPECT_FALSE(bad_reader.open(bad_att_path).ok);
}

} // namespace
