#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace vbi::mcap {

/// Official MCAP v0 8-byte leading and trailing magic sequence: "\x89MCAP0\r\n".
inline constexpr std::array<uint8_t, 8> kMagic = {0x89U, 0x4DU, 0x43U, 0x41U,
                                                  0x50U, 0x30U, 0x0DU, 0x0AU};

/// MCAP v0 record opcodes.
enum class RecordOpcode : uint8_t {
    kHeader = 0x01U,
    kFooter = 0x02U,
    kSchema = 0x03U,
    kChannel = 0x04U,
    kMessage = 0x05U,
    kChunk = 0x06U,
    kMessageIndex = 0x07U,
    kChunkIndex = 0x08U,
    kAttachment = 0x09U,
    kAttachmentIndex = 0x0aU,
    kStatistics = 0x0bU,
    kMetadata = 0x0cU,
    kMetadataIndex = 0x0dU,
    kSummaryOffset = 0x0eU,
    kDataEnd = 0x0fU,
};

/// Incremental IEEE 802.3 CRC-32 hasher (reflected polynomial 0xEDB88320).
class Crc32 {
  public:
    void update(const uint8_t* data, std::size_t len) noexcept;
    void update(uint8_t byte) noexcept;

    [[nodiscard]] uint32_t finalize() const noexcept { return state_ ^ 0xFFFFFFFFU; }
    void reset() noexcept { state_ = 0xFFFFFFFFU; }

  private:
    uint32_t state_{0xFFFFFFFFU};
};

/// Compute IEEE 802.3 CRC-32 over a contiguous byte buffer.
[[nodiscard]] uint32_t crc32(const uint8_t* data, std::size_t len) noexcept;

/// Operation status returned by MCAP reader, writer, and profile helpers.
struct Status {
    bool ok{true};
    std::string message;

    [[nodiscard]] explicit operator bool() const noexcept { return ok; }

    [[nodiscard]] static Status Ok() { return Status{true, {}}; }
    [[nodiscard]] static Status Error(std::string msg) { return Status{false, std::move(msg)}; }
};

struct Header {
    std::string profile{"vbi"};
    std::string library{"vbi-mcap"};
};

struct Schema {
    uint16_t id{0U};
    std::string name;
    std::string encoding;
    std::vector<uint8_t> data;
};

struct Channel {
    uint16_t id{0U};
    uint16_t schema_id{0U};
    std::string topic;
    std::string message_encoding;
    std::map<std::string, std::string> metadata;
};

struct Message {
    uint16_t channel_id{0U};
    uint32_t sequence{0U};
    uint64_t log_time{0U};
    uint64_t publish_time{0U};
    std::vector<uint8_t> data;
};

struct Attachment {
    uint64_t log_time{0U};
    uint64_t create_time{0U};
    std::string name;
    std::string media_type;
    std::vector<uint8_t> data;
    uint32_t crc{0U};
};

struct AttachmentIndex {
    uint64_t offset{0U};
    uint64_t length{0U};
    uint64_t log_time{0U};
    uint64_t create_time{0U};
    uint64_t data_size{0U};
    std::string name;
    std::string media_type;
};

struct Metadata {
    std::string name;
    std::map<std::string, std::string> metadata;
};

struct MetadataIndex {
    uint64_t offset{0U};
    uint64_t length{0U};
    std::string name;
};

struct Statistics {
    uint64_t message_count{0U};
    uint16_t schema_count{0U};
    uint32_t channel_count{0U};
    uint32_t attachment_count{0U};
    uint32_t metadata_count{0U};
    uint32_t chunk_count{0U};
    uint64_t message_start_time{0U};
    uint64_t message_end_time{0U};
    std::map<uint16_t, uint64_t> channel_message_counts;
};

struct ChunkIndex {
    uint64_t message_start_time{0U};
    uint64_t message_end_time{0U};
    uint64_t chunk_start_offset{0U};
    uint64_t chunk_length{0U};
    std::map<uint16_t, uint64_t> message_index_offsets;
    uint64_t message_index_length{0U};
    std::string compression;
    uint64_t compressed_size{0U};
    uint64_t uncompressed_size{0U};
};

struct SummaryOffset {
    uint8_t group_opcode{0U};
    uint64_t group_start{0U};
    uint64_t group_length{0U};
};

struct DataEnd {
    uint32_t data_section_crc{0U};
};

struct Footer {
    uint64_t summary_start{0U};
    uint64_t summary_offset_start{0U};
    uint32_t summary_crc{0U};
};

struct WriterOptions {
    std::string profile{"vbi"};
    std::string library{"vbi-mcap"};
    bool compute_data_crc{true};
    bool compute_summary_crc{true};
    bool atomic_partial{true};
    bool verify_on_close{false};
    bool fsync_on_close{true};
    bool use_chunks{true};
    uint64_t chunk_size_bytes{4ULL * 1024ULL * 1024ULL};
    std::string compression{"auto"};
};

/// Spec-conformant MCAP v0 streaming writer with optional atomic .partial commit.
class Writer {
  public:
    Writer() = default;
    ~Writer();

    Writer(const Writer&) = delete;
    Writer& operator=(const Writer&) = delete;
    Writer(Writer&&) = delete;
    Writer& operator=(Writer&&) = delete;

    [[nodiscard]] Status open(const std::filesystem::path& path, const WriterOptions& opts = {});

    /// Register a schema. If schema.id == 0, a unique non-zero ID is assigned and written back.
    [[nodiscard]] Status add_schema(Schema& schema);

    /// Register a channel. If channel.id == 0, a unique ID is assigned and written back.
    [[nodiscard]] Status add_channel(Channel& channel);

    /// Register a channel with an explicit ID (including ID 0 if required by pass-through).
    [[nodiscard]] Status add_channel_with_id(const Channel& channel);

    [[nodiscard]] Status write_message(const Message& msg);
    [[nodiscard]] Status write_message(uint16_t channel_id, uint32_t sequence, uint64_t log_time,
                                       uint64_t publish_time, const uint8_t* data,
                                       std::size_t size);
    [[nodiscard]] Status add_metadata(const Metadata& metadata);
    [[nodiscard]] Status add_attachment(const Attachment& attachment);

    [[nodiscard]] Status close();
    void abort() noexcept;

    [[nodiscard]] bool is_open() const noexcept { return file_ != nullptr; }
    [[nodiscard]] uint64_t bytes_written() const noexcept { return pos_ + chunk_buf_.size(); }
    [[nodiscard]] uint64_t message_count() const noexcept { return stats_.message_count; }
    [[nodiscard]] const Statistics& statistics() const noexcept { return stats_; }
    [[nodiscard]] const std::filesystem::path& output_path() const noexcept { return final_path_; }
    [[nodiscard]] const std::filesystem::path& partial_path() const noexcept { return write_path_; }

  private:
    Status write_raw(const uint8_t* data, std::size_t len, bool update_data_crc,
                     bool update_summary_crc);
    Status write_record(RecordOpcode opcode, const std::vector<uint8_t>& body, bool update_data_crc,
                        bool update_summary_crc);
    Status write_message_record(uint16_t channel_id, uint32_t sequence, uint64_t log_time,
                                uint64_t publish_time, const uint8_t* data, std::size_t size);
    void append_record_to_chunk(RecordOpcode opcode, const std::vector<uint8_t>& body);
    Status flush_chunk();
    void reset_chunk_state() noexcept;
    void cleanup_open_handle() noexcept;

    std::FILE* file_{nullptr};
    WriterOptions opts_{};
    std::string resolved_compression_;
    std::filesystem::path final_path_;
    std::filesystem::path write_path_;
    uint64_t pos_{0U};
    Crc32 data_crc_;
    Crc32 summary_crc_;

    uint16_t next_schema_id_{1U};
    uint16_t next_channel_id_{1U};
    std::map<uint16_t, Schema> schemas_;
    std::map<uint16_t, Channel> channels_;
    std::vector<uint16_t> schema_order_;
    std::vector<uint16_t> channel_order_;
    Statistics stats_{};

    std::vector<uint8_t> chunk_buf_;
    std::map<uint16_t, std::vector<std::pair<uint64_t, uint64_t>>> chunk_msg_offsets_;
    bool chunk_has_messages_{false};
    uint64_t chunk_start_time_{0U};
    uint64_t chunk_end_time_{0U};
    std::vector<ChunkIndex> chunk_indexes_;
    std::vector<AttachmentIndex> attachment_indexes_;
    std::vector<MetadataIndex> metadata_indexes_;
};

struct ReaderOptions {
    bool validate_crcs{true};
    bool require_data_end{true};
};

struct ReadFilter {
    std::set<std::string> topics;
    std::optional<uint64_t> start_time_ns;
    std::optional<uint64_t> end_time_ns;
    bool use_publish_time{false};
};

/// Sequential cursor for streaming messages from a Reader in O(1) memory (e.g., k-way merge).
class MessageStream {
  public:
    [[nodiscard]] bool at_end() const noexcept { return eof_; }

  private:
    friend class Reader;

    uint64_t offset_{0U};
    std::vector<uint8_t> chunk_buf_;
    std::size_t chunk_pos_{0U};
    bool in_chunk_{false};
    bool eof_{false};
};

/// Spec-conformant MCAP v0 validator and reader.
class Reader {
  public:
    Reader() = default;
    ~Reader();

    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;
    Reader(Reader&& other) noexcept;
    Reader& operator=(Reader&& other) noexcept;

    [[nodiscard]] Status open(const std::filesystem::path& path, const ReaderOptions& opts = {});
    void close() noexcept;

    [[nodiscard]] bool is_open() const noexcept { return file_ != nullptr; }
    [[nodiscard]] uint64_t file_size() const noexcept { return file_size_; }
    [[nodiscard]] uint64_t data_end_offset() const noexcept { return data_end_offset_; }
    [[nodiscard]] const Header& header() const noexcept { return header_; }
    [[nodiscard]] const Footer& footer() const noexcept { return footer_; }
    [[nodiscard]] const DataEnd& data_end() const noexcept { return data_end_; }
    [[nodiscard]] const std::optional<Statistics>& statistics() const noexcept {
        return statistics_;
    }
    [[nodiscard]] const std::map<uint16_t, Schema>& schemas() const noexcept { return schemas_; }
    [[nodiscard]] const std::map<uint16_t, Channel>& channels() const noexcept { return channels_; }
    [[nodiscard]] const std::vector<ChunkIndex>& chunk_indexes() const noexcept {
        return chunk_indexes_;
    }
    [[nodiscard]] const std::vector<Attachment>& attachments() const noexcept {
        return attachments_;
    }
    [[nodiscard]] const std::vector<AttachmentIndex>& attachment_indexes() const noexcept {
        return attachment_indexes_;
    }
    [[nodiscard]] const std::vector<Metadata>& metadata() const noexcept { return metadata_; }
    [[nodiscard]] const std::vector<MetadataIndex>& metadata_indexes() const noexcept {
        return metadata_indexes_;
    }
    [[nodiscard]] const std::vector<SummaryOffset>& summary_offsets() const noexcept {
        return summary_offsets_;
    }

    using MessageCallback = std::function<bool(const Message&, const Channel&, const Schema*)>;
    [[nodiscard]] Status read_messages(const MessageCallback& cb,
                                       const ReadFilter& filter = {}) const;

    [[nodiscard]] Status open_stream(MessageStream& stream) const;
    [[nodiscard]] Status next(MessageStream& stream, Message& out_msg, const Channel*& out_channel,
                              const Schema*& out_schema, bool& has_more) const;

  private:
    Status read_at(uint64_t offset, uint8_t* dst, std::size_t len) const;
    Status parse_summary_section(uint64_t summary_start, uint64_t summary_end);
    Status parse_summary_offset_section(uint64_t offset_start, uint64_t offset_end);
    Status validate_and_locate_data_end(const ReaderOptions& opts);
    Status process_record_bytes(uint8_t opcode, const uint8_t* body, std::size_t body_len,
                                const MessageCallback* cb, const ReadFilter& filter,
                                bool& keep_going) const;

    std::FILE* file_{nullptr};
    uint64_t file_size_{0U};
    uint64_t data_end_offset_{0U};
    uint64_t data_limit_{0U};

    Header header_{};
    Footer footer_{};
    DataEnd data_end_{};
    std::optional<Statistics> statistics_;
    mutable std::map<uint16_t, Schema> schemas_;
    mutable std::map<uint16_t, Channel> channels_;
    std::vector<ChunkIndex> chunk_indexes_;
    std::vector<Attachment> attachments_;
    std::vector<AttachmentIndex> attachment_indexes_;
    std::vector<Metadata> metadata_;
    std::vector<MetadataIndex> metadata_indexes_;
    std::vector<SummaryOffset> summary_offsets_;
};

/// Topic entry inside a `vbi-bag record --profile` YAML configuration.
struct TopicProfileEntry {
    std::string name;
    bool required{true};
    std::string schema;
    std::string encoding;
};

/// Parsed `vbi-bag record --profile` configuration.
struct RecordProfile {
    std::vector<TopicProfileEntry> topics;
    std::optional<uint64_t> max_queue_bytes;
    std::optional<uint64_t> split_bytes;
    std::optional<double> event_before_sec;
    std::optional<double> event_after_sec;
    std::optional<std::string> trigger_topic;
};

/// Parse a strict line-based YAML subset for vbi-bag recording profiles.
[[nodiscard]] Status parse_record_profile_yaml(std::string_view content, RecordProfile& out);

/// Load and parse a YAML recording profile from disk.
[[nodiscard]] Status load_record_profile_yaml(const std::filesystem::path& path,
                                              RecordProfile& out);

} // namespace vbi::mcap
