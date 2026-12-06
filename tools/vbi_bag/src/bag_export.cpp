#include "bag_export.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "bag_common.hpp"
#include "vbi/mcap.hpp"

namespace vbi::bag {
namespace {

enum class CsvDecoderKind {
    kRaw,
    kBallObs3D,
    kBallObs256,
};

CsvDecoderKind classify_csv_decoder(std::string_view schema) noexcept {
    if (schema == "vbi.control.BallObservation3D") {
        return CsvDecoderKind::kBallObs3D;
    }
    if (schema == "volleyball.BallObservation256" || schema == "vbi.demo.BallObservation.v1") {
        return CsvDecoderKind::kBallObs256;
    }
    return CsvDecoderKind::kRaw;
}

std::string bytes_to_hex(const std::vector<uint8_t>& data) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.resize(data.size() * 2U);
    for (std::size_t i = 0U; i < data.size(); ++i) {
        out[2U * i] = kHex[(data[i] >> 4U) & 0x0FU];
        out[2U * i + 1U] = kHex[data[i] & 0x0FU];
    }
    return out;
}

void write_csv_header(std::FILE* f, CsvDecoderKind kind) {
    std::fprintf(f,
                 "seq,log_time_ns,publish_time_ns,sensor_ts_ns,trace_id,payload_bytes,payload_hex");
    if (kind == CsvDecoderKind::kBallObs3D) {
        std::fprintf(
            f, ",stamp_ns,frame_idx,valid,fallback,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,confidence");
    } else if (kind == CsvDecoderKind::kBallObs256) {
        std::fprintf(f, ",frame_id,capture_ts_ns,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,"
                        "confidence,track_id,camera_mask,state_flags");
    }
    std::fprintf(f, "\n");
}

void write_csv_row(std::FILE* f, const vbi::mcap::Message& msg, CsvDecoderKind kind,
                   uint64_t meta_sensor_ts_ns, uint64_t trace_id, bool is_v2) {
    uint64_t sensor_ts_ns = meta_sensor_ts_ns;
    const std::string hex = bytes_to_hex(msg.data);

    if (kind == CsvDecoderKind::kBallObs3D && msg.data.size() >= sizeof(BallObservation3D)) {
        BallObservation3D obs{};
        std::memcpy(&obs, msg.data.data(), sizeof(BallObservation3D));
        if ((!is_v2 || sensor_ts_ns == 0U) && obs.stamp_ns != 0U) {
            sensor_ts_ns = obs.stamp_ns;
        }
        std::fprintf(f,
                     "%u,%llu,%llu,%llu,%llu,%zu,%s,%llu,%llu,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,"
                     "%.9g,%.9g\n",
                     msg.sequence, static_cast<unsigned long long>(msg.log_time),
                     static_cast<unsigned long long>(msg.publish_time),
                     static_cast<unsigned long long>(sensor_ts_ns),
                     static_cast<unsigned long long>(trace_id), msg.data.size(), hex.c_str(),
                     static_cast<unsigned long long>(obs.stamp_ns),
                     static_cast<unsigned long long>(obs.frame_idx),
                     static_cast<unsigned>(obs.valid), static_cast<unsigned>(obs.fallback),
                     obs.pos[0], obs.pos[1], obs.pos[2], obs.vel_hint[0], obs.vel_hint[1],
                     obs.vel_hint[2], obs.confidence);
        return;
    }

    if (kind == CsvDecoderKind::kBallObs256 && msg.data.size() >= sizeof(BallObservation256)) {
        BallObservation256 obs{};
        std::memcpy(&obs, msg.data.data(), sizeof(BallObservation256));
        if ((!is_v2 || sensor_ts_ns == 0U) && obs.capture_ts_ns != 0U) {
            sensor_ts_ns = obs.capture_ts_ns;
        }
        std::fprintf(f,
                     "%u,%llu,%llu,%llu,%llu,%zu,%s,%llu,%llu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
                     "%.9g,%u,%u,%u\n",
                     msg.sequence, static_cast<unsigned long long>(msg.log_time),
                     static_cast<unsigned long long>(msg.publish_time),
                     static_cast<unsigned long long>(sensor_ts_ns),
                     static_cast<unsigned long long>(trace_id), msg.data.size(), hex.c_str(),
                     static_cast<unsigned long long>(obs.frame_id),
                     static_cast<unsigned long long>(obs.capture_ts_ns), obs.position_m[0],
                     obs.position_m[1], obs.position_m[2], obs.velocity_mps[0], obs.velocity_mps[1],
                     obs.velocity_mps[2], static_cast<double>(obs.confidence), obs.track_id,
                     obs.camera_mask, obs.state_flags);
        return;
    }

    std::fprintf(f, "%u,%llu,%llu,%llu,%llu,%zu,%s\n", msg.sequence,
                 static_cast<unsigned long long>(msg.log_time),
                 static_cast<unsigned long long>(msg.publish_time),
                 static_cast<unsigned long long>(sensor_ts_ns),
                 static_cast<unsigned long long>(trace_id), msg.data.size(), hex.c_str());
}

struct CdrSliceReader {
    const uint8_t* payload{nullptr};
    std::size_t len{0U};
    std::size_t pos{0U};

    bool align(std::size_t a) noexcept {
        const std::size_t rem = pos % a;
        if (rem != 0U) {
            const std::size_t pad = a - rem;
            if (pos + pad > len) {
                return false;
            }
            pos += pad;
        }
        return true;
    }

    bool read_u8(uint8_t& out) noexcept {
        if (pos + 1U > len) {
            return false;
        }
        out = payload[pos++];
        return true;
    }

    bool read_u32(uint32_t& out) noexcept {
        if (!align(4U) || pos + 4U > len) {
            return false;
        }
        out = static_cast<uint32_t>(payload[pos]) |
              (static_cast<uint32_t>(payload[pos + 1U]) << 8U) |
              (static_cast<uint32_t>(payload[pos + 2U]) << 16U) |
              (static_cast<uint32_t>(payload[pos + 3U]) << 24U);
        pos += 4U;
        return true;
    }

    bool read_i32(int32_t& out) noexcept {
        uint32_t u = 0U;
        if (!read_u32(u)) {
            return false;
        }
        std::memcpy(&out, &u, sizeof(out));
        return true;
    }

    bool read_string(std::string& out) {
        uint32_t slen = 0U;
        if (!read_u32(slen) || slen == 0U || slen > (len - pos)) {
            return false;
        }
        const std::size_t chars = (payload[pos + slen - 1U] == '\0') ? (slen - 1U) : slen;
        out.assign(reinterpret_cast<const char*>(payload + pos), chars);
        pos += slen;
        return true;
    }
};

struct DecodedImage {
    uint32_t width{0U};
    uint32_t height{0U};
    uint32_t channels{0U}; // 1 or 3 in normalized pixel buffer
    uint64_t sensor_ts_ns{0U};
    std::vector<uint8_t> pixels;
};

bool parse_dims_from_text(std::string_view text, uint32_t& w, uint32_t& h,
                          std::optional<uint32_t>& c) {
    for (std::size_t i = 0U; i < text.size(); ++i) {
        if (text[i] < '0' || text[i] > '9') {
            continue;
        }
        std::size_t j = i;
        while (j < text.size() && text[j] >= '0' && text[j] <= '9') {
            ++j;
        }
        if (j >= text.size() || (text[j] != 'x' && text[j] != 'X')) {
            i = j;
            continue;
        }
        std::size_t k = j + 1U;
        while (k < text.size() && text[k] >= '0' && text[k] <= '9') {
            ++k;
        }
        if (k == j + 1U) {
            i = j;
            continue;
        }
        const std::string w_str(text.substr(i, j - i));
        const std::string h_str(text.substr(j + 1U, k - j - 1U));
        const uint32_t pw = static_cast<uint32_t>(std::strtoul(w_str.c_str(), nullptr, 10));
        const uint32_t ph = static_cast<uint32_t>(std::strtoul(h_str.c_str(), nullptr, 10));
        if (pw == 0U || ph == 0U) {
            i = k;
            continue;
        }
        w = pw;
        h = ph;
        if (k < text.size() && (text[k] == 'x' || text[k] == 'X')) {
            std::size_t m = k + 1U;
            while (m < text.size() && text[m] >= '0' && text[m] <= '9') {
                ++m;
            }
            if (m > k + 1U) {
                const std::string c_str(text.substr(k + 1U, m - k - 1U));
                c = static_cast<uint32_t>(std::strtoul(c_str.c_str(), nullptr, 10));
            }
        }
        return true;
    }
    return false;
}

std::optional<uint32_t> infer_channels_from_encoding(std::string_view enc) noexcept {
    if (enc == "mono8" || enc == "gray8" || enc == "gray" || enc == "8UC1" || enc == "raw_gray") {
        return 1U;
    }
    if (enc == "rgb8" || enc == "bgr8" || enc == "8UC3" || enc == "raw_rgb") {
        return 3U;
    }
    if (enc == "rgba8" || enc == "bgra8" || enc == "8UC4") {
        return 4U;
    }
    return std::nullopt;
}

void normalize_pixels(const uint8_t* src, uint32_t width, uint32_t height, uint32_t src_channels,
                      uint32_t step, bool swap_rb, DecodedImage& out) {
    out.width = width;
    out.height = height;
    out.channels = (src_channels == 1U) ? 1U : 3U;
    const uint32_t row_bytes = width * src_channels;
    const uint32_t stride = (step >= row_bytes) ? step : row_bytes;
    out.pixels.resize(static_cast<std::size_t>(width) * height * out.channels);

    for (uint32_t y = 0U; y < height; ++y) {
        const uint8_t* srow = src + static_cast<std::size_t>(y) * stride;
        uint8_t* drow = out.pixels.data() + static_cast<std::size_t>(y) * width * out.channels;
        if (src_channels == 1U) {
            std::memcpy(drow, srow, width);
        } else if (src_channels == 3U && !swap_rb) {
            std::memcpy(drow, srow, static_cast<std::size_t>(width) * 3U);
        } else {
            for (uint32_t x = 0U; x < width; ++x) {
                const uint8_t* sp = srow + static_cast<std::size_t>(x) * src_channels;
                uint8_t* dp = drow + static_cast<std::size_t>(x) * 3U;
                dp[0] = swap_rb ? sp[2] : sp[0];
                dp[1] = sp[1];
                dp[2] = swap_rb ? sp[0] : sp[2];
            }
        }
    }
}

bool decode_cdr_ros_image(const vbi::mcap::Message& msg, uint64_t fallback_sensor_ts_ns,
                          DecodedImage& out) {
    if (msg.data.size() < 4U || msg.data[0] != 0x00U || msg.data[1] != 0x01U) {
        return false;
    }
    CdrSliceReader r{msg.data.data() + 4U, msg.data.size() - 4U, 0U};
    int32_t sec = 0;
    uint32_t nanosec = 0U;
    std::string frame_id;
    uint32_t height = 0U;
    uint32_t width = 0U;
    std::string enc;
    uint8_t is_bigendian = 0U;
    uint32_t step = 0U;
    uint32_t data_len = 0U;
    if (!r.read_i32(sec) || !r.read_u32(nanosec) || !r.read_string(frame_id) ||
        !r.read_u32(height) || !r.read_u32(width) || !r.read_string(enc) ||
        !r.read_u8(is_bigendian) || !r.read_u32(step) || !r.read_u32(data_len)) {
        return false;
    }
    if (data_len > (r.len - r.pos) || width == 0U || height == 0U) {
        return false;
    }
    const auto maybe_ch = infer_channels_from_encoding(enc);
    if (!maybe_ch.has_value()) {
        return false;
    }
    const uint32_t ch = *maybe_ch;
    const uint64_t stride = std::max<uint64_t>(step, static_cast<uint64_t>(width) * ch);
    if (stride * height > data_len) {
        return false;
    }
    const bool swap_rb = (enc == "bgr8" || enc == "bgra8");
    normalize_pixels(r.payload + r.pos, width, height, ch, step, swap_rb, out);
    if (sec >= 0 && (sec > 0 || nanosec > 0U)) {
        out.sensor_ts_ns =
            static_cast<uint64_t>(static_cast<uint32_t>(sec)) * uint64_t{1000000000U} +
            static_cast<uint64_t>(nanosec);
    } else {
        out.sensor_ts_ns = fallback_sensor_ts_ns;
    }
    (void)is_bigendian;
    return true;
}

bool decode_image_message(const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
                          const vbi::mcap::Schema* schema, const ExportImageOptions& opts,
                          uint64_t fallback_sensor_ts_ns, DecodedImage& out) {
    const std::string schema_name = channel_schema_name(ch, schema);
    const std::string enc = channel_encoding(ch, schema);

    if (schema_name == "sensor_msgs/msg/Image" || enc == "cdr") {
        if (decode_cdr_ros_image(msg, fallback_sensor_ts_ns, out)) {
            return true;
        }
    }

    const bool swap_rb = (enc == "bgr8" || enc == "bgra8");

    if (opts.width.has_value() && opts.height.has_value()) {
        const uint32_t c = opts.channels.value_or(infer_channels_from_encoding(enc).value_or(3U));
        if ((c == 1U || c == 3U || c == 4U) &&
            static_cast<uint64_t>(*opts.width) * (*opts.height) * c == msg.data.size()) {
            normalize_pixels(msg.data.data(), *opts.width, *opts.height, c, 0U, swap_rb, out);
            out.sensor_ts_ns = fallback_sensor_ts_ns;
            return true;
        }
    }

    auto meta_u32 = [&](const char* key) -> std::optional<uint32_t> {
        auto it = ch.metadata.find(key);
        if (it == ch.metadata.end() || it->second.empty()) {
            return std::nullopt;
        }
        return static_cast<uint32_t>(std::strtoul(it->second.c_str(), nullptr, 10));
    };
    const auto mw = meta_u32("vbi.width");
    const auto mh = meta_u32("vbi.height");
    if (mw.has_value() && mh.has_value()) {
        const uint32_t mc =
            meta_u32("vbi.channels").value_or(infer_channels_from_encoding(enc).value_or(3U));
        if ((mc == 1U || mc == 3U || mc == 4U) &&
            static_cast<uint64_t>(*mw) * (*mh) * mc == msg.data.size()) {
            normalize_pixels(msg.data.data(), *mw, *mh, mc, 0U, swap_rb, out);
            out.sensor_ts_ns = fallback_sensor_ts_ns;
            return true;
        }
    }

    if (msg.data.size() >= sizeof(StereoImageHeader)) {
        StereoImageHeader hdr{};
        std::memcpy(&hdr, msg.data.data(), sizeof(StereoImageHeader));
        if (hdr.width > 0U && hdr.height > 0U &&
            (hdr.channels == 1U || hdr.channels == 3U || hdr.channels == 4U) &&
            sizeof(StereoImageHeader) +
                    static_cast<uint64_t>(hdr.width) * hdr.height * hdr.channels ==
                msg.data.size()) {
            normalize_pixels(msg.data.data() + sizeof(StereoImageHeader), hdr.width, hdr.height,
                             hdr.channels, 0U, swap_rb, out);
            out.sensor_ts_ns = fallback_sensor_ts_ns;
            return true;
        }
    }

    uint32_t sw = 0U;
    uint32_t sh = 0U;
    std::optional<uint32_t> sc;
    std::string hash_str;
    if (auto hit = ch.metadata.find(vbi::kAttrSchemaHash); hit != ch.metadata.end()) {
        hash_str = hit->second;
    }
    if (parse_dims_from_text(schema_name, sw, sh, sc) ||
        parse_dims_from_text(hash_str, sw, sh, sc)) {
        const uint32_t c = sc.value_or(infer_channels_from_encoding(enc).value_or(3U));
        if ((c == 1U || c == 3U || c == 4U) &&
            static_cast<uint64_t>(sw) * sh * c == msg.data.size()) {
            normalize_pixels(msg.data.data(), sw, sh, c, 0U, swap_rb, out);
            out.sensor_ts_ns = fallback_sensor_ts_ns;
            return true;
        }
    }

    return false;
}

bool is_image_channel(const vbi::mcap::Channel& ch, const vbi::mcap::Schema* schema) {
    const std::string s = channel_schema_name(ch, schema);
    const std::string e = channel_encoding(ch, schema);
    return s == "raw_image" || s == "sensor_msgs/msg/Image" ||
           s.find("Image") != std::string::npos || e == "raw_image" || e == "rgb8" || e == "bgr8" ||
           e == "gray8" || e == "mono8";
}

bool write_pnm(const std::filesystem::path& path, const DecodedImage& img) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (f == nullptr) {
        return false;
    }
    const char* magic = (img.channels == 1U) ? "P5" : "P6";
    std::fprintf(f, "%s\n%u %u\n255\n", magic, img.width, img.height);
    const std::size_t expected = img.pixels.size();
    const bool ok =
        (std::fwrite(img.pixels.data(), 1U, expected, f) == expected) && (std::fflush(f) == 0);
    std::fclose(f);
    return ok;
}

} // namespace

int run_export_csv(const ExportCsvOptions& opts) {
    if (opts.input_path.empty() || opts.output_path.empty()) {
        std::fprintf(stderr, "vbi-bag export-csv: --output and <input> are required\n");
        return 2;
    }

    vbi::mcap::Reader reader;
    vbi::mcap::Status st = reader.open(opts.input_path);
    if (!st) {
        std::fprintf(stderr, "vbi-bag export-csv: failed to open '%s': %s\n",
                     opts.input_path.c_str(), st.message.c_str());
        return 1;
    }

    vbi::mcap::ReadFilter filter;
    filter.topics.insert(opts.topics.begin(), opts.topics.end());

    const std::filesystem::path out_path(opts.output_path);
    const bool single_file = (out_path.extension() == ".csv");

    struct OpenCsv {
        std::FILE* file{nullptr};
        std::filesystem::path path;
        CsvDecoderKind kind{CsvDecoderKind::kRaw};
        uint64_t rows{0U};
    };

    std::map<uint16_t, OpenCsv> per_channel_csv;
    OpenCsv single_csv;
    std::set<std::string> used_names;

    if (!single_file) {
        std::error_code ec;
        std::filesystem::create_directories(out_path, ec);
        if (ec) {
            std::fprintf(stderr, "vbi-bag export-csv: failed to create dir '%s': %s\n",
                         out_path.c_str(), ec.message().c_str());
            return 1;
        }
    } else {
        const auto parent = out_path.parent_path();
        if (!parent.empty()) {
            std::error_code ec;
            std::filesystem::create_directories(parent, ec);
        }
    }

    auto get_target_csv = [&](const vbi::mcap::Channel& ch,
                              const vbi::mcap::Schema* schema) -> OpenCsv* {
        const CsvDecoderKind kind = classify_csv_decoder(channel_schema_name(ch, schema));
        if (single_file) {
            if (single_csv.file == nullptr) {
                single_csv.path = out_path;
                single_csv.kind = kind;
                single_csv.file = std::fopen(out_path.c_str(), "wb");
                if (single_csv.file == nullptr) {
                    return nullptr;
                }
                write_csv_header(single_csv.file, kind);
            }
            return &single_csv;
        }

        auto it = per_channel_csv.find(ch.id);
        if (it != per_channel_csv.end()) {
            return &it->second;
        }
        std::string stem = sanitize_topic_filename(ch.topic);
        std::string fname = stem + ".csv";
        std::size_t dup = 1U;
        while (used_names.find(fname) != used_names.end()) {
            fname = stem + "_" + std::to_string(dup++) + ".csv";
        }
        used_names.insert(fname);

        OpenCsv entry;
        entry.path = out_path / fname;
        entry.kind = kind;
        entry.file = std::fopen(entry.path.c_str(), "wb");
        if (entry.file == nullptr) {
            return nullptr;
        }
        write_csv_header(entry.file, kind);
        auto [inserted, _] = per_channel_csv.emplace(ch.id, entry);
        return &inserted->second;
    };

    const bool is_v2 = is_v2_bag(reader);
    MsgMetaLookup meta_lookup(reader);

    bool io_failed = false;
    st = reader.read_messages(
        [&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
            const vbi::mcap::Schema* schema) -> bool {
            OpenCsv* target = get_target_csv(ch, schema);
            if (target == nullptr) {
                io_failed = true;
                return false;
            }
            const auto meta = meta_lookup.find(msg);
            const uint64_t meta_sensor_ts =
                meta.has_value() ? meta->sensor_ts_ns : (is_v2 ? 0ULL : msg.publish_time);
            const uint64_t trace_id = meta.has_value() ? meta->trace_id : 0ULL;
            const CsvDecoderKind row_kind = classify_csv_decoder(channel_schema_name(ch, schema));
            write_csv_row(target->file, msg,
                          (row_kind == target->kind) ? row_kind : CsvDecoderKind::kRaw,
                          meta_sensor_ts, trace_id, is_v2);
            ++target->rows;
            return true;
        },
        filter);

    if (single_csv.file != nullptr) {
        std::fclose(single_csv.file);
    }
    for (auto& kv : per_channel_csv) {
        if (kv.second.file != nullptr) {
            std::fclose(kv.second.file);
        }
    }

    if (!st || io_failed) {
        std::fprintf(stderr, "vbi-bag export-csv: export failed: %s\n",
                     io_failed ? std::strerror(errno) : st.message.c_str());
        return 1;
    }

    nlohmann::json files_arr = nlohmann::json::array();
    uint64_t total_rows = 0U;
    if (single_file && !single_csv.path.empty()) {
        files_arr.push_back({{"path", single_csv.path.string()}, {"rows", single_csv.rows}});
        total_rows += single_csv.rows;
    } else {
        for (const auto& kv : per_channel_csv) {
            files_arr.push_back({{"path", kv.second.path.string()}, {"rows", kv.second.rows}});
            total_rows += kv.second.rows;
        }
    }

    nlohmann::json j = {
        {"status", "ok"},
        {"input", opts.input_path},
        {"rows", total_rows},
        {"files", files_arr},
    };
    std::printf("%s\n", j.dump().c_str());
    return 0;
}

int run_export_image(const ExportImageOptions& opts) {
    if (opts.input_path.empty() || opts.output_dir.empty()) {
        std::fprintf(stderr, "vbi-bag export-image: --output DIR and <input> are required\n");
        return 2;
    }

    vbi::mcap::Reader reader;
    vbi::mcap::Status st = reader.open(opts.input_path);
    if (!st) {
        std::fprintf(stderr, "vbi-bag export-image: failed to open '%s': %s\n",
                     opts.input_path.c_str(), st.message.c_str());
        return 1;
    }

    const std::filesystem::path out_dir(opts.output_dir);
    std::error_code ec;
    std::filesystem::create_directories(out_dir, ec);
    if (ec) {
        std::fprintf(stderr, "vbi-bag export-image: failed to create '%s': %s\n", out_dir.c_str(),
                     ec.message().c_str());
        return 1;
    }

    const std::filesystem::path frames_csv_path = out_dir / "frames.csv";
    std::FILE* frames_csv = std::fopen(frames_csv_path.c_str(), "wb");
    if (frames_csv == nullptr) {
        std::fprintf(stderr, "vbi-bag export-image: failed to open '%s': %s\n",
                     frames_csv_path.c_str(), std::strerror(errno));
        return 1;
    }
    std::fprintf(frames_csv,
                 "frame_idx,seq,sensor_ts_ns,pub_ts_ns,log_time_ns,width,height,channels,file\n");

    vbi::mcap::ReadFilter filter;
    filter.topics.insert(opts.topics.begin(), opts.topics.end());

    const bool is_v2 = is_v2_bag(reader);
    MsgMetaLookup meta_lookup(reader);

    uint64_t frame_idx = 0U;
    uint64_t skipped = 0U;
    bool write_failed = false;

    st = reader.read_messages(
        [&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
            const vbi::mcap::Schema* schema) -> bool {
            if (opts.topics.empty() && !is_image_channel(ch, schema)) {
                return true;
            }
            const auto meta = meta_lookup.find(msg);
            const uint64_t fallback_sensor_ts =
                meta.has_value() ? meta->sensor_ts_ns : (is_v2 ? 0ULL : msg.publish_time);
            DecodedImage img;
            if (!decode_image_message(msg, ch, schema, opts, fallback_sensor_ts, img)) {
                ++skipped;
                return true;
            }
            char fname[64];
            std::snprintf(fname, sizeof(fname), "frame_%06llu.%s",
                          static_cast<unsigned long long>(frame_idx),
                          (img.channels == 1U) ? "pgm" : "ppm");
            const std::filesystem::path img_path = out_dir / fname;
            if (!write_pnm(img_path, img)) {
                write_failed = true;
                return false;
            }
            std::fprintf(frames_csv, "%llu,%u,%llu,%llu,%llu,%u,%u,%u,%s\n",
                         static_cast<unsigned long long>(frame_idx), msg.sequence,
                         static_cast<unsigned long long>(img.sensor_ts_ns),
                         static_cast<unsigned long long>(msg.publish_time),
                         static_cast<unsigned long long>(msg.log_time), img.width, img.height,
                         img.channels, fname);
            ++frame_idx;
            return true;
        },
        filter);

    std::fclose(frames_csv);

    if (!st || write_failed) {
        std::fprintf(stderr, "vbi-bag export-image: failed: %s\n",
                     write_failed ? std::strerror(errno) : st.message.c_str());
        return 1;
    }

    nlohmann::json j = {
        {"status", "ok"},
        {"input", opts.input_path},
        {"output_dir", out_dir.string()},
        {"frames_csv", frames_csv_path.string()},
        {"frames", frame_idx},
        {"skipped", skipped},
    };
    std::printf("%s\n", j.dump().c_str());
    return 0;
}

} // namespace vbi::bag
