#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace vbi::bag {

struct ExportCsvOptions {
    std::string input_path;
    std::string output_path;
    std::vector<std::string> topics;
};

struct ExportImageOptions {
    std::string input_path;
    std::string output_dir;
    std::vector<std::string> topics;
    std::optional<uint32_t> width;
    std::optional<uint32_t> height;
    std::optional<uint32_t> channels;
};

int run_export_csv(const ExportCsvOptions& opts);
int run_export_image(const ExportImageOptions& opts);

} // namespace vbi::bag
