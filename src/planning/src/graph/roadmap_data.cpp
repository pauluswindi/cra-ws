#include "planning/graph/roadmap_data.hh"

#include <zip.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <string_view>

namespace planning {
namespace {

using Bytes = std::vector<std::uint8_t>;

[[noreturn]] void invalidArray(const std::string& entry, std::string_view reason) {
    throw std::invalid_argument(entry + ": " + std::string(reason));
}

Bytes readEntry(zip_t& archive, const std::string& entry) {
    zip_stat_t info;
    zip_stat_init(&info);
    if (zip_stat(&archive, entry.c_str(), ZIP_FL_ENC_GUESS, &info) != 0 || !(info.valid & ZIP_STAT_SIZE)) {
        invalidArray(entry, "missing NPZ member");
    }
    if (info.size > Bytes{}.max_size()) invalidArray(entry, "member too large");

    std::unique_ptr<zip_file_t, decltype(&zip_fclose)> file(
        zip_fopen(&archive, entry.c_str(), ZIP_FL_ENC_GUESS), &zip_fclose);
    if (!file) invalidArray(entry, "cannot open NPZ member");
    Bytes bytes(static_cast<std::size_t>(info.size));
    std::size_t offset = 0;
    while (offset < bytes.size()) {
        const auto read = zip_fread(file.get(), bytes.data() + offset, bytes.size() - offset);
        if (read <= 0) invalidArray(entry, "truncated NPZ member");
        offset += static_cast<std::size_t>(read);
    }
    std::uint8_t end = 0;
    if (zip_fread(file.get(), &end, 1) != 0) invalidArray(entry, "invalid NPZ member");
    return bytes;
}

std::uint64_t readBits(const std::uint8_t* bytes, std::size_t width, bool little_endian) {
    std::uint64_t bits = 0;
    for (std::size_t i = 0; i < width; ++i) {
        const auto source = little_endian ? width - 1 - i : i;
        bits = (bits << 8) | bytes[source];
    }
    return bits;
}

class NumericArray {
public:
    NumericArray(zip_t& archive, std::string entry)
        : entry_(std::move(entry)), bytes_(readEntry(archive, entry_)) {
        constexpr std::array<std::uint8_t, 6> kMagic{0x93, 'N', 'U', 'M', 'P', 'Y'};
        if (bytes_.size() < 10 || !std::equal(kMagic.begin(), kMagic.end(), bytes_.begin())) {
            invalidArray(entry_, "invalid NPY header");
        }
        const auto version = bytes_[6];
        if (version < 1 || version > 3) invalidArray(entry_, "unsupported NPY version");
        const std::size_t prefix_size = version == 1 ? 10 : 12;
        if (bytes_.size() < prefix_size) invalidArray(entry_, "truncated NPY header");
        const auto header_size = readBits(bytes_.data() + 8, prefix_size - 8, true);
        if (header_size > bytes_.size() - prefix_size) invalidArray(entry_, "truncated NPY header");
        const std::string header(reinterpret_cast<const char*>(bytes_.data() + prefix_size),
                                 static_cast<std::size_t>(header_size));
        payload_ = prefix_size + header_size;
        parseHeader(header);
        if (count_ > (bytes_.size() - payload_) / width_ ||
            count_ * width_ != bytes_.size() - payload_) {
            invalidArray(entry_, "shape and payload size disagree");
        }
    }

    const std::vector<std::size_t>& shape() const { return shape_; }
    std::size_t size() const { return count_; }

    double value(std::size_t index) const {
        if (fortran_) {
            // Convert a row-major logical index to the on-disk column-major index.
            std::size_t physical = 0;
            std::size_t stride = count_;
            for (std::size_t axis = shape_.size(); axis-- > 0;) {
                stride /= shape_[axis];
                physical += (index % shape_[axis]) * stride;
                index /= shape_[axis];
            }
            index = physical;
        }
        const auto bits = readBits(bytes_.data() + payload_ + index * width_, width_, little_endian_);
        if (kind_ == 'f') {
            if (width_ == 4) {
                const auto word = static_cast<std::uint32_t>(bits);
                float value;
                std::memcpy(&value, &word, sizeof(value));
                return value;
            }
            double value;
            std::memcpy(&value, &bits, sizeof(value));
            return value;
        }
        if (kind_ == 'i' && (bits & (std::uint64_t{1} << (width_ * 8 - 1)))) {
            // Interpret two's-complement without narrowing an out-of-range unsigned integer.
            const auto magnitude = width_ == 8 ? ~bits + 1 : (std::uint64_t{1} << (width_ * 8)) - bits;
            return -static_cast<double>(magnitude);
        }
        return static_cast<double>(bits);
    }

private:
    void parseHeader(const std::string& header) {
        static const std::regex descriptor(R"(['"]descr['"]\s*:\s*['"]([<>=|])([fiu])([1248])['"])");
        static const std::regex order(R"(['"]fortran_order['"]\s*:\s*(True|False))");
        static const std::regex dimensions(R"(['"]shape['"]\s*:\s*\(([^)]*)\))");
        std::smatch match;
        if (!std::regex_search(header, match, descriptor)) invalidArray(entry_, "unsupported numeric dtype");
        const char byte_order = *match[1].first;
        kind_ = *match[2].first;
        width_ = *match[3].first - '0';
        if ((kind_ == 'f' && width_ < 4) || (byte_order == '|' && width_ != 1)) {
            invalidArray(entry_, "unsupported numeric dtype");
        }
        const std::uint16_t one = 1;
        const bool native_little = *reinterpret_cast<const std::uint8_t*>(&one) == 1;
        little_endian_ = byte_order == '<' || (byte_order == '=' && native_little) || byte_order == '|';
        if (!std::regex_search(header, match, order)) invalidArray(entry_, "missing array order");
        fortran_ = match[1] == "True";
        if (!std::regex_search(header, match, dimensions)) invalidArray(entry_, "missing shape");

        const std::string dimension_text = match[1].str();
        std::string_view remaining = dimension_text;
        count_ = 1;
        while (true) {
            const auto next = remaining.find_first_not_of(" \t");
            if (next == std::string_view::npos) break;
            remaining.remove_prefix(next);
            std::size_t dim = 0;
            const auto result = std::from_chars(remaining.data(), remaining.data() + remaining.size(), dim);
            if (result.ec != std::errc{}) invalidArray(entry_, "invalid shape");
            shape_.push_back(dim);
            if (dim != 0 && count_ > std::numeric_limits<std::size_t>::max() / dim) {
                invalidArray(entry_, "shape too large");
            }
            count_ *= dim;
            remaining.remove_prefix(static_cast<std::size_t>(result.ptr - remaining.data()));
            const auto delimiter = remaining.find_first_not_of(" \t");
            if (delimiter == std::string_view::npos) break;
            if (remaining[delimiter] != ',') invalidArray(entry_, "invalid shape");
            remaining.remove_prefix(delimiter + 1);
        }
    }

    std::string entry_;
    Bytes bytes_;
    std::vector<std::size_t> shape_;
    std::size_t payload_ = 0;
    std::size_t count_ = 0;
    std::size_t width_ = 0;
    char kind_ = 0;
    bool fortran_ = false;
    bool little_endian_ = true;
};

template <std::size_t Columns>
std::vector<std::array<double, Columns>> readMatrix(zip_t& archive, const std::string& entry) {
    const NumericArray array(archive, entry);
    if (array.shape().size() != 2 || array.shape()[1] != Columns) {
        invalidArray(entry, "invalid matrix shape");
    }
    std::vector<std::array<double, Columns>> result(array.shape()[0]);
    for (std::size_t row = 0; row < result.size(); ++row) {
        for (std::size_t col = 0; col < Columns; ++col) {
            const auto value = array.value(row * Columns + col);
            if (!std::isfinite(value)) invalidArray(entry, "non-finite value");
            result[row][col] = value;
        }
    }
    return result;
}

}  // namespace

RoadmapData loadRoadmap(const std::filesystem::path& path, bool require_tool_positions) {
    std::unique_ptr<zip_t, decltype(&zip_discard)> archive(
        zip_open(path.c_str(), ZIP_RDONLY, nullptr), &zip_discard);
    if (!archive) throw std::invalid_argument("Cannot open roadmap NPZ: " + path.string());
    RoadmapData data;
    data.joints = readMatrix<5>(*archive, "joint_q.npy");
    if (require_tool_positions) {
        data.tool_positions_m = readMatrix<3>(*archive, "joint_eof.npy");
        if (data.joints.size() != data.tool_positions_m.size()) {
            invalidArray("joint_eof.npy", "row count does not match joint_q");
        }
    }

    const NumericArray edges(*archive, "joint_edges.npy");
    if (edges.size() % 2 != 0) invalidArray("joint_edges.npy", "expected pairs of node indices");
    data.edges.resize(edges.size() / 2);
    for (std::size_t row = 0; row < data.edges.size(); ++row) {
        for (std::size_t col = 0; col < 2; ++col) {
            const auto index = std::trunc(edges.value(row * 2 + col));
            if (!(index >= 0 && index < data.joints.size() && index <= std::numeric_limits<int>::max())) {
                invalidArray("joint_edges.npy", "node index out of range");
            }
            data.edges[row][col] = static_cast<int>(index);
        }
    }

    const NumericArray costs(*archive, "joint_costs.npy");
    if (costs.shape().size() != 1 || costs.size() != data.edges.size()) {
        invalidArray("joint_costs.npy", "edge and cost counts do not match");
    }
    data.costs_rad.reserve(costs.size());
    for (std::size_t i = 0; i < costs.size(); ++i) {
        const double cost = costs.value(i);
        if (!std::isfinite(cost) || cost < 0.0) invalidArray("joint_costs.npy", "invalid edge cost");
        data.costs_rad.push_back(cost);
    }
    return data;
}

}  // namespace planning
