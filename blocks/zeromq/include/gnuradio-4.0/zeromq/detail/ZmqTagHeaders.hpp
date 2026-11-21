#pragma once

#include <cstdint>
#include <cstring>
#include <expected>
#include <optional>
#include <string>
#include <vector>

#include <gnuradio-4.0/Tag.hpp>
#include <gnuradio-4.0/zeromq/detail/ZmqPmtCodec.hpp>

namespace gr::blocks::zeromq::detail {

inline constexpr std::uint16_t kTagHeaderMagic   = 0x5FF0;
inline constexpr std::uint8_t  kTagHeaderVersion = 0x01;

struct ZmqTagHeaderRecord {
    std::uint64_t  offset = 0;
    gr::pmt::Value key{};
    gr::pmt::Value value{};
    gr::pmt::Value srcid{};
};

inline void append_bytes(std::vector<std::uint8_t>& out, const void* data, std::size_t size) {
    const auto* bytes = static_cast<const std::uint8_t*>(data);
    out.insert(out.end(), bytes, bytes + size);
}

template<typename T>
inline void append_native(std::vector<std::uint8_t>& out, T value) {
    append_bytes(out, &value, sizeof(T));
}

template<typename T>
[[nodiscard]] inline std::expected<T, gr::Error> read_native(const std::uint8_t*& ptr, const std::uint8_t* end) {
    if (ptr > end || static_cast<std::size_t>(end - ptr) < sizeof(T)) {
        return std::unexpected(gr::Error("Truncated GR tag header"));
    }
    T value{};
    std::memcpy(&value, ptr, sizeof(T));
    ptr += sizeof(T);
    return value;
}

/// The bytes of an encoded header, or the error of a value the wire format cannot carry.
using EncodedBytes = std::expected<std::vector<std::uint8_t>, gr::Error>;

[[nodiscard]] inline EncodedBytes serialize_tag_header(std::uint64_t offset, const std::vector<ZmqTagHeaderRecord>& tags, PmtWireFormat format = PmtWireFormat::gr4_yaml_v1) {
    std::vector<std::uint8_t> out;
    append_native(out, kTagHeaderMagic);
    append_native(out, kTagHeaderVersion);
    append_native(out, offset);
    const std::uint64_t tag_count = tags.size();
    append_native(out, tag_count);

    for (const auto& tag : tags) {
        append_native(out, tag.offset);
        for (const gr::pmt::Value* field : {&tag.key, &tag.value, &tag.srcid}) {
            const auto bytes = serialize_pmt(*field, format);
            if (!bytes) {
                return bytes;
            }
            append_bytes(out, bytes->data(), bytes->size());
        }
    }

    return out;
}

/// Returns the number of header bytes ahead of the payload, or the error that names why the header was refused.
[[nodiscard]] inline std::expected<std::size_t, gr::Error> parse_tag_header(const std::uint8_t* data, std::size_t size, std::uint64_t& offset_out, std::vector<ZmqTagHeaderRecord>& tags_out, PmtWireFormat format = PmtWireFormat::gr4_yaml_v1) {
    if (size < sizeof(std::uint16_t) + sizeof(std::uint8_t) + sizeof(std::uint64_t) + sizeof(std::uint64_t)) {
        return std::unexpected(gr::Error("incoming zmq msg too small to hold gr tag header!"));
    }

    // the size check above covers the four fixed fields
    const std::uint8_t* ptr            = data;
    const std::uint8_t* end            = data + size;
    const auto          header_magic   = read_native<std::uint16_t>(ptr, end).value();
    const auto          header_version = read_native<std::uint8_t>(ptr, end).value();
    if (header_magic != kTagHeaderMagic) {
        return std::unexpected(gr::Error("gr header magic does not match!"));
    }
    if (header_version != kTagHeaderVersion) {
        return std::unexpected(gr::Error("gr header version too high!"));
    }

    offset_out                            = read_native<std::uint64_t>(ptr, end).value();
    const auto            ntags           = read_native<std::uint64_t>(ptr, end).value();
    constexpr std::size_t min_record_size = sizeof(std::uint64_t) + 3;
    if (ptr > end || ntags > static_cast<std::uint64_t>(end - ptr) / min_record_size) {
        return std::unexpected(gr::Error("Malformed GR tag header tag count"));
    }
    tags_out.clear();
    tags_out.reserve(static_cast<std::size_t>(ntags));

    for (std::uint64_t i = 0; i < ntags; ++i) {
        ZmqTagHeaderRecord tag;
        const auto         offset = read_native<std::uint64_t>(ptr, end);
        if (!offset) {
            return std::unexpected(offset.error());
        }
        tag.offset = *offset;
        for (gr::pmt::Value* field : {&tag.key, &tag.value, &tag.srcid}) {
            auto decoded = deserialize_pmt(ptr, end, format);
            if (!decoded) {
                return std::unexpected(decoded.error());
            }
            *field = std::move(*decoded);
        }
        tags_out.push_back(std::move(tag));
    }

    return static_cast<std::size_t>(ptr - data);
}

inline std::optional<ZmqTagHeaderRecord> tag_record_from_property_map(const gr::property_map& map) {
    const auto key_it   = map.find("key");
    const auto value_it = map.find("value");
    if (key_it == map.end() || value_it == map.end()) {
        return std::nullopt;
    }

    ZmqTagHeaderRecord record;
    record.key   = key_it->second;
    record.value = value_it->second;
    if (const auto srcid_it = map.find("srcid"); srcid_it != map.end()) {
        record.srcid = srcid_it->second;
    }
    return record;
}

inline gr::property_map tag_map_from_record(const ZmqTagHeaderRecord& record) {
    gr::property_map map{std::pmr::get_default_resource()};
    map.emplace("key", record.key);
    map.emplace("value", record.value);
    map.emplace("srcid", record.srcid);
    return map;
}

template<typename InputSpanLikeT>
inline std::vector<ZmqTagHeaderRecord> collect_tag_records(InputSpanLikeT& inData) {
    std::vector<ZmqTagHeaderRecord> tags;
    for (const auto& [relIndex, tagMapRef] : inData.tags()) {
        if (relIndex < 0) {
            continue;
        }
        auto rec = tag_record_from_property_map(tagMapRef.get());
        if (!rec.has_value()) {
            continue;
        }
        rec->offset = static_cast<std::uint64_t>(relIndex);
        tags.push_back(std::move(*rec));
    }
    return tags;
}

[[nodiscard]] inline EncodedBytes message_tag_header(const std::vector<ZmqTagHeaderRecord>& tags, std::size_t item, PmtWireFormat format) {
    std::vector<ZmqTagHeaderRecord> selected;
    for (const auto& tag : tags) {
        if (tag.offset == item) {
            selected.push_back(tag);
            selected.back().offset = 0;
        }
    }
    return serialize_tag_header(0, selected, format);
}

template<typename OutputSpanLikeT>
inline void publish_tag_records(OutputSpanLikeT& outputSpan, std::size_t consumed, const std::vector<ZmqTagHeaderRecord>& tags) {
    for (const auto& tag : tags) {
        if (tag.offset >= consumed) {
            auto              map             = tag_map_from_record(tag);
            const std::size_t relative_offset = tag.offset - consumed;
            outputSpan.publishTag(std::move(map), relative_offset);
        }
    }
}

} // namespace gr::blocks::zeromq::detail
