#pragma once
#include "../trait_helpers.hpp"
#include "ZmqCommon.hpp"
#include "ZmqTagHeaders.hpp"

#include <expected>

namespace gr::blocks::zeromq::detail {
struct DecodedFrame {
    std::size_t                     consumed_bytes = 0;
    std::vector<ZmqTagHeaderRecord> tags;
    gr::pmt::Value                  pmt;
};

// This boundary covers only header/payload validation and decoding. In
// particular, neither socket I/O nor output/tag publication belongs here.
// Returns the decoded frame, or the error that names why the message was refused.
template<typename T>
[[nodiscard]] std::expected<DecodedFrame, gr::Error> decode_message(const zmq::message_t& msg, bool pass_tags, PmtWireFormat format) {
    const auto*   bytes = static_cast<const std::uint8_t*>(msg.data());
    DecodedFrame  decoded;
    std::uint64_t header_offset = 0;
    if (pass_tags) {
        auto consumed = parse_tag_header(bytes, msg.size(), header_offset, decoded.tags, format);
        if (!consumed) {
            return std::unexpected(consumed.error());
        }
        decoded.consumed_bytes = *consumed;
        for (auto& tag : decoded.tags) {
            if (tag.offset >= header_offset) {
                tag.offset -= header_offset;
            }
        }
    }
    const auto size = msg.size() - decoded.consumed_bytes;
    if constexpr (std::is_same_v<T, gr::pmt::Value>) {
        auto pmt = deserialize_pmt(bytes + decoded.consumed_bytes, size, format);
        if (!pmt) {
            return std::unexpected(pmt.error());
        }
        decoded.pmt = std::move(*pmt);
    } else if constexpr (is_vector_of_arithmetic_or_complex_v<T>) {
        if (auto whole = ZmqSocketTransport::require_multiple_of(size, sizeof(typename T::value_type), "ZMQ vector payload"); !whole) {
            return std::unexpected(whole.error());
        }
    } else {
        if (auto whole = ZmqSocketTransport::require_multiple_of(size, sizeof(T), "ZMQ scalar payload"); !whole) {
            return std::unexpected(whole.error());
        }
    }
    return decoded;
}

// Decodes one message, or counts it as refused and returns no frame.
template<typename T>
std::optional<DecodedFrame> decode_frame(const zmq::message_t& msg, bool pass_tags, PmtWireFormat format, ZmqReceiveCounters& counters) {
    auto decoded = decode_message<T>(msg, pass_tags, format);
    if (!decoded) {
        counters.record_refused();
        return std::nullopt;
    }
    return std::move(*decoded);
}
} // namespace gr::blocks::zeromq::detail
