#pragma once

#include "detail/ZmqCommon.hpp"
#include "detail/ZmqReceive.hpp"
#include "detail/ZmqTagHeaders.hpp"
#include "trait_helpers.hpp"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/meta/reflection.hpp>
#include <gnuradio-4.0/zeromq/detail/ZmqPmtCodec.hpp>
#include <optional>
#include <vector>

namespace gr::blocks::zeromq {

template<typename T>
concept ZmqPullSourceAcceptableTypes = std::is_same_v<T, std::vector<typename T::value_type, typename T::allocator_type>> || std::is_same_v<T, std::complex<typename T::value_type>> || std::is_integral<T>::value || std::is_floating_point<T>::value || std::is_same_v<T, gr::pmt::Value>;

template<ZmqPullSourceAcceptableTypes T>

class ZmqPullSource : public gr::Block<ZmqPullSource<T>> {
public:
    using Description = Doc<R""(
@brief ZMQ PULL Source.

This block receives ZMQ messages using a PULL socket and converts to type T.

)"">;

public:
    gr::PortOut<T> out;
    struct Settings {
        std::string   endpoint         = "tcp://127.0.0.1:5555";
        int           timeout          = 100;
        bool          bind             = false;
        bool          pass_tags        = false;
        PmtWireFormat pmt_wire_format  = PmtWireFormat::gr4_yaml_v1;
        int           linger           = 1000;
        int           hwm              = -1;
        std::int64_t  max_message_size = 64 * 1024 * 1024;

        GR_MAKE_REFLECTABLE(Settings, endpoint, timeout, bind, pass_tags, pmt_wire_format, linger, hwm, max_message_size);
    } settings;

    detail::ZmqSocketTransport _transport{zmq::socket_type::pull};
    detail::ZmqReceiveCounters _receive_counters;

    [[maybe_unused]] std::vector<T>                          _pending_items;
    [[maybe_unused]] std::vector<detail::ZmqTagHeaderRecord> _pending_tags;
    std::size_t                                              _pending_offset = 0;

    GR_MAKE_REFLECTABLE(ZmqPullSource, out, settings);

    // processBulk() waits on the socket for up to `timeout`. stop() ends that wait from another thread.
    [[nodiscard]] constexpr bool isBlocking() const noexcept { return true; }

    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if (auto valid = detail::ZmqSocketTransport::require_nonnegative_timeout(s.timeout); !valid) {
            return gr::Refused(s.timeout, valid.error().message);
        }
        if (auto valid = detail::ZmqSocketTransport::require_positive_max_message_size(s.max_message_size); !valid) {
            return gr::Refused(s.max_message_size, valid.error().message);
        }
        return {};
    }

    void start() {
        _pending_items.clear();
        _pending_tags.clear();
        _pending_offset = 0;
        _receive_counters.reset();
        if (auto opened = _transport.open(settings.endpoint, settings.bind, settings.linger, settings.hwm, false, settings.max_message_size); !opened) {
            throw gr::exception(opened.error().message, opened.error().sourceLocation);
        }
    }

    void stop() {
        _transport.close();
        _pending_items.clear();
        _pending_tags.clear();
        _pending_offset = 0;
    }

    void reset() { stop(); }

    [[nodiscard]] std::string                  last_endpoint() const { return _transport.last_endpoint(); }
    [[nodiscard]] detail::ZmqReceiveStatistics receive_statistics() const noexcept { return _receive_counters.snapshot(); }

    [[nodiscard]] work::Status processBulk(OutputSpanLike auto& outputSpan) {
        auto                             operation = _transport.acquire_operation_guard();
        const detail::InvocationDeadline deadline{settings.timeout};
        auto                             cancelled   = detail::cancellation_check(*this);
        const std::size_t                nProcessOut = outputSpan.size();

        size_t      npublished = 0;
        std::size_t messages   = 0;

        auto publish_pending_tags = [&outputSpan](std::size_t base_offset, std::size_t consumed, std::vector<detail::ZmqTagHeaderRecord>& tags) {
            std::vector<detail::ZmqTagHeaderRecord> remaining;
            remaining.reserve(tags.size());
            for (auto& tag : tags) {
                if (tag.offset < consumed) {
                    outputSpan.publishTag(detail::tag_map_from_record(tag), base_offset + static_cast<std::size_t>(tag.offset));
                } else {
                    tag.offset -= consumed;
                    remaining.push_back(std::move(tag));
                }
            }
            tags = std::move(remaining);
        };

        if constexpr (is_vector_of_arithmetic_or_complex_v<T>) {
            while (npublished < nProcessOut && messages < detail::kMaxMessagesPerWork) {
                if (!_pending_items.empty()) {
                    auto& vec = outputSpan[npublished];
                    vec       = _pending_items.front();
                    publish_pending_tags(npublished, 1, _pending_tags);
                    ++npublished;
                    _pending_items.erase(_pending_items.begin());
                    if (npublished >= nProcessOut) {
                        break;
                    }
                }
                if (_transport.wait_readable(deadline, messages == 0 && npublished == 0, cancelled)) {
                    auto parts = detail::receive_all_parts(_transport.socket(), 1);
                    if (!parts) {
                        break;
                    }
                    ++messages;
                    if (parts->has_extra_parts || parts->parts.size() != 1) {
                        _receive_counters.record_refused();
                        continue;
                    }
                    {
                        const auto& msg     = parts->parts.front();
                        auto        decoded = detail::decode_frame<T>(msg, settings.pass_tags, settings.pmt_wire_format, _receive_counters);
                        if (!decoded) {
                            continue;
                        }
                        auto&                       tags           = decoded->tags;
                        [[maybe_unused]] const auto consumed_bytes = decoded->consumed_bytes;
                        const auto*                 payload        = static_cast<const std::uint8_t*>(msg.data()) + consumed_bytes;
                        const auto                  payload_size   = msg.size() - consumed_bytes;

                        auto&  vec  = outputSpan[npublished];
                        size_t nels = payload_size / sizeof(typename T::value_type);
                        vec.resize(nels);
                        detail::copy_items_from_bytes(payload, nels, vec.data());
                        if (settings.pass_tags) {
                            for (const auto& tag : tags) {
                                outputSpan.publishTag(detail::tag_map_from_record(tag), npublished);
                            }
                        }
                        ++npublished;
                        _receive_counters.record_accepted(1);
                        if (nels == 0) {
                            break;
                        }
                    }

                } else {
                    break;
                }
            }
        } else if constexpr (is_arithmetic_or_complex_v<T>) {

            while (messages < detail::kMaxMessagesPerWork) {
                size_t room_in_span = nProcessOut - npublished;
                if (_pending_items.size()) {
                    const auto remaining = _pending_items.size() - _pending_offset;
                    const auto n         = std::min(room_in_span, remaining);
                    std::copy_n(_pending_items.data() + _pending_offset, n, outputSpan.begin() + static_cast<std::ptrdiff_t>(npublished));
                    publish_pending_tags(npublished, n, _pending_tags);
                    npublished += n;
                    _pending_offset += n;
                    if (_pending_offset == _pending_items.size()) {
                        _pending_items.clear();
                        _pending_offset = 0;
                    }
                }

                room_in_span = nProcessOut - npublished;
                if (!room_in_span) {
                    break;
                }
                if (_transport.wait_readable(deadline, messages == 0 && npublished == 0, cancelled)) {
                    auto parts = detail::receive_all_parts(_transport.socket(), 1);
                    if (!parts) {
                        break;
                    }
                    ++messages;
                    if (parts->has_extra_parts || parts->parts.size() != 1) {
                        _receive_counters.record_refused();
                        continue;
                    }
                    {
                        const auto& msg     = parts->parts.front();
                        auto        decoded = detail::decode_frame<T>(msg, settings.pass_tags, settings.pmt_wire_format, _receive_counters);
                        if (!decoded) {
                            continue;
                        }
                        auto&                       tags           = decoded->tags;
                        [[maybe_unused]] const auto consumed_bytes = decoded->consumed_bytes;
                        const auto*                 payload        = static_cast<const std::uint8_t*>(msg.data()) + consumed_bytes;
                        const auto                  payload_size   = msg.size() - consumed_bytes;

                        auto&  vec  = outputSpan;
                        size_t nels = payload_size / sizeof(T);
                        auto   n    = std::min(nels, room_in_span);
                        auto   rem  = nels - n;

                        detail::copy_items_from_bytes(payload, n, vec.data() + npublished);
                        publish_pending_tags(npublished, n, _pending_tags);
                        publish_pending_tags(npublished, n, tags);
                        npublished += n;
                        _receive_counters.record_accepted(nels);
                        if (nels == 0) {
                            break;
                        }
                        if (rem) {
                            _pending_items.resize(rem);
                            _pending_offset = 0;
                            detail::copy_items_from_bytes(payload + n * sizeof(T), rem, _pending_items.data());
                            _pending_tags = std::move(tags);
                            break;
                        }
                    }

                } else {
                    break;
                }
            }
        } else if constexpr (std::is_same_v<T, gr::pmt::Value>) {
            while (npublished < nProcessOut && messages < detail::kMaxMessagesPerWork) {
                if (_transport.wait_readable(deadline, messages == 0 && npublished == 0, cancelled)) {
                    {
                        auto parts = detail::receive_all_parts(_transport.socket(), 1);
                        if (!parts) {
                            break;
                        }
                        ++messages;
                        if (parts->has_extra_parts || parts->parts.size() != 1) {
                            _receive_counters.record_refused();
                            continue;
                        }
                        const auto& msg     = parts->parts.front();
                        auto        decoded = detail::decode_frame<T>(msg, settings.pass_tags, settings.pmt_wire_format, _receive_counters);
                        if (!decoded) {
                            continue;
                        }
                        auto&                       tags           = decoded->tags;
                        [[maybe_unused]] const auto consumed_bytes = decoded->consumed_bytes;
                        outputSpan[npublished]                     = std::move(decoded->pmt);
                        if (settings.pass_tags) {
                            for (const auto& tag : tags) {
                                outputSpan.publishTag(detail::tag_map_from_record(tag), npublished);
                            }
                        }
                        npublished++;
                        _receive_counters.record_accepted(1);
                    }
                } else {
                    break;
                }
            }
        }

        outputSpan.publish(npublished);

        return gr::work::Status::OK;
    }
};

} // namespace gr::blocks::zeromq

GR_REGISTER_BLOCK("gr::blocks::zeromq::ZmqPullSource", gr::blocks::zeromq::ZmqPullSource, ([T]), [ uint8_t, int16_t, int32_t, float, std::complex<float>, std::vector<float>, std::vector<std::complex<float>>, gr::pmt::Value ])
