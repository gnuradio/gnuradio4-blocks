#include <boost/ut.hpp>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <functional>
#include <future>
#include <memory_resource>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/LifeCycle.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/Tag.hpp>
#include <gnuradio-4.0/Tensor.hpp>
#include <gnuradio-4.0/zeromq/ZmqPubSink.hpp>
#include <gnuradio-4.0/zeromq/ZmqPullSource.hpp>
#include <gnuradio-4.0/zeromq/ZmqPushSink.hpp>
#include <gnuradio-4.0/zeromq/ZmqRepSink.hpp>
#include <gnuradio-4.0/zeromq/ZmqReqSource.hpp>
#include <gnuradio-4.0/zeromq/ZmqSubSource.hpp>
#include <gnuradio-4.0/zeromq/detail/ZmqPmtCodec.hpp>
#include <gnuradio-4.0/zeromq/detail/ZmqTagHeaders.hpp>
#include <gnuradio-4.0/zeromq/detail/pmt_legacy_codec.hpp>
#include <zmq.hpp>

using namespace boost::ut;
namespace zdetail = gr::blocks::zeromq::detail;

using PmtBlock = gr::blocks::zeromq::ZmqPushSink<gr::pmt::Value>;
static_assert(gr::refl::reflectable<PmtBlock>);
static_assert(std::same_as<gr::refl::data_member_type<PmtBlock::Settings, "pmt_wire_format">, gr::blocks::zeromq::PmtWireFormat>);

namespace gr::blocks::zeromq::detail {
struct ZmqTransportTestAccess {
    static zmq::socket_t peer(ZmqSocketTransport& transport, zmq::socket_type type) { return zmq::socket_t{transport._context, type}; }
};
} // namespace gr::blocks::zeromq::detail

namespace zmq_blocks_test { // named: clang rejects the reflection helper of a block in an anonymous namespace

using namespace std::chrono_literals;

constexpr auto kHungRun   = 30s; // ends a run that hangs; no case that passes waits for it
constexpr int  kHungRunMs = std::chrono::milliseconds{kHungRun}.count();
constexpr auto kAnyPort   = "tcp://127.0.0.1:0"; // the block binds a free port

gr::property_map make_props(std::initializer_list<std::pair<std::string_view, gr::pmt::Value>> init) {
    gr::property_map out;
    auto*            mr = out.get_allocator().resource();
    for (const auto& [key, value] : init) {
        out.emplace(gr::pmt::Value::Map::value_type{std::pmr::string(key.data(), key.size(), mr), value});
    }
    return out;
}

template<typename Predicate>
bool wait_until(Predicate&& done) {
    const auto deadline = std::chrono::steady_clock::now() + kHungRun;
    while (!done()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

// the endpoint a block has bound, or an empty string before that
template<typename Block>
std::string bound_endpoint(const Block& block) {
    try {
        const auto endpoint = block.last_endpoint();
        return endpoint.ends_with(":0") ? std::string{} : endpoint;
    } catch (const std::logic_error&) {
        return {};
    }
}

class TestEndpoint {
public:
    template<typename Block>
    static TestEndpoint bound_by(Block& block) {
        return TestEndpoint([&block] {
            std::string endpoint;
            if (!wait_until([&] { return !(endpoint = bound_endpoint(block)).empty(); })) {
                throw std::runtime_error("timed out waiting for a ZeroMQ block to bind");
            }
            return endpoint;
        });
    }

    [[nodiscard]] std::string resolve() const { return _resolve(); }

private:
    explicit TestEndpoint(std::function<std::string()> resolve) : _resolve(std::move(resolve)) {}
    std::function<std::string()> _resolve;
};

bool wait_readable(zmq::socket_t& socket) {
    zmq::pollitem_t items[] = {{static_cast<void*>(socket), 0, ZMQ_POLLIN, 0}};
    zmq::poll(items, 1, kHungRun);
    return (items[0].revents & ZMQ_POLLIN) != 0;
}

bool endpoint_can_be_bound(const std::string& endpoint) {
    return wait_until([&] {
        try {
            zmq::context_t context{1};
            zmq::socket_t  socket{context, zmq::socket_type::pair};
            socket.set(zmq::sockopt::linger, 0);
            socket.bind(endpoint);
            socket.unbind(endpoint);
            return true;
        } catch (const zmq::error_t& error) {
            if (error.num() != EADDRINUSE) {
                throw;
            }
            return false;
        }
    });
}

template<typename T>
std::vector<std::uint8_t> to_bytes(const std::vector<T>& payload) {
    std::vector<std::uint8_t> bytes(payload.size() * sizeof(T));
    if (!payload.empty()) {
        std::memcpy(bytes.data(), payload.data(), bytes.size());
    }
    return bytes;
}

using Bytes = std::vector<std::uint8_t>;

Bytes received_bytes(const zmq::message_t& message) {
    const auto* first = static_cast<const std::uint8_t*>(message.data());
    return Bytes(first, first + message.size());
}

// a tag header followed by the payload
Bytes tagged_message(const std::vector<zdetail::ZmqTagHeaderRecord>& tags, const Bytes& payload) {
    auto message = zdetail::serialize_tag_header(0, tags).value();
    message.insert(message.end(), payload.begin(), payload.end());
    return message;
}

// closing a peer's socket leaves its last message this long to go out
void set_linger(zmq::socket_t& socket) { socket.set(zmq::sockopt::linger, kHungRunMs); }

std::thread spawn_push_sender(TestEndpoint endpoint, std::vector<Bytes> messages) {
    return std::thread([endpoint = std::move(endpoint), messages = std::move(messages)] {
        zmq::context_t ctx{1};
        zmq::socket_t  socket{ctx, zmq::socket_type::push};
        set_linger(socket);
        socket.connect(endpoint.resolve());
        for (const auto& message : messages) {
            std::ignore = socket.send(zmq::buffer(message), zmq::send_flags::none);
        }
    });
}

std::future<Bytes> spawn_pull_receiver(TestEndpoint endpoint) {
    return std::async(std::launch::async, [endpoint = std::move(endpoint)] {
        zmq::context_t ctx{1};
        zmq::socket_t  socket{ctx, zmq::socket_type::pull};
        socket.connect(endpoint.resolve());
        zmq::message_t message;
        return wait_readable(socket) && socket.recv(message) ? received_bytes(message) : Bytes{};
    });
}

// the frames of the first message that arrives
std::future<std::vector<Bytes>> spawn_sub_receiver(TestEndpoint endpoint, std::string subscribe_key) {
    return std::async(std::launch::async, [endpoint = std::move(endpoint), subscribe_key = std::move(subscribe_key)] {
        zmq::context_t ctx{1};
        zmq::socket_t  socket{ctx, zmq::socket_type::sub};
        socket.set(zmq::sockopt::subscribe, subscribe_key);
        socket.connect(endpoint.resolve());

        std::vector<Bytes> frames;
        zmq::message_t     message;
        while (wait_readable(socket) && socket.recv(message)) {
            frames.push_back(received_bytes(message));
            if (!socket.get(zmq::sockopt::rcvmore)) {
                break;
            }
        }
        return frames;
    });
}

// sends each payload under its topic, in order, once the block has subscribed
std::thread spawn_pub_sender(TestEndpoint endpoint, std::vector<std::pair<std::string, Bytes>> messages) {
    return std::thread([endpoint = std::move(endpoint), messages = std::move(messages)] {
        zmq::context_t ctx{1};
        zmq::socket_t  socket{ctx, zmq::socket_type::xpub};
        set_linger(socket);
        socket.connect(endpoint.resolve());

        zmq::message_t subscription;
        if (!wait_readable(socket) || !socket.recv(subscription)) {
            return;
        }
        for (const auto& [topic, payload] : messages) {
            if (!topic.empty()) {
                std::ignore = socket.send(zmq::buffer(topic), zmq::send_flags::sndmore);
            }
            std::ignore = socket.send(zmq::buffer(payload), zmq::send_flags::none);
        }
    });
}

std::future<std::vector<Bytes>> spawn_req_client(TestEndpoint endpoint, std::vector<std::uint32_t> request_counts) {
    return std::async(std::launch::async, [endpoint = std::move(endpoint), request_counts = std::move(request_counts)] {
        zmq::context_t ctx{1};
        zmq::socket_t  socket{ctx, zmq::socket_type::req};
        socket.set(zmq::sockopt::linger, 0);
        socket.connect(endpoint.resolve());

        std::vector<Bytes> replies;
        for (const auto request_count : request_counts) {
            zmq::message_t reply;
            if (!socket.send(zmq::buffer(&request_count, sizeof(request_count)), zmq::send_flags::none) || !wait_readable(socket) || !socket.recv(reply)) {
                break;
            }
            replies.push_back(received_bytes(reply));
        }
        return replies;
    });
}

std::thread spawn_rep_responder(TestEndpoint endpoint, std::vector<Bytes> replies) {
    return std::thread([endpoint = std::move(endpoint), replies = std::move(replies)] {
        zmq::context_t ctx{1};
        zmq::socket_t  socket{ctx, zmq::socket_type::rep};
        set_linger(socket);
        socket.connect(endpoint.resolve());
        for (const auto& reply : replies) {
            zmq::message_t request;
            if (!wait_readable(socket) || !socket.recv(request)) {
                return;
            }
            std::ignore = socket.send(zmq::buffer(reply), zmq::send_flags::none);
        }
    });
}

template<typename SchedulerT, typename Predicate>
bool run_until_then_stop(SchedulerT& sched, Predicate&& done) {
    std::optional<std::expected<void, gr::Error>> result;
    std::thread                                   runner([&] { result = sched.runAndWait(); });
    const bool                                    reached = wait_until(done);
    std::ignore                                           = sched.changeStateTo(gr::lifecycle::State::REQUESTED_STOP);
    runner.join();
    return reached && result.has_value() && result->has_value();
}

template<typename T>
bool is_ready(const std::future<T>& future) {
    return future.wait_for(0ms) == std::future_status::ready;
}

template<typename T>
struct AtomicCountingSource : gr::Block<AtomicCountingSource<T>> {
    gr::PortOut<T> out;

    struct Status {
        gr::Size_t count = 0;

        GR_MAKE_REFLECTABLE(Status, count);
    } status;

    GR_MAKE_REFLECTABLE(AtomicCountingSource, out, status);

    [[nodiscard]] T processOne() noexcept {
        const auto value = std::atomic_ref(status.count).fetch_add(1, std::memory_order_acq_rel) + 1;
        return static_cast<T>(value);
    }
};

// publishes its values and their tags once, or over and over with repeat set; it never ends the graph
template<typename T>
struct HoldingSource : gr::Block<HoldingSource<T>> {
    gr::PortOut<T> out;

    GR_MAKE_REFLECTABLE(HoldingSource, out);

    std::vector<T>                                        values;
    std::vector<std::pair<std::size_t, gr::property_map>> tags;
    bool                                                  repeat  = false;
    std::size_t                                           emitted = 0;

    [[nodiscard]] gr::work::Status processBulk(gr::OutputSpanLike auto& output) {
        const auto n = std::min(output.size(), values.size() - emitted);
        std::copy_n(values.begin() + static_cast<std::ptrdiff_t>(emitted), n, output.begin());
        for (const auto& [index, map] : tags) {
            if (index >= emitted && index < emitted + n) {
                output.publishTag(map, index - emitted);
            }
        }
        emitted += n;
        if (repeat && emitted == values.size()) {
            emitted = 0;
        }
        output.publish(n);
        return gr::work::Status::OK;
    }
};

// keeps what it receives; count() may be read while the graph runs, the rest after it
template<typename T>
struct RecordingSink : gr::Block<RecordingSink<T>> {
    gr::PortIn<T> in;

    GR_MAKE_REFLECTABLE(RecordingSink, in);

    std::vector<T>                                        received;
    std::vector<std::pair<std::size_t, gr::property_map>> tags;
    std::atomic<std::size_t>                              n_received{0};

    [[nodiscard]] std::size_t count() const noexcept { return n_received.load(std::memory_order_acquire); }

    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& input) {
        for (const auto& [index, map] : input.tags()) {
            if (index >= 0) {
                tags.emplace_back(received.size() + static_cast<std::size_t>(index), map.get());
            }
        }
        received.insert(received.end(), input.begin(), input.end());
        n_received.store(received.size(), std::memory_order_release);
        return gr::work::Status::OK;
    }
};

static gr::property_map wire_tag(std::string_view key, gr::pmt::Value value, gr::pmt::Value srcid = gr::pmt::Value{}) { return make_props({{"key", gr::pmt::Value(std::string(key))}, {"value", std::move(value)}, {"srcid", std::move(srcid)}}); }

// stops a running block whose timeout is twice kHungRun; true when the stop takes less than kHungRun
template<typename Block>
bool stop_is_prompt() {
    gr::Graph fg;
    auto&     block = fg.emplaceBlock<Block>(make_props({
        {"endpoint", gr::pmt::Value(kAnyPort)},
        {"timeout", gr::pmt::Value(2 * kHungRunMs)},
        {"bind", gr::pmt::Value(true)},
        {"linger", gr::pmt::Value(0)},
    }));
    bool      connected;
    if constexpr (requires { block.out; }) {
        connected = fg.connect<"out", "in">(block, fg.emplaceBlock<RecordingSink<float>>()).has_value();
    } else {
        auto& source  = fg.emplaceBlock<HoldingSource<float>>();
        source.values = {1.f};
        source.repeat = true;
        connected     = fg.connect<"out", "in">(source, block).has_value();
    }
    gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
    if (!connected || !sched.exchange(std::move(fg)).has_value()) {
        return false;
    }
    const auto started = std::chrono::steady_clock::now();
    const bool stopped = run_until_then_stop(sched, [&] {
        if (bound_endpoint(block).empty()) {
            return false;
        }
        // last_endpoint() shows only that the block is bound; the pause gives it time to reach the wait
        std::this_thread::sleep_for(50ms);
        return true;
    });
    return stopped && std::chrono::steady_clock::now() - started < kHungRun;
}

template<typename Source>
void receives_tagged_vectors() {
    using T = std::vector<std::complex<float>>;
    gr::Graph fg;
    auto&     source = fg.emplaceBlock<Source>(make_props({
        {"endpoint", gr::pmt::Value(kAnyPort)},
        {"timeout", gr::pmt::Value(kHungRunMs)},
        {"bind", gr::pmt::Value(true)},
        {"pass_tags", gr::pmt::Value(true)},
    }));
    auto&     sink   = fg.emplaceBlock<RecordingSink<T>>();
    expect(fg.connect<"out", "in">(source, sink).has_value());

    const std::vector<T> vectors{{{1.f, 2.f}, {3.f, 4.f}, {5.f, 6.f}}, {{7.f, 8.f}}};
    std::vector<Bytes>   messages;
    for (std::size_t i = 0; i < vectors.size(); ++i) {
        messages.push_back(tagged_message({{0, gr::pmt::Value("index"), gr::pmt::Value(static_cast<std::int32_t>(i)), gr::pmt::Value{}}}, to_bytes(vectors[i])));
    }
    std::thread peer;
    if constexpr (std::same_as<Source, gr::blocks::zeromq::ZmqPullSource<T>>) {
        peer = spawn_push_sender(TestEndpoint::bound_by(source), messages);
    } else if constexpr (std::same_as<Source, gr::blocks::zeromq::ZmqSubSource<T>>) {
        peer = spawn_pub_sender(TestEndpoint::bound_by(source), {{"", messages[0]}, {"", messages[1]}});
    } else {
        peer = spawn_rep_responder(TestEndpoint::bound_by(source), messages);
    }

    gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
    expect(sched.exchange(std::move(fg)).has_value());
    expect(run_until_then_stop(sched, [&] { return sink.count() >= vectors.size(); }));
    peer.join();
    expect(sink.received == vectors);
    expect(eq(sink.tags.size(), vectors.size()));
    for (std::size_t i = 0; i < sink.tags.size(); ++i) {
        expect(eq(sink.tags[i].first, i));
        expect(eq(sink.tags[i].second.at("value").value_or<std::int32_t>(-1), static_cast<std::int32_t>(i)));
    }
}

std::vector<gr::pmt::Value> make_pmt_fixtures() {
    gr::pmt::Value::Map metadata{std::pmr::get_default_resource()};
    metadata.emplace("scheme", gr::pmt::Value("gr4"));
    metadata.emplace("version", gr::pmt::Value(int32_t{4}));

    gr::pmt::Value::Map nested{std::pmr::get_default_resource()};
    nested.emplace("title", gr::pmt::Value("telemetry"));
    nested.emplace("samples", gr::pmt::Value(gr::Tensor<float>(gr::data_from, std::vector<float>{1.f, 2.f, 3.f, 4.f})));
    nested.emplace("meta", gr::pmt::Value(std::move(metadata)));

    std::vector<gr::pmt::Value> items;
    items.emplace_back(false);
    items.emplace_back(true);
    items.emplace_back(int8_t{-7});
    items.emplace_back(int16_t{-1234});
    items.emplace_back(int32_t{123456});
    items.emplace_back(int64_t{249387429783478});
    items.emplace_back(uint8_t{201});
    items.emplace_back(uint16_t{54321});
    items.emplace_back(uint32_t{3456789012U});
    items.emplace_back(uint64_t{9876543210123456789ULL});
    items.emplace_back(float{3.25f});
    items.emplace_back(double{456.789});
    items.emplace_back(std::complex<float>{1.25f, -2.5f});
    items.emplace_back(std::complex<double>{123.456, -789.321});
    items.emplace_back(std::string{"example"});
    items.emplace_back(gr::Tensor<uint8_t>(gr::data_from, std::vector<uint8_t>{1, 2, 3, 4}));
    items.emplace_back(gr::Tensor<int8_t>(gr::data_from, std::vector<int8_t>{-1, -2, -3, -4}));
    items.emplace_back(gr::Tensor<uint16_t>(gr::data_from, std::vector<uint16_t>{1000, 2000, 3000}));
    items.emplace_back(gr::Tensor<int16_t>(gr::data_from, std::vector<int16_t>{-1000, -2000, 3000}));
    items.emplace_back(gr::Tensor<uint32_t>(gr::data_from, std::vector<uint32_t>{10, 20, 30}));
    items.emplace_back(gr::Tensor<int32_t>(gr::data_from, std::vector<int32_t>{-10, 20, -30}));
    items.emplace_back(gr::Tensor<uint64_t>(gr::data_from, std::vector<uint64_t>{10000000000ULL, 20000000000ULL}));
    items.emplace_back(gr::Tensor<int64_t>(gr::data_from, std::vector<int64_t>{-10000000000LL, 20000000000LL}));
    items.emplace_back(gr::Tensor<float>(gr::data_from, std::vector<float>{3.5f, 4.5f, 5.5f}));
    items.emplace_back(gr::Tensor<double>(gr::data_from, std::vector<double>{6.5, 7.5, 8.5}));
    items.emplace_back(gr::Tensor<std::complex<float>>(gr::data_from, std::vector<std::complex<float>>{
                                                                          {1.5f, -2.5f},
                                                                          {3.5f, -4.5f},
                                                                      }));
    items.emplace_back(gr::Tensor<std::complex<double>>(gr::data_from, std::vector<std::complex<double>>{
                                                                           {1.25, -2.75},
                                                                           {3.125, -4.875},
                                                                       }));
    items.emplace_back(std::move(nested));
    items.emplace_back(gr::Tensor<gr::pmt::Value>(gr::data_from, std::vector<gr::pmt::Value>{gr::pmt::Value(int32_t{123}), gr::pmt::Value(456.789)}));
    items.emplace_back(gr::Tensor<gr::pmt::Value>(gr::data_from, std::vector<gr::pmt::Value>{
                                                                     gr::pmt::Value(int32_t{1}),
                                                                     gr::pmt::Value(gr::Tensor<gr::pmt::Value>(gr::data_from,
                                                                         std::vector<gr::pmt::Value>{
                                                                             gr::pmt::Value(int32_t{2}),
                                                                             gr::pmt::Value(gr::Tensor<gr::pmt::Value>(gr::data_from, std::vector<gr::pmt::Value>{gr::pmt::Value(int32_t{3}), gr::pmt::Value{}})),
                                                                         })),
                                                                 }));
    items.emplace_back(gr::Tensor<gr::pmt::Value>(gr::data_from, std::vector<gr::pmt::Value>{gr::pmt::Value(int32_t{7}), gr::pmt::Value("nested"), gr::pmt::Value(gr::Tensor<float>(gr::data_from, std::vector<float>{9.f, 10.f}))}));
    return items;
}

// depth PAIR tags followed by depth + 1 NULL tags: a pair nested depth levels deep through the car
std::vector<std::uint8_t> legacy_pair_chain(std::size_t depth) {
    std::vector<std::uint8_t> bytes(depth, 0x07U);
    bytes.insert(bytes.end(), depth + 1UZ, 0x06U);
    return bytes;
}

template<typename T>
T retry_value(int n) {
    if constexpr (std::same_as<T, gr::pmt::Value>) {
        return gr::pmt::Value{static_cast<std::uint8_t>(n)};
    } else {
        return {static_cast<float>(n), static_cast<float>(n + 10)};
    }
}

template<template<typename> typename Sink, typename T>
void message_tags_retry() {
    constexpr std::size_t tagged_item = 4; // past the items the socket takes at once
    Sink<T>               sink;
    expect(sink.set({{"endpoint", std::string("inproc://retry")}, {"timeout", 0}, {"linger", 0}, {"hwm", 2}, {"pass_tags", true}}).has_value());
    constexpr bool pub = std::same_as<Sink<T>, gr::blocks::zeromq::ZmqPubSink<T>>;
    if constexpr (pub) {
        expect(sink.set({{"drop_on_hwm", false}}).has_value());
    }
    sink.start();
    auto peer = zdetail::ZmqTransportTestAccess::peer(sink._transport, pub ? zmq::socket_type::sub : zmq::socket_type::pull);
    peer.set(zmq::sockopt::linger, 0);
    peer.set(zmq::sockopt::rcvhwm, 1);
    if constexpr (pub) {
        peer.set(zmq::sockopt::subscribe, "");
    }
    peer.connect(sink.last_endpoint());
    // Pump the inproc attach/subscription commands before starting the batch.
    expect(sink._transport.wait_writable(kHungRunMs));
    if constexpr (pub) {
        expect(sink._transport.socket().get(zmq::sockopt::socket_type) == zmq::socket_type::pub);
        // A received probe proves the subscriber is established. Drain it fully.
        const auto deadline = std::chrono::steady_clock::now() + kHungRun;
        bool       ready    = false;
        while (!ready && std::chrono::steady_clock::now() < deadline) {
            auto guard  = sink._transport.acquire_operation_guard();
            std::ignore = sink._transport.socket().send(zmq::message_t{}, zmq::send_flags::dontwait);
            zmq::message_t probe;
            ready = peer.recv(probe, zmq::recv_flags::dontwait).has_value();
        }
        expect(ready >> fatal);
        zmq::message_t extra;
        while (peer.recv(extra, zmq::recv_flags::dontwait)) {
        }
    }
    gr::PortOut<T> writer;
    expect(writer.connect(sink.in).has_value());
    {
        auto input = writer.template reserve<gr::SpanReleasePolicy::ProcessNone>(6);
        for (int i = 0; i < 6; ++i) {
            input[static_cast<std::size_t>(i)] = retry_value<T>(i + 1);
        }
        input.publishTag(gr::property_map{{"key", "only"}, {"value", 42}}, tagged_item);
        input.publish(6);
    }
    std::size_t received = 0, tag_count = 0;
    bool        partial  = false;
    const auto  deadline = std::chrono::steady_clock::now() + kHungRun;
    while (received < 6 && std::chrono::steady_clock::now() < deadline) {
        const auto before = sink.in.streamReader().available();
        if (before) {
            {
                auto input = sink.in.template get<gr::SpanReleasePolicy::ProcessNone>(before);
                expect(sink.processBulk(input) == gr::work::Status::OK);
                // Match scheduler tag consumption to the accepted input prefix.
                input.consumeTags(input.nRequestedSamplesToConsume());
            }
            const auto after = sink.in.streamReader().available();
            if (received == 0) {
                expect(after > 0 && after < before);
                // No draining: the exact refused item must stay in the GR4 buffer.
                {
                    auto input = sink.in.template get<gr::SpanReleasePolicy::ProcessNone>(after);
                    expect(sink.processBulk(input) == gr::work::Status::OK);
                }
                expect(eq(sink.in.streamReader().available(), after));
                partial = true;
            }
        }
        zmq::message_t msg;
        while (peer.recv(msg, zmq::recv_flags::dontwait)) {
            std::uint64_t                            offset = 0;
            std::vector<zdetail::ZmqTagHeaderRecord> tags;
            const auto                               consumed_bytes = zdetail::parse_tag_header(static_cast<const std::uint8_t*>(msg.data()), msg.size(), offset, tags).value();
            // Decode payload independently of the receiving blocks.
            if constexpr (std::same_as<T, gr::pmt::Value>) {
                expect(zdetail::deserialize_pmt(static_cast<const std::uint8_t*>(msg.data()) + consumed_bytes, msg.size() - consumed_bytes, gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1) == retry_value<T>(static_cast<int>(received + 1)));
            } else {
                T v((msg.size() - consumed_bytes) / sizeof(float));
                std::memcpy(v.data(), static_cast<const std::uint8_t*>(msg.data()) + consumed_bytes, v.size() * sizeof(float));
                expect(v == retry_value<T>(static_cast<int>(received + 1)));
            }
            for (const auto& tag : tags) {
                expect(eq(received, tagged_item));
                expect(eq(tag.offset, std::uint64_t{0}));
                expect(tag.value == gr::pmt::Value{42});
                ++tag_count;
            }
            ++received;
        }
    }
    expect(partial);
    expect(eq(received, 6UZ));
    expect(eq(tag_count, 1UZ));
    expect(eq(sink.in.streamReader().available(), 0UZ));
    expect(sink.send_statistics().refused_messages > 0);
    sink.stop();
}

// Returns the key of the one refusal of a set(), or an empty string when the set is taken.
template<typename Block>
std::string set_refusal(const gr::property_map& changes) {
    Block block;
    expect(block.set({{"endpoint", std::string("inproc://set-refusal")}, {"bind", true}, {"linger", 0}}).has_value());
    const auto  taken = block.set(changes, gr::settings::noWait);
    std::string refusal;
    if (!taken.has_value() && taken.error().size() == 1UZ) {
        refusal = std::string(taken.error().front().key);
    }
    return refusal;
}
} // namespace zmq_blocks_test
using namespace zmq_blocks_test;

const suite ZmqBlocksTests = [] {
    "Pull, Sub and Req sources receive vectors with their tags"_test = [] {
        using T = std::vector<std::complex<float>>;
        receives_tagged_vectors<gr::blocks::zeromq::ZmqPullSource<T>>();
        receives_tagged_vectors<gr::blocks::zeromq::ZmqSubSource<T>>();
        receives_tagged_vectors<gr::blocks::zeromq::ZmqReqSource<T>>();
    };

    "Push sink sends scalar stream payload"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<HoldingSource<float>>();
        source.values    = {1.f, 2.f, 3.f};
        auto& push       = fg.emplaceBlock<gr::blocks::zeromq::ZmqPushSink<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
        }));
        expect(fg.connect<"out", "in">(source, push).has_value());

        auto receiver = spawn_pull_receiver(TestEndpoint::bound_by(push));

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(receiver); }));
        expect(receiver.get() == to_bytes(std::vector<float>{1.f, 2.f, 3.f})) << "without pass_tags the message is the samples alone";
        const auto stats = push.send_statistics();
        expect(eq(stats.messages, std::uint64_t{1}));
        expect(eq(stats.items, std::uint64_t{3}));
        expect(eq(stats.dropped_messages, std::uint64_t{0}));
    };

    "Pull source refuses malformed PMT and receives the next message"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<gr::blocks::zeromq::ZmqPullSource<gr::pmt::Value>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
            {"pmt_wire_format", gr::pmt::Value("gr3")},
        }));
        auto&     sink   = fg.emplaceBlock<RecordingSink<gr::pmt::Value>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        auto peer = spawn_push_sender(TestEndpoint::bound_by(source), {Bytes{0xFF}, legacy_pmt::serialize_to_legacy(gr::pmt::Value(std::int32_t{42})).value()});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 1; }));
        peer.join();
        expect(sink.received == std::vector<gr::pmt::Value>{gr::pmt::Value(std::int32_t{42})});
        const auto stats = source.receive_statistics();
        expect(eq(stats.messages, std::uint64_t{2}));
        expect(eq(stats.items, std::uint64_t{1}));
        expect(eq(stats.refused_messages, std::uint64_t{1}));
    };

    "Pub sink emits keyed multipart raw payload"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<HoldingSource<float>>();
        source.values    = {1.f};
        source.repeat    = true; // a publisher drops what it sends before the subscriber has joined
        auto& pub        = fg.emplaceBlock<gr::blocks::zeromq::ZmqPubSink<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
            {"key", gr::pmt::Value(std::string("telemetry."))},
        }));
        expect(fg.connect<"out", "in">(source, pub).has_value());

        auto receiver = spawn_sub_receiver(TestEndpoint::bound_by(pub), "telemetry.");

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(receiver); }));
        const auto frames = receiver.get();
        expect(eq(frames.size(), 2UZ));
        if (frames.size() == 2) {
            expect(eq(std::string(frames[0].begin(), frames[0].end()), std::string("telemetry.")));
            expect(frames[1] == to_bytes(std::vector<float>(frames[1].size() / sizeof(float), 1.f))) << "without pass_tags the message is the samples alone";
            expect(!frames[1].empty());
        }
        const auto stats = pub.send_statistics();
        expect(stats.messages >= std::uint64_t{1});
        expect(stats.items >= std::uint64_t{1});
    };

    "Sub source refuses an invalid raw payload and receives the next message"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<gr::blocks::zeromq::ZmqSubSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
            {"key", gr::pmt::Value(std::string("telemetry."))},
        }));
        auto&     sink   = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        auto peer = spawn_pub_sender(TestEndpoint::bound_by(source), {{"telemetry.", Bytes{1, 2, 3, 4, 5, 6}}, {"telemetry.", to_bytes(std::vector<float>{43.f})}});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 1; }));
        peer.join();
        expect(sink.received == std::vector<float>{43.f});
        const auto stats = source.receive_statistics();
        expect(eq(stats.messages, std::uint64_t{2}));
        expect(eq(stats.items, std::uint64_t{1}));
        expect(eq(stats.refused_messages, std::uint64_t{1}));
    };

    "Sub source refuses malformed PMT and receives the next message"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<gr::blocks::zeromq::ZmqSubSource<gr::pmt::Value>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
            {"key", gr::pmt::Value(std::string("pmt."))},
            {"pmt_wire_format", gr::pmt::Value("gr3")},
        }));
        auto&     sink   = fg.emplaceBlock<RecordingSink<gr::pmt::Value>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        auto peer = spawn_pub_sender(TestEndpoint::bound_by(source), {{"pmt.", Bytes{0xFF}}, {"pmt.", legacy_pmt::serialize_to_legacy(gr::pmt::Value(std::int32_t{44})).value()}});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 1; }));
        peer.join();
        expect(sink.received == std::vector<gr::pmt::Value>{gr::pmt::Value(std::int32_t{44})});
        const auto stats = source.receive_statistics();
        expect(eq(stats.messages, std::uint64_t{2}));
        expect(eq(stats.items, std::uint64_t{1}));
        expect(eq(stats.refused_messages, std::uint64_t{1}));
    };

    "Sub source subscribes to topic prefix"_test = [] {
        gr::Graph fg;
        auto&     sub  = fg.emplaceBlock<gr::blocks::zeromq::ZmqSubSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
            {"key", gr::pmt::Value(std::string("telemetry."))},
        }));
        auto&     sink = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(sub, sink).has_value());

        auto sender = spawn_pub_sender(TestEndpoint::bound_by(sub), {{"wrong.", to_bytes(std::vector<float>{6.f})}, {"telemetry.stream", to_bytes(std::vector<float>{4.f, 5.f})}});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 2; }));
        sender.join();
        expect(sink.received == std::vector<float>{4.f, 5.f}) << "the topic outside the prefix, sent first, is not received";
    };

    "Req source refuses an invalid raw reply and requests the next one"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<gr::blocks::zeromq::ZmqReqSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(kHungRunMs)},
            {"bind", gr::pmt::Value(true)},
        }));
        auto&     sink   = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        auto peer = spawn_rep_responder(TestEndpoint::bound_by(source), {Bytes{1, 2, 3, 4, 5, 6}, to_bytes(std::vector<float>{45.f})});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 1; }));
        peer.join();
        expect(sink.received == std::vector<float>{45.f});
        const auto stats = source.receive_statistics();
        expect(eq(stats.messages, std::uint64_t{2}));
        expect(eq(stats.items, std::uint64_t{1}));
        expect(eq(stats.refused_messages, std::uint64_t{1}));
    };

    "PMT wire format defaults to GR4 YAML v1"_test = [] {
        PmtBlock block;
        expect(block.settings.pmt_wire_format == gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1);
        expect(eq(gr::meta::enumName(gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1).value(), std::string_view{"gr4_yaml_v1"}));
        expect(eq(gr::meta::enumName(gr::blocks::zeromq::PmtWireFormat::gr3).value(), std::string_view{"gr3"}));

        const auto fixtures = make_pmt_fixtures();
        for (std::size_t index = 0; index < fixtures.size(); ++index) {
            const auto& value         = fixtures[index];
            const auto  yaml_v1_bytes = zdetail::serialize_pmt(value, gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1).value();
            const auto  decoded       = zdetail::deserialize_pmt(yaml_v1_bytes.data(), yaml_v1_bytes.size(), gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1).value();
            expect(decoded.value_type() == value.value_type()) << "fixture " << index;
            expect(decoded.container_type() == value.container_type()) << "fixture " << index;
            if (index < 15UZ) {
                expect(decoded == value) << "scalar fixture " << index;
            } else if (value.container_type() != gr::pmt::Value::ContainerType::Map) {
                expect(zdetail::serialize_pmt(decoded, gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1).value() == yaml_v1_bytes) << "container fixture " << index;
            }
        }

        const auto& value     = fixtures.front();
        const auto  gr3_bytes = zdetail::serialize_pmt(value, gr::blocks::zeromq::PmtWireFormat::gr3).value();
        expect(zdetail::deserialize_pmt(gr3_bytes.data(), gr3_bytes.size(), gr::blocks::zeromq::PmtWireFormat::gr3).value() == value);

        const auto                               gr4_header = zdetail::serialize_tag_header(0, {{0, gr::pmt::Value("key"), value, gr::pmt::Value("src")}}).value();
        std::uint64_t                            offset     = 0;
        std::vector<zdetail::ZmqTagHeaderRecord> tags;
        expect(zdetail::parse_tag_header(gr4_header.data(), gr4_header.size(), offset, tags).has_value());
        expect(eq(tags.size(), static_cast<std::size_t>(1)));
        if (tags.size() == 1) {
            expect(eq(tags.front().key.value_or(std::string_view{}), std::string_view{"key"}));
            expect(tags.front().value == value);
            expect(eq(tags.front().srcid.value_or(std::string_view{}), std::string_view{"src"}));
        }

        const std::vector<std::uint8_t> truncated{0, 0, 0, 4, 'x'};
        const auto                      truncated_decoded = zdetail::deserialize_pmt(truncated.data(), truncated.size(), gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1);
        expect(!truncated_decoded.has_value());

        const auto wrong_format = zdetail::deserialize_pmt(gr3_bytes.data(), gr3_bytes.size(), gr::blocks::zeromq::PmtWireFormat::gr4_yaml_v1);
        expect(!wrong_format.has_value());
    };

    "ZMQ codecs reject truncated buffers"_test = [] {
        const auto tag_header = zdetail::serialize_tag_header(0, {}).value();
        for (std::size_t size = 0; size < tag_header.size(); ++size) {
            std::uint64_t                            offset = 0;
            std::vector<zdetail::ZmqTagHeaderRecord> tags;
            expect(!zdetail::parse_tag_header(tag_header.data(), size, offset, tags).has_value()) << "tag header of" << size << "bytes";
        }

        const auto pmt = legacy_pmt::serialize_to_legacy(gr::pmt::Value(std::uint32_t{0x12345678U})).value();
        for (std::size_t size = 0; size < pmt.size(); ++size) {
            expect(!legacy_pmt::deserialize_from_legacy(pmt.data(), size).has_value()) << "legacy PMT of" << size << "bytes";
        }

        const std::vector<std::uint8_t> huge_vector{0x0A, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x00};
        const auto                      huge = legacy_pmt::deserialize_from_legacy(huge_vector.data(), huge_vector.size());
        expect(!huge.has_value());

        auto trailing = legacy_pmt::serialize_to_legacy(gr::pmt::Value(true)).value();
        trailing.push_back(0);
        const auto trailing_decoded = legacy_pmt::deserialize_from_legacy(trailing.data(), trailing.size());
        expect(!trailing_decoded.has_value());

        const auto long_string = legacy_pmt::serialize_to_legacy(gr::pmt::Value(std::string(65536, 'x')));
        expect(!long_string.has_value());
    };

    "Legacy PMT pair chain decodes at the nesting bound and is refused past it"_test = [] {
        constexpr std::size_t bound   = legacy_pmt::kMaxNestingDepth;
        const auto            at      = legacy_pair_chain(bound);
        const auto            decoded = legacy_pmt::deserialize_from_legacy(at.data(), at.size()).value();
        expect(legacy_pmt::serialize_to_legacy(decoded).value() == at);

        const auto past = legacy_pair_chain(bound + 1UZ);
        expect(!legacy_pmt::deserialize_from_legacy(past.data(), past.size()).has_value()) << "a pair chain one past the bound decodes";
    };

    "Rep sink honors a smaller, a zero and a larger request count"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<HoldingSource<float>>();
        source.values    = {1.f, 2.f, 3.f, 4.f, 5.f};
        auto& rep        = fg.emplaceBlock<gr::blocks::zeromq::ZmqRepSink<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(100)},
            {"bind", gr::pmt::Value(true)},
        }));
        expect(fg.connect<"out", "in">(source, rep).has_value());

        auto client = spawn_req_client(TestEndpoint::bound_by(rep), {2U, 0U, 7U});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(client); }));
        const auto replies = client.get();
        expect(eq(replies.size(), 3UZ));
        if (replies.size() == 3) {
            expect(replies[0] == to_bytes(std::vector<float>{1.f, 2.f}));
            expect(replies[1].empty()) << "a request for 0 items consumes none";
            expect(replies[2] == to_bytes(std::vector<float>{3.f, 4.f, 5.f})) << "a request for 7 gets the 3 items left";
        }
        const auto stats = rep.send_statistics();
        expect(eq(stats.messages, std::uint64_t{3}));
        expect(eq(stats.items, std::uint64_t{5}));
        expect(eq(stats.refused_messages, std::uint64_t{0}));
    };

    "Rep sink replies with one vector to a request"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<HoldingSource<std::vector<float>>>();
        source.values    = {{1.f, 2.f, 3.f}, {4.f}};
        auto& rep        = fg.emplaceBlock<gr::blocks::zeromq::ZmqRepSink<std::vector<float>>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(100)},
            {"bind", gr::pmt::Value(true)},
        }));
        expect(fg.connect<"out", "in">(source, rep).has_value());

        auto client = spawn_req_client(TestEndpoint::bound_by(rep), {1U, 1U});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(client); }));
        const auto replies = client.get();
        expect(replies == std::vector<Bytes>{to_bytes(std::vector<float>{1.f, 2.f, 3.f}), to_bytes(std::vector<float>{4.f})});
    };

    "Rep sink emits legacy PMT bytes for supported fixtures"_test = [] {
        gr::Graph  fg;
        auto&      source   = fg.emplaceBlock<HoldingSource<gr::pmt::Value>>();
        const auto fixtures = make_pmt_fixtures();
        source.values       = fixtures;
        auto& rep           = fg.emplaceBlock<gr::blocks::zeromq::ZmqRepSink<gr::pmt::Value>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(100)},
            {"bind", gr::pmt::Value(true)},
            {"pmt_wire_format", gr::pmt::Value("gr3")},
        }));
        expect(fg.connect<"out", "in">(source, rep).has_value());

        auto client = spawn_req_client(TestEndpoint::bound_by(rep), std::vector<std::uint32_t>(fixtures.size(), 1U));

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(client); }));
        const auto replies = client.get();
        expect(eq(replies.size(), fixtures.size()));
        if (replies.size() == fixtures.size()) {
            for (std::size_t i = 0; i < fixtures.size(); ++i) {
                expect(replies[i] == legacy_pmt::serialize_to_legacy(fixtures[i]).value());
            }
        }
    };

    "Req source receives legacy PMT payloads"_test = [] {
        gr::Graph          fg;
        std::vector<Bytes> payloads;
        for (const auto& fixture : make_pmt_fixtures()) {
            payloads.push_back(legacy_pmt::serialize_to_legacy(fixture).value());
        }

        auto& source = fg.emplaceBlock<gr::blocks::zeromq::ZmqReqSource<gr::pmt::Value>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(kHungRunMs)},
            {"bind", gr::pmt::Value(true)},
            {"pmt_wire_format", gr::pmt::Value("gr3")},
        }));
        auto& sink   = fg.emplaceBlock<RecordingSink<gr::pmt::Value>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        auto responder = spawn_rep_responder(TestEndpoint::bound_by(source), payloads);

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= payloads.size(); }));
        responder.join();
        expect(eq(sink.received.size(), payloads.size()));
        if (sink.received.size() == payloads.size()) {
            for (std::size_t i = 0; i < payloads.size(); ++i) {
                expect(legacy_pmt::serialize_to_legacy(sink.received[i]).value() == payloads[i]);
            }
        }
    };

    "Push sink preserves multiple tags at one offset"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<HoldingSource<float>>();
        source.values    = {1.f};
        source.tags      = {
            {0UZ, wire_tag("alpha", gr::pmt::Value(std::int32_t{11}), gr::pmt::Value("src-a"))}, {0UZ, wire_tag("beta", gr::pmt::Value(std::int32_t{22}), gr::pmt::Value("src-b"))}, {0UZ, make_props({{"native", gr::pmt::Value(std::int32_t{42})}})}, // neither key nor value, so no record
            {0UZ, make_props({{"key", gr::pmt::Value("gamma")}})},                                                                                                                                                                                      // no value, so no record
        };
        auto& push = fg.emplaceBlock<gr::blocks::zeromq::ZmqPushSink<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
            {"pass_tags", gr::pmt::Value(true)},
        }));
        expect(fg.connect<"out", "in">(source, push).has_value());

        auto receiver = spawn_pull_receiver(TestEndpoint::bound_by(push));

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(receiver); }));
        const auto message = receiver.get();
        expect(!message.empty());
        if (!message.empty()) {
            std::uint64_t                            header_offset = 0;
            std::vector<zdetail::ZmqTagHeaderRecord> tags;
            const auto                               consumed = zdetail::parse_tag_header(message.data(), message.size(), header_offset, tags).value();
            expect(eq(header_offset, 0ULL));
            expect(eq(tags.size(), 2UZ));
            if (tags.size() == 2) {
                expect(eq(tags[0].offset, 0ULL));
                expect(eq(tags[0].key.value_or(std::string{}), std::string{"alpha"}));
                expect(eq(tags[0].value.value_or<std::int32_t>(0), 11));
                expect(eq(tags[0].srcid.value_or(std::string{}), std::string{"src-a"}));
                expect(eq(tags[1].offset, 0ULL));
                expect(eq(tags[1].key.value_or(std::string{}), std::string{"beta"}));
                expect(eq(tags[1].value.value_or<std::int32_t>(0), 22));
                expect(eq(tags[1].srcid.value_or(std::string{}), std::string{"src-b"}));
            }
            expect(Bytes(message.begin() + static_cast<std::ptrdiff_t>(consumed), message.end()) == to_bytes(std::vector<float>{1.f}));
        }
    };

    "Pull source receives tag headers"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<gr::blocks::zeromq::ZmqPullSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(100)},
            {"bind", gr::pmt::Value(true)},
            {"pass_tags", gr::pmt::Value(true)},
        }));
        auto&     sink   = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        const auto message = tagged_message(
            {
                {0, gr::pmt::Value("alpha"), gr::pmt::Value(std::int32_t{11}), gr::pmt::Value("src-a")},
                {0, gr::pmt::Value("gamma"), gr::pmt::Value(std::int32_t{33}), gr::pmt::Value("src-c")},
                {2, gr::pmt::Value("beta"), gr::pmt::Value(std::int32_t{22}), gr::pmt::Value("src-b")},
            },
            to_bytes(std::vector<float>{1.f, 2.f, 3.f, 4.f}));
        auto peer = spawn_push_sender(TestEndpoint::bound_by(source), {message});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 4; }));
        peer.join();
        expect(sink.received == std::vector<float>{1.f, 2.f, 3.f, 4.f});
        expect(eq(sink.tags.size(), 3UZ));
        if (sink.tags.size() == 3) {
            expect(eq(sink.tags[0].first, 0UZ));
            expect(eq(sink.tags[0].second.at("key").value_or(std::string{}), std::string{"alpha"}));
            expect(eq(sink.tags[0].second.at("value").value_or<std::int32_t>(0), 11));
            expect(eq(sink.tags[1].first, 0UZ));
            expect(eq(sink.tags[1].second.at("key").value_or(std::string{}), std::string{"gamma"}));
            expect(eq(sink.tags[1].second.at("value").value_or<std::int32_t>(0), 33));
            expect(eq(sink.tags[2].first, 2UZ));
            expect(eq(sink.tags[2].second.at("key").value_or(std::string{}), std::string{"beta"}));
            expect(eq(sink.tags[2].second.at("value").value_or<std::int32_t>(0), 22));
        }
    };

    "Pub sink emits tag headers"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<HoldingSource<float>>();
        source.values    = {1.f};
        source.tags      = {{0UZ, wire_tag("alpha", gr::pmt::Value(std::int32_t{11}), gr::pmt::Value("src-a"))}};
        source.repeat    = true; // a publisher drops what it sends before the subscriber has joined
        auto& pub        = fg.emplaceBlock<gr::blocks::zeromq::ZmqPubSink<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(25)},
            {"bind", gr::pmt::Value(true)},
            {"pass_tags", gr::pmt::Value(true)},
            {"key", gr::pmt::Value(std::string("tag."))},
        }));
        expect(fg.connect<"out", "in">(source, pub).has_value());

        auto receiver = spawn_sub_receiver(TestEndpoint::bound_by(pub), "tag.");

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(receiver); }));
        const auto frames = receiver.get();
        expect(eq(frames.size(), 2UZ));
        if (frames.size() == 2) {
            expect(eq(std::string(frames[0].begin(), frames[0].end()), std::string("tag.")));
            std::uint64_t                            header_offset = 0;
            std::vector<zdetail::ZmqTagHeaderRecord> tags;
            const auto                               consumed = zdetail::parse_tag_header(frames[1].data(), frames[1].size(), header_offset, tags).value();
            expect(eq(header_offset, 0ULL));
            expect(eq(tags.size(), 1UZ));
            if (tags.size() == 1) {
                expect(eq(tags[0].offset, 0ULL));
                expect(eq(tags[0].key.value_or(std::string{}), std::string{"alpha"}));
                expect(eq(tags[0].value.value_or<std::int32_t>(0), 11));
            }
            expect(eq(frames[1].size() - consumed, sizeof(float)));
        }
    };

    "Sub source receives tag headers"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<gr::blocks::zeromq::ZmqSubSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(100)},
            {"bind", gr::pmt::Value(true)},
            {"pass_tags", gr::pmt::Value(true)},
            {"key", gr::pmt::Value(std::string("tag."))},
        }));
        auto&     sink   = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        const auto message = tagged_message(
            {
                {0, gr::pmt::Value("alpha"), gr::pmt::Value(std::int32_t{11}), gr::pmt::Value("src-a")},
                {3, gr::pmt::Value("beta"), gr::pmt::Value(std::int32_t{22}), gr::pmt::Value("src-b")},
            },
            to_bytes(std::vector<float>{1.f, 2.f, 3.f, 4.f}));
        auto peer = spawn_pub_sender(TestEndpoint::bound_by(source), {{"tag.", message}});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 4; }));
        peer.join();
        expect(sink.received == std::vector<float>{1.f, 2.f, 3.f, 4.f});
        expect(eq(sink.tags.size(), 2UZ));
        if (sink.tags.size() == 2) {
            expect(eq(sink.tags[0].first, 0UZ));
            expect(eq(sink.tags[0].second.at("key").value_or(std::string{}), std::string{"alpha"}));
            expect(eq(sink.tags[0].second.at("value").value_or<std::int32_t>(0), 11));
            expect(eq(sink.tags[1].first, 3UZ));
            expect(eq(sink.tags[1].second.at("key").value_or(std::string{}), std::string{"beta"}));
            expect(eq(sink.tags[1].second.at("value").value_or<std::int32_t>(0), 22));
        }
    };

    "Rep sink emits tag headers"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<HoldingSource<float>>();
        source.values    = {1.f, 2.f, 3.f, 4.f};
        source.tags      = {{0UZ, wire_tag("alpha", gr::pmt::Value(std::int32_t{11}), gr::pmt::Value("src-a"))}};
        auto& rep        = fg.emplaceBlock<gr::blocks::zeromq::ZmqRepSink<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(100)},
            {"bind", gr::pmt::Value(true)},
            {"pass_tags", gr::pmt::Value(true)},
        }));
        expect(fg.connect<"out", "in">(source, rep).has_value());

        auto client = spawn_req_client(TestEndpoint::bound_by(rep), {4U});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return is_ready(client); }));
        const auto replies = client.get();
        expect(eq(replies.size(), 1UZ));
        if (replies.size() == 1) {
            std::uint64_t                            header_offset = 0;
            std::vector<zdetail::ZmqTagHeaderRecord> tags;
            const auto                               consumed = zdetail::parse_tag_header(replies[0].data(), replies[0].size(), header_offset, tags).value();
            expect(eq(header_offset, 0ULL));
            expect(eq(tags.size(), 1UZ));
            if (tags.size() == 1) {
                expect(eq(tags[0].offset, 0ULL));
                expect(eq(tags[0].key.value_or(std::string{}), std::string{"alpha"}));
                expect(eq(tags[0].value.value_or<std::int32_t>(0), 11));
            }
            expect(eq(replies[0].size() - consumed, 4UZ * sizeof(float)));
        }
    };

    "Req source receives tag headers"_test = [] {
        gr::Graph fg;
        auto&     source = fg.emplaceBlock<gr::blocks::zeromq::ZmqReqSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(kHungRunMs)},
            {"bind", gr::pmt::Value(true)},
            {"pass_tags", gr::pmt::Value(true)},
        }));
        auto&     sink   = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(source, sink).has_value());

        const auto message = tagged_message(
            {
                {0, gr::pmt::Value("alpha"), gr::pmt::Value(std::int32_t{11}), gr::pmt::Value("src-a")},
                {2, gr::pmt::Value("beta"), gr::pmt::Value(std::int32_t{22}), gr::pmt::Value("src-b")},
            },
            to_bytes(std::vector<float>{1.f, 2.f, 3.f, 4.f}));
        auto peer = spawn_rep_responder(TestEndpoint::bound_by(source), {message});

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 4; }));
        peer.join();
        expect(sink.received == std::vector<float>{1.f, 2.f, 3.f, 4.f});
        expect(eq(sink.tags.size(), 2UZ));
        if (sink.tags.size() == 2) {
            expect(eq(sink.tags[0].first, 0UZ));
            expect(eq(sink.tags[0].second.at("key").value_or(std::string{}), std::string{"alpha"}));
            expect(eq(sink.tags[0].second.at("value").value_or<std::int32_t>(0), 11));
            expect(eq(sink.tags[1].first, 2UZ));
            expect(eq(sink.tags[1].second.at("key").value_or(std::string{}), std::string{"beta"}));
            expect(eq(sink.tags[1].second.at("value").value_or<std::int32_t>(0), 22));
        }
    };

    "Runtime REP applies upstream backpressure without a requester"_test = [] {
        constexpr std::size_t buffer_size = 4096;
        gr::Graph             fg;
        auto&                 source = fg.emplaceBlock<AtomicCountingSource<float>>();
        auto&                 rep    = fg.emplaceBlock<gr::blocks::zeromq::ZmqRepSink<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(1)},
            {"bind", gr::pmt::Value(true)},
        }));
        expect(fg.connect<"out", "in">(source, rep, {.minBufferSize = buffer_size}).has_value());

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        auto runner = std::async(std::launch::async, [&] { return sched.runAndWait(); });
        expect(wait_until([&] { return std::atomic_ref(source.status.count).load(std::memory_order_acquire) >= buffer_size; }));
        // the first requester comes once the buffer is full, and finds the stream from its first sample
        const auto replies = spawn_req_client(TestEndpoint::bound_by(rep), {2U}).get();
        std::ignore        = sched.changeStateTo(gr::lifecycle::State::REQUESTED_STOP);
        expect(runner.get().has_value());
        expect(replies == std::vector<Bytes>{to_bytes(std::vector<float>{1.f, 2.f})});
        expect(source.status.count <= source.out.bufferSize() + 2UZ) << "the source waits for room in the buffer";
    };

    "Runtime REQ resets after peer loss and reaches replacement REP"_test = [] {
        gr::Graph fg;
        auto&     req  = fg.emplaceBlock<gr::blocks::zeromq::ZmqReqSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(100)},
            {"bind", gr::pmt::Value(true)},
        }));
        auto&     sink = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(req, sink).has_value());

        std::atomic<bool> done{false};
        auto              peers = std::async(std::launch::async, [&, endpoint = TestEndpoint::bound_by(req)] {
            const auto     resolved_endpoint = endpoint.resolve();
            zmq::context_t ctx{1};
            zmq::message_t request;
            {
                zmq::socket_t lost{ctx, zmq::socket_type::rep};
                lost.connect(resolved_endpoint);
                if (!wait_readable(lost) || !lost.recv(request)) {
                    return;
                }
            }
            zmq::socket_t replacement{ctx, zmq::socket_type::rep};
            replacement.set(zmq::sockopt::linger, 0);
            replacement.set(zmq::sockopt::rcvtimeo, 100);
            replacement.connect(resolved_endpoint);
            const float value = 17.f;
            // answers every request: the block drops one that has waited too long and sends another
            while (!done.load(std::memory_order_acquire)) {
                if (replacement.recv(request)) {
                    std::ignore = replacement.send(zmq::buffer(&value, sizeof(value)), zmq::send_flags::none);
                }
            }
        });

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        expect(run_until_then_stop(sched, [&] { return sink.count() >= 1; }));
        done.store(true, std::memory_order_release);
        peers.get();
        expect(!sink.received.empty());
        expect(sink.received == std::vector<float>(sink.received.size(), 17.f));
    };

    "Runtime lifecycle cancellation interrupts all six block families"_test = [] {
        expect(stop_is_prompt<gr::blocks::zeromq::ZmqPullSource<float>>());
        expect(stop_is_prompt<gr::blocks::zeromq::ZmqReqSource<float>>());
        expect(stop_is_prompt<gr::blocks::zeromq::ZmqSubSource<float>>());
        expect(stop_is_prompt<gr::blocks::zeromq::ZmqPushSink<float>>());
        expect(stop_is_prompt<gr::blocks::zeromq::ZmqRepSink<float>>());
        expect(stop_is_prompt<gr::blocks::zeromq::ZmqPubSink<float>>());
    };

    "Runtime continuous zero replies yield and stop promptly"_test = [] {
        gr::Graph fg;
        auto&     req  = fg.emplaceBlock<gr::blocks::zeromq::ZmqReqSource<float>>(make_props({
            {"endpoint", gr::pmt::Value(kAnyPort)},
            {"timeout", gr::pmt::Value(2 * kHungRunMs)},
            {"bind", gr::pmt::Value(true)},
            {"linger", gr::pmt::Value(0)},
        }));
        auto&     sink = fg.emplaceBlock<RecordingSink<float>>();
        expect(fg.connect<"out", "in">(req, sink).has_value());

        std::atomic<bool>        done{false};
        std::atomic<std::size_t> transactions{0};
        std::thread              peer([&, endpoint = TestEndpoint::bound_by(req)] {
            zmq::context_t ctx{1};
            zmq::socket_t  rep{ctx, zmq::socket_type::rep};
            rep.set(zmq::sockopt::linger, 0);
            rep.set(zmq::sockopt::rcvtimeo, 100);
            rep.connect(endpoint.resolve());
            while (!done.load(std::memory_order_acquire)) {
                zmq::message_t request;
                if (rep.recv(request) && rep.send(zmq::message_t{}, zmq::send_flags::none)) {
                    ++transactions;
                }
            }
                     });

        gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> sched;
        expect(sched.exchange(std::move(fg)).has_value());
        const auto started = std::chrono::steady_clock::now();
        expect(run_until_then_stop(sched, [&] { return transactions.load(std::memory_order_acquire) >= 4; }));
        expect(std::chrono::steady_clock::now() - started < kHungRun);
        done.store(true, std::memory_order_release);
        peer.join();
        expect(sink.received.empty());
    };

    "Runtime same instance restart creates fresh sockets for all families"_test = [] {
        auto restart = []<typename Block>(Block& block) {
            expect(block.set({{"endpoint", std::string(kAnyPort)}, {"bind", true}, {"linger", 0}}).has_value());
            block.start();
            const auto first_endpoint = block.last_endpoint();
            expect(!first_endpoint.ends_with(":0"));
            block.stop();
            expect(endpoint_can_be_bound(first_endpoint));
            block.start();
            const auto second_endpoint = block.last_endpoint();
            expect(!second_endpoint.ends_with(":0"));
            if constexpr (requires { block.settings.max_message_size; }) {
                expect(eq(block._transport.socket().get(zmq::sockopt::maxmsgsize), block.settings.max_message_size)) << "the socket has the limit";
            }
            block.stop();
        };
        gr::blocks::zeromq::ZmqPullSource<float> pull;
        gr::blocks::zeromq::ZmqPushSink<float>   push;
        gr::blocks::zeromq::ZmqReqSource<float>  req;
        gr::blocks::zeromq::ZmqRepSink<float>    rep;
        gr::blocks::zeromq::ZmqSubSource<float>  sub;
        gr::blocks::zeromq::ZmqPubSink<float>    pub;
        restart(pull);
        restart(push);
        restart(req);
        restart(rep);
        restart(sub);
        restart(pub);
    };

    "Push PMT per-message tags and retry"_test = [] { message_tags_retry<gr::blocks::zeromq::ZmqPushSink, gr::pmt::Value>(); };

    "Push vector per-message tags and retry"_test = [] { message_tags_retry<gr::blocks::zeromq::ZmqPushSink, std::vector<float>>(); };

    "Pub PMT per-message tags and retry"_test = [] { message_tags_retry<gr::blocks::zeromq::ZmqPubSink, gr::pmt::Value>(); };

    "Pub vector per-message tags and retry"_test = [] { message_tags_retry<gr::blocks::zeromq::ZmqPubSink, std::vector<float>>(); };

    "set refuses a negative timeout and a size limit below one"_test = [] {
        const std::string timeoutRefusal = "timeout";
        const std::string sizeRefusal    = "max_message_size";
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqPushSink<float>>({{"timeout", -1}}), timeoutRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqPubSink<float>>({{"timeout", -1}}), timeoutRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqRepSink<float>>({{"timeout", -1}}), timeoutRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqPullSource<float>>({{"timeout", -1}}), timeoutRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqSubSource<float>>({{"timeout", -1}}), timeoutRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqReqSource<float>>({{"timeout", -1}}), timeoutRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqRepSink<float>>({{"max_message_size", std::int64_t{0}}}), sizeRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqPullSource<float>>({{"max_message_size", std::int64_t{0}}}), sizeRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqSubSource<float>>({{"max_message_size", std::int64_t{0}}}), sizeRefusal));
        expect(eq(set_refusal<gr::blocks::zeromq::ZmqReqSource<float>>({{"max_message_size", std::int64_t{0}}}), sizeRefusal));
    };
};

int main() { return boost::ut::cfg<boost::ut::override>.run(); }
