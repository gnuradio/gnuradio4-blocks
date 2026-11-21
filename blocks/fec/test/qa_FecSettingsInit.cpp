#include <boost/ut.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <format>
#include <memory>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>

#include <gnuradio-4.0/fec/ConvBlocks.hpp>
#include <gnuradio-4.0/fec/InterleaveBlocks.hpp>
#include <gnuradio-4.0/fec/RsBlocks.hpp>

#include <gnuradio-4.0/testing/InitChecks.hpp>

// The fec blocks' refusals at the initialization that no settings graph loads. The settings graphs (CMakeLists.txt) prove
// the rest, the refusal of each block built without its code, kind or pattern among them.

namespace {

using namespace gr::blocks::fec;

template<typename TBlock>
void expectInitializes(gr::property_map constructed, std::string_view what) {
    boost::ut::expect(!gr::testing::initRefused<TBlock>(std::move(constructed))) << std::format("{} initializes", what);
}

[[nodiscard]] std::string reasonsOf(const gr::settings::Rejected& refused) {
    std::string reasons;
    for (const gr::settings::Rejection& entry : refused) {
        reasons += std::format("'{}': {}; ", entry.key, entry.reason);
    }
    return reasons;
}

[[nodiscard]] std::vector<std::string> keysOf(const gr::settings::Rejected& refused) {
    std::vector<std::string> keys;
    for (const gr::settings::Rejection& entry : refused) {
        keys.push_back(entry.key);
    }
    return keys;
}

} // namespace

namespace qa_fec_settings_init {

// emits `n_records` records of 50 information bits, then ends the stream
struct BitRecords : gr::Block<BitRecords> {
    gr::PortOut<gr::DataSet<std::uint8_t>, gr::Async> out;

    struct Settings {
        gr::Size_t n_records = 3U;

        GR_MAKE_REFLECTABLE(Settings, n_records);
    } settings;

    GR_MAKE_REFLECTABLE(BitRecords, out, settings);

    std::size_t _sent = 0UZ;

    void start() { _sent = 0UZ; }

    gr::work::Status processBulk(gr::OutputSpanLike auto& outSpan) {
        const std::size_t n = std::min(outSpan.size(), static_cast<std::size_t>(settings.n_records) - _sent);
        for (std::size_t i = 0UZ; i < n; ++i) {
            gr::DataSet<std::uint8_t> record;
            record.signal_values.assign(50UZ, std::uint8_t{1U});
            outSpan[i] = std::move(record);
        }
        outSpan.publish(n);
        _sent += n;
        return _sent >= settings.n_records ? gr::work::Status::DONE : gr::work::Status::OK;
    }
};

// counts the records it receives
struct RecordTally : gr::Block<RecordTally> {
    gr::PortIn<gr::DataSet<std::uint8_t>, gr::Async> in;

    GR_MAKE_REFLECTABLE(RecordTally, in);

    std::atomic<std::size_t> received{0UZ};

    gr::work::Status processBulk(gr::InputSpanLike auto& inSpan) {
        received.fetch_add(inSpan.size(), std::memory_order_relaxed);
        std::ignore = inSpan.consume(inSpan.size());
        return gr::work::Status::OK;
    }
};

// an encoder built with nothing given, between a source and a sink, under a scheduler
struct EncoderChain {
    gr::scheduler::Simple<> scheduler;
    BitRecords*             source  = nullptr;
    ConvEncode*             encoder = nullptr;
    RecordTally*            sink    = nullptr;

    EncoderChain() {
        using boost::ut::expect;
        using boost::ut::fatal;
        gr::Graph flow;
        source  = std::addressof(flow.emplaceBlock<BitRecords>());
        encoder = std::addressof(flow.emplaceBlock<ConvEncode>());
        sink    = std::addressof(flow.emplaceBlock<RecordTally>());
        expect(fatal(flow.connect<"out", "in">(*source, *encoder).has_value()));
        expect(fatal(flow.connect<"out", "in">(*encoder, *sink).has_value()));
        expect(fatal(scheduler.exchange(std::move(flow)).has_value()));
    }
};

} // namespace qa_fec_settings_init

const boost::ut::suite<"fec settings at the initialization"> fecInitTests = [] {
    using namespace boost::ut;

    "a GF(64) Reed-Solomon encoder and decoder refuse a dual basis"_test = [] {
        // a GF(64) code refuses a basis: the family has no dual basis
        const auto expectBasisRefused = [](auto& block, std::string_view which) {
            const auto checked = block.check({});
            expect(fatal(!checked.has_value())) << std::format("{} takes a basis", which);
            expect(keysOf(checked.error()) == std::vector<std::string>{"basis"}) << std::format("{}: {}", which, reasonsOf(checked.error()));
            expect(reasonsOf(checked.error()).contains("'basis': set under code gf64")) << std::format("{}: {}", which, reasonsOf(checked.error()));
        };
        RsEncode gf64Encoder({{"roots", gr::Size_t{16U}}, {"basis", std::string("dual")}});
        RsDecode gf64Decoder({{"roots", gr::Size_t{16U}}, {"basis", std::string("dual")}});
        expectBasisRefused(gf64Encoder, "a GF(64) encoder");
        expectBasisRefused(gf64Decoder, "a GF(64) decoder");
    };

    "a windowed interleaver initializes, and a convolutional deinterleaver refuses an output window"_test = [] {
        expectInitializes<Interleave<std::uint8_t>>({{"kind", std::string("block")}, {"rows", gr::Size_t{2U}}, {"cols", gr::Size_t{8U}}, {"window_offset", gr::Size_t{2U}}, {"window_length", gr::Size_t{8U}}}, "a windowed block interleaver");
        // a convolutional deinterleaver refuses an output window: the window addresses a frame
        for (const std::string_view key : {std::string_view("output_offset"), std::string_view("output_length")}) {
            Deinterleave<std::uint8_t> windowed({{"kind", std::string("convolutional")}, {"branches", gr::Size_t{4U}}, {"unit_delay", gr::Size_t{2U}}, {std::pmr::string(key), gr::Size_t{1U}}});
            const auto                 checked = windowed.check({});
            expect(fatal(!checked.has_value())) << std::format("a convolutional deinterleaver takes {}", key);
            expect(keysOf(checked.error()) == std::vector<std::string>{std::string(key)}) << reasonsOf(checked.error());
            expect(reasonsOf(checked.error()).contains("not 0 when kind is convolutional: 1")) << reasonsOf(checked.error());
        }

        // the kernel's own rules on how the values combine refuse under the setting at fault
        const auto expectKernelRefusal = [](auto&& block, const std::vector<std::string>& keys) {
            const auto checked = block.check({});
            expect(fatal(!checked.has_value())) << std::format("refused under {}", keys.front());
            expect(keysOf(checked.error()) == keys) << reasonsOf(checked.error());
        };
        expectKernelRefusal(Interleave<std::uint8_t>({{"kind", std::string("block")}, {"rows", gr::Size_t{2048U}}, {"cols", gr::Size_t{1024U}}}), {"rows", "cols"});
        expectKernelRefusal(Interleave<std::uint8_t>({{"kind", std::string("block")}, {"rows", gr::Size_t{2U}}, {"cols", gr::Size_t{8U}}, {"window_offset", gr::Size_t{16U}}}), {"window_offset"});
        expectKernelRefusal(Interleave<std::uint8_t>({{"kind", std::string("block")}, {"rows", gr::Size_t{2U}}, {"cols", gr::Size_t{8U}}, {"window_offset", gr::Size_t{2U}}, {"window_length", gr::Size_t{15U}}}), {"window_length"});
        expectKernelRefusal(Deinterleave<std::uint8_t>({{"kind", std::string("block")}, {"rows", gr::Size_t{2048U}}, {"cols", gr::Size_t{1024U}}}), {"rows", "cols"});
    };
};

const boost::ut::suite<"a convolutional block with no code"> notReadyTests = [] {
    using namespace boost::ut;

    "one set of a code name makes the encoder ready, and the graph starts"_test = [] {
        qa_fec_settings_init::EncoderChain chain;
        expect(fatal(chain.encoder->set(gr::property_map{{"code", std::string("ccsds")}}).has_value()));
        expect(gr::settings::detail::settingsOf(*chain.encoder).ready().has_value());
        expect(eq(chain.encoder->_code.constraintLength, 7UZ)) << "the apply hook built the code";

        const std::expected<void, gr::Error> ran = chain.scheduler.runAndWait();
        expect(fatal(ran.has_value())) << (ran ? std::string{} : ran.error().message);
        expect(eq(chain.sink->received.load(), 3UZ));
        expect(eq(chain.encoder->nRecords, std::uint64_t{3U}) && eq(chain.encoder->nInfoBits, std::uint64_t{150U}));
    };

    "a set of a constraint length alone is refused and keeps no value"_test = [] {
        gr::Graph   flow;
        ConvEncode& encoder = flow.emplaceBlock<ConvEncode>();
        const auto  refused = encoder.set(gr::property_map{{"constraint_length", gr::Size_t{7U}}});
        expect(fatal(!refused.has_value()));
        expect(keysOf(refused.error()) == std::vector<std::string>{"polynomials"}) << reasonsOf(refused.error());
        expect(reasonsOf(refused.error()).contains("entries out of range [2, 4]: 0")) << reasonsOf(refused.error());
        expect(!gr::settings::detail::settingsOf(encoder).ready().has_value());
    };
};

int main() { /* not needed for ut */ }
