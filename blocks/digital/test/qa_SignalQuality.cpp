#include <boost/ut.hpp>

#include <array>
#include <complex>
#include <cstdint>
#include <span>
#include <string>
#include <tuple>
#include <vector>

#include <gnuradio-4.0/digital/SignalQuality.hpp>

#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

namespace {

using CF = std::complex<float>;

/// Feeds @p symbols to @p block with its record port unconnected. A meter leaves the last symbol of a call unconsumed,
/// so the loop calls until all are taken.
template<typename TBlock>
void feedUnwired(TBlock& block, std::span<const CF> symbols) {
    namespace test = gr::blocks::testing::span;
    while (!symbols.empty()) {
        test::InputSpan<CF>                  inSpan(symbols);
        test::OutputSpan<gr::DataSet<float>> outSpan(std::span<gr::DataSet<float>>{}, 0UZ, nullptr, false);
        std::ignore = block.processBulk(inSpan, outSpan);
        if (inSpan.consumed == 0UZ) {
            return;
        }
        symbols = symbols.subspan(inSpan.consumed);
    }
}

} // namespace

const boost::ut::suite<"signal quality"> signalQualityTests = [] {
    using namespace boost::ut;

    "a polled meter reads finite values, follows its window and restarts with its settings"_test = [] {
        constexpr std::array<CF, 4UZ> kOffByATenth{CF{1.1f, 0.f}, CF{0.1f, 1.f}, CF{-0.9f, 0.f}, CF{0.1f, -1.f}};
        std::vector<CF>               symbols(512UZ);
        for (std::size_t i = 0UZ; i < symbols.size(); ++i) {
            symbols[i] = kOffByATenth[i % kOffByATenth.size()];
        }
        const std::span<const CF> stream(symbols);
        gr::property_map          settings{{"constellation", std::string("custom")}, {"points", std::vector<float>{1.f, 0.f, 0.f, 1.f, -1.f, 0.f, 0.f, -1.f}}, {"window", gr::Size_t{512U}}};

        gr::blocks::digital::EvmMeter<float> evm(settings);
        settings["method"] = std::string("decision_directed");
        gr::blocks::digital::SnrEstimator<float> snr(settings);
        gr::testing::initialize(evm);
        gr::testing::initialize(snr);
        evm.start();
        snr.start();

        expect(eq(evm.evmRms(), 0.0)) << "a poll before the first symbol";
        expect(eq(evm.evmPeak(), 0.0));
        expect(approx(evm.evmDb(), -400.0, 1e-9)) << "the logarithm of zero has a floor";
        expect(eq(snr.snrDb(), -100.0)) << "minus the default ceiling";
        expect(eq(evm.coverage(), 0.0));
        expect(eq(snr.coverage(), 0.0));

        feedUnwired(evm, stream.first(256UZ));
        feedUnwired(snr, stream.first(256UZ));
        expect(eq(evm.coverage(), 0.5)) << "half of the first window";
        expect(eq(snr.coverage(), 0.5));
        expect(eq(evm.nWindows(), std::uint64_t{0}));
        expect(eq(snr.nWindows(), std::uint64_t{0}));
        expect(approx(evm.evmRms(), 0.1, 1e-6));
        expect(approx(snr.snrDb(), 20.0, 1e-4));

        feedUnwired(evm, stream.subspan(256UZ));
        feedUnwired(snr, stream.subspan(256UZ));
        expect(eq(evm.coverage(), 1.0));
        expect(eq(snr.coverage(), 1.0));
        expect(eq(evm.nWindows(), std::uint64_t{1}));
        expect(eq(snr.nWindows(), std::uint64_t{1}));
        expect(approx(evm.merDb(), 20.0, 1e-4));
        expect(approx(evm.merDb(), snr.snrDb(), 1e-9)) << "the two blocks measure one quantity";

        gr::testing::applyOrThrow(evm, {{"window", gr::Size_t{1024U}}});
        gr::testing::applyOrThrow(snr, {{"window", gr::Size_t{1024U}}});
        expect(eq(evm.coverage(), 0.0)) << "a settings change opens a new window";
        expect(eq(snr.coverage(), 0.0));
        expect(eq(evm.nWindows(), std::uint64_t{0}));
        expect(eq(snr.nWindows(), std::uint64_t{0}));
    };
};

int main() { /* not needed for UT */ }
