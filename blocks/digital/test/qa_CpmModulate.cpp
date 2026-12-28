#include <boost/ut.hpp>

#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <numbers>
#include <print>
#include <span>
#include <string>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>

#include <gnuradio-4.0/algorithm/channel/NoisePower.hpp>
#include <gnuradio-4.0/analog/QuadratureDemod.hpp>
#include <gnuradio-4.0/channel/Awgn.hpp>
#include <gnuradio-4.0/digital/CpmModulate.hpp>
#include <gnuradio-4.0/digital/PamSymbols.hpp>
#include <gnuradio-4.0/filter/DesignedFilter.hpp>
#include <gnuradio-4.0/sync/SymbolSync.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>

namespace {

using gr::blocks::analog::QuadratureDemod;
using gr::blocks::channel::AwgnChannel;
using gr::blocks::digital::CpmModulate;
using gr::blocks::digital::PamSlicer;
using gr::blocks::filter::DesignedFilter;
using gr::blocks::sync::SymbolSync;
using gr::blocks::testing::ProcessFunction;
using gr::blocks::testing::TagSink;
using gr::blocks::testing::TagSource;

using CF = std::complex<float>;

constexpr double kPi = std::numbers::pi;

struct Rng {
    std::uint64_t state = 0x9e3779b97f4a7c15ULL;

    [[nodiscard]] std::uint64_t next() noexcept {
        state ^= state << 13U;
        state ^= state >> 7U;
        state ^= state << 17U;
        return state;
    }
};

/// A deterministic symbol stream on the odd M-PAM grid the modulator reads.
[[nodiscard]] std::vector<float> pamStream(std::size_t count, std::size_t levels, std::uint64_t seed) {
    Rng                rng{seed};
    std::vector<float> symbols(count);
    for (float& symbol : symbols) {
        const std::size_t rank = rng.next() % levels;
        symbol                 = static_cast<float>(2.0 * static_cast<double>(rank) - static_cast<double>(levels - 1UZ));
    }
    return symbols;
}

/**
 * @brief The whole receive chain, from the symbol stream to one label per recovered symbol.
 *
 * @param channelBandwidth cutoff of the filter ahead of the discriminator, in symbol rates
 */
[[nodiscard]] std::vector<std::uint8_t> receiveThroughNoise(std::span<const float> symbols, std::size_t sps, double h, double esN0_db, std::uint64_t seed, double channelBandwidth) {
    gr::Graph  graph;
    const auto values = gr::Tensor<float>(symbols.begin(), symbols.end());
    auto&      source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(symbols.size())}, {"values", values}, {"sample_rate", 1.0f}});

    auto& modulator = graph.emplaceBlock<CpmModulate<float>>({{"samples_per_symbol", static_cast<gr::Size_t>(sps)}, {"modulation_index", h}, {"pulse", std::string("rect")}, {"pulse_length", gr::Size_t(1)}});
    auto& channel   = graph.emplaceBlock<AwgnChannel<CF>>({{"noise_power", static_cast<double>(gr::channel::noisePowerFor(static_cast<float>(esN0_db), 1.0f, static_cast<float>(sps)))}, {"seed", seed}});
    auto& front     = graph.emplaceBlock<DesignedFilter<CF, float>>({{"profile", std::string("lowpass")}, {"sample_rate", static_cast<float>(sps)}, {"cutoff", channelBandwidth}, {"transition_width", 0.5 * channelBandwidth}});
    auto& demod     = graph.emplaceBlock<QuadratureDemod<float>>({{"gain", static_cast<float>(static_cast<double>(sps) / (kPi * h))}});
    auto& lowpass   = graph.emplaceBlock<DesignedFilter<float, float>>({{"profile", std::string("lowpass")}, {"sample_rate", static_cast<float>(sps)}, {"cutoff", 0.5}, {"transition_width", 0.5}});
    auto& timing    = graph.emplaceBlock<SymbolSync<float>>({{"samples_per_symbol", static_cast<double>(sps)}, {"detector", std::string("mueller_muller")}, {"constellation", std::string("bpsk")}, {"interpolator", std::string("mmse8")}, {"noise_bandwidth", 0.002}});
    auto& slicer    = graph.emplaceBlock<PamSlicer<float>>({{"n_levels", gr::Size_t(2)}});
    auto& sink      = graph.emplaceBlock<TagSink<std::uint8_t, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

    boost::ut::expect(graph.connect<"out", "in">(source, modulator).has_value());
    boost::ut::expect(graph.connect<"out", "in">(modulator, channel).has_value());
    boost::ut::expect(graph.connect<"out", "in">(channel, front).has_value());
    boost::ut::expect(graph.connect<"out", "in">(front, demod).has_value());
    boost::ut::expect(graph.connect<"out", "in">(demod, lowpass).has_value());
    boost::ut::expect(graph.connect<"out", "in">(lowpass, timing).has_value());
    boost::ut::expect(graph.connect<"out", "in">(timing, slicer).has_value());
    boost::ut::expect(graph.connect<"out", "in">(slicer, sink).has_value());

    gr::scheduler::Simple<> scheduler;
    boost::ut::expect(scheduler.exchange(std::move(graph)).has_value());
    const auto run = scheduler.runAndWait();
    boost::ut::expect(run.has_value()) << (run.has_value() ? std::string{} : run.error().message);
    return {sink._samples.begin(), sink._samples.end()};
}

/**
 * @brief The bit error rate of @p decided against @p symbols, at the lag that minimizes it.
 *
 * The chain's total delay is the filter's group delay plus whatever offset the timing loop settled on, so the lag is
 * measured rather than derived; @p settle drops the symbols the loop spends acquiring.
 */
[[nodiscard]] std::pair<double, std::ptrdiff_t> bitErrorRate(std::span<const float> symbols, std::span<const std::uint8_t> decided, std::size_t settle) {
    double         best = 1.0;
    std::ptrdiff_t at   = 0;
    for (std::ptrdiff_t lag = -16; lag <= 0; ++lag) {
        std::size_t errors  = 0UZ;
        std::size_t counted = 0UZ;
        for (std::size_t k = settle; k < decided.size(); ++k) {
            const std::ptrdiff_t index = static_cast<std::ptrdiff_t>(k) + lag;
            if (index < 0 || index >= static_cast<std::ptrdiff_t>(symbols.size())) {
                continue;
            }
            const std::uint8_t wanted = symbols[static_cast<std::size_t>(index)] > 0.f ? 1U : 0U;
            errors += decided[k] != wanted ? 1UZ : 0UZ;
            ++counted;
        }
        if (counted < decided.size() / 2UZ) {
            continue;
        }
        const double rate = static_cast<double>(errors) / static_cast<double>(counted);
        if (rate < best) {
            best = rate;
            at   = lag;
        }
    }
    return {best, at};
}

} // namespace

const boost::ut::suite<"CpmModulate"> cpmModulateTests = [] {
    using namespace boost::ut;

    "a discriminator receiver behind a channel filter stays near the noncoherent reference"_test = [] {
        constexpr std::size_t kSps              = 8UZ;
        constexpr double      kH                = 0.5;
        constexpr std::size_t kSymbols          = 40000UZ;
        constexpr std::size_t kSettle           = 200UZ;
        constexpr double      kChannelBandwidth = 0.6; ///< symbol rates, the cutoff the packaged demod recipe carries

        // The channel filter sets the noise bandwidth of the discriminator. Without it the noise of all eight symbol
        // rates reaches the discriminator, and the error rate is far above the reference.
        constexpr double kEsN0[] = {6.0, 10.0};

        const std::vector<float> symbols = pamStream(kSymbols, 2UZ, 0x243F6A8885A308D3ULL);

        double previous = 1.0;
        for (const double esN0_db : kEsN0) {
            const std::vector<std::uint8_t> decided = receiveThroughNoise(symbols, kSps, kH, esN0_db, 0xC0FFEEULL, kChannelBandwidth);
            const auto [rate, lag]                  = bitErrorRate(symbols, decided, kSettle);
            const double reference                  = 0.5 * std::exp(-std::pow(10.0, esN0_db / 10.0) / 2.0);
            std::println("CpmModulate 2-FSK behind a channel filter at Es/N0 {:4.1f} dB: BER {:.3e} at lag {}, noncoherent reference {:.3e}, ratio {:.2f}", esN0_db, rate, lag, reference, rate / reference);

            expect(lt(rate, 2.0 * reference)) << std::format("Es/N0 {} dB: BER {:.3e} against twice the noncoherent reference, {:.3e}", esN0_db, rate, 2.0 * reference);
            expect(lt(rate, previous)) << std::format("Es/N0 {} dB: the rate falls as the noise does", esN0_db);
            previous = rate;
        }
    };
};

int main() { /* not needed for UT */ }
