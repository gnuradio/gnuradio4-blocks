#include <benchmark.hpp>

#include <gnuradio-4.0/algorithm/filter/FilterDesign.hpp>
#include <gnuradio-4.0/algorithm/filter/FrequencyDomainFilter.hpp>
#include <gnuradio-4.0/algorithm/filter/PolyphaseResampler.hpp>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <random>
#include <span>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <vector>

namespace {

using C       = std::complex<float>;
using Samples = std::vector<C, gr::allocator::Aligned<C, gr::algorithm::kSimdFftAlignment>>;

constexpr std::size_t kSamples = 65'536UZ; // at least, rounded up to whole blocks
constexpr std::size_t kRepeats = 11UZ;

[[nodiscard]] Samples noise(std::size_t n) {
    std::mt19937                          rng(1U);
    std::uniform_real_distribution<float> uniform(-1.0f, 1.0f);
    Samples                               out(n);
    for (C& v : out) {
        const float re = uniform(rng);
        v              = C{re, uniform(rng)};
    }
    return out;
}

/// The input samples both kernels take in a call.
[[nodiscard]] std::size_t callSize(const gr::filter::BlockPlan& plan) { return (kSamples + plan.hop() - 1UZ) / plan.hop() * plan.hop(); }

template<typename TTap>
[[nodiscard]] std::vector<TTap> lowpass(std::size_t nTaps, double cutoff) {
    const std::vector<float> real = gr::filter::fir::design::kaiserLowpass(nTaps, cutoff, 80.0);
    std::vector<TTap>        out(real.size());
    for (std::size_t i = 0UZ; i < out.size(); ++i) {
        if constexpr (std::is_floating_point_v<TTap>) {
            out[i] = real[i];
        } else {
            out[i] = std::polar(1.0f, 0.01f * static_cast<float>(i)) * real[i];
        }
    }
    return out;
}

template<typename TTap>
void benchPolyphase(std::string_view name, const Samples& in, const std::vector<TTap>& taps, std::size_t decimation) {
    gr::filter::PolyphaseResampler<C, TTap> filter(1UZ, decimation, std::span<const TTap>(taps));
    std::vector<C>                          out(in.size() / decimation + 1UZ);
    ::benchmark::benchmark<kRepeats>(name, in.size()) = [&] { std::ignore = filter.process(in, out); };
}

void benchBlocks(std::string_view name, const Samples& in, const gr::filter::BlockPlan& plan, const std::vector<C>& taps, std::size_t decimation) {
    gr::filter::FrequencyDomainFilter<float> filter(plan, taps, decimation);
    std::vector<C>                           out(filter.outputsFor(in.size()));
    ::benchmark::benchmark<kRepeats>(name, in.size()) = [&] { std::ignore = filter.process(in, out); };
}

void benchTaps(std::size_t nTaps, std::size_t decimation) {
    const gr::filter::BlockPlan plan   = gr::filter::planBlocks({.minOverlap = nTaps - 1UZ, .decimation = decimation}).value();
    const Samples               in     = noise(callSize(plan));
    const double                cutoff = 0.4 / static_cast<double>(decimation);
    const auto                  name   = [&](std::string_view kernel) { return std::format("{:5} taps, 1/{:<2} {}", nTaps, decimation, kernel); };

    benchPolyphase(name("polyphase, real taps"), in, lowpass<float>(nTaps, cutoff), decimation);
    benchPolyphase(name("polyphase, complex taps"), in, lowpass<C>(nTaps, cutoff), decimation);
    benchBlocks(name(std::format("blocks of {}", plan.blockSize)), in, plan, lowpass<C>(nTaps, cutoff), decimation);
}

} // namespace

/// The cost per complex input sample of the block filter and of the polyphase kernel on the same input.
void benchFrequencyDomainFilter() {
    using boost::ut::operator""_test;

    "FrequencyDomainFilter: ns per input sample"_test = [] {
        for (const std::size_t decimation : {1UZ, 8UZ, 25UZ}) {
            for (const std::size_t nTaps : {33UZ, 65UZ, 127UZ, 255UZ, 383UZ, 511UZ, 1025UZ}) {
                benchTaps(nTaps, decimation);
            }
            ::benchmark::results::add_separator();
        }
        benchTaps(11'001UZ, 1UZ);
    };
}

inline const boost::ut::suite<"frequency-domain filter benchmarks"> _frequency_domain_filter_bm = [] { benchFrequencyDomainFilter(); };

int main() { /* not needed by the UT framework */ }
