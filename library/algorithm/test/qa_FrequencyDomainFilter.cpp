#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include <gnuradio-4.0/algorithm/filter/FrequencyDomainFilter.hpp>

namespace {

using gr::filter::BlockPlan;
using gr::filter::FrequencyDomainFilter;
using gr::filter::planBlocks;

using CD = std::complex<double>;

template<typename T>
[[nodiscard]] std::vector<T> noise(std::size_t n, std::uint32_t seed) {
    std::mt19937                           rng(seed);
    std::uniform_real_distribution<double> uniform(-0.7, 0.7);
    std::vector<T>                         x(n);
    for (T& v : x) {
        if constexpr (std::is_floating_point_v<T>) {
            v = static_cast<T>(uniform(rng));
        } else {
            using Part    = typename T::value_type;
            const Part re = static_cast<Part>(uniform(rng));
            v             = T{re, static_cast<Part>(uniform(rng))};
        }
    }
    return x;
}

/// Appends what @p filter makes of @p in to @p stream.
template<typename F>
void feed(FrequencyDomainFilter<F>& filter, std::span<const std::complex<F>> in, std::vector<std::complex<F>>& stream) {
    const std::size_t before = stream.size();
    stream.resize(before + filter.outputsFor(in.size()));
    filter.process(in, std::span(stream).subspan(before));
}

[[nodiscard]] CD widen(const auto& v) { return {static_cast<double>(std::real(v)), static_cast<double>(std::imag(v))}; }

/// The rounding error allowed over the largest output.
template<typename F>
constexpr double kRounding = 16.0 * static_cast<double>(std::numeric_limits<F>::epsilon());

/// 65 taps against the convolution sum, from output 0.
template<typename F, typename TTap>
void checkTaps(std::size_t decimation) {
    using namespace boost::ut;
    using C = std::complex<F>;

    const std::vector<TTap> taps = noise<TTap>(65UZ, 7U);
    const BlockPlan         plan = planBlocks({.minOverlap = taps.size() - 1UZ, .decimation = decimation}).value();
    const std::vector<C>    in   = noise<C>(3UZ * plan.blockSize, 11U);

    FrequencyDomainFilter<F> filter(plan, taps, decimation);
    std::vector<C>           out;
    feed<F>(filter, in, out);
    expect(ge(out.size(), 2UZ * plan.blockSize / decimation));

    double worst = 0.0;
    double peak  = 0.0;
    for (std::size_t j = 0UZ; j < out.size(); ++j) {
        const std::size_t at = j * decimation;
        CD                sum{};
        for (std::size_t k = 0UZ; k < std::min(taps.size(), at + 1UZ); ++k) {
            sum += widen(taps[k]) * widen(in[at - k]);
        }
        worst = std::max(worst, std::abs(widen(out[j]) - sum));
        peak  = std::max(peak, std::abs(sum));
    }
    expect(lt(worst / peak, kRounding<F>)) << "decimation" << decimation;
}

const boost::ut::suite<"FrequencyDomainFilter"> frequencyDomainFilterTests = [] {
    using namespace boost::ut;

    "the output is the direct filter, decimated"_test = [] {
        for (const std::size_t decimation : {1UZ, 8UZ, 25UZ}) {
            checkTaps<float, float>(decimation);
            checkTaps<float, std::complex<float>>(decimation);
        }
        checkTaps<double, std::complex<double>>(8UZ);
    };

    "the cut of a stream into calls does not change the output"_test = [] {
        using C = std::complex<float>;

        const std::vector<float> taps = noise<float>(65UZ, 3U);
        const BlockPlan          plan = planBlocks({.minOverlap = taps.size() - 1UZ, .decimation = 4UZ}).value();
        const std::vector<C>     in   = noise<C>(12UZ * plan.blockSize, 5U);

        FrequencyDomainFilter<float> filter(plan, taps, 4UZ);
        std::vector<C>               whole;
        feed<float>(filter, in, whole);

        filter.reset();
        std::vector<C>   pieces;
        const std::array calls{1UZ, plan.overlap - 1UZ, plan.blockSize - 1UZ, plan.hop(), 3UZ * plan.blockSize + 5UZ};
        std::size_t      at = 0UZ;
        for (std::size_t call = 0UZ; at < in.size(); ++call) {
            const std::size_t count = std::min(calls[call % calls.size()], in.size() - at);
            feed<float>(filter, std::span(in).subspan(at, count), pieces);
            at += count;
        }

        expect(fatal(eq(whole.size(), pieces.size())));
        float worst = 0.0f;
        float peak  = 0.0f;
        for (std::size_t i = 0UZ; i < whole.size(); ++i) {
            worst = std::max(worst, std::abs(whole[i] - pieces[i]));
            peak  = std::max(peak, std::abs(whole[i]));
        }
        expect(lt(static_cast<double>(worst / peak), kRounding<float>));
    };

    "what the blocks cannot do is refused"_test = [] {
        expect(!planBlocks({.minOverlap = 40'000UZ}).has_value()) << "longer than half the longest block";
        expect(!planBlocks({.minOverlap = 64UZ, .decimation = 0UZ}).has_value());
        expect(!planBlocks({.minOverlap = 64UZ, .decimation = 7UZ}).has_value());

        const BlockPlan          plan{.blockSize = 4096UZ, .overlap = 512UZ};
        const std::vector<float> taps(plan.overlap + 2UZ, 0.01f);
        const auto               refused = [&plan](const auto& set, std::size_t decimation) { return throws<std::invalid_argument>([&] { FrequencyDomainFilter<float>(plan, set, decimation); }); };
        expect(refused(taps, 1UZ)) << "a tap too many";
        expect(refused(std::span(taps).first(0UZ), 1UZ));
        expect(refused(std::span(taps).first(9UZ), 0UZ));
        expect(refused(std::span(taps).first(9UZ), 3UZ));
        expect(refused(std::vector{1.0, std::numeric_limits<double>::quiet_NaN()}, 1UZ));

        FrequencyDomainFilter<float>           filter(plan, std::span(taps).first(9UZ));
        const std::vector<std::complex<float>> in(2UZ * plan.blockSize);
        std::vector<std::complex<float>>       tooShort(filter.outputsFor(in.size()) - 1UZ);
        expect(throws<std::invalid_argument>([&] { filter.process(in, tooShort); }));
    };
};

} // namespace

int main() { /* not needed for UT */ }
