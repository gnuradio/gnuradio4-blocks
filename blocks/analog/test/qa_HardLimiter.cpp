#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cfenv>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstdint>
#include <limits>
#include <random>
#include <span>
#include <tuple>
#include <type_traits>
#include <vector>

#include <gnuradio-4.0/analog/HardLimiter.hpp>

namespace {

#if defined(FE_DIVBYZERO) && defined(FE_OVERFLOW)
constexpr int kWatchedFlags = FE_DIVBYZERO | FE_OVERFLOW;
#else
constexpr int kWatchedFlags = 0; // a target without floating-point flags, such as WebAssembly
#endif

/// @brief The type of the reference unit sample: double for float parts, long double for double parts.
template<std::floating_point P>
using Wide = std::conditional_t<std::same_as<P, float>, double, long double>;

/// @brief The steps a `std::complex<P>` part may lie from the reference: the stated bound, plus two where long double has only
/// double's precision, because the reference's magnitude and divide then round in double.
template<std::floating_point P>
constexpr std::uint64_t kStepBound = std::same_as<P, float> ? 4U : (std::numeric_limits<long double>::digits > std::numeric_limits<double>::digits ? 3U : 5U);

/// @brief Whether the accuracy the block states holds for `sample`: a `std::complex<double>` sample divided by its magnitude
/// from `std::abs` loses digits when that magnitude is subnormal, and gives zero when it exceeds the largest double.
template<typename C>
[[nodiscard]] bool accuracyStated(const C& sample) {
    using P = typename C::value_type;
    if constexpr (std::same_as<P, double>) {
        const long double magnitude = std::abs(std::complex<long double>(sample));
        return magnitude >= static_cast<long double>(std::numeric_limits<P>::min()) && magnitude <= static_cast<long double>(std::numeric_limits<P>::max());
    } else {
        return true;
    }
}

/// @brief Finite samples: every pair of parts from the signed zeros, one, the smallest subnormal and the smallest and
/// largest normals of either sign, then random finite bit patterns and Gaussian noise.
template<typename C>
[[nodiscard]] std::vector<C> finiteSamples() {
    using P                         = typename C::value_type;
    using L                         = std::numeric_limits<P>;
    using Bits                      = std::conditional_t<sizeof(P) == 4UZ, std::uint32_t, std::uint64_t>;
    const std::array<P, 10UZ> parts = {P{0}, -P{0}, P{1}, -P{1}, L::denorm_min(), -L::denorm_min(), L::min(), -L::min(), L::max(), -L::max()};
    std::vector<C>            samples;
    for (const P re : parts) {
        for (const P im : parts) {
            samples.emplace_back(re, im);
        }
    }
    std::mt19937_64                     rng(20261103U);
    std::uniform_int_distribution<Bits> bits;
    std::normal_distribution<P>         noise(P{0}, static_cast<P>(0.3));
    while (samples.size() < 8192UZ) {
        const P re = std::bit_cast<P>(bits(rng));
        const P im = std::bit_cast<P>(bits(rng));
        const C pattern(re, im);
        if (std::isfinite(pattern.real()) && std::isfinite(pattern.imag())) {
            samples.push_back(pattern);
        }
        const P noiseRe = noise(rng);
        samples.emplace_back(noiseRe, noise(rng));
    }
    return samples;
}

/// @brief The number of steps of the type `P` between `a` and `b`, the two zeros one value.
template<std::floating_point P>
[[nodiscard]] std::uint64_t steps(P a, P b) {
    using Bits             = std::conditional_t<sizeof(P) == 4UZ, std::uint32_t, std::uint64_t>;
    constexpr Bits signBit = Bits{1} << (8UZ * sizeof(P) - 1UZ);
    const auto     ordered = [](P x) -> Bits {
        const Bits pattern = std::bit_cast<Bits>(x);
        return (pattern & signBit) != 0U ? static_cast<Bits>(signBit - (pattern & static_cast<Bits>(~signBit))) : static_cast<Bits>(signBit + pattern);
    };
    const Bits first  = ordered(a);
    const Bits second = ordered(b);
    return first > second ? first - second : second - first;
}

/// @brief The block's output for `in`, through one call of its bulk function.
template<typename T>
[[nodiscard]] std::vector<T> limit(const std::vector<T>& in) {
    gr::blocks::analog::HardLimiter<T> block;
    std::vector<T>                     out(in.size());
    std::ignore = block.processBulk(std::span<const T>(in), std::span<T>(out));
    return out;
}

/// @brief Magnitudes over the range of `P` for which the block states its accuracy, across both ends of the vector range.
template<std::floating_point P>
[[nodiscard]] std::vector<P> magnitudes() {
    using L = std::numeric_limits<P>;
    if constexpr (std::same_as<P, float>) {
        return {L::denorm_min(), 3.f * L::denorm_min(), 1e-40f, 1e-30f, 1e-20f, 1e-15f, 1e-6f, 0.001f, 0.5f, 1.0f, 42.0f, 1e12f, 1e15f, 1e20f, 1e30f, 1e38f, 0.5f * L::max()};
    } else {
        return {L::min(), 1e-300, 1e-290, 1e-200, 1e-150, 1e-6, 0.001, 0.5, 1.0, 42.0, 1e100, 1e145, 1e150, 1e200, 1e290, 1e300, 0.5 * L::max()};
    }
}

} // namespace

const boost::ut::suite<"HardLimiter"> hardLimiterTests = [] {
    using namespace boost::ut;
    using ComplexTypes = std::tuple<std::complex<float>, std::complex<double>>;

    "each part is within its type's step bound of the exact unit sample over the range of magnitudes; a zero or NaN sample gives no finite nonzero part"_test = []<typename C>() {
        using P                = typename C::value_type;
        using W                = Wide<P>;
        const P        top     = std::numeric_limits<P>::max();
        const P        nan     = std::numeric_limits<P>::quiet_NaN();
        std::vector<C> samples = finiteSamples<C>();
        for (const P magnitude : magnitudes<P>()) {
            for (int step = 0; step < 16; ++step) {
                const P phase = static_cast<P>(step) * static_cast<P>(0.3926991) - P{3};
                samples.emplace_back(magnitude * std::cos(phase), magnitude * std::sin(phase));
            }
        }
        samples.emplace_back(top, top);
        samples.emplace_back(-top, top);
        for (const std::size_t at : {std::size_t{0}, std::size_t{255}, std::size_t{256}, std::size_t{257}, std::size_t{511}, std::size_t{512}, samples.size() - 1UZ}) {
            samples[at] = (at % 2UZ == 0UZ) ? C{P{0}, P{0}} : C{nan, P{2}}; // edge samples at tile boundaries
        }
        const std::vector<C> out     = limit(samples);
        std::size_t          outside = 0UZ;
        std::size_t          zeros   = 0UZ;
        std::size_t          nans    = 0UZ;
        for (std::size_t i = 0UZ; i < samples.size(); ++i) {
            if (samples[i] == C{}) {
                zeros += static_cast<std::size_t>(out[i] != C{});
                continue;
            }
            if (std::isnan(samples[i].real()) || std::isnan(samples[i].imag())) {
                const auto finiteNonzero = [](P part) { return std::isfinite(part) && part != P{0}; };
                nans += static_cast<std::size_t>(finiteNonzero(out[i].real()) || finiteNonzero(out[i].imag()));
                continue;
            }
            if (!accuracyStated(samples[i])) {
                continue; // the block states no accuracy outside [min, max] of the magnitude
            }
            const std::complex<W> wide(samples[i]);
            const std::complex<W> unit = wide / std::abs(wide);
            outside += static_cast<std::size_t>(steps(out[i].real(), static_cast<P>(unit.real())) > kStepBound<P> || steps(out[i].imag(), static_cast<P>(unit.imag())) > kStepBound<P>);
        }
        expect(eq(zeros, 0UZ)) << "zero samples whose output is not zero";
        expect(eq(nans, 0UZ)) << "NaN samples with a finite nonzero part";
        expect(eq(outside, 0UZ)) << "samples with a part more than" << kStepBound<P> << "steps from the exact unit sample";
    } | ComplexTypes{};

    // Silence, an ordinary sample and one at the top of the float range leave the floating-point flags clear.
    "a zero, a unit and the largest finite complex<float> sample raise no divide-by-zero or overflow flag"_test = [] {
        using C                               = std::complex<float>;
        const std::vector<C>               in = {C(0.f, 0.f), C(1.f, 0.f), C(std::numeric_limits<float>::max(), 0.f)};
        std::vector<C>                     out(in.size());
        gr::blocks::analog::HardLimiter<C> block;
        std::feclearexcept(FE_ALL_EXCEPT);
        std::ignore      = block.processBulk(std::span<const C>(in), std::span<C>(out));
        const int raised = std::fetestexcept(kWatchedFlags);
        expect(eq(raised, 0)) << "flags raised";
        expect(out == std::vector<C>{C(0.f, 0.f), C(1.f, 0.f), C(1.f, 0.f)}) << "unit samples";
    };

    "the real form gives the signum's bits for every input"_test = [] {
        using L                               = std::numeric_limits<float>;
        const std::vector<float>        edges = {0.f, -0.f, 1.f, -1.f, L::denorm_min(), -L::denorm_min(), L::min(), -L::min(), L::max(), -L::max(), L::infinity(), -L::infinity(), L::quiet_NaN(), -L::quiet_NaN()};
        std::vector<float>              in    = edges;
        std::mt19937                    rng(20261206U);
        std::normal_distribution<float> noise(0.f, 1.f);
        for (std::size_t i = 0UZ; i < 1000UZ; ++i) {
            in.push_back(noise(rng));
        }
        in.insert(in.end(), edges.begin(), edges.end()); // the edge values also end the span
        const std::vector<float> out    = limit(in);
        std::size_t              differ = 0UZ;
        for (std::size_t i = 0UZ; i < in.size(); ++i) {
            const float signum = in[i] > 0.f ? 1.f : (in[i] < 0.f ? -1.f : 0.f);
            differ += static_cast<std::size_t>(std::bit_cast<std::uint32_t>(out[i]) != std::bit_cast<std::uint32_t>(signum));
        }
        expect(eq(differ, 0UZ)) << "outputs that differ from the signum";
    };
};

int main() { /* not needed for UT */ }
