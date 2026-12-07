#include <boost/ut.hpp>

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>
#include <span>
#include <tuple>
#include <type_traits>
#include <vector>

#include <gnuradio-4.0/algorithm/kernel/Dot.hpp>

namespace {

using CF = std::complex<float>;

/// One `(sample, tap)` pair, sample first.
template<typename S, typename H>
struct Combo {
    using Sample = S;
    using Tap    = H;

    [[nodiscard]] static constexpr const char* name() {
        if constexpr (std::is_same_v<S, float>) {
            return "float samples, float taps";
        } else if constexpr (std::is_same_v<H, float>) {
            return "complex samples, float taps";
        } else {
            return "complex samples, complex taps";
        }
    }
};

using Combos = std::tuple<Combo<CF, float>, Combo<float, float>, Combo<CF, CF>>;

template<typename Body>
void forEachCombo(Body&& body) {
    std::apply([&](auto... combo) { (body(combo), ...); }, Combos{});
}

/// Arm lengths: 3 is a scalar tail alone with real taps; 37 and 269 are whole steps and a scalar tail in every pair, and
/// 269 is a long arm, as an arbitrary resampler's arms of 270 taps are.
constexpr std::array<std::size_t, 3UZ> kArmLengths{3UZ, 37UZ, 269UZ};

template<typename T>
[[nodiscard]] std::vector<T> noise(std::size_t n, std::uint32_t seed) {
    std::mt19937                          rng(seed);
    std::uniform_real_distribution<float> uniform(-0.7f, 0.7f);
    std::vector<T>                        out(n);
    for (T& v : out) {
        if constexpr (std::is_same_v<T, float>) {
            v = uniform(rng);
        } else {
            const float re = uniform(rng);
            v              = T{re, uniform(rng)};
        }
    }
    return out;
}

[[nodiscard]] std::complex<double> widen(float v) { return {static_cast<double>(v), 0.0}; }
[[nodiscard]] std::complex<double> widen(CF v) { return {static_cast<double>(v.real()), static_cast<double>(v.imag())}; }

/// The dot product of @p n taps from @p h with the samples from @p x, in double, and the sum of its products' magnitudes.
template<typename S, typename H>
[[nodiscard]] std::pair<std::complex<double>, double> directSum(const H* h, const S* x, std::size_t n) {
    std::complex<double> acc{};
    double               magnitudes = 0.0;
    for (std::size_t i = 0UZ; i < n; ++i) {
        const std::complex<double> product = widen(h[i]) * widen(x[i]);
        acc += product;
        magnitudes += std::abs(widen(h[i])) * std::abs(widen(x[i]));
    }
    return {acc, magnitudes};
}

/**
 * @brief The most a float dot product of @p n taps may depart from its direct sum in double.
 *
 * Any order of summing m real products departs from their exact sum by at most gamma_m times the sum of their
 * magnitudes, gamma_m = m u / (1 - m u) with u the unit roundoff, fused or not. A part of an output sums at most 2n
 * products (complex taps on complex samples), and an output's complex error is at most sqrt(2) times its parts' worst.
 * The sum in double carries its own gamma_m.
 */
[[nodiscard]] double roundingBound(std::size_t n, double magnitudes) {
    const double m     = 2.0 * static_cast<double>(n);
    const auto   gamma = [m](double u) { return m * u / (1.0 - m * u); };
    return std::numbers::sqrt2 * (gamma(static_cast<double>(std::numeric_limits<float>::epsilon()) / 2.0) + gamma(std::numeric_limits<double>::epsilon() / 2.0)) * magnitudes;
}

/// The samples of @p x as the interleaved values the entries read.
template<typename S>
[[nodiscard]] const float* values(const std::vector<S>& x) {
    return reinterpret_cast<const float*>(x.data());
}

} // namespace

const boost::ut::suite<"dot-product kernel"> dotKernelTests = [] {
    using namespace boost::ut;

    "dotStrided is the direct sum of each output's run"_test = [] {
        forEachCombo([](auto c) {
            using S      = typename decltype(c)::Sample;
            using H      = typename decltype(c)::Tap;
            using Output = typename gr::filter::detail::PolyphaseTraits<S, H>::Output;

            constexpr std::size_t kArms   = 3UZ;
            std::size_t           outside = 0UZ;
            for (const std::size_t n : kArmLengths) {
                const std::vector<H>            taps = noise<H>(kArms * n, 11U);
                const gr::filter::TapBank<S, H> bank(std::span<const H>(taps), n);
                for (const std::size_t stride : {1UZ, 3UZ}) {
                    // at stride 1 with real taps, a filter's or a decimator's phase, outputs in lanes: at eight lanes,
                    // 3 outputs are fewer than one vector holds, 13 and 19 blocks of one vector and 100 blocks of
                    // several, each count ending in a block that is not whole; at stride 3, and with complex taps:
                    // whole passes of every width, then outputs one at a time
                    for (const std::size_t count : {3UZ, 13UZ, 19UZ, 100UZ}) {
                        const std::vector<S> x = noise<S>(stride * (count - 1UZ) + n, 13U);
                        std::vector<Output>  y(count);
                        gr::filter::dotStrided(bank, 1UZ, values(x), stride, count, y.data());
                        for (std::size_t j = 0UZ; j < count; ++j) {
                            const auto [want, magnitudes] = directSum(taps.data() + n, x.data() + stride * j, n);
                            outside += std::abs(widen(y[j]) - want) > roundingBound(n, magnitudes) ? 1UZ : 0UZ;
                        }
                    }
                }
            }
            expect(eq(outside, 0UZ)) << decltype(c)::name();
        });
    };

    "dotArms is the direct sum of the run against each arm"_test = [] {
        forEachCombo([](auto c) {
            using S      = typename decltype(c)::Sample;
            using H      = typename decltype(c)::Tap;
            using Output = typename gr::filter::detail::PolyphaseTraits<S, H>::Output;

            constexpr std::size_t kArms   = 6UZ;
            constexpr std::size_t kFirst  = 1UZ;
            std::size_t           outside = 0UZ;
            for (const std::size_t n : kArmLengths) {
                const std::vector<H>            taps = noise<H>(kArms * n, 17U);
                const gr::filter::TapBank<S, H> bank(std::span<const H>(taps), n);
                const std::vector<S>            x = noise<S>(n, 19U);

                std::array<Output, 4UZ> y{};
                const auto              check = [&](std::size_t blended) {
                    for (std::size_t a = 0UZ; a < blended; ++a) {
                        const auto [want, magnitudes] = directSum(taps.data() + (kFirst + a) * n, x.data(), n);
                        outside += std::abs(widen(y[a]) - want) > roundingBound(n, magnitudes) ? 1UZ : 0UZ;
                    }
                };
                gr::filter::dotArms<2UZ>(bank, kFirst, values(x), y.data());
                check(2UZ);
                gr::filter::dotArms<4UZ>(bank, kFirst, values(x), y.data());
                check(4UZ);
            }
            expect(eq(outside, 0UZ)) << decltype(c)::name();
        });
    };
};

int main() { /* tests are automatically registered and run */ }
