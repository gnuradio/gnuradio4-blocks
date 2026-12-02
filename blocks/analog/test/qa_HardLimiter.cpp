#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cfenv>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <random>
#include <span>
#include <tuple>
#include <vector>

#include <gnuradio-4.0/analog/HardLimiter.hpp>

namespace {

#if defined(FE_DIVBYZERO) && defined(FE_OVERFLOW)
constexpr int kWatchedFlags = FE_DIVBYZERO | FE_OVERFLOW;
#else
constexpr int kWatchedFlags = 0; // a target without floating-point flags, such as WebAssembly
#endif

/// @brief Finite samples: every pair of parts from the signed zeros, one, the smallest subnormal and the smallest and
/// largest normals of either sign, then random finite bit patterns and Gaussian noise.
[[nodiscard]] std::vector<std::complex<float>> finiteSamples() {
    using L                                = std::numeric_limits<float>;
    const std::array<float, 10UZ>    parts = {0.f, -0.f, 1.f, -1.f, L::denorm_min(), -L::denorm_min(), L::min(), -L::min(), L::max(), -L::max()};
    std::vector<std::complex<float>> samples;
    for (const float re : parts) {
        for (const float im : parts) {
            samples.emplace_back(re, im);
        }
    }
    std::mt19937                                 rng(20261103U);
    std::uniform_int_distribution<std::uint32_t> bits;
    std::normal_distribution<float>              noise(0.f, 0.3f);
    while (samples.size() < 8192UZ) {
        const std::complex<float> pattern(std::bit_cast<float>(bits(rng)), std::bit_cast<float>(bits(rng)));
        if (std::isfinite(pattern.real()) && std::isfinite(pattern.imag())) {
            samples.push_back(pattern);
        }
        samples.emplace_back(noise(rng), noise(rng));
    }
    return samples;
}

/// @brief The number of float steps between `a` and `b`, the two zeros one value.
[[nodiscard]] std::int64_t floatSteps(float a, float b) {
    const auto ordered = [](float x) {
        const std::int32_t bits = std::bit_cast<std::int32_t>(x);
        return bits < 0 ? -std::int64_t{bits & 0x7fffffff} : std::int64_t{bits};
    };
    return std::abs(ordered(a) - ordered(b));
}

/// @brief The block's output for `in`, through its bulk function in pieces of `chunk` samples.
[[nodiscard]] std::vector<std::complex<float>> limit(const std::vector<std::complex<float>>& in, std::size_t chunk) {
    gr::blocks::analog::HardLimiter<std::complex<float>> block;
    std::vector<std::complex<float>>                     out(in.size());
    for (std::size_t base = 0UZ; base < in.size(); base += chunk) {
        const std::size_t count = std::min(chunk, in.size() - base);
        std::ignore             = block.processBulk(std::span<const std::complex<float>>(in).subspan(base, count), std::span<std::complex<float>>(out).subspan(base, count));
    }
    return out;
}

[[nodiscard]] bool sameBits(float a, float b) { return std::bit_cast<std::uint32_t>(a) == std::bit_cast<std::uint32_t>(b); }

} // namespace

const boost::ut::suite<"HardLimiter"> hardLimiterTests = [] {
    using namespace boost::ut;
    using gr::blocks::analog::HardLimiter;
    using CF = std::complex<float>;

    static_assert(gr::HasConstProcessOneFunction<HardLimiter<float>>, "the real form is stateless: may sit anywhere in a fused run");

    "every output has unit magnitude and the input's phase, from the subnormal range to the top of the float range"_test = [] {
        const float        tiny = std::numeric_limits<float>::denorm_min();
        const float        top  = std::numeric_limits<float>::max();
        std::vector<CF>    in;
        std::vector<float> magnitudes = {tiny, 3.f * tiny, 1e-40f, 1e-30f, 1e-20f, 1e-15f, 1e-6f, 0.001f, 0.5f, 1.0f, 42.0f, 1e12f, 1e15f, 1e20f, 1e30f, 1e38f, 0.5f * top};
        for (const float magnitude : magnitudes) {
            for (int step = 0; step < 16; ++step) {
                const float phase = static_cast<float>(step) * 0.3926991f - 3.0f;
                // a subnormal magnitude holds few bits: its parts are built, then the exact phase is read back
                in.emplace_back(magnitude * std::cos(phase), magnitude * std::sin(phase));
            }
        }
        in.emplace_back(top, top);
        in.emplace_back(-top, top);
        const std::vector<CF> out = limit(in, in.size());
        for (std::size_t i = 0UZ; i < in.size(); ++i) {
            const std::complex<double> wide(in[i]);
            if (wide == std::complex<double>{}) {
                continue; // a magnitude below the smallest subnormal rounds both parts to zero
            }
            const std::complex<double> unit(out[i]);
            expect(lt(std::abs(std::abs(unit) - 1.0), 3e-7)) << "unit magnitude within 3e-7, sample" << i;
            const std::complex<double> reference = wide / std::abs(wide);
            expect(lt(std::abs(unit - reference), 5e-7)) << "the phase is kept, sample" << i;
        }
    };

    "each part is within four float steps of the unit sample computed in double, and a zero sample gives zero"_test = [] {
        const std::vector<CF> samples       = finiteSamples();
        const std::vector<CF> out           = limit(samples, samples.size());
        std::size_t           doubleOutside = 0UZ;
        std::size_t           zeros         = 0UZ;
        for (std::size_t i = 0UZ; i < samples.size(); ++i) {
            if (samples[i] == CF{}) {
                zeros += static_cast<std::size_t>(out[i].real() != 0.f || out[i].imag() != 0.f);
                continue;
            }
            const std::complex<double> wide(samples[i]);
            const std::complex<double> unit = wide / std::abs(wide);
            doubleOutside += static_cast<std::size_t>(floatSteps(out[i].real(), static_cast<float>(unit.real())) > 4 || floatSteps(out[i].imag(), static_cast<float>(unit.imag())) > 4);
        }
        expect(eq(zeros, 0UZ)) << "zero samples with a nonzero output";
        expect(eq(doubleOutside, 0UZ)) << "samples more than four float steps from the double std result";
    };

    "any chunking gives the whole-span result, with an edge sample at each tile boundary"_test = [] {
        std::vector<CF> in  = finiteSamples();
        const float     nan = std::numeric_limits<float>::quiet_NaN();
        for (const std::size_t at : {std::size_t{0}, std::size_t{255}, std::size_t{256}, std::size_t{257}, std::size_t{511}, std::size_t{512}, in.size() - 1UZ}) {
            in[at] = (at % 2UZ == 0UZ) ? CF{0.f, 0.f} : CF{nan, 2.f};
        }
        const std::vector<CF> whole = limit(in, in.size());
        for (const std::size_t chunk : {std::size_t{1}, std::size_t{3}, std::size_t{255}, std::size_t{256}, std::size_t{257}, std::size_t{1000}}) {
            const std::vector<CF> pieces = limit(in, chunk);
            std::size_t           differ = 0UZ;
            for (std::size_t i = 0UZ; i < in.size(); ++i) {
                differ += static_cast<std::size_t>(!sameBits(pieces[i].real(), whole[i].real()) || !sameBits(pieces[i].imag(), whole[i].imag()));
            }
            expect(eq(differ, 0UZ)) << "samples that differ from the whole-span result, chunk" << chunk;
        }
        expect(eq(whole[0].real(), 0.f) && eq(whole[256].imag(), 0.f)) << "the zeros at tile starts";
    };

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

    "the real form is the signum"_test = [] {
        HardLimiter<float> block;
        expect(eq(block.processOne(0.f), 0.f));
        expect(eq(block.processOne(-0.f), 0.f));
        expect(eq(block.processOne(0.001f), 1.f));
        expect(eq(block.processOne(1e30f), 1.f));
        expect(eq(block.processOne(-0.001f), -1.f));
        expect(eq(block.processOne(-1e30f), -1.f));
    };
};

int main() { /* not needed for UT */ }
