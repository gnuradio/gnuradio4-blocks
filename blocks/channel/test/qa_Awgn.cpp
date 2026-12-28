#include <boost/ut.hpp>

#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <functional>
#include <numeric>
#include <span>
#include <tuple>
#include <vector>

#include <gnuradio-4.0/channel/Awgn.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

namespace {

template<typename T>
[[nodiscard]] gr::blocks::channel::AwgnChannel<T> makeChannel(double noisePower, std::uint64_t seed) {
    gr::blocks::channel::AwgnChannel<T> block({{"noise_power", noisePower}, {"seed", seed}});
    boost::ut::expect(block.check({}).has_value());
    return block;
}

template<typename T>
[[nodiscard]] std::vector<T> processed(gr::blocks::channel::AwgnChannel<T>& block, const std::vector<T>& input) {
    std::vector<T> out(input.size());
    std::ignore = block.processBulk(std::span<const T>(input), std::span<T>(out));
    return out;
}

/// Runs a zero input through the block, so the output IS the noise.
template<typename T>
[[nodiscard]] std::vector<T> noiseOnly(double noisePower, std::uint64_t seed, std::size_t nSamples) {
    auto block = makeChannel<T>(noisePower, seed);
    return processed(block, std::vector<T>(nSamples, T{}));
}

[[nodiscard]] double meanPower(std::span<const float> x) {
    return std::transform_reduce(x.begin(), x.end(), 0.0, std::plus{}, [](float v) { return static_cast<double>(v) * static_cast<double>(v); }) / static_cast<double>(x.size());
}

[[nodiscard]] double meanPower(std::span<const std::complex<float>> x) {
    return std::transform_reduce(x.begin(), x.end(), 0.0, std::plus{}, [](std::complex<float> v) { return static_cast<double>(std::norm(v)); }) / static_cast<double>(x.size());
}

} // namespace

const boost::ut::suite<"AwgnChannel"> awgnTests = [] {
    using namespace boost::ut;
    using C = std::complex<float>;

    // The setting is the mean power of what is added, and means the same for both sample types. The bounds are five
    // standard deviations or more of each estimate over kLong samples.
    "the noise has the set power in independent parts, follows the seed and adds to the input"_test = [] {
        constexpr std::size_t kLong = 200'000UZ;
        for (const double power : {0.01, 4.0}) {
            const double real    = meanPower(noiseOnly<float>(power, 7ULL, kLong));
            const double complex = meanPower(noiseOnly<C>(power, 7ULL, kLong));
            expect(lt(std::abs(real / power - 1.0), 0.02)) << std::format("real: wanted {}, measured {:g}", power, real);
            expect(lt(std::abs(complex / power - 1.0), 0.02)) << std::format("complex: wanted {}, measured {:g}", power, complex);
        }

        double inPhase = 0., quadrature = 0., cross = 0.;
        for (const C v : noiseOnly<C>(1.0, 7ULL, kLong)) {
            inPhase += static_cast<double>(v.real()) * static_cast<double>(v.real());
            quadrature += static_cast<double>(v.imag()) * static_cast<double>(v.imag());
            cross += static_cast<double>(v.real()) * static_cast<double>(v.imag());
        }
        expect(lt(std::abs(cross) / std::sqrt(inPhase * quadrature), 0.02)) << "the two parts are uncorrelated";
        expect(lt(std::abs(inPhase / quadrature - 1.0), 0.03)) << "and hold half the power each";
        expect(noiseOnly<C>(1.0, 8ULL, 64UZ) != noiseOnly<C>(1.0, 7ULL, 64UZ)) << "another seed is other noise";

        const std::vector<C> ones(kLong, C(1.f, -0.f));
        auto                 noisy = makeChannel<C>(0.1, 5ULL);
        expect(lt(std::abs(meanPower(processed(noisy, ones)) / 1.1 - 1.0), 0.02)) << "the noise adds to the input";
        auto                 off    = makeChannel<C>(0.0, 3ULL);
        const std::vector<C> copied = processed(off, ones);
        expect(copied == ones && std::signbit(copied.front().imag())) << "power 0 copies the input, a negative zero included";
    };

    "a noise power set on a running block is the power of the samples that follow"_test = [] {
        auto                 block = makeChannel<C>(1.0, 4ULL);
        const std::vector<C> zeros(20'000UZ, C{});
        block.start();
        const double before = meanPower(processed(block, zeros));
        expect(gr::testing::setAndApply(block, {{"noise_power", 4.0}}).empty());
        const double after = meanPower(processed(block, zeros));
        expect(lt(std::abs(before - 1.0), 0.05)) << std::format("measured {:g}, set 1", before);
        expect(lt(std::abs(after / 4.0 - 1.0), 0.05)) << std::format("measured {:g}, set 4", after);
    };
};

int main() { /* not needed for UT */ }
