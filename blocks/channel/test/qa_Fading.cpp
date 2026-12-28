#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <numbers>
#include <span>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gnuradio-4.0/channel/Multipath.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

namespace {

using C = std::complex<float>;

template<typename Block>
[[nodiscard]] Block configured(gr::property_map settings) {
    Block block(std::move(settings));
    boost::ut::expect(block.check({}).has_value());
    return block;
}

/// A constant unit input makes the output of a single-tap channel the tap process itself.
[[nodiscard]] std::vector<C> tapProcess(const gr::property_map& settings, std::size_t nSamples) {
    auto                 block = configured<gr::blocks::channel::FadingChannel<C>>(settings);
    const std::vector<C> ones(nSamples, C(1.f, 0.f));
    std::vector<C>       out(nSamples);
    std::ignore = block.processBulk(std::span<const C>(ones), std::span<C>(out));
    return out;
}

[[nodiscard]] double meanPower(std::span<const C> x) {
    double total = 0.;
    for (const C v : x) {
        total += static_cast<double>(std::norm(v));
    }
    return total / static_cast<double>(x.size());
}

/// Normalized complex autocorrelation of the tap process at a lag in samples.
[[nodiscard]] double autocorrelationAt(std::span<const C> h, std::size_t lag) {
    std::complex<double> correlation{0., 0.};
    double               energy = 0.;
    for (std::size_t k = 0UZ; k + lag < h.size(); ++k) {
        const auto a = std::complex<double>(h[k + lag]);
        const auto b = std::complex<double>(h[k]);
        correlation += a * std::conj(b);
        energy += std::norm(b);
    }
    return std::abs(correlation) / energy;
}

/// J0 from its power series, sum_k (-1)^k (x/2)^{2k} / (k!)^2, summed until a term falls below 1e-16 of the
/// running sum. The test carries its own J0 because the C++17 special mathematical functions are optional in
/// practice: libc++ declares none of them. The arguments used here stay at or below pi, where fewer than
/// twenty terms reach the precision of a double.
[[nodiscard]] double besselJ0(double x) {
    const double quarterSquare = 0.25 * x * x;
    double       term          = 1.;
    double       sum           = 1.;
    for (int k = 1; k <= 64; ++k) {
        term *= -quarterSquare / static_cast<double>(k * k);
        sum += term;
        if (std::abs(term) <= 1e-16 * std::abs(sum)) {
            break;
        }
    }
    return sum;
}

/// The spread of the estimate comes from the random arrival angles and falls with the square root of their number. With
/// 256 angles each bound is more than three times that spread.
constexpr double kNearTenth   = 0.02; // at a lag of a tenth of 1/f_d
constexpr double kNearQuarter = 0.10; // at a lag of a quarter of 1/f_d

struct LiveChange {
    std::vector<C>       gains{};        ///< the tap process; `gains[before]` is the first sample at the new settings
    std::complex<double> beforeUpdate{}; ///< the tap gain at position `before`, read at the old settings
    std::complex<double> afterUpdate{};  ///< the same gain, read once the new settings have been applied
};

/// Runs a single-tap channel for `before` samples, applies `change` to the block while it runs, and runs `after`
/// more. A constant unit input makes the output the tap process itself.
[[nodiscard]] LiveChange liveChange(const gr::property_map& settings, const gr::property_map& change, std::size_t before, std::size_t after) {
    auto block = configured<gr::blocks::channel::FadingChannel<C>>(settings);
    block.start(); // only a running block retunes; before that a settings change draws a new realization

    LiveChange result;
    result.gains.resize(before + after);
    const std::vector<C> ones(std::max(before, after), C(1.f, 0.f));
    std::ignore = block.processBulk(std::span<const C>(ones.data(), before), std::span<C>(result.gains.data(), before));

    result.beforeUpdate = block.currentGains().front();
    std::ignore         = gr::testing::setAndApply(block, change);
    result.afterUpdate  = block.currentGains().front();

    std::ignore = block.processBulk(std::span<const C>(ones.data(), after), std::span<C>(result.gains.data() + before, after));
    return result;
}

} // namespace

const boost::ut::suite<"fading channel"> fadingTests = [] {
    using namespace boost::ut;
    using gr::blocks::channel::FadingChannel;

    constexpr double fs = 10'000.;
    constexpr double fd = 50.;

    const gr::property_map kSingleTap{{"sample_rate", static_cast<float>(fs)}, //
        {"delays", std::vector<gr::Size_t>{0U}}, {"powers_db", std::vector<double>{0.0}}, {"max_doppler", fd}, {"seed", std::uint64_t(4)}};
    gr::property_map       manyAngles = kSingleTap;
    manyAngles["n_sinusoids"]         = gr::Size_t{256U};

    // Clarke's isotropic scattering gives a J0 autocorrelation; this is what makes the process a fading
    // channel rather than merely a random one
    "autocorrelation follows the Bessel envelope, Doppler 0 holds the gain, and the seed draws it"_test = [&] {
        const auto h = tapProcess(manyAngles, 100'000UZ);
        for (const auto& [lagFraction, bound] : {std::pair{0.1, kNearTenth}, std::pair{0.25, kNearQuarter}}) {
            const auto   lag      = static_cast<std::size_t>(std::llround(lagFraction / fd * fs));
            const double measured = autocorrelationAt(std::span<const C>(h), lag);
            const double bessel   = std::abs(besselJ0(2. * std::numbers::pi_v<double> * fd * static_cast<double>(lag) / fs));
            expect(lt(std::abs(measured - bessel), bound)) << std::format("lag {:.2f}/f_d: measured {:.4f}, J0 {:.4f}", lagFraction, measured, bessel);
        }

        gr::property_map frozen = kSingleTap;
        frozen["max_doppler"]   = 0.0;
        const auto held         = tapProcess(frozen, 4096UZ);
        expect(std::ranges::all_of(held, [&held](C gain) { return gain == held.front(); })) << "Doppler 0 holds the gain";
        gr::property_map other = frozen;
        other["seed"]          = std::uint64_t(5);
        expect(tapProcess(other, 1UZ).front() != held.front()) << "another seed draws another gain";
    };

    "a Doppler set on a running channel keeps the gain reached and is the rate the process then follows"_test = [&] {
        constexpr std::size_t kBefore    = 1000UZ; // not a multiple of the 256-sample phasor restore interval
        constexpr std::size_t kMeasured  = 100'000UZ;
        constexpr double      kUnchanged = 1e-9; // the tap carries unit mean power
        constexpr double      twoPi      = 2. * std::numbers::pi_v<double>;
        const double          newFd      = 2. * fd;

        const auto run = liveChange(manyAngles, {{"max_doppler", newFd}}, kBefore, kMeasured);
        expect(lt(std::abs(run.afterUpdate - run.beforeUpdate), kUnchanged)) << "the change keeps the gain it had reached";
        const std::span<const C> after(run.gains.data() + kBefore, kMeasured);

        for (const auto& [lagFraction, bound] : {std::pair{0.1, kNearTenth}, std::pair{0.25, kNearQuarter}}) {
            const auto   lag      = static_cast<std::size_t>(std::llround(lagFraction / newFd * fs));
            const double measured = autocorrelationAt(after, lag);
            const double atNew    = std::abs(besselJ0(twoPi * newFd * static_cast<double>(lag) / fs));
            expect(lt(std::abs(measured - atNew), bound)) << std::format("lag {:.2f}/f_d: measured {:.4f}, J0 at the new Doppler {:.4f}", lagFraction, measured, atNew);
        }

        gr::property_map rician = kSingleTap; // the line of sight has a phase of its own
        rician["k_factor"]      = 4.0;
        const auto retuned      = liveChange(rician, {{"max_doppler", newFd}}, kBefore, 1UZ);
        expect(lt(std::abs(retuned.afterUpdate - retuned.beforeUpdate), kUnchanged)) << "a Rician tap keeps its gain too";
    };

    // A line of sight does not shift the mean: it rotates at its own Doppler, so it averages away like the
    // diffuse part. What it changes is the steadiness of the envelope. For a Rayleigh tap |h|^2 is
    // exponential and its variance equals its mean squared; a Rician tap of factor K has variance
    // (1 + 2K)/(1 + K)^2, so a strong line flattens the deep fades out.
    "a Rician factor steadies the envelope by its stated law"_test = [&] {
        const auto varianceOfPower = [](std::span<const C> h) {
            const double mean = meanPower(h);
            double       sum  = 0.;
            for (const C v : h) {
                const double d = static_cast<double>(std::norm(v)) - mean;
                sum += d * d;
            }
            return sum / static_cast<double>(h.size());
        };

        for (const double k : {0., 4., 10.}) {
            gr::property_map settings = kSingleTap;
            settings["k_factor"]      = k;
            const auto   h            = tapProcess(settings, 400'000UZ);
            const double measured     = varianceOfPower(std::span<const C>(h));
            const double expected     = (1. + 2. * k) / ((1. + k) * (1. + k));
            expect(lt(std::abs(measured - expected), 0.15)) << std::format("K = {:.0f}: measured {:.4f}, expected {:.4f}", k, measured, expected);
            expect(lt(std::abs(meanPower(h) - 1.0), 0.05)) << "a Rician tap still carries the profile's power";
        }
    };

    "profiles normalize to unit total power"_test = [&] {
        const gr::property_map twoTap{{"sample_rate", static_cast<float>(fs)}, //
            {"delays", std::vector<gr::Size_t>{0U, 3U}}, {"powers_db", std::vector<double>{0.0, -3.0}}, {"max_doppler", fd}, {"seed", std::uint64_t(9)}};

        auto                 block = configured<FadingChannel<C>>(twoTap);
        const std::vector<C> impulseFree(200'000UZ, C(1.f, 0.f));
        std::vector<C>       out(impulseFree.size());
        std::ignore = block.processBulk(std::span<const C>(impulseFree), std::span<C>(out));
        // both taps see the same constant input, so the output power is the sum of the tap powers plus their
        // cross terms, which average away over many coherence times
        expect(lt(std::abs(meanPower(std::span<const C>(out)) - 1.0), 0.1)) << std::format("normalized two-tap power {:g}", meanPower(std::span<const C>(out)));
        expect(gt(std::abs(out[3] - out[2]), 5.f * std::abs(out[2] - out[0]))) << "the second path starts three samples after the first";
    };

    "delays that do not ascend and tables of two lengths are refused, naming the setting"_test = [] {
        const auto refusedKeyOf = [](std::vector<gr::Size_t> delays, std::vector<double> powers) {
            FadingChannel<C> block({{"delays", std::move(delays)}, {"powers_db", std::move(powers)}});
            const auto       initialized = block.check({});
            return initialized.has_value() || initialized.error().empty() ? std::string{} : initialized.error().front().key;
        };
        expect(eq(refusedKeyOf({}, {}), std::string("delays")));
        expect(eq(refusedKeyOf({3U, 3U}, {0.0, 0.0}), std::string("delays")));
        expect(eq(refusedKeyOf({0U, 1U}, {0.0}), std::string("powers_db")));
    };
};

int main() { /* not needed for UT */ }
