#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <random>
#include <span>
#include <type_traits>
#include <vector>

#include <gnuradio-4.0/algorithm/sync/MmseInterpolator.hpp>

// The interpolator takes exactly the two real and two complex floating-point types, and computes in their real scalar.
static_assert(gr::sync::InterpolatorSample<float> && gr::sync::InterpolatorSample<double>);
static_assert(gr::sync::InterpolatorSample<std::complex<float>> && gr::sync::InterpolatorSample<std::complex<double>>);
static_assert(!gr::sync::InterpolatorSample<int> && !gr::sync::InterpolatorSample<long double> && !gr::sync::InterpolatorSample<std::complex<long double>>);
static_assert(std::is_same_v<gr::sync::detail::InterpolatorScalar<float>::type, float> && std::is_same_v<gr::sync::detail::InterpolatorScalar<double>::type, double>);
static_assert(std::is_same_v<gr::sync::detail::InterpolatorScalar<std::complex<float>>::type, float> && std::is_same_v<gr::sync::detail::InterpolatorScalar<std::complex<double>>::type, double>);

namespace {

using gr::sync::mmseCorrelation;
using gr::sync::mmseDifferentiatorTaps;
using gr::sync::MmseInterpolatorBank;
using gr::sync::mmseTaps;

using CD = std::complex<double>;

constexpr double kPi = std::numbers::pi;

/// @brief `H(w) = sum_k h_k exp(-j w d_k)` with `d_k = k - L/2`, the response the objective fits.
[[nodiscard]] CD responseOf(std::span<const double> taps, double frequency) {
    const double center = 0.5 * static_cast<double>(taps.size());
    CD           acc{};
    for (std::size_t k = 0UZ; k < taps.size(); ++k) {
        acc += taps[k] * std::polar(1.0, -2.0 * kPi * frequency * (static_cast<double>(k) - center));
    }
    return acc;
}

[[nodiscard]] double maxAbsolute(std::span<const double> values) {
    double worst = 0.0;
    for (double v : values) {
        worst = std::max(worst, std::abs(v));
    }
    return worst;
}

/// @brief A real signal whose spectrum is exactly zero above 0.24 cycles/sample, evaluable at any real position.
class BandLimitedSignal {
public:
    explicit BandLimitedSignal(std::uint32_t seed) {
        std::mt19937                           rng(seed);
        std::uniform_real_distribution<double> phase(0.0, 2.0 * kPi);
        double                                 power = 0.0;
        for (std::size_t i = 0UZ; i < kTones; ++i) {
            _frequency[i] = 0.02 + 0.22 * static_cast<double>(i) / static_cast<double>(kTones - 1UZ);
            _phase[i]     = phase(rng);
            _amplitude[i] = 1.0 / (1.0 + static_cast<double>(i));
            power += 0.5 * _amplitude[i] * _amplitude[i];
        }
        const double scale = 1.0 / std::sqrt(power); // unit RMS, so an absolute error is a relative one
        for (double& a : _amplitude) {
            a *= scale;
        }
    }

    [[nodiscard]] double at(double t) const {
        double sum = 0.0;
        for (std::size_t i = 0UZ; i < kTones; ++i) {
            sum += _amplitude[i] * std::cos(2.0 * kPi * _frequency[i] * t + _phase[i]);
        }
        return sum;
    }

private:
    static constexpr std::size_t kTones             = 12UZ;
    double                       _frequency[kTones] = {};
    double                       _phase[kTones]     = {};
    double                       _amplitude[kTones] = {};
};

} // namespace

const boost::ut::suite<"mmse interpolator"> mmseTests = [] {
    using namespace boost::ut;

    "the interpolated sample sits at i + L/2 - 1 + mu"_test = [] {
        // The test that pins the delay convention. Everything downstream, every tag this feeds,
        // moves by one input sample if the window is booked one sample later.
        const BandLimitedSignal    signal(11U);
        const MmseInterpolatorBank bank(8, 128, 0.25, false);

        std::vector<double> samples(64);
        for (std::size_t n = 0UZ; n < samples.size(); ++n) {
            samples[n] = signal.at(static_cast<double>(n));
        }
        constexpr std::size_t kStart = 20UZ;

        for (double mu : {0.0, 0.3, 0.7}) {
            const double interpolated = bank.interpolate(samples.data() + kStart, bank.row(mu));
            const double atConvention = signal.at(static_cast<double>(kStart) + 3.0 + mu);
            expect(lt(std::abs(interpolated - atConvention), 1.0e-3)) << std::format("mu={:.2f}: {:+.8f} against the exact {:+.8f}", mu, interpolated, atConvention);
        }
        expect(lt(std::abs(bank.interpolate(samples.data() + kStart, bank.row(0.0)) - samples[kStart + 3UZ]), 1.0e-10)) << "at mu = 0 it is sample selection, exactly";
        expect(eq(bank.delay(), 3UZ)) << "which is L/2 - 1";
    };

    "the response error and the band-edge droop are the measured tables"_test = [] {
        struct AccuracyRow {
            int    nTaps    = 0;
            double band     = 0.0;
            double expected = 0.0;
        };
        constexpr AccuracyRow kAccuracy[] = {{6, 0.25, 6.94e-03}, {6, 1.0 / 3.0, 5.02e-02}, {8, 0.25, 1.20e-03}, {8, 1.0 / 3.0, 1.69e-02}, {12, 0.25, 3.56e-05}, {12, 1.0 / 3.0, 1.90e-03}};

        for (const AccuracyRow& row : kAccuracy) {
            double worst   = 0.0;
            double worstMu = 0.0;
            for (int i = 0; i <= 32; ++i) {
                const double              mu   = static_cast<double>(i) / 32.0;
                const std::vector<double> taps = mmseTaps(row.nTaps, row.band, mu).value();
                double                    here = 0.0;
                for (int j = 0; j <= 200; ++j) {
                    const double frequency = row.band * static_cast<double>(j) / 200.0;
                    here                   = std::max(here, std::abs(responseOf(taps, frequency) - std::polar(1.0, 2.0 * kPi * frequency * mu)));
                }
                if (here > worst) {
                    worst   = here;
                    worstMu = mu;
                }
            }
            expect(lt(std::abs(worst / row.expected - 1.0), 0.05)) << std::format("L={} B={:.4f}: {:.3e} against {:.3e}", row.nTaps, row.band, worst, row.expected);
            expect(approx(worstMu, 0.5, 1.0e-9)) << "and the worst mu is 0.5, in every case";
        }

        struct DroopRow {
            double frequency = 0.0;
            double magnitude = 0.0;
        };
        constexpr DroopRow kDroop[] = {{0.25, 0.99880}, {0.30, 0.97537}, {0.35, 0.88920}, {0.40, 0.69761}, {0.45, 0.38821}};

        const std::vector<double> half = mmseTaps(8, 0.25, 0.5).value();
        for (const DroopRow& row : kDroop) {
            expect(approx(std::abs(responseOf(half, row.frequency)), row.magnitude, 1.0e-4)) << std::format("|H({:.2f})| = {:.5f}", row.frequency, std::abs(responseOf(half, row.frequency)));
        }
        // At two samples per symbol and rolloff 0.35 the signal's own band edge is 0.3375, where
        // the interpolator is 0.73 dB down.
        const double atTwoSamplesPerSymbol = std::abs(responseOf(half, 0.3375));
        expect(lt(20.0 * std::log10(atTwoSamplesPerSymbol), -0.7)) << std::format("|H(0.3375)| = {:.5f}, {:.2f} dB", atTwoSamplesPerSymbol, 20.0 * std::log10(atTwoSamplesPerSymbol));
        expect(gt(20.0 * std::log10(atTwoSamplesPerSymbol), -0.8));
    };

    "the differentiator differentiates"_test = [] {
        const MmseInterpolatorBank bank(8, 128, 0.25, true);
        for (double frequency : {0.05, 0.10, 0.20}) {
            std::vector<double> samples(64);
            for (std::size_t n = 0UZ; n < samples.size(); ++n) {
                samples[n] = std::cos(2.0 * kPi * frequency * static_cast<double>(n) + 0.4);
            }
            for (double mu : {0.0, 0.25, 0.5, 0.75}) {
                constexpr std::size_t kStart   = 20UZ;
                const double          position = static_cast<double>(kStart) + 3.0 + mu;
                const double          slope    = bank.differentiate(samples.data() + kStart, bank.row(mu));
                // d/dn cos(2 pi f n + phi) = 2 pi f cos(2 pi f n + phi + pi/2)
                const double expected = 2.0 * kPi * frequency * std::cos(2.0 * kPi * frequency * position + 0.4 + kPi / 2.0);
                expect(lt(std::abs(slope - expected), 0.01 * 2.0 * kPi * frequency)) << std::format("f={:.2f} mu={:.2f}: {:+.6f} against {:+.6f}", frequency, mu, slope, expected);
            }
        }
    };

    "the bank is the same solve, reversed, on a grid of 129 rows"_test = [] {
        const MmseInterpolatorBank bank(8, 128, 0.25, true);
        expect(eq(bank.size(), 8UZ));
        expect(eq(bank.steps(), 128UZ));
        expect(that % bank.hasDerivative());

        // The bank and mmseTaps are separately compiled copies of one solve. They round apart where the compiler fuses
        // a multiply and a subtraction in one copy and not in the other. R's condition number leaves each double solve
        // about eleven significant digits of the row's largest tap, and the two agree within 2e-11 times that tap. The
        // stored float adds up to half a float step of the tap.
        constexpr double kHalfStep = 0.5 * static_cast<double>(std::numeric_limits<float>::epsilon());
        for (std::size_t row : {0UZ, 1UZ, 32UZ, 64UZ, 100UZ, 128UZ}) {
            const double                 mu          = static_cast<double>(row) / 128.0;
            const std::vector<double>    reference   = mmseTaps(8, 0.25, mu).value();
            const std::vector<double>    slope       = mmseDifferentiatorTaps(8, 0.25, mu).value();
            const std::span<const float> stored      = bank.tapsFor(row);
            const std::span<const float> storedSlope = bank.derivativeTapsFor(row);
            const double                 solveBound  = 2.0e-11 * maxAbsolute(reference);
            const double                 slopeBound  = 2.0e-11 * maxAbsolute(slope);
            for (std::size_t k = 0UZ; k < 8UZ; ++k) {
                const double tap      = reference[7UZ - k];
                const double slopeTap = slope[7UZ - k];
                expect(le(std::abs(static_cast<double>(stored[k]) - tap), solveBound + kHalfStep * std::abs(tap))) << std::format("row {} tap {}: the bank holds the solve reversed, {:.9g} against {:.9g}", row, k, stored[k], tap);
                expect(le(std::abs(static_cast<double>(storedSlope[k]) - slopeTap), slopeBound + kHalfStep * std::abs(slopeTap))) << std::format("row {} tap {}: and the differentiator's, {:.9g} against {:.9g}", row, k, storedSlope[k], slopeTap);
            }
        }

        expect(eq(bank.row(0.0), 0UZ));
        expect(eq(bank.row(1.0), 128UZ));
        expect(eq(bank.row(0.5), 64UZ));
        expect(eq(bank.row(0.5 + 1.0 / 512.0), 64UZ)) << "round to nearest, so the quantization error never exceeds half a step";
        expect(eq(bank.row(0.5 + 3.0 / 512.0), 65UZ));
        expect(eq(bank.row(-0.3), 0UZ)) << "outside [0,1] is a caller error and is clamped, never wrapped";
        expect(eq(bank.row(1.7), 128UZ));
        expect(eq(bank.row(0.5 + 1.0 / 256.0), 65UZ)) << "a tie goes up";
        expect(eq(bank.row(std::numeric_limits<double>::quiet_NaN()), 0UZ));
    };

    "degenerate designs throw"_test = [] {
        expect(!mmseTaps(7, 0.25, 0.5).has_value()) << "an odd tap count has no center pair to straddle";
        expect(!mmseTaps(0, 0.25, 0.5).has_value());
        expect(!mmseTaps(8, 0.0, 0.5).has_value());
        expect(!mmseTaps(8, 0.5, 0.5).has_value()) << "the whole band is not a design band";
        expect(!mmseDifferentiatorTaps(7, 0.25, 0.5).has_value() && !mmseCorrelation(8, 0.5).has_value()) << "the differentiator and the matrix refuse the same";
        expect(throws<std::invalid_argument>([] { (void)MmseInterpolatorBank(7, 128, 0.25); })) << "a bank refuses the design as its constructor's exception";
        expect(throws<std::invalid_argument>([] { (void)MmseInterpolatorBank(8, 100, 0.25); })) << "nSteps must be a power of two";
        expect(nothrow([] { (void)MmseInterpolatorBank(12, 256, 1.0 / 3.0); }));
    };
};

int main() { /* tests are automatically registered and run */ }
