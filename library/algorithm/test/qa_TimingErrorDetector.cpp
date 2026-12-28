#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <random>
#include <type_traits>
#include <vector>

#include <gnuradio-4.0/algorithm/sync/TimingErrorDetector.hpp>

// The detectors take exactly the two real and two complex floating-point types, and compute in their real scalar.
static_assert(gr::sync::TimingSample<float> && gr::sync::TimingSample<double>);
static_assert(gr::sync::TimingSample<std::complex<float>> && gr::sync::TimingSample<std::complex<double>>);
static_assert(!gr::sync::TimingSample<int> && !gr::sync::TimingSample<long double> && !gr::sync::TimingSample<std::complex<long double>>);
static_assert(std::is_same_v<gr::sync::detail::TimingScalarT<float>, float> && std::is_same_v<gr::sync::detail::TimingScalarT<double>, double>);
static_assert(std::is_same_v<gr::sync::detail::TimingScalarT<std::complex<float>>, float> && std::is_same_v<gr::sync::detail::TimingScalarT<std::complex<double>>, double>);

namespace {

using gr::sync::earlyLateError;
using gr::sync::earlyLateGain;
using gr::sync::gardnerError;
using gr::sync::gardnerGain;
using gr::sync::modifiedMuellerMullerError;
using gr::sync::modifiedMuellerMullerGain;
using gr::sync::muellerMullerError;
using gr::sync::muellerMullerGain;
using gr::sync::signalTimesSlopeError;
using gr::sync::signalTimesSlopeGain;
using gr::sync::signumTimesSlopeError;
using gr::sync::signumTimesSlopeGain;
using gr::sync::TimingDetector;
using gr::sync::zeroCrossingError;
using gr::sync::zeroCrossingGain;

using CD = std::complex<double>;

constexpr double kPi = std::numbers::pi;

/// @brief The raised-cosine channel pulse, `q(t)`, with the symbol period as the time unit.
[[nodiscard]] double raisedCosineAt(double t, double rolloff) { return gr::sync::raisedCosinePulse(t, rolloff); }

/// @brief `q'(t)` in the same units, by a four-point central difference the pulse is smooth enough for.
[[nodiscard]] double raisedCosineSlopeAt(double t, double rolloff) {
    constexpr double h = 1.0e-4;
    return (raisedCosineAt(t - 2.0 * h, rolloff) - 8.0 * raisedCosineAt(t - h, rolloff) //
               + 8.0 * raisedCosineAt(t + h, rolloff) - raisedCosineAt(t + 2.0 * h, rolloff)) /
           (12.0 * h);
}

enum class Modulation { Bpsk, Qpsk };

/**
 * @brief An ideal Nyquist channel sampled at a stated timing error, with everything a detector reads.
 *
 * `tau` is the timing error in symbol periods, positive when the estimate is early, so the sample is
 * taken at `(k - tau)T`. The pulse is evaluated directly rather than through a filter chain and an
 * interpolator, so the gains here are a property of the detectors and not of an interpolator's
 * band-edge droop.
 */
struct NyquistChannel {
    std::vector<CD> sample;    /// y[k]
    std::vector<CD> midpoint;  /// y[k-1/2]
    std::vector<CD> lookahead; /// y[k+1/2]
    std::vector<CD> slope;     /// y'[k], per symbol period, as the maximum-likelihood forms read it
    std::vector<CD> decision;  /// the nearest constellation point of y[k]

    static constexpr int kSpan = 40; /// symbols of pulse tail kept either side
};

[[nodiscard]] NyquistChannel makeChannel(std::size_t nSymbols, double rolloff, double tau, Modulation modulation, double amplitude, std::uint32_t seed) {
    std::mt19937    rng(seed);
    const double    half = amplitude * std::numbers::sqrt2 / 2.0;
    std::vector<CD> symbols(nSymbols);
    for (std::size_t k = 0UZ; k < nSymbols; ++k) {
        const std::uint64_t bits = rng();
        symbols[k]               = modulation == Modulation::Qpsk ? CD{(bits & 1U) != 0U ? half : -half, (bits & 2U) != 0U ? half : -half} //
                                                                  : CD{(bits & 1U) != 0U ? amplitude : -amplitude, 0.0};
    }

    const std::size_t   width = static_cast<std::size_t>(2 * NyquistChannel::kSpan + 1);
    std::vector<double> onGrid(width);
    std::vector<double> earlyGrid(width);
    std::vector<double> lateGrid(width);
    std::vector<double> slopeGrid(width);
    for (int n = -NyquistChannel::kSpan; n <= NyquistChannel::kSpan; ++n) {
        const std::size_t i = static_cast<std::size_t>(n + NyquistChannel::kSpan);
        onGrid[i]           = raisedCosineAt(static_cast<double>(n) - tau, rolloff);
        earlyGrid[i]        = raisedCosineAt(static_cast<double>(n) - 0.5 - tau, rolloff);
        lateGrid[i]         = raisedCosineAt(static_cast<double>(n) + 0.5 - tau, rolloff);
        slopeGrid[i]        = raisedCosineSlopeAt(static_cast<double>(n) - tau, rolloff);
    }

    NyquistChannel out;
    out.sample.assign(nSymbols, CD{});
    out.midpoint.assign(nSymbols, CD{});
    out.lookahead.assign(nSymbols, CD{});
    out.slope.assign(nSymbols, CD{});
    out.decision.assign(nSymbols, CD{});
    for (std::size_t k = static_cast<std::size_t>(NyquistChannel::kSpan); k + static_cast<std::size_t>(NyquistChannel::kSpan) < nSymbols; ++k) {
        CD on{};
        CD early{};
        CD late{};
        CD derivative{};
        for (int n = -NyquistChannel::kSpan; n <= NyquistChannel::kSpan; ++n) {
            const CD          symbol = symbols[k - static_cast<std::size_t>(n)];
            const std::size_t i      = static_cast<std::size_t>(n + NyquistChannel::kSpan);
            on += symbol * onGrid[i];
            early += symbol * earlyGrid[i];
            late += symbol * lateGrid[i];
            derivative += symbol * slopeGrid[i];
        }
        out.sample[k]    = on;
        out.midpoint[k]  = early;
        out.lookahead[k] = late;
        out.slope[k]     = derivative;
        // Sliced, not the transmitted symbol: a detector that needs decisions gets the ones a
        // receiver would have, so the S-curve folds back rather than running away beyond a quarter
        // symbol.
        out.decision[k] = modulation == Modulation::Qpsk ? CD{on.real() >= 0.0 ? half : -half, on.imag() >= 0.0 ? half : -half} //
                                                         : CD{on.real() >= 0.0 ? amplitude : -amplitude, 0.0};
    }
    return out;
}

[[nodiscard]] double errorAt(const NyquistChannel& channel, std::size_t k, TimingDetector detector) {
    switch (detector) {
    case TimingDetector::mueller_muller: return muellerMullerError(channel.sample[k], channel.sample[k - 1UZ], channel.decision[k], channel.decision[k - 1UZ]);
    case TimingDetector::modified_mueller_muller: return modifiedMuellerMullerError(channel.sample[k], channel.sample[k - 1UZ], channel.sample[k - 2UZ], channel.decision[k], channel.decision[k - 1UZ], channel.decision[k - 2UZ], 1.0e30);
    case TimingDetector::zero_crossing: return zeroCrossingError(channel.midpoint[k], channel.decision[k], channel.decision[k - 1UZ]);
    case TimingDetector::gardner: return gardnerError(channel.sample[k], channel.sample[k - 1UZ], channel.midpoint[k]);
    case TimingDetector::early_late: return earlyLateError(channel.sample[k], channel.midpoint[k], channel.lookahead[k]);
    // The clip is opened out so the gain measured here is the S-curve slope rather than the clip's.
    case TimingDetector::signal_times_slope_ml: return signalTimesSlopeError(channel.sample[k], channel.slope[k], 1.0e30);
    case TimingDetector::signum_times_slope_ml: return signumTimesSlopeError(channel.sample[k], channel.slope[k], 1.0e30);
    }
    return 0.0;
}

struct Statistics {
    double mean      = 0.0;
    double deviation = 0.0;
    double worst     = 0.0;
};

[[nodiscard]] Statistics statisticsOf(const NyquistChannel& channel, TimingDetector detector) {
    const std::size_t first      = static_cast<std::size_t>(NyquistChannel::kSpan) + 4UZ;
    double            sum        = 0.0;
    double            sumSquares = 0.0;
    double            worst      = 0.0;
    std::size_t       count      = 0UZ;
    for (std::size_t k = first; k + static_cast<std::size_t>(NyquistChannel::kSpan) < channel.sample.size(); ++k) {
        const double error = errorAt(channel, k, detector);
        sum += error;
        sumSquares += error * error;
        worst = std::max(worst, std::abs(error));
        ++count;
    }
    const double mean = sum / static_cast<double>(count);
    return {mean, std::sqrt(std::max(0.0, sumSquares / static_cast<double>(count) - mean * mean)), worst};
}

constexpr double kRolloffs[] = {0.22, 0.35, 0.50};
constexpr double kChord      = 0.02; /// the symmetric offset the S-curve slope is taken over

[[nodiscard]] const char* nameOf(TimingDetector detector) {
    switch (detector) {
    case TimingDetector::mueller_muller: return "M&M";
    case TimingDetector::modified_mueller_muller: return "modified M&M";
    case TimingDetector::zero_crossing: return "zero crossing";
    case TimingDetector::gardner: return "gardner";
    case TimingDetector::early_late: return "early-late";
    case TimingDetector::signal_times_slope_ml: return "signal x slope";
    case TimingDetector::signum_times_slope_ml: return "signum x slope";
    }
    return "?";
}

} // namespace

const boost::ut::suite<"timing error detectors"> timingDetectorTests = [] {
    using namespace boost::ut;

    "every gain function agrees with the channel it is quoted on"_test = [] {
        // The gain functions evaluate an expectation over the pulse; this measures the same quantity by running the
        // kernels over a modulated channel and taking the secant of the S-curve. Agreement across all seven is what
        // proves the two share a sign convention and a scale.
        constexpr TimingDetector kAll[] = {TimingDetector::mueller_muller, TimingDetector::modified_mueller_muller, TimingDetector::zero_crossing, //
            TimingDetector::gardner, TimingDetector::early_late, TimingDetector::signal_times_slope_ml, TimingDetector::signum_times_slope_ml};

        // The measurement is a mean over a finite draw, so its own error sets the tolerance. The blind forms on BPSK at
        // the smallest rolloff are the noisiest: over fifty seeds this length leaves them within 3.7%.
        constexpr std::size_t kSymbols = 60000UZ;
        for (double rolloff : kRolloffs) {
            for (Modulation modulation : {Modulation::Bpsk, Modulation::Qpsk}) {
                // The signum form is the one gain that scales with the constellation's mean axis magnitude rather
                // than with its power, and a real-valued symbol leaves the imaginary term of the kernel at zero.
                const double axis   = modulation == Modulation::Qpsk ? std::numbers::sqrt2 / 2.0 : 0.5;
                const auto   gainOf = [rolloff, axis](TimingDetector detector) {
                    switch (detector) {
                    case TimingDetector::mueller_muller: return muellerMullerGain(rolloff);
                    case TimingDetector::modified_mueller_muller: return modifiedMuellerMullerGain(rolloff);
                    case TimingDetector::zero_crossing: return zeroCrossingGain(rolloff);
                    case TimingDetector::gardner: return gardnerGain(rolloff);
                    case TimingDetector::early_late: return earlyLateGain(rolloff);
                    case TimingDetector::signal_times_slope_ml: return signalTimesSlopeGain(rolloff);
                    case TimingDetector::signum_times_slope_ml: return signumTimesSlopeGain(rolloff, axis);
                    }
                    return 0.0;
                };
                const NyquistChannel forward  = makeChannel(kSymbols, rolloff, +kChord, modulation, 1.0, 5150U);
                const NyquistChannel backward = makeChannel(kSymbols, rolloff, -kChord, modulation, 1.0, 5150U);

                for (TimingDetector detector : kAll) {
                    const double measured = (statisticsOf(forward, detector).mean - statisticsOf(backward, detector).mean) / (2.0 * kChord);
                    const double stated   = gainOf(detector);
                    const double error    = std::abs(measured - stated) / stated;
                    expect(lt(error, 0.05)) << std::format("{} {} rolloff {}: measured {:.5f} against the stated {:.5f}", nameOf(detector), modulation == Modulation::Qpsk ? "QPSK" : "BPSK", rolloff, measured, stated);
                }
            }
        }
    };

    "the gains that reach a closed form hit it exactly"_test = [] {
        // Anchors that hold whatever the channel does: two limits of the zero-crossing gain, the linearity of the
        // maximum-likelihood form in the excess bandwidth, and the identity between Gardner and early-late.
        expect(approx(zeroCrossingGain(0.0), 8.0 / kPi, 1.0e-8)) << "sinc leaves 8/pi";
        expect(approx(zeroCrossingGain(1.0), 3.0, 1.0e-7)) << "and full excess bandwidth leaves exactly 3";

        for (double rolloff : {0.0, 0.13, 0.35, 0.5, 0.77, 1.0}) {
            expect(approx(signalTimesSlopeGain(rolloff), kPi * kPi * rolloff / 4.0, 1.0e-15)) << std::format("rolloff {}", rolloff);
            expect(approx(earlyLateGain(rolloff), gardnerGain(rolloff), 1.0e-15)) << std::format("rolloff {}: one S-curve, one gain", rolloff);
            expect(approx(gardnerGain(rolloff, 4.0), 4.0 * gardnerGain(rolloff), 1.0e-12)) << "and the blind gains carry the symbol power";
        }

        // A pulse confined to the Nyquist band carries no timing line for a detector that reads no decisions.
        expect(eq(gardnerGain(0.0), 0.0));
        expect(eq(earlyLateGain(0.0), 0.0));
        expect(eq(signalTimesSlopeGain(0.0), 0.0));
        // Taking a sign is itself a decision, so that one form keeps its gain there.
        expect(approx(signumTimesSlopeGain(0.0, 1.0), kPi * kPi / 3.0, 1.0e-15));
    };

    "the sign is the one the loop needs"_test = [] {
        // The wrong sign makes the loop diverge. The gain case checks the sign of the two slope forms.
        for (const double tau : {0.02, 0.2, 0.4}) {
            const NyquistChannel early = makeChannel(8000UZ, 0.35, +tau, Modulation::Qpsk, 1.0, 77U);
            const NyquistChannel late  = makeChannel(8000UZ, 0.35, -tau, Modulation::Qpsk, 1.0, 77U);
            for (TimingDetector detector : {TimingDetector::mueller_muller, TimingDetector::modified_mueller_muller, TimingDetector::zero_crossing, TimingDetector::gardner, TimingDetector::early_late}) {
                expect(gt(statisticsOf(early, detector).mean, 0.0)) << std::format("{}: E[e] at tau = +{} is positive", nameOf(detector), tau);
                expect(lt(statisticsOf(late, detector).mean, 0.0)) << std::format("{}: E[e] at tau = -{} is negative", nameOf(detector), tau);
            }
        }
    };

    "self-noise, including the exact zero that makes M&M the default where decisions exist"_test = [] {
        for (Modulation modulation : {Modulation::Bpsk, Modulation::Qpsk}) {
            const NyquistChannel channel = makeChannel(20000UZ, 0.35, 0.0, modulation, 1.0, 5150U);

            for (TimingDetector detector : {TimingDetector::mueller_muller, TimingDetector::modified_mueller_muller}) {
                const Statistics statistics = statisticsOf(channel, detector);
                expect(lt(statistics.worst, 1.0e-6)) << std::format("{}: every single-symbol error is zero on an ideal Nyquist channel with correct decisions, worst {:.3g}", nameOf(detector), statistics.worst);
            }

            const double gardner  = statisticsOf(channel, TimingDetector::gardner).deviation;
            const double crossing = statisticsOf(channel, TimingDetector::zero_crossing).deviation;
            expect(lt(std::abs(gardner - crossing), 1.0e-9)) << "Gardner and zero crossing coincide exactly at tau = 0 with correct decisions, so their raw self-noise is the same number";

            const double earlyLate = statisticsOf(channel, TimingDetector::early_late).deviation;
            expect(gt(earlyLate / gardner, 3.2)) << std::format("early-late costs {:.2f}x Gardner's self-noise for an identical S-curve", earlyLate / gardner);
            expect(lt(earlyLate / gardner, 3.4));
        }
    };

    "Gardner and early-late are blind, and M&M is not"_test = [] {
        const NyquistChannel channel = makeChannel(4000UZ, 0.35, 0.05, Modulation::Qpsk, 1.0, 5150U);
        const double         gardner = statisticsOf(channel, TimingDetector::gardner).mean;
        const double         late    = statisticsOf(channel, TimingDetector::early_late).mean;
        const double         muller  = statisticsOf(channel, TimingDetector::mueller_muller).mean;

        double mullerDrift = 0.0;
        for (const double angle : {1.0, 2.5}) {
            const CD       rotation = std::polar(1.0, angle);
            NyquistChannel rotated  = channel;
            for (CD& v : rotated.sample) {
                v *= rotation;
            }
            for (CD& v : rotated.midpoint) {
                v *= rotation;
            }
            for (CD& v : rotated.lookahead) {
                v *= rotation;
            }
            // The decisions are left unrotated, as they stand before a carrier loop runs.
            expect(lt(std::abs(statisticsOf(rotated, TimingDetector::gardner).mean - gardner), 1.0e-6)) << "a common rotation leaves Re{(u-v)conj(w)} unchanged";
            expect(lt(std::abs(statisticsOf(rotated, TimingDetector::early_late).mean - late), 1.0e-6));
            mullerDrift = std::max(mullerDrift, std::abs(statisticsOf(rotated, TimingDetector::mueller_muller).mean - muller));
        }
        expect(gt(mullerDrift, 0.01)) << std::format("and M&M's error does move, by {:.4f}", mullerDrift);
    };

    "the kernels take real input, and three of them clip"_test = [] {
        // Real input is the same formula with the imaginary term absent, and it must compile as such.
        expect(approx(muellerMullerError(0.5f, 0.25f, 1.0f, 1.0f), 0.25f, 1.0e-7f));
        expect(approx(gardnerError(1.0, 0.0, 0.5), -0.5, 1.0e-15));
        expect(approx(earlyLateError(1.0, 0.25, 0.75), 0.5, 1.0e-15));
        expect(approx(zeroCrossingError(0.5, 1.0, -1.0), -1.0, 1.0e-15));

        // The three that clip do so symmetrically; the rest run unbounded.
        expect(approx(modifiedMuellerMullerError(CD{50.0, 0.0}, CD{}, CD{}, CD{1.0, 0.0}, CD{1.0, 0.0}, CD{}), 1.0, 1.0e-15));
        expect(approx(modifiedMuellerMullerError(CD{-50.0, 0.0}, CD{}, CD{}, CD{1.0, 0.0}, CD{1.0, 0.0}, CD{}), -1.0, 1.0e-15));
        expect(approx(signalTimesSlopeError(CD{4.0, 0.0}, CD{4.0, 0.0}), 1.0, 1.0e-15));
        expect(approx(signalTimesSlopeError(CD{1.0, 0.0}, CD{1.0, 0.0}), 0.5, 1.0e-15));
        expect(approx(signumTimesSlopeError(CD{7.0, 0.0}, CD{0.5, 0.0}), 0.25, 1.0e-15)) << "the signum removes one factor of amplitude";
        expect(approx(signumTimesSlopeError(CD{0.0, 0.0}, CD{0.5, 0.5}), 0.0, 1.0e-15)) << "and a zero sample contributes nothing rather than a sign";
        expect(gt(std::abs(gardnerError(CD{100.0, 0.0}, CD{}, CD{100.0, 0.0})), 100.0)) << "Gardner does not clip";
    };
};

int main() { /* tests are automatically registered and run */ }
