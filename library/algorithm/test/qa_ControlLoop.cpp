#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>

#include <gnuradio-4.0/algorithm/sync/ControlLoop.hpp>

namespace {

using gr::sync::ControlLoop;
using gr::sync::designLoopGains;
using gr::sync::LoopGains;
using gr::sync::LoopOrder;
using gr::sync::PhaseWrap;
using gr::sync::wrapPhase;
using gr::sync::wrapPhaseBounded;

constexpr double kPi    = std::numbers::pi;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kFlat  = std::numbers::sqrt2 / 2.0; /// the classical maximally flat damping

/// One row of Rice's gain design at full precision, which an eight-decimal tabulation rounds.
struct GainRow {
    double noiseBandwidth = 0.0;
    double damping        = 0.0;
    double theta          = 0.0;
    double alpha          = 0.0;
    double beta           = 0.0;
};

constexpr GainRow kGainTable[] = {
    {0.001, std::numbers::sqrt2 / 2.0, 0.0009428090415820633, 0.0026631134814793767, 3.5508179753058353e-06}, //
    {0.010, std::numbers::sqrt2 / 2.0, 0.0094280904158206330, 0.0263134812735724940, 3.5084641698096656e-04}, //
    {0.100, std::numbers::sqrt2 / 2.0, 0.0942809041582063400, 0.2334630350194552600, 3.1128404669260700e-02}, //
    {0.010, 1.0, 0.0080000000000000000, 0.0314940791131267300, 2.5195263290501383e-04},                       //
};

/// The first-order gain for a noise bandwidth.
struct FirstOrderRow {
    double requested = 0.0;
    double gain      = 0.0; /// lambda = 4*Bn*T / (1 + 2*Bn*T)
};

constexpr FirstOrderRow kFirstOrderTable[] = {
    {0.001, 0.003992015968063872}, //
    {0.005, 0.019801980198019802}, //
    {0.010, 0.039215686274509800}, //
    {0.050, 0.181818181818181820}, //
    {0.100, 0.333333333333333370}, //
};

/// @brief The first-order loop's `Bn*T = (1/(2*pi)) * integral_0^pi |H(e^{jw})|^2 dw`, midpoint rule; the closed form is `lambda / (2 * (2 - lambda))`.
[[nodiscard]] double deliveredNoiseBandwidthFirstOrder(double lambda, std::size_t grid = 1UZ << 16) {
    double total = 0.0;
    for (std::size_t k = 0UZ; k < grid; ++k) {
        const double               w = kPi * (static_cast<double>(k) + 0.5) / static_cast<double>(grid);
        const std::complex<double> z{std::cos(w), std::sin(w)};
        total += std::norm(lambda / (z - (1.0 - lambda)));
    }
    return total / (2.0 * static_cast<double>(grid));
}

/**
 * @brief Close a second-order loop on a phase ramp: the reference advances by @p rate every step.
 *
 * A frequency step at the loop's input is a ramp in phase, and the phase is what a second-order loop
 * tracks; driving it with a frequency error instead exercises the integrator arm alone and settles
 * at `beta*Kdet` per step rather than at the loop bandwidth. The error is formed from the phase
 * before the update, which is the convention the closed-loop transfer function is written in.
 */
template<typename Loop>
void trackRamp(Loop& loop, double rate, double detectorGain, std::size_t steps, double* peakPhaseError = nullptr) {
    using State      = typename Loop::value_type;
    double reference = 0.0;
    for (std::size_t n = 0UZ; n < steps; ++n) {
        const double difference = wrapPhase(reference - static_cast<double>(loop.phase()));
        if (peakPhaseError != nullptr) {
            *peakPhaseError = std::max(*peakPhaseError, std::abs(difference));
        }
        [[maybe_unused]] const State instant = loop.step(static_cast<State>(detectorGain * difference));
        reference                            = wrapPhase(reference + rate);
    }
}

} // namespace

const boost::ut::suite<"control loop"> controlLoopTests = [] {
    using namespace boost::ut;

    "Rice's gains are the table"_test = [] {
        for (const GainRow& row : kGainTable) {
            const LoopGains gains = designLoopGains(row.noiseBandwidth, row.damping, 1.0).value();
            expect(approx(gains.theta, row.theta, 1e-9 * row.theta)) << row.noiseBandwidth << " at zeta " << row.damping << ": theta";
            expect(approx(gains.alpha, row.alpha, 1e-9 * row.alpha)) << row.noiseBandwidth << " at zeta " << row.damping << ": alpha";
            expect(approx(gains.beta, row.beta, 1e-9 * row.beta)) << row.noiseBandwidth << " at zeta " << row.damping << ": beta";
        }

        const LoopGains gains = designLoopGains(0.01, kFlat, 1.0).value();
        expect(approx(0.01, gains.theta * (kFlat + 0.25 / kFlat), 1e-15)) << "theta is wn*T/2";

        const LoopGains scaled = designLoopGains(0.01, kFlat, 4.0).value();
        expect(approx(scaled.alpha * 4.0, gains.alpha, 1e-15)) << "Kdet divides both arms";
        expect(approx(scaled.beta * 4.0, gains.beta, 1e-15));
        expect(approx(scaled.theta, gains.theta, 1e-15)) << "and leaves theta unchanged";
    };

    "the first-order gain delivers the bandwidth that was asked"_test = [] {
        for (const FirstOrderRow& row : kFirstOrderTable) {
            const LoopGains gains = designLoopGains(row.requested, 1.0, 1.0, LoopOrder::First).value();
            expect(eq(gains.alpha, 0.0)) << "a first-order loop has no proportional arm";
            expect(eq(gains.theta, 0.0)) << "and no natural frequency to report";
            expect(approx(gains.beta, row.gain, 1e-15));

            expect(approx(deliveredNoiseBandwidthFirstOrder(gains.beta), row.requested, 1e-9)) << row.requested << ": the bandwidth the loop delivers";
        }

        expect(approx(designLoopGains(0.01, 0.3, 5.0, LoopOrder::First).value().beta * 5.0, designLoopGains(0.01, 4.0, 1.0, LoopOrder::First).value().beta, 1e-15)) << "Kdet divides the first-order gain too, and damping is not consulted";

        ControlLoop<double> loop(0.01, kFlat, 1.0, -1.0, 1.0, LoopOrder::First);
        expect(eq(loop.alpha(), 0.0));
        expect(!loop.setGains(0.1, 0.01).has_value()) << "setGains cannot install a proportional arm on a first-order loop";
        loop.setNoiseBandwidth(0.05).value();
        expect(eq(loop.alpha(), 0.0)) << "and a live bandwidth change does not re-derive one";
        expect(approx(loop.beta(), 0.2 / 1.1, 1e-15));
    };

    "a frequency step leaves no steady-state error"_test = [] {
        struct Case {
            double bandwidth = 0.0;
            double damping   = 0.0;
            double detector  = 0.0;
            double rate      = 0.0;
        };
        const Case kCases[] = {{0.010, kFlat, 1.0, 0.002}, {0.001, kFlat, 1.0, 0.0002}, {0.010, 1.0, 2.5, 0.002}, {0.050, 0.5, 0.4, 0.010}};

        for (const Case& item : kCases) {
            ControlLoop<double> loop(item.bandwidth, item.damping, item.detector);
            double              peak = 0.0;
            trackRamp(loop, item.rate, item.detector, static_cast<std::size_t>(20.0 / item.bandwidth), &peak);
            expect(approx(loop.frequency(), item.rate, 1e-9)) << "Bn*T " << item.bandwidth << ": frequency " << loop.frequency();
            expect(lt(peak, kPi)) << "and the transient slipped no cycle";
        }

        // The first-order loop is driven by its own detector, which measures the frequency directly.
        for (const double bandwidth : {0.001, 0.010, 0.100}) {
            constexpr double    kDetector = 3.0;
            constexpr double    kTarget   = 0.02;
            ControlLoop<double> loop(bandwidth, 1.0, kDetector, -1.0, 1.0, LoopOrder::First);
            for (std::size_t n = 0UZ; n < static_cast<std::size_t>(20.0 / bandwidth); ++n) {
                [[maybe_unused]] const double instant = loop.step(kDetector * (kTarget - loop.frequency()));
            }
            expect(approx(loop.frequency(), kTarget, 1e-9)) << "first order, Bn*T " << bandwidth;
        }

        // A float loop cannot reach 1e-9 and is not asked to: the integrator stops moving once
        // beta*error falls under half an ulp of the state. That dead band is what double is for.
        ControlLoop<float> narrow(0.010, kFlat, 1.0);
        trackRamp(narrow, 0.002, 1.0, 2000UZ);
        expect(approx(static_cast<double>(narrow.frequency()), 0.002, 1e-5));
    };

    "the clamp is on the integrator, so saturation leaves no windup"_test = [] {
        constexpr double kBandwidth = 0.01;
        constexpr double kLimit     = 0.01;

        const auto saturate = static_cast<std::size_t>(10.0 / kBandwidth);
        const auto recover  = static_cast<std::size_t>(20.0 / kBandwidth);

        ControlLoop<double> loop(kBandwidth, kFlat, 1.0, -kLimit, kLimit);
        for (std::size_t n = 0UZ; n < saturate; ++n) {
            [[maybe_unused]] const double instant = loop.step(1.0);
        }
        expect(eq(loop.frequency(), kLimit)) << "parked against the bound";
        expect(that % loop.saturated());

        double peak = 0.0;
        trackRamp(loop, 0.0, 1.0, recover, &peak); // the target drops to zero: a constant input phase
        expect(lt(std::abs(loop.frequency()), 1e-9)) << "frequency " << loop.frequency();
        expect(that % !loop.saturated());
        expect(lt(peak, kPi)) << "and the recovery slipped no cycle";
    };

    "the wrap is remainder, and remainder terminates"_test = [] {
        expect(eq(wrapPhase(0.0), 0.0));
        expect(eq(wrapPhase(kPi), kPi));
        expect(eq(wrapPhase(-kPi), -kPi));
        expect(eq(wrapPhase(kTwoPi), 0.0));
        expect(approx(wrapPhase(3.0 * kPi), -kPi, 1e-15)) << "ties resolve to the negative end";
        expect(lt(wrapPhase(3.0 * kPi), 0.0));
        expect(approx(wrapPhase(-3.0 * kPi), kPi, 1e-15));
        expect(gt(wrapPhase(-3.0 * kPi), 0.0));
        expect(approx(wrapPhase(100.0), -0.530964914873383, 1e-12));
        expect(approx(wrapPhase(-1.0e6), 0.357564167046875, 1e-12));
        expect(approx(wrapPhase(1.0e30), 0.027836527240, 1e-12));

        expect(that % std::isnan(wrapPhase(std::numeric_limits<double>::quiet_NaN()))) << "NaN propagates rather than trapping";
        expect(that % std::isnan(wrapPhase(std::numeric_limits<double>::infinity()))) << "and infinity returns";
        expect(le(std::abs(wrapPhase(1.0e30f)), std::numbers::pi_v<float>)) << "float too";
    };

    "the step's wrap equals the remainder"_test = [] {
        constexpr float kPiF    = std::numbers::pi_v<float>;
        constexpr float kTwoPiF = 2.0f * kPiF;

        expect(eq(wrapPhaseBounded(0.0f), 0.0f));
        expect(eq(wrapPhaseBounded(kPiF), kPiF));
        expect(eq(wrapPhaseBounded(-kPiF), -kPiF));

        for (const float x : {1.0f, std::nextafter(kPiF, 4.0f), 5.0f, kTwoPiF, 7.0f, 3.0f * kPiF, 1.0e3f}) {
            for (const float phase : {x, -x}) {
                expect(eq(wrapPhaseBounded(phase), std::remainder(phase, kTwoPiF))) << "phase " << phase;
                expect(le(std::abs(wrapPhaseBounded(phase)), kPiF)) << "phase " << phase;
            }
        }

        // The default frequency bounds are open, and one step can carry the phase past 3*pi.
        ControlLoop<float> unbounded(0.100, kFlat, 1.0);
        const float        instant = unbounded.step(100.0f);
        expect(gt(instant, 3.0f * kPiF));
        expect(eq(unbounded.phase(), wrapPhase(instant))) << "one step wraps past 3*pi";

        ControlLoop<float> loop(0.100, kFlat, 1.0, -kPiF, kPiF);
        loop.setPhase(1.0e7f);
        expect(eq(loop.phase(), wrapPhase(1.0e7f))) << "setPhase wraps any phase";
        loop.reset(1.0e7f, 0.0f);
        expect(eq(loop.phase(), wrapPhase(1.0e7f))) << "and so does reset";
    };

    "crossed bounds throw, and the limit cycle is unrepresentable"_test = [] {
        expect(throws<std::invalid_argument>([] { ControlLoop<double>(0.01, kFlat, 1.0, 0.5, 0.1); })) << "0.5, 0.1, 0.5, 0.1, ... once per sample is not a clamp";

        ControlLoop<double> loop(0.01, kFlat, 1.0, -1.0, 1.0);
        expect(!loop.setMinFrequency(2.0).has_value());
        expect(!loop.setMaxFrequency(-2.0).has_value());
        expect(eq(loop.minFrequency(), -1.0)) << "and a rejected bound changes nothing";
        expect(eq(loop.maxFrequency(), 1.0));

        loop.setFrequency(0.8);
        expect(eq(loop.frequency(), 0.8));
        loop.setMaxFrequency(0.5).value();
        expect(eq(loop.frequency(), 0.5)) << "changing a bound re-clamps the state immediately";
        expect(that % loop.saturated());
        loop.setMaxFrequency(1.0).value();
        expect(eq(loop.frequency(), 0.5)) << "and widening it back does not restore what was clamped away";
        expect(that % !loop.saturated());

        loop.setFrequency(9.0);
        expect(eq(loop.frequency(), 1.0)) << "setting the frequency clamps the assignment";
        expect(that % loop.saturated());
        loop.setFrequency(-9.0);
        expect(eq(loop.frequency(), -1.0));

        ControlLoop<double> unbounded(0.01, 1.0, 1.0);
        expect(that % !unbounded.saturated()) << "infinite bounds are a loop with no clamp, not one with a forgotten clamp";
        expect(!designLoopGains(0.0, 1.0, 1.0).has_value()) << "a bandwidth of zero designs nothing";
        expect(!designLoopGains(0.01, 0.0, 1.0).has_value());
        expect(!designLoopGains(0.01, 1.0, 0.0).has_value()) << "and a detector gain of zero is the misconfiguration the mandatory argument exists to prevent";
        expect(!unbounded.setGains(-0.1, 0.01).has_value()) << "negative gains are a sign error in the detector, not a loop setting";
        unbounded.setGains(1.33, 2.5).value();
        expect(eq(unbounded.alpha(), 1.33)) << "gains outside [0, 1] are the caller's business: a range check here would exclude this design's own output";
    };

    "reset is the whole of the state"_test = [] {
        ControlLoop<double> loop(0.01, kFlat, 1.0, -0.4, 0.4);
        trackRamp(loop, 0.003, 1.0, 5000UZ);
        expect(gt(std::abs(loop.frequency()), 1e-6));

        loop.reset(0.25, 0.1);
        expect(eq(loop.phase(), 0.25));
        expect(eq(loop.frequency(), 0.1));

        loop.reset(7.0, 9.0);
        expect(approx(loop.phase(), wrapPhase(7.0), 1e-15)) << "the phase is wrapped";
        expect(eq(loop.frequency(), 0.4)) << "and the frequency clamped";

        // Two loops given the same reset are the same loop: the reset sets the whole of the state.
        ControlLoop<double> fresh(0.01, kFlat, 1.0, -0.4, 0.4);
        fresh.reset(0.25, 0.1);
        ControlLoop<double> used(0.01, kFlat, 1.0, -0.4, 0.4);
        trackRamp(used, 0.003, 1.0, 5000UZ);
        used.reset(0.25, 0.1);
        for (int n = 0; n < 200; ++n) {
            const double error = 0.01 * static_cast<double>(n % 7) - 0.02;
            expect(eq(fresh.step(error), used.step(error)));
        }
        expect(eq(fresh.frequency(), used.frequency()));
        expect(eq(fresh.phase(), used.phase()));

        ControlLoop<double, PhaseWrap::None> unwrapped(0.01, 1.0, 1.0);
        unwrapped.setPhase(1000.0);
        expect(eq(unwrapped.phase(), 1000.0)) << "the wrap mode is compile time, so the step keeps no branch for it";

        ControlLoop<double, PhaseWrap::Period> timing(0.01, 1.0, 1.0, 0.5, 8.0);
        timing.reset(0.0, 4.0);
        expect(eq(timing.frequency(), 4.0));
        timing.setPhase(9.5);
        expect(approx(timing.phase(), 1.5, 1e-15)) << "a timing loop wraps modulo its own period, not modulo 2*pi";
    };

    "a live bandwidth change moves no state"_test = [] {
        ControlLoop<double> loop(0.002, kFlat, 1.0, -0.5, 0.5);
        trackRamp(loop, 0.001, 1.0, 20000UZ);

        const double frequency = loop.frequency();
        const double phase     = loop.phase();
        const double alpha     = loop.alpha();

        loop.setNoiseBandwidth(0.02).value();
        expect(eq(loop.frequency(), frequency)) << "widening the loop to reacquire keeps the frequency it found";
        expect(eq(loop.phase(), phase));
        expect(gt(loop.alpha(), alpha)) << "and only the gains move";
        expect(eq(loop.noiseBandwidth(), 0.02));

        loop.setDamping(2.0).value();
        expect(eq(loop.frequency(), frequency));
        loop.setDetectorGain(4.0).value();
        expect(eq(loop.frequency(), frequency));
        expect(approx(loop.alpha(), designLoopGains(0.02, 2.0, 4.0).value().alpha, 1e-15));

        loop.setOrder(LoopOrder::First).value();
        expect(eq(loop.frequency(), frequency)) << "and changing the order only zeroes alpha";
        expect(eq(loop.phase(), phase));
        expect(eq(loop.alpha(), 0.0));
        expect(approx(loop.beta(), designLoopGains(0.02, 2.0, 4.0, LoopOrder::First).value().beta, 1e-15));

        expect(!loop.setNoiseBandwidth(-1.0).has_value());
        expect(eq(loop.noiseBandwidth(), 0.02)) << "a rejected setting leaves the gains alone";
    };
};

int main() { /* tests are automatically registered and run */ }
