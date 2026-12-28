#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <random>
#include <span>
#include <utility>
#include <vector>

#include <gnuradio-4.0/algorithm/filter/FilterDesign.hpp>
#include <gnuradio-4.0/algorithm/sync/BandEdgeFilter.hpp>
#include <gnuradio-4.0/algorithm/sync/ControlLoop.hpp>

namespace {

using gr::sync::bandEdgeCenter;
using gr::sync::bandEdgeDetectorGain;
using gr::sync::bandEdgeDetectorGainPerRadian;
using gr::sync::BandEdgeDiscriminant;
using gr::sync::BandEdgeFilters;
using gr::sync::bandEdgeFrequencyLimit;
using gr::sync::bandEdgePrototype;
using gr::sync::ControlLoop;
using gr::sync::designBandEdgeFilters;
using gr::sync::discriminant;
using gr::sync::LoopOrder;
using gr::sync::normalizedDiscriminant;

using CF = std::complex<float>;
using CD = std::complex<double>;

constexpr double kPi = std::numbers::pi;

/**
 * @brief Root-raised-cosine shaped QPSK at `sps`, scaled to a stated mean power, at zero offset.
 *
 * The offset is applied by the caller as it feeds the discriminant, so one shaped stream serves
 * every point of an S-curve; the signal generation is the expensive half and does not depend on
 * the offset.
 */
[[nodiscard]] std::vector<CF> shapedQpsk(std::size_t nSymbols, int sps, double rolloff, double power, std::uint32_t seed) {
    const std::vector<float> pulse = gr::filter::fir::design::rootRaisedCosine(static_cast<std::size_t>(11 * sps + 1), static_cast<double>(sps), rolloff, 1.0).value();
    std::mt19937             rng(seed);

    const double    half = std::numbers::sqrt2 / 2.0;
    std::vector<CD> symbols(nSymbols * static_cast<std::size_t>(sps), CD{});
    for (std::size_t k = 0UZ; k < nSymbols; ++k) {
        const std::uint64_t bits                   = rng();
        symbols[k * static_cast<std::size_t>(sps)] = {(bits & 1U) != 0U ? half : -half, (bits & 2U) != 0U ? half : -half};
    }

    std::vector<CD> shaped(symbols.size(), CD{});
    for (std::size_t n = 0UZ; n < symbols.size(); ++n) {
        CD acc{};
        for (std::size_t t = 0UZ; t < pulse.size(); ++t) {
            if (n >= t) {
                acc += static_cast<double>(pulse[t]) * symbols[n - t];
            }
        }
        shaped[n] = acc;
    }

    double            mean = 0.0;
    const std::size_t skip = pulse.size();
    for (std::size_t n = skip; n < shaped.size(); ++n) {
        mean += std::norm(shaped[n]);
    }
    mean /= static_cast<double>(shaped.size() - skip);

    const double    gain = std::sqrt(power / mean);
    std::vector<CF> out(shaped.size(), CF{});
    for (std::size_t n = 0UZ; n < shaped.size(); ++n) {
        out[n] = {static_cast<float>(gain * shaped[n].real()), static_cast<float>(gain * shaped[n].imag())};
    }
    return out;
}

/// @brief The number of leading samples dropped before an average is taken: filter rise plus loop settling.
constexpr std::size_t kSettle = 600UZ;

/// @brief `E[e]` for a shaped stream offset by @p offset cycles/sample.
template<typename Error>
[[nodiscard]] double meanError(std::span<const CF> signal, int nTaps, double sps, double rolloff, double offset, Error&& error) {
    BandEdgeDiscriminant<> detector(nTaps, sps, rolloff);
    double                 accumulated = 0.0;
    std::size_t            counted     = 0UZ;
    for (std::size_t n = 0UZ; n < signal.size(); ++n) {
        const CD   rotated = CD(signal[n]) * std::polar(1.0, 2.0 * kPi * offset * static_cast<double>(n));
        const auto powers  = detector.step(CF{static_cast<float>(rotated.real()), static_cast<float>(rotated.imag())});
        if (n >= kSettle) {
            accumulated += static_cast<double>(error(powers));
            ++counted;
        }
    }
    return accumulated / static_cast<double>(counted);
}

/// @brief The S-curve slope at zero, from a symmetric chord, the definition of `Kdet`.
template<typename Error>
[[nodiscard]] double detectorSlope(std::span<const CF> signal, int nTaps, double sps, double rolloff, Error&& error, double chord = 0.0025) {
    return (meanError(signal, nTaps, sps, rolloff, +chord, error) - meanError(signal, nTaps, sps, rolloff, -chord, error)) / (2.0 * chord);
}

} // namespace

const boost::ut::suite<"band-edge filter"> bandEdgeTests = [] {
    using namespace boost::ut;

    "the grid is centered for every length and every samples-per-symbol"_test = [] {
        for (int nTaps : {44, 45}) {
            for (double sps : {2.0, 4.0}) {
                const BandEdgeFilters filters = designBandEdgeFilters(nTaps, sps, 0.35).value();
                const std::size_t     len     = filters.prototype.size();

                float asymmetry = 0.0f;
                float conjugacy = 0.0f;
                for (std::size_t i = 0UZ; i < len; ++i) {
                    asymmetry = std::max(asymmetry, std::abs(filters.prototype[i] - filters.prototype[len - 1UZ - i]));
                    conjugacy = std::max(conjugacy, std::abs(filters.lower[i] - std::conj(filters.upper[i])));
                }
                expect(eq(asymmetry, 0.0f)) << std::format("N={} sps={}: max|b - reverse(b)| must be exactly zero", nTaps, sps);
                expect(eq(conjugacy, 0.0f)) << std::format("N={} sps={}: lower must be conj(upper) elementwise and exactly", nTaps, sps);
            }
        }
    };

    "the detector gain is sps times the input power"_test = [] {
        struct GainRow {
            int    nTaps   = 0;
            int    sps     = 0;
            double rolloff = 0.0;
            double power   = 0.0;
        };
        constexpr GainRow kRows[] = {{23, 2, 0.35, 1.0}, {45, 4, 0.35, 1.0}, {45, 4, 0.35, 4.0}, {89, 8, 0.35, 1.0}, {45, 4, 0.22, 1.0}, {45, 4, 0.50, 1.0}, {33, 4, 0.35, 1.0}, {65, 4, 0.35, 1.0}};

        for (const GainRow& row : kRows) {
            const std::vector<CF> signal    = shapedQpsk(8000UZ, row.sps, row.rolloff, row.power, 999U);
            const double          slope     = detectorSlope(signal, row.nTaps, row.sps, row.rolloff, discriminant);
            const double          predicted = bandEdgeDetectorGain(row.sps, row.power);
            expect(lt(std::abs(slope - predicted) / predicted, 0.03)) << std::format("sps={} a={} N={} P={}: Kdet {:.4f} against sps*P = {:.4f}", row.sps, row.rolloff, row.nTaps, row.power, slope, predicted);
            expect(approx(bandEdgeDetectorGainPerRadian(row.sps, row.power), predicted / (2.0 * kPi), 1.0e-12)) << "the gain per radian per sample";
        }
    };

    "the normalized discriminant has the same gain at every input power"_test = [] {
        double gains[3] = {};
        int    at       = 0;
        for (double power : {0.25, 1.0, 4.0}) {
            const std::vector<CF> signal = shapedQpsk(6000UZ, 4, 0.35, power, 7U);
            gains[at++]                  = detectorSlope(signal, 45, 4.0, 0.35, [](auto powers) { return normalizedDiscriminant(powers); });
        }
        // The signal differs only by a scalar, so the ratio is exactly one until float rounding says
        // otherwise; five figures is what is asserted.
        expect(lt(std::abs(gains[0] / gains[1] - 1.0), 1.0e-5)) << std::format("normalized Kdet at P = 0.25 and 1.0: {:.5f}, {:.5f}", gains[0], gains[1]);
        expect(lt(std::abs(gains[2] / gains[1] - 1.0), 1.0e-5)) << std::format("normalized Kdet at P = 4.0 and 1.0: {:.5f}, {:.5f}", gains[2], gains[1]);
        expect(gt(gains[1], 40.0)) << "and it is an order of magnitude steeper than the unnormalized one, in its own units";
    };

    "the loop pulls in from inside the range and saturates outside it"_test = [] {
        constexpr int    nTaps   = 45;
        constexpr int    sps     = 4;
        constexpr double rolloff = 0.35;
        const double     limit   = bandEdgeFrequencyLimit(sps, rolloff);

        const auto settle = [&](double offset, double noiseBandwidth, std::size_t nSymbols) {
            const std::vector<CF>                           signal = shapedQpsk(nSymbols, sps, rolloff, 1.0, 4242U);
            BandEdgeDiscriminant<>                          detector(nTaps, static_cast<double>(sps), rolloff);
            ControlLoop<double, gr::sync::PhaseWrap::TwoPi> loop(noiseBandwidth, 1.0, bandEdgeDetectorGainPerRadian(sps, 1.0), -limit, limit, LoopOrder::First);

            double      tail    = 0.0;
            std::size_t counted = 0UZ;
            for (std::size_t n = 0UZ; n < signal.size(); ++n) {
                const CD offsetted = CD(signal[n]) * std::polar(1.0, 2.0 * kPi * offset * static_cast<double>(n));
                // The header's sign: the error is |yu|^2 - |yl|^2, so the derotation runs against it.
                const CD   derotated = offsetted * std::polar(1.0, -loop.phase());
                const auto powers    = detector.step(CF{static_cast<float>(derotated.real()), static_cast<float>(derotated.imag())});
                (void)loop.step(static_cast<double>(discriminant(powers)));
                if (n + signal.size() / 4UZ >= signal.size()) {
                    tail += loop.frequency();
                    ++counted;
                }
            }
            return std::pair{tail / static_cast<double>(counted), loop.saturated()};
        };

        struct ClosedLoopRow {
            double offset    = 0.0;
            double tolerance = 0.0;
        };
        constexpr ClosedLoopRow kRows[] = {{-0.020, 0.01}, {0.005, 0.01}, {0.020, 0.01}, {0.050, 0.01}};
        for (const ClosedLoopRow& row : kRows) {
            const auto   result = settle(row.offset, 0.01, 12000UZ);
            const double ideal  = 2.0 * kPi * row.offset;
            expect(lt(std::abs(result.first - ideal) / std::abs(ideal), row.tolerance)) << std::format("offset {:+.4f} cycles/sample: settled {:+.5f} rad/sample against {:+.5f}", row.offset, result.first, ideal);
            expect(!result.second) << "and it is tracking, not parked against a bound";
        }

        const double pullIn  = bandEdgeCenter(sps, rolloff);
        const auto   inside  = settle(0.9 * pullIn, 0.02, 20000UZ);
        const auto   outside = settle(1.5 * pullIn, 0.02, 20000UZ);
        expect(lt(std::abs(inside.first - 2.0 * kPi * 0.9 * pullIn) / (2.0 * kPi * 0.9 * pullIn), 0.05)) << std::format("0.9 of the pull-in range converges: {:+.5f}", inside.first);
        expect(outside.second) << std::format("1.5 of it saturates against the clamp: {:+.5f}", outside.first);
    };

    "degenerate parameters throw rather than designing something meaningless"_test = [] {
        expect(!bandEdgePrototype(2, 4.0, 0.35).has_value());
        expect(!bandEdgePrototype(45, 0.0, 0.35).has_value());
        expect(!bandEdgePrototype(45, -4.0, 0.35).has_value());
        expect(!bandEdgePrototype(45, 4.0, 1.5).has_value());
        expect(!bandEdgePrototype(45, 4.0, -0.1).has_value());

        // Even and non-dividing lengths are accepted by the centered grid.
        expect(designBandEdgeFilters(44, 4.0, 0.35).has_value());
        expect(designBandEdgeFilters(23, 2.5, 0.35).has_value());
    };
};

int main() { /* tests are automatically registered and run */ }
