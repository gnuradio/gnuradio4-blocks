#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>
#include <span>
#include <vector>

#include <gnuradio-4.0/algorithm/channel/NoisePower.hpp>
#include <gnuradio-4.0/algorithm/digital/CpmPulse.hpp>
#include <gnuradio-4.0/algorithm/filter/FilterDesign.hpp>
#include <gnuradio-4.0/algorithm/sync/PreambleTone.hpp>

// These cases check that the fitted phase points the way a timing tag does, and that the statistic tells an AIS preamble
// from noise and from data. The signal comes from an FSK modulator (CpmPulse), a channel filter, a discriminator and a
// lowpass filter (gr::filter::design).

namespace {

using gr::sync::PreambleToneEstimator;
using gr::sync::PreambleToneFit;

using CD = std::complex<double>;

/// ITU-R M.1371 Annex 2 section 3 at a 48 kHz discriminator rate: five samples a symbol exactly.
constexpr double      kSampleRate = 48000.0;
constexpr double      kSymbolRate = 9600.0;
constexpr double      kModIndex   = 0.5;
constexpr double      kBt         = 0.4;
constexpr std::size_t kSps        = 5UZ;
constexpr std::size_t kSpan       = 3UZ; ///< symbols the Gaussian frequency pulse spans
constexpr std::size_t kPreamble   = 24UZ;
constexpr std::size_t kWindow     = kPreamble * kSps;
constexpr double      kToneBin    = 0.5 / static_cast<double>(kSps);

constexpr double kDefaultThreshold = 0.35; ///< a window with a larger statistic counts as a preamble

constexpr double kPi = std::numbers::pi;

/// @brief The recipe's discriminator gain: a full-response symbol then averages to its own amplitude.
[[nodiscard]] constexpr double discriminatorGain() noexcept { return static_cast<double>(kSps) / (kPi * kModIndex); }

/// @brief The training sequence as an AIS scene builds it: alternating, opening on the level an NRZI encoder starts at.
[[nodiscard]] std::vector<float> alternating(std::size_t count) {
    std::vector<float> symbols(count);
    for (std::size_t k = 0UZ; k < count; ++k) {
        symbols[k] = (k % 2UZ) == 0UZ ? -1.f : 1.f;
    }
    return symbols;
}

[[nodiscard]] std::vector<CD> modulate(std::span<const float> symbols) {
    gr::digital::CpmPulse<float> pulse;
    pulse.configure(gr::digital::CpmPulseShape::gaussian, kSpan, kSps, kModIndex, kBt).value();

    std::vector<double> increments(symbols.size() * kSps);
    std::ignore = pulse.incrementsFor(symbols, std::span<double>(increments));

    std::vector<CD> baseband(increments.size());
    double          phase = 0.0;
    for (std::size_t k = 0UZ; k < increments.size(); ++k) {
        phase += increments[k];
        baseband[k] = std::polar(1.0, phase);
    }
    return baseband;
}

[[nodiscard]] std::vector<float> designedLowpass(double cutoffSymbolRates) {
    gr::filter::fir::design::FilterSpec spec;
    spec.sampleRate      = kSampleRate;
    spec.cutoff          = cutoffSymbolRates * kSymbolRate;
    spec.transitionWidth = 0.5 * cutoffSymbolRates * kSymbolRate;
    return gr::filter::fir::design::designLowpass(spec).value();
}

/// @brief Linear-phase filtering with the design's own group delay removed, so a cascade shares one time axis.
template<typename T>
[[nodiscard]] std::vector<T> filtered(std::span<const T> signal, std::span<const float> taps) {
    const std::size_t lead = (taps.size() - 1UZ) / 2UZ;
    std::vector<T>    out(signal.size());
    for (std::size_t n = 0UZ; n < signal.size(); ++n) {
        const std::size_t index = n + lead;
        const std::size_t first = index + 1UZ > signal.size() ? index + 1UZ - signal.size() : 0UZ;
        const std::size_t last  = std::min(taps.size(), index + 1UZ);
        T                 sum{};
        for (std::size_t k = first; k < last; ++k) {
            sum += static_cast<double>(taps[k]) * signal[index - k];
        }
        out[n] = sum;
    }
    return out;
}

/// @brief The recipe's discriminator: the phase advance between consecutive samples, scaled onto the symbol grid.
[[nodiscard]] std::vector<double> discriminate(std::span<const CD> baseband) {
    std::vector<double> out(baseband.size(), 0.0);
    for (std::size_t n = 1UZ; n < baseband.size(); ++n) {
        out[n] = discriminatorGain() * std::arg(baseband[n] * std::conj(baseband[n - 1UZ]));
    }
    return out;
}

struct Rng {
    std::mt19937_64                  engine;
    std::normal_distribution<double> normal{0.0, 1.0};

    explicit Rng(std::uint64_t seed) : engine(seed) {}

    [[nodiscard]] double        gaussian() { return normal(engine); }
    [[nodiscard]] std::uint64_t bits() { return engine(); }
    [[nodiscard]] CD            circular(double power) {
        const double scale = std::sqrt(0.5 * power);
        return {scale * gaussian(), scale * gaussian()};
    }
};

/// @brief Adds noise at @p esN0Db, then applies the channel filter, the discriminator and the lowpass filter.
[[nodiscard]] std::vector<double> runChain(std::span<const CD> baseband, double esN0Db, Rng& rng, std::span<const float> channel, std::span<const float> post) {
    std::vector<CD> noisy(baseband.begin(), baseband.end());
    const double    power = gr::channel::noisePowerFor(esN0Db, 1.0, static_cast<double>(kSps));
    for (CD& sample : noisy) {
        sample += rng.circular(power);
    }
    const std::vector<CD>     band          = filtered<CD>(std::span<const CD>(noisy), channel);
    const std::vector<double> discriminator = discriminate(std::span<const CD>(band));
    return filtered<double>(std::span<const double>(discriminator), post);
}

/// @brief NRZI: hold the level on a one, transition on a zero, so a run of zeros is an alternating channel pattern.
[[nodiscard]] std::vector<float> nrziData(std::size_t count, Rng& rng) {
    std::vector<float> symbols(count);
    std::uint8_t       level = 0U;
    std::uint64_t      pool  = 0ULL;
    for (std::size_t k = 0UZ; k < count; ++k) {
        if (k % 64UZ == 0UZ) {
            pool = rng.bits();
        }
        const auto bit = static_cast<std::uint8_t>((pool >> (k % 64UZ)) & 1ULL);
        level          = static_cast<std::uint8_t>(bit != 0U ? level : (level ^ 1U));
        symbols[k]     = level != 0U ? 1.f : -1.f;
    }
    return symbols;
}

} // namespace

const boost::ut::suite<"preamble tone"> preambleToneTests = [] {
    using namespace boost::ut;

    const std::vector<float> channel = designedLowpass(0.6);
    const std::vector<float> post    = designedLowpass(0.5);

    "configure refuses a tone or a window it cannot measure, and keeps the window it had"_test = [] {
        PreambleToneEstimator estimator;
        estimator.configure(static_cast<double>(kSps), static_cast<double>(kPreamble)).value();
        const std::size_t window = estimator.windowLength();
        expect(!estimator.configure(1.0, 16.0).has_value()) << "two samples a period at most";
        expect(!estimator.configure(std::numeric_limits<double>::infinity(), 16.0).has_value());
        expect(!estimator.configure(4.0, 0.0).has_value()) << "a window of no symbols";
        expect(!estimator.configure(1.2, 1.0).has_value()) << "a window of one sample";
        expect(eq(estimator.windowLength(), window)) << "a refused configure changes nothing";
    };

    "the lattice reproduces the offset to the next extremum, and its sign"_test = [] {
        // This is the test that would catch a sign flip between the estimator and a timing tag, and nothing
        // downstream would: a lattice reflected about the window's first sample still decodes, one symbol late.
        for (const double sps : {4.0, 5.0, 4.3}) {
            PreambleToneEstimator estimator;
            estimator.configure(sps, static_cast<double>(kPreamble)).value();
            for (int step = 0; step < 21; ++step) {
                const double phase   = -kPi + 2.0 * kPi * static_cast<double>(step) / 20.0;
                const double instant = estimator.instantAfter(phase, 0.0);
                // the instant the lattice names is where the continuous tone's own derivative vanishes
                const double carrier = std::cos(2.0 * kPi * (0.5 / sps) * instant + phase);
                expect(ge(instant, -1e-12)) << "the first instant at or after the window's first sample";
                expect(lt(instant, sps + 1e-9)) << "and inside one symbol of it";
                expect(lt(std::abs(std::abs(carrier) - 1.0), 1e-9)) << "sps=" << sps << " phase=" << phase;
            }
        }

        const std::vector<float>  symbols  = alternating(200UZ);
        const std::vector<CD>     baseband = modulate(std::span<const float>(symbols));
        const std::vector<double> bare     = discriminate(std::span<const CD>(baseband));

        PreambleToneEstimator estimator;
        estimator.configure(static_cast<double>(kSps), static_cast<double>(kPreamble)).value();

        std::vector<std::size_t> offsets;
        for (std::size_t start = 200UZ; start <= 205UZ; ++start) {
            const PreambleToneFit fit  = estimator.fit(std::span<const double>(bare).subspan(start, kWindow));
            const double          next = estimator.instantAfter(fit.phase, 0.0);
            // an instant on the window's own first sample is equally the zeroth lattice point and the sps-th, and
            // which of the two a phase of exactly pi lands on is a rounding decision, so the offset is read modulo
            offsets.push_back(static_cast<std::size_t>(std::llround(next)) % kSps);
            expect(lt(std::abs(next - std::round(next)), 1e-6)) << "the noiseless preamble's extrema sit on samples";
        }
        const std::vector<std::size_t> expected{2UZ, 1UZ, 0UZ, 4UZ, 3UZ, 2UZ};
        expect(that % (offsets == expected)) << "the AIS preamble's extrema fall on absolute samples congruent to 2 modulo 5";
    };

    "the sliding statistic follows the exact fit"_test = [] {
        // The sliding sum accumulates rounding errors. Its statistic must stay close to that of the exact fit.
        constexpr std::size_t kLong = 100000UZ;
        Rng                   noise(0xD21F7ULL);

        PreambleToneEstimator estimator;
        estimator.configure(static_cast<double>(kSps), static_cast<double>(kPreamble)).value();
        std::vector<double> history(kWindow, 0.0);
        double              worst = 0.0;
        for (std::size_t n = 0UZ; n < kLong; ++n) {
            const double sample    = std::cos(2.0 * kPi * kToneBin * static_cast<double>(n)) + 0.5 * noise.gaussian();
            const double recursive = estimator.push(sample);
            history[n % kWindow]   = sample;
            if (n + 1UZ >= kWindow && (n % 1024UZ) == 0UZ) {
                std::vector<double> ordered(kWindow);
                for (std::size_t k = 0UZ; k < kWindow; ++k) {
                    ordered[k] = history[(n + 1UZ + k) % kWindow];
                }
                const double exact = estimator.fit(std::span<const double>(ordered)).statistic;
                worst              = std::max(worst, std::abs(recursive - exact) / std::max(exact, 1e-12));
            }
        }
        expect(lt(worst, 1e-6)) << "the recursion stays good enough to choose a window";
    };

    "the null distribution runs heavier than the white-noise model, and the threshold clears it anyway"_test = [&channel, &post] {
        // Beta(1, N/2 - 1) is the distribution of one of N/2 *independent* periodogram bins against their sum, and
        // the chain's noise at this tap is not white: the post-detection lowpass has its own -6 dB point at the
        // tone's frequency, so the window's energy sits closer to that bin than a white model puts it and the tail
        // runs heavier. The default threshold therefore rests on the measured tail.
        constexpr std::size_t kWindows = 200000UZ;

        Rng                       rng(0x0E15EULL);
        const std::vector<CD>     silence(kWindows + 4UZ * kWindow, CD{});
        const std::vector<double> noise = runChain(std::span<const CD>(silence), 20.0, rng, std::span<const float>(channel), std::span<const float>(post));

        PreambleToneEstimator estimator;
        estimator.configure(static_cast<double>(kSps), static_cast<double>(kPreamble)).value();

        constexpr std::array<double, 4UZ> kLevels{0.05, 0.10, 0.15, kDefaultThreshold};
        std::array<std::size_t, 4UZ>      exceeded{};
        double                            total   = 0.0;
        std::size_t                       counted = 0UZ;
        for (std::size_t n = 2UZ * kWindow; n < noise.size() && counted < kWindows; ++n) {
            const double value = estimator.push(noise[n]);
            if (!estimator.filled()) {
                continue;
            }
            ++counted;
            total += value;
            for (std::size_t which = 0UZ; which < kLevels.size(); ++which) {
                exceeded[which] += value > kLevels[which] ? 1UZ : 0UZ;
            }
        }
        const auto rateAbove = [&exceeded, &counted](std::size_t which) { return static_cast<double>(exceeded[which]) / static_cast<double>(counted); };

        const double model = 2.0 / static_cast<double>(kWindow);
        const double mean  = total / static_cast<double>(counted);
        expect(lt(std::abs(mean / model - 1.0), 0.25)) << "the coloring leaves the mean near the model, which is what makes Lambda's scale invariance usable: " << mean;
        for (std::size_t which = 0UZ; which < 3UZ; ++which) {
            const double tail = std::pow(1.0 - kLevels[which], static_cast<double>(kWindow) / 2.0 - 1.0);
            expect(gt(rateAbove(which), 0.8 * tail)) << "colored noise concentrates energy toward the bin, so the measured tail is never the lighter one, at " << kLevels[which];
        }
        // A rate rather than a count of exactly zero: the noise comes from std::normal_distribution, whose stream
        // is not specified by the standard, so an exact extreme value is an assertion about one library's sequence.
        expect(lt(rateAbove(3UZ), 5.0e-4)) << "the default threshold sits above the noise-only tail: " << exceeded[3] << " windows of " << counted << " reached it";
    };

    "the preamble is declared wherever the chain can decode at all"_test = [&channel, &post] {
        // What the threshold has to exclude is a preset taken from a region with no tone: a preamble-shaped data
        // region is harmless, the tone being genuinely there and its phase genuinely the symbol phase.
        constexpr std::size_t kWindows = 200UZ;

        const std::vector<float> symbols  = alternating(kPreamble + 32UZ);
        const std::vector<CD>    baseband = modulate(std::span<const float>(symbols));
        const std::size_t        start    = 16UZ * kSps;

        PreambleToneEstimator estimator;
        estimator.configure(static_cast<double>(kSps), static_cast<double>(kPreamble)).value();

        struct Outcome {
            std::size_t declared    = 0UZ;
            double      timingError = 0.0; // RMS, in symbols
        };
        Rng        rng(0xDE7ECULL);
        const auto measureAt = [&](double esN0Db) {
            Outcome outcome;
            double  squares = 0.0;
            for (std::size_t trial = 0UZ; trial < kWindows; ++trial) {
                const std::vector<double> noisy = runChain(std::span<const CD>(baseband), esN0Db, rng, std::span<const float>(channel), std::span<const float>(post));
                const PreambleToneFit     fit   = estimator.fit(std::span<const double>(noisy).subspan(start, kWindow));
                // without noise the first extremum is the window's sample 2
                const double late = (estimator.instantAfter(fit.phase, 0.0) - 2.0) / static_cast<double>(kSps);
                squares += late * late;
                outcome.declared += fit.statistic > kDefaultThreshold ? 1UZ : 0UZ;
            }
            outcome.timingError = std::sqrt(squares / static_cast<double>(kWindows));
            return outcome;
        };

        const Outcome clear = measureAt(14.0);
        expect(ge(clear.declared, 198UZ)) << "nearly every aligned window at 14 dB";
        // the Cramer-Rao bound of the timing error in symbols, sqrt(2 S / (A^2 N)) / pi: S is the noise density at the
        // tone, A the tone's amplitude after the channel filter, N the window's samples
        const double bound = 0.8418 / std::sqrt(static_cast<double>(kPreamble) * std::pow(10.0, 1.4));
        expect(lt(clear.timingError, 1.25 * bound)) << "the timing error in noise, against a bound of " << bound;
        expect(ge(measureAt(10.0).declared, 170UZ)) << "and most at 10 dB, which is already below the chain's own noise knee";

        constexpr std::size_t     kDataWindows = 100000UZ;
        Rng                       data(0xDA7AULL);
        const std::vector<float>  line      = nrziData(kDataWindows / kSps + 4UZ * kPreamble, data);
        const std::vector<CD>     modulated = modulate(std::span<const float>(line));
        const std::vector<double> stream    = runChain(std::span<const CD>(modulated), 20.0, data, std::span<const float>(channel), std::span<const float>(post));

        std::size_t reached = 0UZ;
        std::size_t counted = 0UZ;
        for (std::size_t n = 2UZ * kWindow; n + 2UZ * kWindow < stream.size(); ++n) {
            const double value = estimator.push(stream[n]);
            if (estimator.filled()) {
                reached += value > kDefaultThreshold ? 1UZ : 0UZ;
                ++counted;
            }
        }
        // Random data can hold a run of alternating symbols, which passes the threshold. The check limits how often
        // that happens.
        expect(lt(static_cast<double>(reached) / static_cast<double>(counted), 5.0e-4)) << "random data seldom looks like a preamble: " << reached << " windows of " << counted;
    };
};

int main() { /* tests are automatically registered and run */ }
