#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <print>
#include <span>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include <gnuradio-4.0/meta/MagicEnum.hpp>

#include <gnuradio-4.0/algorithm/analysis/Autocorrelation.hpp>
#include <gnuradio-4.0/algorithm/rng/GaussianNoise.hpp>
#include <gnuradio-4.0/algorithm/rng/Xoshiro256pp.hpp>

using namespace boost::ut;
using gr::analysis::AcfConfig;
using gr::analysis::AcfKind;
using gr::analysis::acfLagTail;
using gr::analysis::acfMedianLowerBound;
using gr::analysis::acfNormalDeviate;
using gr::analysis::AcfNormalization;
using gr::analysis::acfPeakThresholdDb;
using gr::analysis::acfRealThreshold;
using gr::analysis::acfRecordThreshold;
using gr::analysis::AcfResult;
using gr::analysis::acfScatter;
using gr::analysis::acfThreshold;

namespace {

using Complex           = std::complex<float>;
constexpr double kTwoPi = 2. * std::numbers::pi_v<double>;

/// One published record, copied out of the spans the kernel passes to its sink.
struct Record {
    std::vector<float> magnitude{};
    std::vector<float> phase{};
    double             zeroLag{};
    double             scatter{};
    double             threshold{};
    double             peakThresholdDb{};
    std::uint64_t      sampleStart{};
    std::size_t        nAveraged{};
    std::uint64_t      nDistinct{};
    double             nPairs{};
    std::size_t        scatterLag{};
    bool               realValued{};
};

[[nodiscard]] Record copyOf(const AcfResult& result) {
    return Record{
        .magnitude       = std::vector<float>(result.magnitude.begin(), result.magnitude.end()),
        .phase           = std::vector<float>(result.phase.begin(), result.phase.end()),
        .zeroLag         = result.zeroLag,
        .scatter         = result.scatter,
        .threshold       = result.threshold,
        .peakThresholdDb = result.peakThresholdDb,
        .sampleStart     = result.sampleStart,
        .nAveraged       = result.nAveraged,
        .nDistinct       = result.nDistinctSamples,
        .nPairs          = result.nPairs,
        .scatterLag      = result.scatterLag,
        .realValued      = result.realValued,
    };
}

/// @brief Drives a prepared kernel over one span, presenting the remainder again after each call.
template<typename T>
[[nodiscard]] std::vector<Record> drive(gr::analysis::Autocorrelation<T>& kernel, std::span<const T> in, bool flushTail = true) {
    std::vector<Record> records;
    const auto          sink = [&records](const AcfResult& result) { records.push_back(copyOf(result)); };
    std::size_t         at   = 0UZ;
    while (at < in.size()) {
        const std::size_t used = kernel.process(in.subspan(at), sink);
        if (used == 0UZ) {
            break;
        }
        at += used;
    }
    if (flushTail) {
        std::ignore = kernel.flush(sink);
    }
    return records;
}

/// @brief The whole estimate of one window by the direct `O(N L)` sum in double, the reference for the transform path.
///
/// It tapers the mean-removed sequence and sums the products at each lag. With the mean removed it adds
/// `r_w(tau) / (r_w(0) (N - 1))` of the zero lag to lag `tau`. It divides by the taper's own autocorrelation or by
/// its value at zero.
template<typename T>
[[nodiscard]] std::vector<double> directRatios(const AcfConfig& config, std::span<const T> window) {
    const std::size_t        n     = config.windowLength;
    const std::size_t        lags  = config.maxLag;
    const std::vector<float> taper = gr::algorithm::window::create<float>(config.window, n).value();

    std::vector<std::complex<double>> u(n);
    std::complex<double>              mean{};
    for (std::size_t k = 0UZ; k < n; ++k) {
        std::complex<double> value{};
        if constexpr (std::is_same_v<T, float>) {
            const double sample = static_cast<double>(window[k]);
            value               = config.kind == AcfKind::envelope ? std::complex<double>(sample * sample, 0.) : std::complex<double>(sample, 0.);
        } else {
            const double re = static_cast<double>(window[k].real());
            const double im = static_cast<double>(window[k].imag());
            value           = config.kind == AcfKind::envelope ? std::complex<double>(re * re + im * im, 0.) : std::complex<double>(re, im);
        }
        u[k] = value;
        mean += value;
    }
    mean /= static_cast<double>(n);
    if (!config.removeMean) {
        mean = std::complex<double>{};
    }
    for (std::size_t k = 0UZ; k < n; ++k) {
        u[k] = (u[k] - mean) * static_cast<double>(taper[k]);
    }

    std::vector<double>               ratios(lags + 1UZ, 0.);
    std::vector<double>               taperAcf(lags + 1UZ, 0.);
    std::vector<std::complex<double>> sums(lags + 1UZ);
    std::vector<double>               magnitudes(lags + 1UZ, 0.);
    for (std::size_t lag = 0UZ; lag <= lags; ++lag) {
        double rw{};
        for (std::size_t k = 0UZ; k + lag < n; ++k) {
            rw += static_cast<double>(taper[k]) * static_cast<double>(taper[k + lag]);
            sums[lag] += u[k + lag] * std::conj(u[k]);
        }
        taperAcf[lag] = rw;
    }
    for (std::size_t lag = 0UZ; lag <= lags; ++lag) {
        const double restored = config.removeMean && lag > 0UZ ? sums[0UZ].real() * taperAcf[lag] / (taperAcf[0UZ] * static_cast<double>(n - 1UZ)) : 0.;
        magnitudes[lag]       = std::abs(sums[lag] + restored);
    }
    for (std::size_t lag = 0UZ; lag <= lags; ++lag) {
        double ratio = magnitudes[0UZ] > 0. ? magnitudes[lag] / magnitudes[0UZ] : 0.;
        if (config.normalization == AcfNormalization::unbiased) {
            ratio = taperAcf[lag] > 0. ? ratio * taperAcf[0UZ] / taperAcf[lag] : 0.;
        }
        ratios[lag] = ratio;
    }
    return ratios;
}

[[nodiscard]] std::vector<Complex> complexNoise(std::size_t n, std::uint64_t seed) {
    gr::rng::Xoshiro256pp         rng(seed);
    gr::rng::GaussianNoise<float> gauss(rng);
    std::vector<Complex>          out(n);
    for (Complex& sample : out) {
        sample = gauss.complexSample();
    }
    return out;
}

[[nodiscard]] std::vector<float> realNoise(std::size_t n, std::uint64_t seed) {
    gr::rng::Xoshiro256pp         rng(seed);
    gr::rng::GaussianNoise<float> gauss(rng);
    std::vector<float>            out(n);
    for (float& sample : out) {
        sample = gauss();
    }
    return out;
}

/// @brief The largest published ratio over lags `[first, last]`, and its lag.
[[nodiscard]] std::pair<std::size_t, double> peakOver(std::span<const float> magnitude, std::size_t first, std::size_t last) {
    std::size_t at   = first;
    double      best = -1.;
    for (std::size_t lag = first; lag <= last && lag < magnitude.size(); ++lag) {
        if (static_cast<double>(magnitude[lag]) > best) {
            best = static_cast<double>(magnitude[lag]);
            at   = lag;
        }
    }
    return {at, best};
}

/// @brief The scatter of each lag `0..L` of a record of rectangular windows `hop` apart. A product at lag `tau` carries
/// one unit of weight per window that holds it. The sum of the squared weights is then
/// `K (N - tau) + 2 sum_m (K - m) max(0, N - tau - m hop)`.
[[nodiscard]] std::vector<double> rectangularScatter(std::size_t n, std::size_t lags, std::size_t hop, std::size_t windows, AcfNormalization normalization) {
    std::vector<double> scatter(lags + 1UZ, 0.);
    for (std::size_t lag = 1UZ; lag <= lags; ++lag) {
        auto squares = static_cast<double>(windows * (n - lag));
        for (std::size_t m = 1UZ; m < windows && m * hop < n - lag; ++m) {
            squares += 2. * static_cast<double>(windows - m) * static_cast<double>(n - lag - m * hop);
        }
        const auto divisor = static_cast<double>(windows * (normalization == AcfNormalization::biased ? n : n - lag));
        scatter[lag]       = std::sqrt(squares) / divisor;
    }
    return scatter;
}

[[nodiscard]] AcfConfig baseConfig(std::size_t n, std::size_t lags, AcfKind kind, AcfNormalization normalization) {
    AcfConfig config{};
    config.windowLength  = n;
    config.maxLag        = lags;
    config.kind          = kind;
    config.normalization = normalization;
    config.overlap       = 0.;
    config.nAverages     = 1UZ;
    return config;
}

} // namespace

const suite<"autocorrelation free functions"> _acfFunctions = [] {
    "the detection multiple depends on the searched lags and the rate alone"_test = [] {
        // at one pair the threshold is the multiple sqrt(ln(L/p)) itself
        constexpr std::array<std::pair<std::size_t, double>, 4> kCases{{{256UZ, 3.186}, {1024UZ, 3.397}, {2048UZ, 3.497}, {4096UZ, 3.595}}};
        for (const auto& [lags, expected] : kCases) {
            const double multiple = acfThreshold(1UZ, lags, 1e-2);
            expect(std::abs(multiple - expected) < 1e-3) << std::format("L={} p=1e-2: multiple {:.4f} against {:.4f}", lags, multiple, expected);
        }
        constexpr std::array<std::pair<std::size_t, double>, 4> kTighter{{{256UZ, 3.529}, {1024UZ, 3.720}, {2048UZ, 3.812}, {4096UZ, 3.902}}};
        for (const auto& [lags, expected] : kTighter) {
            const double multiple = acfThreshold(1UZ, lags, 1e-3);
            expect(std::abs(multiple - expected) < 1e-3) << std::format("L={} p=1e-3: multiple {:.4f} against {:.4f}", lags, multiple, expected);
        }
        // and it scales as the scatter does
        expect(std::abs(acfThreshold(4096UZ, 1024UZ, 1e-3) - 3.720 / 64.) < 1e-4);
    };

    "the median's lower bound holds its tail by the exact binomial count"_test = [] {
        // With equal scatters the count of lags below a height is binomial. The median of the L lags and lag 0 lies
        // below the height when floor((L+1)/2) + 1 lags do.
        constexpr double scatter = 0.03;
        for (const std::size_t lags : {16UZ, 255UZ, 1024UZ}) {
            for (const bool real : {false, true}) {
                for (const double tail : {5e-3, 5e-2}) {
                    const std::vector<double> equal(lags, scatter);
                    const double              height = acfMedianLowerBound(equal, tail, real);
                    const double              below  = 1. - acfLagTail(height, scatter, real);
                    const auto                count  = static_cast<double>(lags);
                    double                    exact  = 0.;
                    for (std::size_t k = (lags + 1UZ) / 2UZ + 1UZ; k <= lags; ++k) {
                        const auto hits = static_cast<double>(k);
                        exact += std::exp(std::lgamma(count + 1.) - std::lgamma(hits + 1.) - std::lgamma(count - hits + 1.) + hits * std::log(below) + (count - hits) * std::log(1. - below));
                    }
                    std::println("median lower bound: L={:>4} {} tail {}: {:.4f} scatters, exact probability below it {:.3e}", lags, real ? "real" : "complex", tail, height / scatter, exact);
                    expect(exact <= tail) << std::format("L={} {} tail {}: exact {:.3e}", lags, real ? "real" : "complex", tail, exact);
                    const std::vector<double> doubled(lags, 2. * scatter);
                    expect(eq(acfMedianLowerBound(doubled, tail, real), 2. * height)) << "the bound scales with the scatter";
                }
            }
        }
        const std::vector<double> single{scatter};
        expect(eq(acfMedianLowerBound(single, 1e-3, false), 1.)) << "over one lag the median is lag 0 or above it";
        std::vector<double> mostlySilent(16UZ, 0.);
        mostlySilent[0UZ] = scatter;
        expect(eq(acfMedianLowerBound(mostlySilent, 1e-3, false), 0.)) << "a median of silent lags reads zero";
        expect(std::isinf(acfPeakThresholdDb(mostlySilent, 1e-3, false))) << "and no margin over it holds";
    };

    "a real estimate has a heavier tail and needs a higher threshold"_test = [] {
        // The two-sided normal deviate t solves erfc(t/sqrt2) = tail. The checks use its tabulated values.
        expect(std::abs(acfNormalDeviate(0.05) - 1.959964) < 1e-5) << std::format("{:.6f}", acfNormalDeviate(0.05));
        expect(std::abs(acfNormalDeviate(0.01) - 2.575829) < 1e-5) << std::format("{:.6f}", acfNormalDeviate(0.01));
        expect(std::abs(acfNormalDeviate(0.002699796) - 3.) < 1e-5) << std::format("{:.6f}", acfNormalDeviate(0.002699796));

        const double              rayleigh = acfThreshold(3072UZ, 1024UZ, 1e-3);
        const double              normal   = acfRealThreshold(3072UZ, 1024UZ, 1e-3);
        const std::vector<double> equal(1024UZ, acfScatter(3072UZ));
        expect(normal > rayleigh) << std::format("real {:.5f} against complex {:.5f}", normal, rayleigh);
        std::println("thresholds at nPairs=3072, L=1024, p=1e-3: complex {:.5f} ({:.3f} dB over the median), real {:.5f} ({:.3f} dB)", rayleigh, acfPeakThresholdDb(equal, 1e-3, false), normal, acfPeakThresholdDb(equal, 1e-3, true));
    };

    "over lags of equal scatter the record threshold is the closed form"_test = [] {
        const std::vector<double> equal(1024UZ, acfScatter(3072UZ));
        for (const double pFa : {1e-2, 1e-3}) {
            const double complexThreshold = acfRecordThreshold(equal, pFa, false);
            const double realThreshold    = acfRecordThreshold(equal, pFa, true);
            expect(std::abs(complexThreshold / acfThreshold(3072UZ, 1024UZ, pFa) - 1.) < 1e-12) << std::format("p={}: complex {:.9f}", pFa, complexThreshold);
            expect(std::abs(realThreshold / acfRealThreshold(3072UZ, 1024UZ, pFa) - 1.) < 1e-9) << std::format("p={}: real {:.9f}", pFa, realThreshold);
        }
        // a lag of zero scatter publishes zero and adds nothing to the rate
        std::vector<double> withSilent = equal;
        withSilent.push_back(0.);
        expect(std::abs(acfRecordThreshold(withSilent, 1e-3, false) / acfRecordThreshold(equal, 1e-3, false) - 1.) < 1e-12);
    };
};

const suite<"autocorrelation kernel"> _acfKernel = [] {
    "Wiener-Khinchin equals the direct sum"_test = [] {
        using Taper = gr::algorithm::window::Type;
        constexpr std::array<std::tuple<std::size_t, std::size_t, Taper>, 5> kGeometries{{{64UZ, 8UZ, Taper::rectangular}, {256UZ, 100UZ, Taper::rectangular}, {2048UZ, 512UZ, Taper::rectangular}, {1024UZ, 1023UZ, Taper::rectangular}, {1024UZ, 256UZ, Taper::hann}}};
        const auto                                                           check = []<typename T>(const AcfConfig& config, const std::vector<T>& input) {
            gr::analysis::Autocorrelation<T> kernel;
            kernel.prepare(config).value();
            const std::vector<Record> records = drive(kernel, std::span<const T>(input));
            expect(fatal(eq(records.size(), 1UZ))) << "one window, one record";
            const std::vector<float>& magnitude = records[0UZ].magnitude;
            const std::vector<double> reference = directRatios<T>(config, std::span<const T>(input));
            const std::string         label     = std::format("N={} L={} {} {} {} of {} input", config.windowLength, config.maxLag, magic_enum::enum_name(config.window), gr::analysis::acfKindName(config.kind), gr::analysis::acfNormalizationName(config.normalization), std::is_same_v<T, float> ? "real" : "complex");
            expect(fatal(eq(magnitude.size(), reference.size()))) << label;
            expect(magnitude[0UZ] == 1.f) << label << ": lag zero is exactly one by construction";

            std::size_t apart = 0UZ;
            std::size_t last  = 0UZ;
            for (std::size_t lag = 0UZ; lag < reference.size(); ++lag) {
                if (!(std::abs(static_cast<double>(magnitude[lag]) - reference[lag]) < 1e-5 * std::max(reference[lag], 1e-6))) {
                    ++apart;
                    last = lag;
                }
            }
            expect(eq(apart, 0UZ)) << std::format("{}: lags off by 1e-5 or more, the last at {}: {:.9f} against {:.9f}", label, last, magnitude[last], reference[last]);
        };
        for (const auto& [n, lags, taper] : kGeometries) {
            const std::vector<Complex> complexInput = complexNoise(n, 0x9E37ULL + n);
            const std::vector<float>   realInput    = realNoise(n, 0xC0FFEEULL + n);
            for (const AcfKind kind : {AcfKind::complex, AcfKind::envelope}) {
                for (const AcfNormalization normalization : {AcfNormalization::unbiased, AcfNormalization::biased}) {
                    AcfConfig config = baseConfig(n, lags, kind, normalization);
                    config.window    = taper;
                    check(config, complexInput);
                    check(config, realInput);
                }
            }
        }
    };

    "an envelope modulation is found at its period, above the record's threshold"_test = [] {
        constexpr std::size_t n      = 4096UZ;
        constexpr std::size_t lags   = 1024UZ;
        constexpr std::size_t period = 64UZ;
        std::vector<Complex>  input  = complexNoise(n, 0x9005ULL);
        for (std::size_t k = 0UZ; k < n; ++k) {
            input[k] *= static_cast<float>(std::sqrt(1. + 0.9 * std::cos(kTwoPi * static_cast<double>(k) / static_cast<double>(period))));
        }
        gr::analysis::Autocorrelation<Complex> kernel;
        kernel.prepare(baseConfig(n, lags, AcfKind::envelope, AcfNormalization::unbiased)).value();
        const std::vector<Record> found = drive(kernel, std::span<const Complex>(input));
        expect(fatal(eq(found.size(), 1UZ)));

        // The magnitude of a cosine also peaks at the odd half periods. The search stays within a quarter period.
        const auto [at, best] = peakOver(found[0UZ].magnitude, period - period / 4UZ, period + period / 4UZ);
        expect(at >= period - period / 8UZ && at <= period + period / 8UZ) << std::format("lag {} against {}", at, period);
        expect(best > found[0UZ].threshold) << std::format("{:.4f} against the threshold {:.4f}", best, found[0UZ].threshold);
        expect(found[0UZ].realValued) << "an envelope estimate is real";
    };

    "mean removal, and a constant-modulus envelope with nothing to correlate"_test = [] {
        constexpr std::size_t n    = 4096UZ;
        constexpr std::size_t lags = 512UZ;

        std::vector<Complex> offset = complexNoise(n, 0xD1CEULL);
        for (Complex& sample : offset) {
            sample += Complex{1.f, 0.f}; // a DC offset equal to the rms
        }

        AcfConfig kept  = baseConfig(n, lags, AcfKind::complex, AcfNormalization::unbiased);
        kept.removeMean = false;
        gr::analysis::Autocorrelation<Complex> keptKernel;
        keptKernel.prepare(kept).value();
        const std::vector<Record> withPedestal = drive(keptKernel, std::span<const Complex>(offset));
        double                    lowest       = 1.;
        for (std::size_t lag = 1UZ; lag <= lags; ++lag) {
            lowest = std::min(lowest, static_cast<double>(withPedestal[0UZ].magnitude[lag]));
        }
        std::println("mean kept: an offset puts a pedestal of at least {:.4f} under every lag", lowest);
        expect(lowest >= 0.4) << std::format("every lag reads at least 0.4, lowest {:.4f}", lowest);

        AcfConfig removed  = kept;
        removed.removeMean = true;
        gr::analysis::Autocorrelation<Complex> removedKernel;
        removedKernel.prepare(removed).value();
        const std::vector<Record> withoutPedestal = drive(removedKernel, std::span<const Complex>(offset));
        const auto [at, best]                     = peakOver(withoutPedestal[0UZ].magnitude, 1UZ, lags);
        std::ignore                               = at;
        std::println("mean removed: the largest lag reads {:.4f} against a scatter of {:.4f}", best, withoutPedestal[0UZ].scatter);
        expect(best < 6. * withoutPedestal[0UZ].scatter) << "with the mean removed every lag stays under six scatter units";

        // A constant-modulus input has no envelope fluctuation. The estimator counts the window degenerate and
        // publishes no record.
        std::vector<Complex>  constant(n);
        gr::rng::Xoshiro256pp rng(0x1234ULL);
        for (std::size_t k = 0UZ; k < n; ++k) {
            const double phase = kTwoPi * rng.uniform01<double>();
            constant[k]        = Complex{static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase))};
        }
        AcfConfig                              envelope = baseConfig(n, lags, AcfKind::envelope, AcfNormalization::unbiased);
        gr::analysis::Autocorrelation<Complex> envelopeKernel;
        envelopeKernel.prepare(envelope).value();
        const std::vector<Record> none = drive(envelopeKernel, std::span<const Complex>(constant));
        expect(none.empty()) << "a constant-modulus envelope publishes no record";
        expect(eq(envelopeKernel.nDegenerate, std::uint64_t{1ULL})) << "and the window is counted degenerate";
        expect(eq(envelopeKernel.nWindows, std::uint64_t{1ULL}));
        expect(eq(envelopeKernel.nRecords, std::uint64_t{0ULL}));
    };

    "the window counters add up, and the remainder stays with the caller"_test = [] {
        constexpr std::size_t n      = 256UZ;
        constexpr std::size_t lags   = 64UZ;
        AcfConfig             config = baseConfig(n, lags, AcfKind::complex, AcfNormalization::unbiased);
        config.overlap               = 0.5;
        config.nAverages             = 4UZ;

        gr::analysis::Autocorrelation<Complex> kernel;
        kernel.prepare(config).value();
        expect(eq(kernel.hop(), 128UZ));

        const std::vector<Complex> input = complexNoise(2000UZ, 0x777ULL);
        std::vector<Record>        records;
        const auto                 sink = [&records](const AcfResult& result) { records.push_back(copyOf(result)); };
        std::size_t                at   = 0UZ;
        while (at < input.size()) {
            const std::size_t used = kernel.process(std::span<const Complex>(input).subspan(at), sink);
            if (used == 0UZ) {
                break;
            }
            at += used;
        }
        const std::size_t tail = input.size() - at;
        expect(lt(tail, n)) << "the remainder is shorter than a window";
        expect(eq(kernel.nSamples, at));
        expect(eq(kernel.nWindows, config.nAverages * kernel.nRecords + kernel.windowsPending() + kernel.nDegenerate + kernel.nNonFinite));
        expect(eq(records.size(), kernel.nRecords));
        for (std::size_t k = 0UZ; k < records.size(); ++k) {
            expect(eq(records[k].nAveraged, config.nAverages));
            expect(eq(records[k].sampleStart, k * config.nAverages * kernel.hop()));
            expect(eq(records[k].nDistinct, n + (config.nAverages - 1UZ) * kernel.hop()));
        }
        std::ignore = kernel.flush(sink);
        expect(eq(kernel.nPartialFlushes, records.size() > 0UZ ? 1UZ : 0UZ));
    };

    "the scatter counts the products overlapping windows share"_test = [] {
        constexpr std::size_t      n        = 256UZ;
        constexpr std::size_t      lags     = 64UZ;
        constexpr std::size_t      averages = 4UZ;
        const std::vector<Complex> input    = complexNoise(4096UZ, 0x5CA7ULL);
        for (const double overlap : {0., 0.5, 0.75}) {
            for (const AcfNormalization normalization : {AcfNormalization::unbiased, AcfNormalization::biased}) {
                AcfConfig config = baseConfig(n, lags, AcfKind::complex, normalization);
                config.overlap   = overlap;
                config.nAverages = averages;
                gr::analysis::Autocorrelation<Complex> kernel;
                kernel.prepare(config).value();
                const std::vector<Record> records = drive(kernel, std::span<const Complex>(input), false);
                expect(fatal(ge(records.size(), 1UZ)));
                const std::vector<double> closed = rectangularScatter(n, lags, kernel.hop(), averages, normalization);
                for (std::size_t lag = 1UZ; lag <= lags; ++lag) {
                    expect(std::abs(kernel.lagScatter()[lag] / closed[lag] - 1.) < 1e-9) << std::format("overlap {} {} lag {}: {:.8f} against {:.8f}", overlap, gr::analysis::acfNormalizationName(normalization), lag, kernel.lagScatter()[lag], closed[lag]);
                }
                const auto   noisiest = static_cast<std::size_t>(std::distance(closed.begin(), std::ranges::max_element(closed)));
                const double divisor  = static_cast<double>(normalization == AcfNormalization::biased ? n : n - noisiest);
                const double pairs    = std::pow(static_cast<double>(n - noisiest) / (divisor * closed[noisiest]), 2.);
                expect(eq(records[0UZ].scatterLag, noisiest)) << std::format("overlap {} {}: the scatter holds for the noisiest lag", overlap, gr::analysis::acfNormalizationName(normalization));
                expect(std::abs(records[0UZ].scatter / closed[noisiest] - 1.) < 1e-9);
                expect(std::abs(records[0UZ].nPairs / pairs - 1.) < 1e-9) << std::format("{:.3f} effective products against {:.3f}", records[0UZ].nPairs, pairs);
                expect(eq(noisiest, normalization == AcfNormalization::biased ? 1UZ : lags)) << "the biased scatter is largest at lag 1, the unbiased at lag L";
            }
        }
    };

    "the threshold holds the stated false-alarm rate under each taper, overlap and normalization"_test = [] {
        constexpr std::size_t n        = 192UZ;
        constexpr std::size_t lags     = 64UZ;
        constexpr std::size_t averages = 4UZ;
        constexpr std::size_t records  = 400UZ;
        constexpr double      pFa      = 0.25;
        std::uint64_t         seed     = 0xFA1A0000ULL;
        for (const auto& [taper, overlap, normalization] : {std::tuple{gr::algorithm::window::Type::rectangular, 0.5, AcfNormalization::biased}, std::tuple{gr::algorithm::window::Type::hann, 0., AcfNormalization::unbiased}}) {
            AcfConfig config      = baseConfig(n, lags, AcfKind::complex, normalization);
            config.window         = taper;
            config.overlap        = overlap;
            config.nAverages      = averages;
            config.falseAlarmRate = pFa;
            gr::analysis::Autocorrelation<Complex> kernel;
            kernel.prepare(config).value();

            const std::vector<Complex> noise     = complexNoise(records * averages * kernel.hop() + n, ++seed);
            std::size_t                fired     = 0UZ;
            std::size_t                seen      = 0UZ;
            double                     threshold = 0.;
            const auto                 sink      = [&](const AcfResult& result) {
                if (seen++ < records) {
                    threshold = result.threshold;
                    fired += *std::ranges::max_element(result.magnitude.subspan(1UZ)) > static_cast<float>(result.threshold) ? 1UZ : 0UZ;
                }
            };
            std::size_t at = 0UZ;
            while (at < noise.size()) {
                const std::size_t used = kernel.process(std::span<const Complex>(noise).subspan(at), sink);
                if (used == 0UZ) {
                    break;
                }
                at += used;
            }
            // Noise lags are close to independent. A record clears the threshold with a probability near
            // 1 - prod(1 - tail) over its lags, a little below the stated rate the union bound sets. The lags
            // share the zero lag and the window means, and the measured rate lies up to a few percent below
            // that product. A correct threshold falls outside four binomial standard deviations about it in
            // about 1 of 4000 runs of the two arms.
            double quiet = 1.;
            for (const double scatter : kernel.lagScatter().subspan(1UZ)) {
                quiet *= 1. - acfLagTail(threshold, scatter, false);
            }
            const double expected = 1. - quiet;
            const double bound    = 4. * std::sqrt(expected * (1. - expected) / static_cast<double>(records));
            const double measured = static_cast<double>(fired) / static_cast<double>(records);
            std::println("false alarms: {} overlap {} {}: {} of {} records, rate {:.4f} against {:.4f} +/- {:.4f} (stated {:.4f})", magic_enum::enum_name(taper), overlap, gr::analysis::acfNormalizationName(normalization), fired, records, measured, expected, bound, pFa);
            expect(fatal(ge(seen, records)));
            expect(expected <= pFa) << "the union bound lies at or above the rate of independent lags";
            expect(std::abs(measured - expected) <= bound) << std::format("{} overlap {} {}: rate {:.4f} against {:.4f} within {:.4f}", magic_enum::enum_name(taper), overlap, gr::analysis::acfNormalizationName(normalization), measured, expected, bound);
        }
    };

    "under long averaging a noise lag has zero mean, and the threshold holds its rate"_test = [] {
        // Mean removal alone gives each lag of white noise the mean -1/(N-1) of the zero lag under the unbiased
        // normalization and -r_w(tau)/(r_w(0) (N-1)) under the biased one. The scatter falls as 1/sqrt(K), and the
        // offset does not. At N = 64 and K = 64 the offset is about one scatter unit. The estimator adds the offset
        // back.
        constexpr std::size_t n        = 64UZ;
        constexpr std::size_t lags     = 16UZ;
        constexpr std::size_t averages = 64UZ;
        constexpr std::size_t records  = 100UZ;
        constexpr double      pFa      = 0.1;
        std::uint64_t         seed     = 0x0FF5E700ULL;
        for (const auto& [taper, overlap, normalization] : {std::tuple{gr::algorithm::window::Type::rectangular, 0., AcfNormalization::unbiased}, std::tuple{gr::algorithm::window::Type::hann, 0.5, AcfNormalization::biased}}) {
            AcfConfig config      = baseConfig(n, lags, AcfKind::complex, normalization);
            config.window         = taper;
            config.overlap        = overlap;
            config.nAverages      = averages;
            config.falseAlarmRate = pFa;
            gr::analysis::Autocorrelation<Complex> kernel;
            kernel.prepare(config).value();
            const std::span<const double> taperAcf = kernel.taperAutocorrelation();
            const bool                    biased   = normalization == AcfNormalization::biased;
            // the size of the offset mean removal alone gives lag `tau`
            const auto offset = [&taperAcf, biased](std::size_t lag) { return (biased ? taperAcf[lag] / taperAcf[0UZ] : 1.) / static_cast<double>(n - 1UZ); };

            const std::vector<Complex> noise     = complexNoise(records * averages * kernel.hop() + n, ++seed);
            std::size_t                fired     = 0UZ;
            std::size_t                seen      = 0UZ;
            double                     threshold = 0.;
            double                     relative  = 0.; // the sum of each lag's real part over its offset
            const auto                 sink      = [&](const AcfResult& result) {
                if (seen++ < records) {
                    threshold = result.threshold;
                    fired += *std::ranges::max_element(result.magnitude.subspan(1UZ)) > static_cast<float>(result.threshold) ? 1UZ : 0UZ;
                    for (std::size_t lag = 1UZ; lag <= lags; ++lag) {
                        relative += static_cast<double>(result.magnitude[lag]) * std::cos(static_cast<double>(result.phase[lag])) / offset(lag);
                    }
                }
            };
            std::size_t at = 0UZ;
            while (at < noise.size()) {
                const std::size_t used = kernel.process(std::span<const Complex>(noise).subspan(at), sink);
                if (used == 0UZ) {
                    break;
                }
                at += used;
            }
            expect(fatal(ge(seen, records)));

            // The real part of a lag scatters by s/sqrt(2) about its mean. The mean below averages `records * lags`
            // such parts, each over its lag's offset, and has the standard error below. Without the share the
            // estimator adds back, it would lie near -1.
            double quiet  = 1.;
            double spread = 0.;
            for (std::size_t lag = 1UZ; lag <= lags; ++lag) {
                const double scatter = kernel.lagScatter()[lag];
                quiet *= 1. - acfLagTail(threshold, scatter, false);
                spread += 0.5 * (scatter / offset(lag)) * (scatter / offset(lag));
            }
            const double mean          = relative / static_cast<double>(records * lags);
            const double standardError = std::sqrt(spread / static_cast<double>(records)) / static_cast<double>(lags);
            const double expected      = 1. - quiet;
            const double bound         = 4. * std::sqrt(expected * (1. - expected) / static_cast<double>(records));
            const double measured      = static_cast<double>(fired) / static_cast<double>(records);
            std::println("long averaging: {} overlap {} {} K={}: lag mean {:+.3f} offsets (standard error {:.3f}); {} of {} records, rate {:.4f} against {:.4f} +/- {:.4f} (stated {:.4f})", magic_enum::enum_name(taper), overlap, gr::analysis::acfNormalizationName(normalization), averages, mean, standardError, fired, records, measured, expected, bound, pFa);
            expect(std::abs(mean) <= 5. * standardError) << std::format("{} {}: the lags' mean is {:+.3f} offsets, within five standard errors of zero", magic_enum::enum_name(taper), gr::analysis::acfNormalizationName(normalization), mean);
            expect(std::abs(measured - expected) <= bound) << std::format("{} {}: rate {:.4f} against {:.4f} within {:.4f}", magic_enum::enum_name(taper), gr::analysis::acfNormalizationName(normalization), measured, expected, bound);
        }
    };

    "the envelope kind without mean removal publishes an infinite threshold and margin"_test = [] {
        // Without mean removal the envelope of complex Gaussian noise keeps its mean P, and its variance is P^2. Every
        // lag then reads near one half. The complex kind of zero-mean noise keeps lags of zero mean and a finite
        // threshold.
        constexpr std::size_t      n     = 1024UZ;
        constexpr std::size_t      lags  = 16UZ;
        const std::vector<Complex> noise = complexNoise(4UZ * n, 0xE5E5ULL);
        for (const AcfKind kind : {AcfKind::envelope, AcfKind::complex}) {
            AcfConfig config  = baseConfig(n, lags, kind, AcfNormalization::unbiased);
            config.removeMean = false;
            config.nAverages  = 4UZ;
            gr::analysis::Autocorrelation<Complex> kernel;
            kernel.prepare(config).value();
            const std::vector<Record> records = drive(kernel, std::span<const Complex>(noise), false);
            expect(fatal(eq(records.size(), 1UZ)));
            const Record& record = records[0UZ];
            double        sum    = 0.;
            for (std::size_t lag = 1UZ; lag <= lags; ++lag) {
                sum += static_cast<double>(record.magnitude[lag]);
            }
            const double mean = sum / static_cast<double>(lags);
            std::println("mean kept: {} kind: lags 1..{} average {:.4f}; threshold {}, margin {} dB", gr::analysis::acfKindName(kind), lags, mean, record.threshold, record.peakThresholdDb);
            if (kind == AcfKind::envelope) {
                expect(std::abs(mean - 0.5) < 0.1) << std::format("the envelope lags average {:.4f}, near one half", mean);
                expect(std::isinf(record.threshold) && record.threshold > 0.) << "the envelope kind publishes no finite threshold";
                expect(std::isinf(record.peakThresholdDb) && record.peakThresholdDb > 0.) << "and no finite margin";
            } else {
                expect(std::isfinite(record.threshold)) << "the complex kind keeps a finite threshold";
                expect(std::isfinite(record.peakThresholdDb)) << "and a finite margin";
            }
        }
    };

    "the decibel margin over a record's own median holds the stated rate"_test = [] {
        // A detector refers the margin to the median of the record's L + 1 values, lag 0 included, and fires at a
        // local maximum of lags 1..L-1 above it.
        const auto fires = [](std::span<const float> magnitude, double marginDb) {
            if (magnitude.empty()) {
                return false;
            }
            std::vector<float> sorted(magnitude.begin(), magnitude.end());
            const auto         middle = static_cast<std::ptrdiff_t>(sorted.size() / 2UZ);
            std::nth_element(sorted.begin(), sorted.begin() + middle, sorted.end());
            const double cutoff = static_cast<double>(sorted.at(static_cast<std::size_t>(middle))) * std::pow(10., marginDb / 10.);
            for (std::size_t lag = 1UZ; lag + 1UZ < magnitude.size(); ++lag) {
                if (static_cast<double>(magnitude[lag]) > cutoff && magnitude[lag] >= magnitude[lag - 1UZ] && magnitude[lag] > magnitude[lag + 1UZ]) {
                    return true;
                }
            }
            return false;
        };
        constexpr std::size_t n       = 64UZ;
        constexpr std::size_t records = 3000UZ;
        constexpr double      pFa     = 0.02;
        // Four binomial standard deviations over the stated rate: a detector at exactly that rate exceeds the bound in
        // about 1 of 10000 seeds per arm.
        const double  bound = pFa + 4. * std::sqrt(pFa * (1. - pFa) / static_cast<double>(records));
        std::uint64_t seed  = 0xDB0001ULL;
        for (const auto& [taper, normalization, lags] : {std::tuple{gr::algorithm::window::Type::hann, AcfNormalization::biased, n / 4UZ}, std::tuple{gr::algorithm::window::Type::rectangular, AcfNormalization::biased, n / 2UZ}, std::tuple{gr::algorithm::window::Type::hann, AcfNormalization::unbiased, n - 1UZ}}) {
            AcfConfig config      = baseConfig(n, lags, AcfKind::complex, normalization);
            config.window         = taper;
            config.falseAlarmRate = pFa;
            gr::analysis::Autocorrelation<Complex> kernel;
            kernel.prepare(config).value();

            const std::vector<Complex> noise  = complexNoise(records * n, ++seed);
            std::size_t                fired  = 0UZ;
            double                     margin = 0.;
            const auto                 sink   = [&](const AcfResult& result) {
                margin = result.peakThresholdDb;
                fired += fires(result.magnitude, result.peakThresholdDb) ? 1UZ : 0UZ;
            };
            expect(fatal(eq(kernel.process(std::span<const Complex>(noise), sink), noise.size())));
            expect(fatal(eq(kernel.nRecords, std::uint64_t{records})));
            const double measured = static_cast<double>(fired) / static_cast<double>(records);
            std::println("median margin: {} {} L={:>3} of N={}: {:.3f} dB, {} of {} records, rate {:.4f} against at most {:.4f} (bound {:.4f})", magic_enum::enum_name(taper), gr::analysis::acfNormalizationName(normalization), lags, n, margin, fired, records, measured, pFa, bound);
            expect(measured <= bound) << std::format("{} {} L={}: rate {:.4f} against {:.4f}", magic_enum::enum_name(taper), gr::analysis::acfNormalizationName(normalization), lags, measured, bound);
        }
    };

    "a lag whose noise model lies below the transform's resolution publishes zero and is left out of the threshold"_test = [] {
        // Under the unbiased normalization a Hann taper's correlation at the lags next to N is a product of its end
        // values, and its `sum c^2` lies far below the transform's rounding. The reference forms `sum c^2` and `r_w` by
        // direct sums over the record's windows.
        constexpr std::size_t    n     = 1024UZ;
        constexpr std::size_t    lags  = n - 1UZ;
        const std::vector<float> taper = gr::algorithm::window::create<float>(gr::algorithm::window::Type::hann, n).value();
        for (const auto& [averages, overlap] : {std::pair{1UZ, 0.}, std::pair{4UZ, 0.5}}) {
            AcfConfig config = baseConfig(n, lags, AcfKind::complex, AcfNormalization::unbiased);
            config.window    = gr::algorithm::window::Type::hann;
            config.overlap   = overlap;
            config.nAverages = averages;
            gr::analysis::Autocorrelation<Complex> kernel;
            kernel.prepare(config).value();
            const std::size_t          hop     = kernel.hop();
            const std::size_t          span    = n + (averages - 1UZ) * hop;
            const std::vector<Complex> noise   = complexNoise(2UZ * averages * hop + n, 0x2E50ULL + averages);
            const std::vector<Record>  records = drive(kernel, std::span<const Complex>(noise), false);
            expect(fatal(ge(records.size(), 2UZ)));

            std::vector<double> squares(lags + 1UZ, 0.);
            std::vector<double> direct(lags + 1UZ, 0.);
            std::vector<double> weights(span);
            for (std::size_t lag = 0UZ; lag <= lags; ++lag) {
                std::ranges::fill(weights, 0.);
                double overlapSum = 0.;
                for (std::size_t k = 0UZ; k + lag < n; ++k) {
                    const double product = static_cast<double>(taper[k]) * static_cast<double>(taper[k + lag]);
                    overlapSum += product;
                    for (std::size_t window = 0UZ; window < averages; ++window) {
                        weights[window * hop + k] += product;
                    }
                }
                for (const double weight : weights) {
                    squares[lag] += weight * weight;
                }
                direct[lag] = overlapSum > 0. ? std::sqrt(squares[lag]) / (static_cast<double>(averages) * overlapSum) : 0.;
            }

            std::vector<double> kept(lags, 0.);
            std::size_t         silent = 0UZ;
            for (std::size_t lag = 1UZ; lag <= lags; ++lag) {
                const double modeled = kernel.lagScatter()[lag];
                if (modeled > 0.) {
                    kept[lag - 1UZ] = direct[lag];
                    expect(std::abs(modeled / direct[lag] - 1.) < 1e-4) << std::format("K={} lag {}: modeled scatter {:.6g} against the direct sum {:.6g}", averages, lag, modeled, direct[lag]);
                } else {
                    ++silent;
                    for (const Record& record : records) {
                        expect(eq(record.magnitude[lag], 0.f)) << std::format("K={} lag {}: a lag without a model publishes zero", averages, lag);
                    }
                }
                if (squares[lag] > 1e-9 * squares[0UZ]) {
                    expect(modeled > 0.) << std::format("K={} lag {}: a lag well above the resolution keeps its model", averages, lag);
                }
            }
            const double threshold = acfRecordThreshold(kept, config.falseAlarmRate, false);
            std::println("resolution: Hann K={} L={} of N={}: {} lags without a model, noisiest lag {} on {:.2f} products, threshold {:.5f} against {:.5f} over the direct sums", averages, lags, n, silent, records[0UZ].scatterLag, records[0UZ].nPairs, records[0UZ].threshold, threshold);
            expect(ge(records[0UZ].nPairs, 1.)) << "a lag stands on at least one effective product";
            expect(std::abs(records[0UZ].threshold / threshold - 1.) < 1e-4) << "the threshold covers the lags that keep a model";
        }
    };

    "a record published after nAverages falls below the windows pending counts apart from full records"_test = [] {
        constexpr std::size_t n      = 64UZ;
        AcfConfig             config = baseConfig(n, 8UZ, AcfKind::complex, AcfNormalization::unbiased);
        config.nAverages             = 16UZ;
        gr::analysis::Autocorrelation<Complex> kernel;
        kernel.prepare(config).value();

        const std::vector<Complex>     input   = complexNoise(15UZ * n, 0x4A4AULL);
        const std::span<const Complex> samples = std::span<const Complex>(input);
        std::vector<Record>            records;
        const auto                     sink = [&records](const AcfResult& result) { records.push_back(copyOf(result)); };
        expect(eq(kernel.process(samples.first(10UZ * n), sink), 10UZ * n));
        expect(records.empty());
        kernel.setAveraging(4UZ).value();
        expect(eq(kernel.process(samples.subspan(10UZ * n, n), sink), n));
        expect(fatal(eq(records.size(), 1UZ)));
        expect(eq(records[0UZ].nAveraged, 11UZ)) << "the next window publishes every window pending";
        expect(eq(kernel.nLongRecords, std::uint64_t{1ULL})) << "and the record counts as a long one";
        expect(eq(kernel.nRecords, std::uint64_t{0ULL})) << "not as a record of nAverages windows";
        expect(eq(kernel.process(samples.subspan(11UZ * n), sink), 4UZ * n));
        expect(fatal(eq(records.size(), 2UZ)));
        expect(eq(records[1UZ].nAveraged, 4UZ));
        expect(eq(kernel.nRecords, std::uint64_t{1ULL}));
        expect(eq(kernel.nLongRecords, std::uint64_t{1ULL}));
    };

    "a flush counts its record by the windows it holds, after nAverages falls to or below them"_test = [] {
        constexpr std::size_t      n     = 64UZ;
        const std::vector<Complex> input = complexNoise(10UZ * n, 0x4A4BULL);
        struct FlushArm {
            std::size_t   averages;
            std::uint64_t full;
            std::uint64_t longer;
            std::uint64_t partial;
        };
        for (const auto& [averages, full, longer, partial] : {FlushArm{4UZ, 0ULL, 1ULL, 0ULL}, FlushArm{10UZ, 1ULL, 0ULL, 0ULL}, FlushArm{16UZ, 0ULL, 0ULL, 1ULL}}) {
            AcfConfig config = baseConfig(n, 8UZ, AcfKind::complex, AcfNormalization::unbiased);
            config.nAverages = 16UZ;
            gr::analysis::Autocorrelation<Complex> kernel;
            kernel.prepare(config).value();
            std::vector<Record> records;
            const auto          sink = [&records](const AcfResult& result) { records.push_back(copyOf(result)); };
            expect(eq(kernel.process(std::span<const Complex>(input), sink), 10UZ * n));
            expect(fatal(eq(kernel.windowsPending(), 10UZ)));
            kernel.setAveraging(averages).value();
            expect(kernel.flush(sink));
            expect(fatal(eq(records.size(), 1UZ)));
            expect(eq(records[0UZ].nAveraged, 10UZ)) << std::format("nAverages {}: the flush publishes the ten windows pending", averages);
            expect(eq(kernel.nRecords, full)) << std::format("nAverages {}: a record of exactly nAverages windows", averages);
            expect(eq(kernel.nLongRecords, longer)) << std::format("nAverages {}: a record of more", averages);
            expect(eq(kernel.nPartialFlushes, partial)) << std::format("nAverages {}: a record of fewer", averages);
            expect(eq(kernel.nPartialWindows, 10U * partial)) << std::format("nAverages {}: the windows of a record of fewer", averages);
        }
    };

    "a window holding a NaN or an infinity is counted apart and publishes nothing"_test = [] {
        constexpr std::size_t n    = 64UZ;
        constexpr std::size_t lags = 8UZ;
        for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
            std::vector<Complex> input = complexNoise(3UZ * n, 0x0BADULL);
            input[n + 5UZ]             = Complex{bad, 0.f};
            gr::analysis::Autocorrelation<Complex> kernel;
            kernel.prepare(baseConfig(n, lags, AcfKind::complex, AcfNormalization::unbiased)).value();
            const std::vector<Record> records = drive(kernel, std::span<const Complex>(input), false);
            expect(eq(kernel.nWindows, std::uint64_t{3ULL}));
            expect(eq(kernel.nNonFinite, std::uint64_t{1ULL})) << std::format("{}: the window holding it is counted non-finite", bad);
            expect(eq(kernel.nDegenerate, std::uint64_t{0ULL})) << "and not degenerate";
            expect(eq(records.size(), 2UZ));
            for (const Record& record : records) {
                expect(std::ranges::all_of(record.magnitude, [](float value) { return std::isfinite(value); }));
            }
        }
    };

    "prepare and the setters refuse invalid settings"_test = [] {
        gr::analysis::Autocorrelation<Complex> kernel;
        AcfConfig                              config = baseConfig(1024UZ, 256UZ, AcfKind::complex, AcfNormalization::unbiased);

        AcfConfig tooShort    = config;
        tooShort.windowLength = 8UZ;
        expect(!kernel.prepare(tooShort).has_value());
        AcfConfig zeroLag = config;
        zeroLag.maxLag    = 0UZ;
        expect(!kernel.prepare(zeroLag).has_value());
        AcfConfig lagAtWindow = config;
        lagAtWindow.maxLag    = lagAtWindow.windowLength;
        expect(!kernel.prepare(lagAtWindow).has_value());
        AcfConfig noAverages = config;
        noAverages.nAverages = 0UZ;
        expect(!kernel.prepare(noAverages).has_value());
        AcfConfig fullOverlap = config;
        fullOverlap.overlap   = 1.;
        expect(!kernel.prepare(fullOverlap).has_value());
        AcfConfig zeroRate      = config;
        zeroRate.falseAlarmRate = 0.;
        expect(!kernel.prepare(zeroRate).has_value());
        expect(kernel.prepare(config).has_value());
        expect(!kernel.setAveraging(0UZ).has_value());
        expect(!kernel.setFalseAlarmRate(1.).has_value());
    };
};

int main() { /* not needed for UT */ }
