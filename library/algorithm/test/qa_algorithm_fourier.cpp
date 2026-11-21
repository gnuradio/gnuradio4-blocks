#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <random>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <type_traits>
#include <vector>

#include <boost/ut.hpp>

#if defined(__unix__) && !defined(__EMSCRIPTEN__)
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <gnuradio-4.0/meta/formatter.hpp>

#include <gnuradio-4.0/algorithm/filter/FilterDesign.hpp>
#include <gnuradio-4.0/algorithm/fourier/fft.hpp>
#include <gnuradio-4.0/algorithm/fourier/fft_common.hpp>
#include <gnuradio-4.0/algorithm/fourier/window.hpp>

template<typename T>
std::vector<T> generateSinSample(std::size_t N, double sample_rate, double frequency, double amplitude) {
    std::vector<T> signal(N);
    for (std::size_t i = 0; i < N; i++) {
        if constexpr (gr::meta::complex_like<T>) {
            signal[i] = {static_cast<typename T::value_type>(amplitude * std::sin(2. * std::numbers::pi * frequency * static_cast<double>(i) / sample_rate)), 0.};
        } else {
            signal[i] = static_cast<T>(amplitude * std::sin(2. * std::numbers::pi * frequency * static_cast<double>(i) / sample_rate));
        }
    }
    return signal;
}

template<typename TIn>
std::vector<std::complex<double>> naiveDft(const std::vector<TIn>& in) {
    const std::size_t                 n = in.size();
    std::vector<std::complex<double>> out(n);
    for (std::size_t k = 0; k < n; ++k) {
        std::complex<double> acc{};
        for (std::size_t i = 0; i < n; ++i) {
            const double angle = -2. * std::numbers::pi * static_cast<double>((i * k) % n) / static_cast<double>(n);
            acc += std::complex<double>(static_cast<double>(in[i].real()), static_cast<double>(in[i].imag())) * std::polar<double>(1., angle);
        }
        out[k] = acc;
    }
    return out;
}

template<typename TActual>
double relativeL2Error(const TActual& actual, const std::vector<std::complex<double>>& reference) {
    double num = 0.;
    double den = 0.;
    for (std::size_t k = 0; k < reference.size(); ++k) {
        const std::complex<double> a{static_cast<double>(actual[k].real()), static_cast<double>(actual[k].imag())};
        num += std::norm(a - reference[k]);
        den += std::norm(reference[k]);
    }
    return den > 0. ? std::sqrt(num / den) : std::sqrt(num);
}

template<typename T>
std::vector<T> deterministicComplexSignal(std::size_t n) {
    std::vector<T> signal(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double x = std::sin(0.7 * static_cast<double>(i) + 0.3) + 0.4 * std::cos(2.9 * static_cast<double>(i));
        const double y = std::cos(1.3 * static_cast<double>(i) - 0.9) - 0.2 * std::sin(0.11 * static_cast<double>(i));
        signal[i]      = T(static_cast<typename T::value_type>(x), static_cast<typename T::value_type>(y));
    }
    return signal;
}

// The same broadband signal for a real-valued input. Two tones and no symmetry leave every bin occupied.
template<typename T>
std::vector<T> deterministicSignal(std::size_t n) {
    if constexpr (gr::meta::complex_like<T>) {
        return deterministicComplexSignal<T>(n);
    } else {
        std::vector<T> signal(n);
        for (std::size_t i = 0; i < n; ++i) {
            signal[i] = static_cast<T>(std::sin(0.7 * static_cast<double>(i) + 0.3) + 0.4 * std::cos(2.9 * static_cast<double>(i)));
        }
        return signal;
    }
}

template<typename TActual>
std::vector<std::complex<double>> asDoubleSpectrum(const TActual& spectrum) {
    std::vector<std::complex<double>> out(spectrum.size());
    for (std::size_t k = 0; k < spectrum.size(); ++k) {
        out[k] = std::complex<double>(static_cast<double>(spectrum[k].real()), static_cast<double>(spectrum[k].imag()));
    }
    return out;
}

// One bin whose parts spread over 2^-60 to 2^60, every pair of the edge values (signed zeros, infinities, NaN, the
// smallest subnormal, the smallest normal, one and the largest float), then more spread bins in all four quadrants.
std::vector<std::complex<float>> spectrumTestBins(std::size_t n) {
    constexpr float                       inf = std::numeric_limits<float>::infinity();
    constexpr float                       nan = std::numeric_limits<float>::quiet_NaN();
    constexpr float                       sub = std::numeric_limits<float>::denorm_min();
    constexpr float                       low = std::numeric_limits<float>::min();
    constexpr float                       big = std::numeric_limits<float>::max();
    constexpr std::array                  edges{0.f, -0.f, inf, -inf, nan, sub, -sub, low, 1.f, -1.f, big, -big};
    std::mt19937                          rng(4242U);
    std::uniform_real_distribution<float> exponent(-60.f, 60.f);
    std::bernoulli_distribution           negative(0.5);
    const auto                            part = [&] { return negative(rng) ? -std::exp2(exponent(rng)) : std::exp2(exponent(rng)); };

    std::vector<std::complex<float>> bins;
    const float                      first = part();
    bins.emplace_back(first, part());
    for (const float re : edges) {
        for (const float im : edges) {
            bins.emplace_back(re, im);
        }
    }
    while (bins.size() < n) {
        const float re = part();
        bins.emplace_back(re, part());
    }
    bins.resize(n);
    return bins;
}

// True where `got` and `want` are the same infinity, NaN or signed zero, or where they differ by at most
// `units` times 2^-24 of `want` plus `absolute` and two of the smallest subnormal.
bool withinBound(float got, float want, double units, double absolute = 0.) {
    if (!std::isfinite(want) || !std::isfinite(got) || want == 0.f) {
        return (std::isnan(got) && std::isnan(want)) || std::bit_cast<std::uint32_t>(got) == std::bit_cast<std::uint32_t>(want);
    }
    const double bound = units * std::ldexp(std::abs(static_cast<double>(want)), -24) + absolute + 2. * static_cast<double>(std::numeric_limits<float>::denorm_min());
    return std::abs(static_cast<double>(got) - static_cast<double>(want)) <= bound;
}

template<gr::meta::array_or_vector_type T, gr::meta::array_or_vector_type U = T>
bool equalVectors(const T& v1, const U& v2, double tolerance = std::is_same_v<typename T::value_type, double> ? 1.e-5 : 1e-4) {
    if (v1.size() != v2.size()) {
        return false;
    }
    if constexpr (gr::meta::complex_like<typename T::value_type>) {
        return std::ranges::equal(v1, v2, [&tolerance](const auto& l, const auto& r) { return std::abs(l.real() - r.real()) < static_cast<typename T::value_type>(tolerance) && std::abs(l.imag() - r.imag()) < static_cast<typename T::value_type>(tolerance); });
    } else {
        return std::ranges::equal(v1, v2, [&tolerance](const auto& l, const auto& r) { return std::abs(static_cast<double>(l) - static_cast<double>(r)) < tolerance; });
    }
}

// Window figures of merit, all recomputed from the coefficients rather than quoted.
// The transform is |DFT(w)| zero-padded to nFft; the main lobe is bounded by descending from the transform's
// peak to the first local minimum and the peak sidelobe level is the highest point beyond it, relative to the
// peak. ENBW is N sum(w^2)/(sum w)^2 and the coherent gain is sum(w)/N -- these three answer the spectral
// analysis question. The stopband attenuation answers the FIR design question instead and is a property of the
// filter, not of the window: a sinc lowpass at 0.25 cycles/sample windowed with w and scaled to unit DC gain,
// read as the highest |H| beyond the first stopband null. The two differ by up to 17 dB and neither substitutes
// for the other.
namespace windowMetrics {

[[nodiscard]] inline std::vector<double> magnitudeSpectrum(const std::vector<double>& coefficients, std::size_t nFft) {
    static gr::algorithm::FFT<double> fft; // one instance: the plan for a given length is built once
    std::vector<double>               padded(nFft, 0.);
    std::ranges::copy(coefficients, padded.begin());
    const auto          spectrum = fft.compute(padded);
    std::vector<double> magnitude(nFft / 2UZ + 1UZ);
    for (std::size_t k = 0UZ; k < magnitude.size(); ++k) {
        magnitude[k] = std::abs(spectrum[k]);
    }
    return magnitude;
}

[[nodiscard]] inline double peakSidelobeDb(const std::vector<double>& coefficients, std::size_t nFft) {
    const auto        magnitude = magnitudeSpectrum(coefficients, nFft);
    const std::size_t peak      = static_cast<std::size_t>(std::ranges::max_element(magnitude) - magnitude.begin());
    std::size_t       edge      = peak;
    while (edge + 1UZ < magnitude.size() && magnitude[edge + 1UZ] < magnitude[edge]) {
        ++edge;
    }
    return 20. * std::log10(*std::max_element(magnitude.begin() + static_cast<std::ptrdiff_t>(edge), magnitude.end()) / magnitude[peak]);
}

[[nodiscard]] inline double enbw(const std::vector<double>& coefficients) {
    const double sum       = std::accumulate(coefficients.begin(), coefficients.end(), 0.);
    const double sumSquare = std::inner_product(coefficients.begin(), coefficients.end(), coefficients.begin(), 0.);
    return static_cast<double>(coefficients.size()) * sumSquare / (sum * sum);
}

[[nodiscard]] inline double coherentGain(const std::vector<double>& coefficients) { return std::accumulate(coefficients.begin(), coefficients.end(), 0.) / static_cast<double>(coefficients.size()); }

[[nodiscard]] inline double stopbandAttenuationDb(const std::vector<double>& coefficients, std::size_t nFft) {
    constexpr double    fc     = 0.25; // cycles/sample, the sinc's own argument and therefore the -6 dB point
    const std::size_t   n      = coefficients.size();
    const double        center = static_cast<double>(n - 1UZ) / 2.;
    std::vector<double> taps(n);
    for (std::size_t i = 0UZ; i < n; ++i) {
        const double x = 2. * fc * (static_cast<double>(i) - center);
        taps[i]        = 2. * fc * (x == 0. ? 1. : std::sin(std::numbers::pi * x) / (std::numbers::pi * x)) * coefficients[i];
    }
    const double dcGain = std::accumulate(taps.begin(), taps.end(), 0.);
    std::ranges::transform(taps, taps.begin(), [dcGain](double tap) { return tap / dcGain; });

    const auto  magnitude = magnitudeSpectrum(taps, nFft);
    std::size_t nullBin   = static_cast<std::size_t>(fc * static_cast<double>(nFft));
    while (nullBin + 1UZ < magnitude.size() && magnitude[nullBin + 1UZ] < magnitude[nullBin]) { // descend to the first stopband null
        ++nullBin;
    }
    return -20. * std::log10(*std::max_element(magnitude.begin() + static_cast<std::ptrdiff_t>(nullBin), magnitude.end()));
}

} // namespace windowMetrics

template<typename TInput, typename TOutput, template<typename, typename, auto...> typename TAlgo>
struct TestTypes {
    using InType   = TInput;
    using OutType  = TOutput;
    using AlgoType = TAlgo<TInput, TOutput>;
};

const boost::ut::suite<"FFT algorithms and window functions"> windowTests = [] {
    using namespace boost::ut;
    using namespace boost::ut::reflection;
    using gr::algorithm::window::create;
    using gr::algorithm::FFT;

    using ComplexTypesToTest = std::tuple<
        // complex input, same in-out precision
        TestTypes<std::complex<float>, std::complex<float>, FFT>, TestTypes<std::complex<double>, std::complex<double>, FFT>,
        // complex input, different in-out precision
        TestTypes<std::complex<float>, std::complex<double>, FFT>, TestTypes<std::complex<double>, std::complex<float>, FFT>>;

    using RealTypesToTest = std::tuple<
        // real input, same in-out precision
        TestTypes<float, std::complex<float>, FFT>, TestTypes<double, std::complex<double>, FFT>,
        // real input, different in-out precision
        TestTypes<double, std::complex<float>, FFT>, TestTypes<double, std::complex<float>, FFT>>;

    using AllTypesToTest = decltype(std::tuple_cat(std::declval<ComplexTypesToTest>(), std::declval<RealTypesToTest>()));

    "FFT algo sin tests"_test = []<typename T>() {
        typename T::AlgoType fftAlgo{};
        constexpr double     tolerance{1.e-5};
        struct TestParams {
            gr::Size_t N{1024};           // must be power of 2
            double     sample_rate{128.}; // must be power of 2 (only for the unit test for easy comparison with true result)
            double     frequency{1.};
            double     amplitude{1.};
            bool       outputInDb{false};
        };

        std::vector<TestParams> testCases = {{256, 128., 10., 5., false}, {512, 4., 1., 1., false}, {512, 32., 1., 0.1, false}, {256, 128., 10., 5., false}};
        for (const auto& t : testCases) {
            assert(std::has_single_bit(t.N));
            assert(std::has_single_bit(static_cast<std::size_t>(t.sample_rate)));

            const auto signal{generateSinSample<typename T::InType>(t.N, t.sample_rate, t.frequency, t.amplitude)};
            auto       fftResult         = fftAlgo.compute(signal);
            auto       magnitudeSpectrum = gr::algorithm::fft::computeMagnitudeSpectrum(fftResult, {.computeHalfSpectrum = true}).value();
            auto       fullSpectrum      = gr::algorithm::fft::computeMagnitudeSpectrum(fftResult).value();
            auto       phase             = gr::algorithm::fft::computePhaseSpectrum(fftResult, {.outputInDeg = true, .unwrapPhase = true}).value();
            const auto peakIndex{static_cast<std::size_t>(std::distance(magnitudeSpectrum.begin(), std::ranges::max_element(magnitudeSpectrum)))};
            const auto peakAmplitude = magnitudeSpectrum[peakIndex];
            const auto peakFrequency{static_cast<double>(peakIndex) * t.sample_rate / static_cast<double>(t.N)};

            const auto expectedAmplitude = t.outputInDb ? 20. * log10(std::abs(t.amplitude)) : t.amplitude;
            expect(approx(static_cast<double>(peakAmplitude), expectedAmplitude, tolerance)) << std::format("{} equal amplitude", type_name<T>());
            expect(approx(peakFrequency, t.frequency, tolerance)) << std::format("{} equal frequency", type_name<T>());
            expect(approx(static_cast<double>(fullSpectrum[peakIndex]), expectedAmplitude / 2., tolerance)) << std::format("{} full spectrum splits the amplitude over the mirrored pair", type_name<T>());
        }
    } | AllTypesToTest{};

    "an empty bin reads in dB at the stated floor"_test = []<typename T>() {
        using Precision = typename T::value_type;
        std::vector<T> bins(8UZ, T{0, 0});
        bins[1UZ]          = T{4, 0}; // full-spectrum level 4/8, half-spectrum level 2*4/8
        const auto full    = gr::algorithm::fft::computeMagnitudeSpectrum(bins, {}, {.outputInDb = true}).value();
        const auto half    = gr::algorithm::fft::computeMagnitudeSpectrum(bins, {}, {.computeHalfSpectrum = true, .outputInDb = true}).value();
        const auto floorDb = static_cast<Precision>(gr::math::kDbFloor);
        expect(eq(full[0UZ], floorDb)) << "a zero bin reads as the floor, not as an infinity";
        expect(eq(half[2UZ], floorDb));
        expect(approx(full[1UZ], Precision(20) * std::log10(Precision(0.5)), Precision(1e-5f)));
        expect(approx(half[1UZ], Precision(0), Precision(1e-5f)));
        expect(std::ranges::all_of(full, [](Precision v) { return std::isfinite(v); }));
    } | std::tuple<std::complex<float>, std::complex<double>>{};

    "FFT algo pattern tests"_test = []<typename T>() {
        using InType = T::InType;
        typename T::AlgoType fftAlgo{};
        constexpr double     tolerance{1.e-5};
        constexpr gr::Size_t N{16};
        static_assert(N == 16, "expected values are calculated for N == 16");

        std::vector<InType> signal(N);
        std::size_t         expectedPeakIndex{0};
        InType              expectedFft0{0., 0.};
        double              expectedPeakAmplitude{0.};
        for (std::size_t iT = 0; iT < 5; iT++) {
            if (iT == 0) {
                std::ranges::fill(signal.begin(), signal.end(), InType(0., 0.));
                expectedFft0          = {0., 0.};
                expectedPeakAmplitude = 0.;
            } else if (iT == 1) {
                std::ranges::fill(signal.begin(), signal.end(), InType(1., 0.));
                expectedFft0          = {16., 0.};
                expectedPeakAmplitude = 1.;
            } else if (iT == 2) {
                std::ranges::fill(signal.begin(), signal.end(), InType(1., 1.));
                expectedFft0          = {16., 16.};
                expectedPeakAmplitude = std::sqrt(2.);
            } else if (iT == 3) {
                std::iota(signal.begin(), signal.end(), 1);
                expectedFft0          = {136., 0.};
                expectedPeakAmplitude = 8.5;
            } else if (iT == 4) {
                int i = 0;
                std::ranges::generate(signal.begin(), signal.end(), [&i] { return InType(static_cast<typename InType::value_type>(i++ % 2), 0.); });
                expectedFft0          = {8., 0.};
                expectedPeakAmplitude = 0.5;
            }

            auto fftResult         = fftAlgo.compute(signal);
            auto magnitudeSpectrum = gr::algorithm::fft::computeMagnitudeSpectrum(fftResult).value();

            const auto peakIndex{static_cast<std::size_t>(std::distance(magnitudeSpectrum.begin(), std::ranges::max_element(magnitudeSpectrum)))};
            const auto peakAmplitude{magnitudeSpectrum[peakIndex]};

            expect(eq(peakIndex, expectedPeakIndex)) << std::format("<{}> equal peak index", type_name<T>());
            expect(approx(static_cast<double>(peakAmplitude), expectedPeakAmplitude, tolerance)) << std::format("<{}> equal amplitude", type_name<T>());
            expect(approx(static_cast<double>(fftResult[0].real()), static_cast<double>(expectedFft0.real()), tolerance)) << std::format("<{}> equal fft[0].real()", type_name<T>());
            expect(approx(static_cast<double>(fftResult[0].imag()), static_cast<double>(expectedFft0.imag()), tolerance)) << std::format("<{}> equal fft[0].imag()", type_name<T>());
        }
    } | ComplexTypesToTest{};

    // FFT<>::compute equals the unnormalized forward DFT for sizes that are not a power of two
    "non-power-of-two forward DFT"_test = []<typename T>() {
        using InType    = typename T::InType;
        using ValueType = typename T::OutType::value_type;
        typename T::AlgoType fftAlgo{};

        const double tolerance = std::is_same_v<ValueType, float> ? 1.e-4 : 1.e-10;
        for (const std::size_t n : {3UZ, 5UZ, 6UZ, 7UZ, 9UZ, 10UZ, 12UZ, 13UZ, 100UZ, 257UZ, 1000UZ, 1009UZ}) {
            const auto signal    = deterministicComplexSignal<InType>(n);
            const auto reference = naiveDft(signal);
            const auto result    = fftAlgo.compute(signal);

            expect(eq(result.size(), n)) << std::format("<{}> n={} output size", type_name<T>(), n);
            expect(lt(relativeL2Error(result, reference), tolerance)) << std::format("<{}> n={} relative L2 error {}", type_name<T>(), n, relativeL2Error(result, reference));
        }
    } | ComplexTypesToTest{};

    // unnormalized convention: backward(forward(x)) == N*x, across the SimdFFT, radix-2 and Bluestein paths
    "forward/backward round-trip"_test = []<typename TVal>() {
        using Cplx = std::complex<TVal>;
        gr::algorithm::FFT<Cplx, Cplx>                                     forwardFft{};
        gr::algorithm::FFT<Cplx, Cplx, gr::algorithm::Direction::Backward> backwardFft{};

        const double tolerance = std::is_same_v<TVal, float> ? 1.e-4 : 1.e-12;
        for (const std::size_t n : {8UZ, 12UZ, 16UZ, 64UZ, 100UZ, 257UZ, 1024UZ}) {
            const auto signal    = deterministicComplexSignal<Cplx>(n);
            const auto spectrum  = forwardFft.compute(signal);
            const auto roundTrip = backwardFft.compute(spectrum);

            std::vector<std::complex<double>> expected(n);
            for (std::size_t i = 0; i < n; ++i) {
                expected[i] = std::complex<double>(static_cast<double>(signal[i].real()), static_cast<double>(signal[i].imag())) * static_cast<double>(n);
            }
            expect(lt(relativeL2Error(roundTrip, expected), tolerance)) << std::format("<{}> n={} round-trip relative L2 error {}", type_name<TVal>(), n, relativeL2Error(roundTrip, expected));
        }
    } | std::tuple<float, double>();

    // one instance interleaving transform lengths matches a dedicated instance per length, bit for bit, over
    // more distinct lengths than the plan cache holds and across the SimdFFT, radix-2 and Bluestein paths
    "interleaved transform lengths"_test = []<typename T>() {
        using InType = typename T::InType;
        typename T::AlgoType interleaved{};

        constexpr std::array lengths{1024UZ, 8UZ, 1009UZ, 4096UZ, 100UZ};
        for (std::size_t round = 0UZ; round < 3UZ; ++round) {
            for (const std::size_t n : lengths) {
                const auto           signal = generateSinSample<InType>(n, static_cast<double>(n), 5., 1.);
                typename T::AlgoType dedicated{};
                const auto           expected = dedicated.compute(signal);
                const auto           actual   = interleaved.compute(signal);

                expect(eq(actual.size(), n)) << std::format("<{}> n={} output size", type_name<T>(), n);
                expect(std::ranges::equal(actual, expected)) << std::format("<{}> n={} round={} interleaved matches a dedicated instance", type_name<T>(), n, round);
            }
        }
    } | AllTypesToTest{};

    // the two-argument overload hands back the caller's own buffer for an lvalue output and an owning container for an rvalue output
    "compute output ownership"_test = [] {
        using Cplx                               = std::complex<double>;
        constexpr std::size_t          N         = 8UZ;
        constexpr double               tolerance = 1.e-12;
        gr::algorithm::FFT<Cplx, Cplx> fftAlgo{};

        const std::vector<Cplx> signal(N, Cplx(1., 0.));
        std::vector<Cplx>       output(N);

        static_assert(std::is_lvalue_reference_v<decltype(fftAlgo.compute(signal, output))>);
        static_assert(!std::is_reference_v<decltype(fftAlgo.compute(signal, std::vector<Cplx>(N)))>);

        const auto& borrowed = fftAlgo.compute(signal, output);
        expect(&borrowed == &output) << "an lvalue output is returned by reference";

        const auto& owned = fftAlgo.compute(signal, std::vector<Cplx>(N));
        expect(eq(owned.size(), N)) << "an rvalue output survives the call expression";
        expect(approx(owned[0].real(), static_cast<double>(N), tolerance)) << "DC bin of a constant input";
        for (std::size_t k = 1UZ; k < N; ++k) {
            expect(approx(std::abs(owned[k]), 0., tolerance)) << std::format("bin {} of a constant input", k);
        }
    };

    // The PocketFFT backend keeps the native path's result, not only its convention. The two engines factor a length
    // differently. They agree to rounding and not bit for bit. The bound is on the relative L2 norm of the difference
    // over the whole spectrum.
    //
    // The bound is not the precision's own epsilon. It grows with length because of the native path, not because of
    // PocketFFT. precomputeTwiddleFactors() builds each stage's table by repeated multiplication, and its error grows
    // with the table's length. PocketFFT computes every twiddle from an exact trigonometric call in double and rounds
    // once. The test below, "backend accuracy against a double reference", separates the two. The numbers here are
    // measured, 5.1e-13 for double and 1.5e-4 for float at n = 65536.
    "PocketFFT matches the native backend"_test = []<typename T>() {
        using InType           = typename T::InType;
        using ValueType        = typename T::OutType::value_type;
        const double tolerance = std::is_same_v<ValueType, float> ? 5.e-4 : 5.e-12;

        typename T::AlgoType native{};
        typename T::AlgoType pocket{};
        native.backend = gr::algorithm::FftBackend::Native;
        pocket.backend = gr::algorithm::FftBackend::PocketFFT;

        // powers of two, then composite lengths the radix-2 path cannot take: 2 x 5^4, 2^5 x 5^3, 3 x 5 x 7, a prime
        bool enginesRan = true;
        for (const std::size_t n : {8UZ, 16UZ, 32UZ, 64UZ, 256UZ, 1024UZ, 4096UZ, 16384UZ, 65536UZ, 1250UZ, 4000UZ, 105UZ, 1009UZ}) {
            enginesRan           = enginesRan && native.resolveBackend(n) == gr::algorithm::FftBackend::Native && pocket.resolveBackend(n) == gr::algorithm::FftBackend::PocketFFT;
            const auto signal    = deterministicSignal<InType>(n);
            const auto reference = asDoubleSpectrum(native.compute(signal));
            const auto actual    = pocket.compute(signal);

            expect(eq(actual.size(), n)) << std::format("<{}> n={} output size", type_name<T>(), n);
            expect(lt(relativeL2Error(actual, reference), tolerance)) << std::format("<{}> n={} relative L2 error {}", type_name<T>(), n, relativeL2Error(actual, reference));
        }
        expect(enginesRan) << std::format("<{}> each arm ran the engine it names", type_name<T>());
    } | AllTypesToTest{};

    // Long single-precision transforms at 2^18 and 2^20. The native path holds tables as long as the record, so the
    // comparison stops at 2^20. The 2^22 length is checked against a direct sum of a few bins below.
    "PocketFFT matches the native backend at the display lengths"_test = [] {
        using Cplx = std::complex<float>;
        gr::algorithm::FFT<Cplx, Cplx> native{};
        gr::algorithm::FFT<Cplx, Cplx> pocket{};
        native.backend = gr::algorithm::FftBackend::Native;
        pocket.backend = gr::algorithm::FftBackend::PocketFFT;

        bool enginesRan = true;
        for (const std::size_t n : {1UZ << 18UZ, 1UZ << 20UZ}) {
            enginesRan           = enginesRan && native.resolveBackend(n) == gr::algorithm::FftBackend::Native && pocket.resolveBackend(n) == gr::algorithm::FftBackend::PocketFFT;
            const auto signal    = deterministicComplexSignal<Cplx>(n);
            const auto reference = asDoubleSpectrum(native.compute(signal));
            const auto actual    = pocket.compute(signal);
            expect(lt(relativeL2Error(actual, reference), 1.e-3)) << std::format("n={} relative L2 error {}", n, relativeL2Error(actual, reference));
        }
        expect(enginesRan) << "each arm ran the engine it names";
    };

    // Which of the two the disagreement above belongs to. Both float backends are measured against the same input
    // transformed in double precision. The "non-power-of-two forward DFT" case above checks that transform against a
    // direct DFT. PocketFFT stays near the precision's own epsilon. The error of the native path's twiddle recurrence
    // grows with the transform length.
    "backend accuracy against a double reference"_test = [] {
        using Cplx = std::complex<float>;
        using gr::algorithm::FftBackend;

        for (const std::size_t n : {4096UZ, 16384UZ, 65536UZ}) {
            const auto signal = deterministicComplexSignal<Cplx>(n);

            std::vector<std::complex<double>> wide(n);
            for (std::size_t i = 0; i < n; ++i) {
                wide[i] = std::complex<double>(static_cast<double>(signal[i].real()), static_cast<double>(signal[i].imag()));
            }
            gr::algorithm::FFT<std::complex<double>, std::complex<double>> exact{};
            exact.backend        = FftBackend::PocketFFT;
            const auto reference = exact.compute(wide);

            double worstPocket = 0.;
            bool   enginesRan  = true;
            for (const auto backend : {FftBackend::Native, FftBackend::Simd, FftBackend::PocketFFT}) {
                gr::algorithm::FFT<Cplx, Cplx> fft{};
                fft.backend       = backend;
                enginesRan        = enginesRan && fft.resolveBackend(n) == backend;
                const auto error  = relativeL2Error(fft.compute(signal), reference);
                const auto native = backend == FftBackend::Native;
                expect(lt(error, native ? 1.e-3 : 1.e-5)) << std::format("n={} backend {} relative L2 error {}", n, static_cast<int>(backend), error);
                if (backend == FftBackend::PocketFFT) {
                    worstPocket = error;
                }
            }
            expect(lt(worstPocket, 2.e-6)) << std::format("n={} PocketFFT stays near float epsilon: {}", n, worstPocket);
            expect(enginesRan) << std::format("n={} each arm ran the engine it names", n);
        }
    };

    // the backward direction, both on its own against the native backend and as the round-trip the convention names
    "PocketFFT backward transform"_test = []<typename TVal>() {
        using Cplx = std::complex<TVal>;
        gr::algorithm::FFT<Cplx, Cplx, gr::algorithm::Direction::Backward> native{};
        gr::algorithm::FFT<Cplx, Cplx, gr::algorithm::Direction::Backward> pocket{};
        gr::algorithm::FFT<Cplx, Cplx>                                     forward{};
        native.backend  = gr::algorithm::FftBackend::Native;
        pocket.backend  = gr::algorithm::FftBackend::PocketFFT;
        forward.backend = gr::algorithm::FftBackend::PocketFFT;

        const double tolerance = std::is_same_v<TVal, float> ? 1.e-4 : 1.e-12; // the native path's bound, as above
        for (const std::size_t n : {16UZ, 64UZ, 1024UZ, 4096UZ, 1250UZ, 1009UZ}) {
            const auto signal    = deterministicComplexSignal<Cplx>(n);
            const auto reference = asDoubleSpectrum(native.compute(signal));
            const auto actual    = pocket.compute(signal);
            expect(lt(relativeL2Error(actual, reference), tolerance)) << std::format("<{}> n={} backward relative L2 error {}", type_name<TVal>(), n, relativeL2Error(actual, reference));

            std::vector<std::complex<double>> scaled(n); // unnormalized: backward(forward(x)) == N*x
            for (std::size_t i = 0; i < n; ++i) {
                scaled[i] = std::complex<double>(static_cast<double>(signal[i].real()), static_cast<double>(signal[i].imag())) * static_cast<double>(n);
            }
            const auto roundTrip = pocket.compute(forward.compute(signal));
            expect(lt(relativeL2Error(roundTrip, scaled), tolerance)) << std::format("<{}> n={} round-trip relative L2 error {}", type_name<TVal>(), n, relativeL2Error(roundTrip, scaled));
        }
    } | std::tuple<float, double>();

    // real input is forward-only and produces the full N-bin spectrum, mirrored by Hermitian symmetry
    "PocketFFT real input keeps the full spectrum"_test = []<typename TVal>() {
        gr::algorithm::FFT<TVal, std::complex<TVal>> pocket{};
        pocket.backend = gr::algorithm::FftBackend::PocketFFT;

        const auto epsilon = std::numeric_limits<TVal>::epsilon();
        for (const std::size_t n : {32UZ, 64UZ, 2048UZ, 8192UZ, 105UZ, 1000UZ}) {
            const auto signal   = deterministicSignal<TVal>(n);
            const auto spectrum = pocket.compute(signal);

            expect(eq(spectrum.size(), n)) << std::format("<{}> n={} output size", type_name<TVal>(), n);
            expect(lt(std::abs(spectrum[0].imag()), epsilon)) << std::format("<{}> n={} DC is real", type_name<TVal>(), n);

            const auto scale     = std::abs(spectrum[0]) + TVal(1);
            TVal       asymmetry = TVal(0);
            for (std::size_t k = 1; k < n; ++k) {
                asymmetry = std::max(asymmetry, std::abs(spectrum[k] - std::conj(spectrum[n - k])) / scale);
            }
            expect(lt(asymmetry, TVal(8) * epsilon)) << std::format("<{}> n={} worst Hermitian asymmetry {}", type_name<TVal>(), n, asymmetry);
        }
    } | std::tuple<float, double>();

    // the plan is the instance's own and is built once per length, not once per compute()
    "PocketFFT plans once per length"_test = [] {
        using Cplx = std::complex<float>;
        gr::algorithm::FFT<Cplx, Cplx> fft{};
        fft.backend = gr::algorithm::FftBackend::PocketFFT;

        const auto        first = deterministicComplexSignal<Cplx>(4096UZ);
        const auto        other = deterministicComplexSignal<Cplx>(1024UZ);
        std::vector<Cplx> outFirst(4096UZ);
        std::vector<Cplx> outOther(1024UZ);

        for (std::size_t i = 0; i < 64UZ; ++i) {
            fft.compute(first, outFirst);
        }
        expect(eq(fft.pocketPlanBuilds, 1UZ)) << "one plan for 64 compute() calls of one length";

        fft.compute(other, outOther);
        expect(eq(fft.pocketPlanBuilds, 2UZ)) << "the second length plans once";

        for (std::size_t i = 0; i < 8UZ; ++i) { // the parked plan comes back with the rest of the per-length state
            fft.compute(first, outFirst);
            fft.compute(other, outOther);
        }
        expect(eq(fft.pocketPlanBuilds, 2UZ)) << "alternating two known lengths plans neither again";
    };

    // The four-step split factors the transform exactly. It is held to the agreement expected of two float engines of
    // the same accuracy, not to the loose bound the native path's twiddle recurrence forces. SimdFFT is the reference
    // because Auto runs it at these lengths on one thread. The thread count must not change the answer. The split does
    // the same arithmetic in the same order however the batches are shared out.
    "the four-step split matches SimdFFT"_test = [] {
        using Cplx = std::complex<float>;
        gr::algorithm::FFT<Cplx, Cplx> simd{};
        gr::algorithm::FFT<Cplx, Cplx> split{};
        simd.backend  = gr::algorithm::FftBackend::Simd;
        split.backend = gr::algorithm::FftBackend::FourStep;

        bool enginesRan      = true;
        bool sameAcrossCount = true;
        for (const std::size_t n : {1UZ << 16UZ, 1UZ << 18UZ, 1UZ << 20UZ}) {
            enginesRan           = enginesRan && simd.resolveBackend(n) == gr::algorithm::FftBackend::Simd && split.resolveBackend(n) == gr::algorithm::FftBackend::FourStep;
            const auto signal    = deterministicComplexSignal<Cplx>(n);
            const auto reference = asDoubleSpectrum(simd.compute(signal));
            split.threads        = 1UZ;
            const auto oneThread = split.compute(signal);
            for (const std::size_t threads : {1UZ, 2UZ, 4UZ}) {
                split.threads     = threads;
                const auto actual = split.compute(signal);
                sameAcrossCount   = sameAcrossCount && std::ranges::equal(actual, oneThread);
                expect(eq(actual.size(), n)) << std::format("n={} threads={} output size", n, threads);
                expect(lt(relativeL2Error(actual, reference), 1.e-5)) << std::format("n={} threads={} relative L2 error {}", n, threads, relativeL2Error(actual, reference));
            }
        }
        expect(enginesRan) << "the split arm ran the split and the reference arm ran SimdFFT";
        expect(sameAcrossCount) << "the spectrum is bit for bit the same at every thread count";
    };

    // 2^22, the length the split is built for. A second engine at this length would double the memory of the case.
    // A few bins are summed directly in double instead, in the bin order of the definition. An error beyond float
    // rounding in any one of them means a wrong table or a wrong batch.
    "the four-step split at 2^22 matches a direct sum of selected bins"_test = [] {
        using Cplx = std::complex<float>;
        gr::algorithm::FFT<Cplx, Cplx> split{};
        split.backend = gr::algorithm::FftBackend::FourStep;
        split.threads = 4UZ;

        const std::size_t n      = 1UZ << 22UZ;
        const auto        signal = deterministicComplexSignal<Cplx>(n);
        const auto        actual = split.compute(signal);
        expect(split.resolveBackend(n) == gr::algorithm::FftBackend::FourStep) << "the split ran";
        expect(eq(actual.size(), n));

        double energy = 0.;
        for (const auto& v : signal) {
            energy += std::norm(std::complex<double>(static_cast<double>(v.real()), static_cast<double>(v.imag())));
        }
        double worst = 0.;
        for (const std::size_t k : {0UZ, 1UZ, 1UZ << 11UZ, (1UZ << 11UZ) + 1UZ, n / 2UZ, n - 1UZ}) {
            std::complex<double> sum{};
            for (std::size_t i = 0; i < n; ++i) {
                const double angle = -2. * std::numbers::pi * static_cast<double>((i * k) & (n - 1UZ)) / static_cast<double>(n);
                sum += std::complex<double>(static_cast<double>(signal[i].real()), static_cast<double>(signal[i].imag())) * std::polar(1., angle);
            }
            const std::complex<double> got(static_cast<double>(actual[k].real()), static_cast<double>(actual[k].imag()));
            worst = std::max(worst, std::abs(got - sum) / std::sqrt(energy)); // the rms bin magnitude is sqrt(energy)
        }
        expect(lt(worst, 1.e-5)) << std::format("worst selected bin error, relative to the rms bin: {}", worst);
    };

    // the backward direction, and the round trip the unnormalized convention names
    "the four-step split runs backward"_test = [] {
        using Cplx = std::complex<float>;
        gr::algorithm::FFT<Cplx, Cplx, gr::algorithm::Direction::Backward> simd{};
        gr::algorithm::FFT<Cplx, Cplx, gr::algorithm::Direction::Backward> split{};
        gr::algorithm::FFT<Cplx, Cplx>                                     forward{};
        simd.backend    = gr::algorithm::FftBackend::Simd;
        split.backend   = gr::algorithm::FftBackend::FourStep;
        split.threads   = 4UZ;
        forward.backend = gr::algorithm::FftBackend::FourStep;
        forward.threads = 4UZ;

        bool enginesRan = true;
        for (const std::size_t n : {1UZ << 16UZ, 1UZ << 18UZ}) {
            enginesRan           = enginesRan && simd.resolveBackend(n) == gr::algorithm::FftBackend::Simd && split.resolveBackend(n) == gr::algorithm::FftBackend::FourStep && forward.resolveBackend(n) == gr::algorithm::FftBackend::FourStep;
            const auto signal    = deterministicComplexSignal<Cplx>(n);
            const auto reference = asDoubleSpectrum(simd.compute(signal));
            const auto actual    = split.compute(signal);
            expect(lt(relativeL2Error(actual, reference), 1.e-5)) << std::format("n={} backward relative L2 error {}", n, relativeL2Error(actual, reference));

            std::vector<std::complex<double>> scaled(n); // unnormalized: backward(forward(x)) == N*x
            for (std::size_t i = 0; i < n; ++i) {
                scaled[i] = std::complex<double>(static_cast<double>(signal[i].real()), static_cast<double>(signal[i].imag())) * static_cast<double>(n);
            }
            const auto roundTrip = split.compute(forward.compute(signal));
            expect(lt(relativeL2Error(roundTrip, scaled), 1.e-5)) << std::format("n={} round-trip relative L2 error {}", n, relativeL2Error(roundTrip, scaled));
        }
        expect(enginesRan) << "each arm ran the engine it names";
    };

    // The split's per-length state is parked and restored with the rest. Alternating two lengths rebuilds neither
    // table, so each length's table and work buffer keep their addresses. A length that comes back gives the same
    // spectrum it gave the first time.
    "the four-step split parks its tables"_test = [] {
        using Cplx = std::complex<float>;
        gr::algorithm::FFT<Cplx, Cplx> split{};
        split.backend = gr::algorithm::FftBackend::FourStep;
        split.threads = 2UZ;

        const auto first          = deterministicComplexSignal<Cplx>(1UZ << 16UZ);
        const auto other          = deterministicComplexSignal<Cplx>(1UZ << 17UZ);
        const auto firstReference = asDoubleSpectrum(split.compute(first));
        const auto firstTable     = split.fourStepTwiddles.data();
        const auto firstWork      = split.fourStepWork.data();
        const auto otherReference = asDoubleSpectrum(split.compute(other));
        const auto otherTable     = split.fourStepTwiddles.data();
        const auto otherWork      = split.fourStepWork.data();
        expect(firstTable != otherTable && firstWork != otherWork) << "each length owns its table and work buffer";

        bool   samePlace = true;
        double worst     = 0.;
        for (std::size_t i = 0; i < 4UZ; ++i) {
            worst     = std::max(worst, relativeL2Error(split.compute(first), firstReference));
            samePlace = samePlace && split.fourStepTwiddles.data() == firstTable && split.fourStepWork.data() == firstWork;
            worst     = std::max(worst, relativeL2Error(split.compute(other), otherReference));
            samePlace = samePlace && split.fourStepTwiddles.data() == otherTable && split.fourStepWork.data() == otherWork;
        }
        expect(samePlace) << "a length that comes back finds its own table and work buffer where it left them";
        expect(lt(worst, 1.e-12)) << "and gives the same spectrum";
    };

#if defined(__unix__) && !defined(__EMSCRIPTEN__)
    // The first threaded call starts the pool. A child forked after that runs a threaded transform to the end and
    // gets the parent's spectrum bit for bit. An alarm ends a child that waits for workers a fork does not carry over.
    "a forked child runs a threaded transform"_test = [] {
        using Cplx = std::complex<float>;
        gr::algorithm::FFT<Cplx, Cplx> split{};
        split.backend = gr::algorithm::FftBackend::FourStep;
        split.threads = 4UZ;
        if (split.effectiveThreads() < 2UZ) {
            return; // one logical CPU runs the split inline and starts no pool
        }

        const auto signal    = deterministicComplexSignal<Cplx>(1UZ << 16UZ);
        const auto reference = split.compute(signal);
        const auto pid       = fork();
        if (pid == 0) {
            alarm(20U);
            const auto again = split.compute(signal);
            _exit(std::ranges::equal(again, reference) ? 0 : 1);
        }
        expect(ge(pid, 0)) << "fork succeeded";

        int status = 0;
        waitpid(pid, &status, 0);
        const bool finished = WIFEXITED(status) && WEXITSTATUS(status) == 0;
        expect(finished) << std::format("the child ended with status {:#x}: exit {}, signal {}", status, WIFEXITED(status) ? WEXITSTATUS(status) : -1, WIFSIGNALED(status) ? WTERMSIG(status) : 0);
    };
#endif

    // useSimdFFT vetoes every backend except the native path, and only while the backend is left at Auto
    "backend selection"_test = [] {
        using Cplx = std::complex<float>;
        using gr::algorithm::FftBackend;
        gr::algorithm::FFT<Cplx, Cplx> fft{};

        expect(fft.backend == FftBackend::Auto) << "Auto is the default";
        expect(fft.useSimdFFT) << "the legacy switch defaults to enabled";
        expect(fft.resolveBackend(4096UZ) == FftBackend::Simd) << "Auto takes SimdFFT at a short power of two";
        expect(fft.resolveBackend(1UZ << 22UZ) == FftBackend::Simd) << "and at a display length, where it is still the fastest";
        expect(fft.resolveBackend(1250UZ) == FftBackend::PocketFFT) << "Auto takes PocketFFT at a composite length SimdFFT rejects";
        expect(fft.resolveBackend(105UZ) == FftBackend::PocketFFT) << "and at 3 x 5 x 7";
        expect(fft.resolveBackend(1009UZ) == FftBackend::Native) << "but keeps the native Bluestein where the largest prime factor exceeds the root and the padded length is under three times n";
        expect(fft.resolveBackend(1049UZ) == FftBackend::PocketFFT) << "and leaves a prime whose padded length is nearly four times n to PocketFFT";
        expect(fft.resolveBackend(4099UZ) == FftBackend::PocketFFT) << "as it does at four times n";

        fft.useSimdFFT = false;
        expect(fft.resolveBackend(4096UZ) == FftBackend::Native) << "the legacy switch pins the native path";
        expect(fft.resolveBackend(1UZ << 22UZ) == FftBackend::Native) << "and pins it at every length";
        fft.threads = 4UZ;
        expect(fft.resolveBackend(1UZ << 22UZ) == FftBackend::Native) << "and at every thread count, where the split would otherwise run";
        fft.threads = 1UZ;

        fft.backend = FftBackend::PocketFFT;
        expect(fft.resolveBackend(4096UZ) == FftBackend::PocketFFT) << "an explicit backend outranks the legacy switch";

        fft.backend = FftBackend::Simd;
        expect(fft.resolveBackend(1009UZ) == FftBackend::Native) << "a size SimdFFT cannot take falls back to the native path";
    };

    // `threads` moves Auto off SimdFFT, and only at a length where the split is faster. The clamp is against the
    // machine. A caller may ask for more threads than the machine has without oversubscribing it.
    "thread count and the four-step's selection"_test = [] {
        using Cplx = std::complex<float>;
        using gr::algorithm::FftBackend;
        gr::algorithm::FFT<Cplx, Cplx> fft{};

        expect(eq(fft.threads, 1UZ)) << "one thread is the default";
        expect(eq(fft.effectiveThreads(), 1UZ)) << "and it is what one thread means";
        expect(fft.resolveBackend(1UZ << 22UZ) == FftBackend::Simd) << "on one thread Auto keeps SimdFFT at every power of two";

        fft.threads = 4UZ;
        if (fft.effectiveThreads() > 1UZ) {
            expect(fft.resolveBackend(1UZ << 22UZ) == FftBackend::FourStep) << "above one thread Auto takes the split at a display length";
            expect(fft.resolveBackend(gr::algorithm::FFT<Cplx, Cplx>::kFourStepMinSize) == FftBackend::FourStep) << "and from the threshold upward";
        } else {
            expect(fft.resolveBackend(1UZ << 22UZ) == FftBackend::Simd) << "a machine with one logical CPU clamps the request to one thread and keeps SimdFFT";
        }
        expect(fft.resolveBackend(gr::algorithm::FFT<Cplx, Cplx>::kFourStepMinSize / 2UZ) == FftBackend::Simd) << "below the threshold Auto keeps SimdFFT, where the batches do not cover their own passes";
        expect(fft.resolveBackend(1250UZ) == FftBackend::PocketFFT) << "and at a length that is not a power of two";

        fft.backend = FftBackend::FourStep;
        expect(fft.resolveBackend(1250UZ) == FftBackend::PocketFFT) << "an explicitly pinned split still falls back where it cannot run";
        expect(fft.resolveBackend(1UZ << 20UZ) == FftBackend::FourStep) << "and runs where it can";
        expect(fft.resolveBackend(4096UZ) == FftBackend::FourStep) << "including below the threshold, which is Auto's policy and not a limit of the engine";

        fft.threads = 1UZ;
        expect(fft.resolveBackend(1UZ << 20UZ) == FftBackend::FourStep) << "an explicit backend is not vetoed by the thread count";

        fft.threads = 1024UZ;
        expect(le(fft.effectiveThreads(), static_cast<std::size_t>(std::max(1U, std::thread::hardware_concurrency())))) << "the request is clamped to what the machine has";

        gr::algorithm::FFT<float, Cplx> realInput{};
        realInput.threads = 4UZ;
        expect(realInput.resolveBackend(1UZ << 20UZ) == FftBackend::Simd) << "real input stays on the existing paths, which produce the full mirrored spectrum";
    };

    // amplitude scaling: 1/N over the full spectrum, 2/N over the half spectrum except at DC and Nyquist
    "magnitude spectrum scaling"_test = []<typename TVal>() {
        using Cplx                               = std::complex<TVal>;
        constexpr std::size_t          N         = 64UZ;
        constexpr double               tolerance = 1.e-5;
        gr::algorithm::FFT<Cplx, Cplx> fftAlgo{};

        for (const std::size_t bin : {0UZ, 1UZ, 7UZ, 32UZ}) {
            std::vector<Cplx> signal(N);
            for (std::size_t i = 0; i < N; ++i) {
                const double angle = 2. * std::numbers::pi * static_cast<double>((bin * i) % N) / static_cast<double>(N);
                signal[i]          = Cplx(static_cast<TVal>(std::cos(angle)), static_cast<TVal>(std::sin(angle)));
            }
            const auto full = gr::algorithm::fft::computeMagnitudeSpectrum(fftAlgo.compute(signal)).value();
            expect(approx(static_cast<double>(full[bin]), 1., tolerance)) << std::format("<{}> unit complex exponential at bin {}", type_name<TVal>(), bin);
        }

        constexpr double      amplitude = 3.;
        constexpr std::size_t cosineBin = 5UZ;
        std::vector<Cplx>     cosine(N);
        for (std::size_t i = 0; i < N; ++i) {
            cosine[i] = Cplx(static_cast<TVal>(amplitude * std::cos(2. * std::numbers::pi * static_cast<double>(cosineBin * i) / static_cast<double>(N))), TVal(0));
        }
        const auto cosineSpectrum = fftAlgo.compute(cosine);
        expect(approx(static_cast<double>(gr::algorithm::fft::computeMagnitudeSpectrum(cosineSpectrum, {.computeHalfSpectrum = true}).value()[cosineBin]), amplitude, tolerance)) << std::format("<{}> real cosine, half spectrum", type_name<TVal>());
        expect(approx(static_cast<double>(gr::algorithm::fft::computeMagnitudeSpectrum(cosineSpectrum).value()[cosineBin]), amplitude / 2., tolerance)) << std::format("<{}> real cosine, full spectrum", type_name<TVal>());

        const std::vector<Cplx> dc(N, Cplx(TVal(2), TVal(0)));
        const auto              dcSpectrum = fftAlgo.compute(dc);
        expect(approx(static_cast<double>(gr::algorithm::fft::computeMagnitudeSpectrum(dcSpectrum).value()[0]), 2., tolerance)) << std::format("<{}> DC, full spectrum", type_name<TVal>());
        expect(approx(static_cast<double>(gr::algorithm::fft::computeMagnitudeSpectrum(dcSpectrum, {.computeHalfSpectrum = true}).value()[0]), 2., tolerance)) << std::format("<{}> DC, half spectrum", type_name<TVal>());
    } | std::tuple<float, double>();

    // gr::meta's float hypot, log10 and atan2 are within 2 ulp of the exact result, and the test takes the C
    // library's within 2. An ulp is at most 2^-23 of a value. Two results then differ by at most 8 times 2^-24 of
    // either. Each further rounding of the two paths adds 2 times 2^-24. A level in dB moves by 20/ln(10) times
    // the magnitude's relative difference.
    "float magnitude spectrum against the C library"_test = [] {
        static_assert(gr::algorithm::fft::detail::kSpectrumInVectors<const std::vector<std::complex<float>>&, std::vector<float>&>);
        constexpr double kMagnitudeUnits = 8. + 2.;
        constexpr double kLevelUnits     = 8. + 2.;
        const double     levelAbsolute   = 20. / std::numbers::ln10 * std::ldexp(kMagnitudeUnits, -24);
        for (const std::size_t N : {1031UZ, 64UZ, 3UZ}) {
            const auto bins = spectrumTestBins(N);
            for (const bool half : {false, true}) {
                for (const bool dB : {false, true}) {
                    const auto        got = gr::algorithm::fft::computeMagnitudeSpectrum(bins, {}, {.computeHalfSpectrum = half, .outputInDb = dB}).value();
                    const std::size_t M   = half ? N / 2UZ : N;
                    std::size_t       outside{0UZ};
                    std::string       firstOutside;
                    for (std::size_t k = 0UZ; k < std::min(M, got.size()); ++k) {
                        const bool  folded = half && k != 0UZ && k != N / 2UZ;
                        const float mag    = std::hypot(bins[k].real(), bins[k].imag()) * ((folded ? 2.f : 1.f) / static_cast<float>(N));
                        const float want   = dB ? gr::math::amplitudeToDb(mag) : mag;
                        if (!(dB ? withinBound(got[k], want, kLevelUnits, levelAbsolute) : withinBound(got[k], want, kMagnitudeUnits))) {
                            if (outside++ == 0UZ) {
                                firstOutside = std::format("bin {} of ({}, {}): {} against {}", k, bins[k].real(), bins[k].imag(), got[k], want);
                            }
                        }
                    }
                    expect(eq(got.size(), M));
                    expect(eq(outside, 0UZ)) << std::format("N {} half {} dB {}: {} bins outside the bound, first {}", N, half, dB, outside, firstOutside);
                }
            }
            const auto shifted   = gr::algorithm::fft::computeMagnitudeSpectrum(bins, {}, {.shiftSpectrum = true}).value();
            auto       unshifted = gr::algorithm::fft::computeMagnitudeSpectrum(bins).value();
            std::ranges::rotate(unshifted, unshifted.begin() + static_cast<std::ptrdiff_t>(N / 2UZ));
            expect(std::ranges::equal(shifted, unshifted, [](float a, float b) { return withinBound(a, b, 0.); })) << std::format("N {}: the shifted spectrum is the spectrum rotated by N/2", N);
        }
    };

    "float phase spectrum against the C library"_test = [] {
        constexpr double kPhaseUnits = 8.;
        for (const std::size_t N : {1031UZ, 64UZ, 3UZ}) {
            const auto bins = spectrumTestBins(N);
            for (const bool half : {false, true}) {
                const auto        got = gr::algorithm::fft::computePhaseSpectrum(bins, {}, {.computeHalfSpectrum = half}).value();
                const std::size_t M   = half ? N / 2UZ : N;
                std::size_t       outside{0UZ};
                std::string       firstOutside;
                for (std::size_t k = 0UZ; k < std::min(M, got.size()); ++k) {
                    const float want = std::atan2(bins[k].imag(), bins[k].real());
                    if (!withinBound(got[k], want, kPhaseUnits)) {
                        if (outside++ == 0UZ) {
                            firstOutside = std::format("bin {} of ({}, {}): {} against {}", k, bins[k].real(), bins[k].imag(), got[k], want);
                        }
                    }
                }
                expect(eq(got.size(), M));
                expect(eq(outside, 0UZ)) << std::format("N {} half {}: {} bins outside the bound, first {}", N, half, outside, firstOutside);
            }
        }
    };

    "Unwrap Phase tests"_test = [] {
        std::vector<double> phase = {0.2, -1., 2.5, -3.1, 0.9, -0.5, 1.2, 0.8, 1.5, -1.2, -2.7, 0.9, -0.8, -1.4, 0.6, 1.1, -1.9, 0.4, 1.3, -0.7};
        // Output generated with python numpy.unwrap(phase)
        std::vector<double> expOut = {0.2, -1., -3.78318531, -3.1, -5.38318531, -6.78318531, -5.08318531, -5.48318531, -4.78318531, -7.48318531, -8.98318531, -11.66637061, -13.36637061, -13.96637061, -11.96637061, -11.46637061, -14.46637061, -12.16637061, -11.26637061, -13.26637061};
        gr::algorithm::fft::unwrapPhase(phase);
        expect(equalVectors(phase, expOut)) << "unwrapped phases are equal";
    };

    "window pre-computed array tests"_test = []<typename T>() { // this tests regression w.r.t. changed implementations
        // Expected value for size 8
        std::array RectangularRef{1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f};
        std::array HammingRef{0.07672f, 0.25053218f, 0.64108455f, 0.9542833f, 0.95428324f, 0.6410846f, 0.25053206f, 0.07672f};
        std::array HannRef{0.f, 0.1882550991f, 0.611260467f, 0.950484434f, 0.950484434f, 0.611260467f, 0.1882550991f, 0.f};
        std::array BlackmanRef{0.f, 0.09045342435f, 0.4591829575f, 0.9203636181f, 0.9203636181f, 0.4591829575f, 0.09045342435f, 0.f};
        std::array BlackmanHarrisRef{0.00006f, 0.03339172348f, 0.3328335043f, 0.8893697722f, 0.8893697722f, 0.3328335043f, 0.03339172348f, 0.00006f};
        std::array BlackmanNuttallRef{0.0003628f, 0.03777576895f, 0.34272762f, 0.8918518611f, 0.8918518611f, 0.34272762f, 0.03777576895f, 0.0003628f};
        std::array ExponentialRef{0.0010032727f, 0.0072136726f, 0.0518673257f, 0.3729334040f, 0.3729334040f, 0.0518673257f, 0.0072136726f, 0.0010032727f};
        std::array FlatTopRef{0.f, -0.0358150410f, 0.0092233033f, 0.7815529111f, 0.7815529111f, 0.0092233033f, -0.0358150410f, 0.f};
        std::array NuttallRef{0.f, 0.0311427368f, 0.3264168059f, 0.8876284573f, 0.8876284573f, 0.3264168059f, 0.0311427368f, 0.f};
        std::array KaiserRef{0.5714348848f, 0.7650986027f, 0.9113132365f, 0.9899091685f, 0.9899091685f, 0.9113132365f, 0.7650986027f, 0.5714348848f};
        std::array BartlettRef{0.f, 0.2857142857f, 0.5714285714f, 0.8571428571f, 0.8571428571f, 0.5714285714f, 0.2857142857f, 0.f};
        std::array WelchRef{0.f, 0.4897959184f, 0.8163265306f, 0.9795918367f, 0.9795918367f, 0.8163265306f, 0.4897959184f, 0.f};
        std::array ParzenRef{0.00390625f, 0.10546875f, 0.47265625f, 0.91796875f, 0.91796875f, 0.47265625f, 0.10546875f, 0.00390625f};
        std::array TukeyRef{0.f, 0.6112604670f, 1.f, 1.f, 1.f, 1.f, 0.6112604670f, 0.f};
        std::array GaussianRef{0.0439369336f, 0.2030327963f, 0.5632793505f, 0.9382155957f, 0.9382155957f, 0.5632793505f, 0.2030327963f, 0.0439369336f};

        // check all windows for unwanted changes
        using enum gr::algorithm::window::Type;
        expect(equalVectors(create<T>(none, 8).value(), RectangularRef)) << std::format("<{}> equal Rectangular vector {} vs. ref: {}", type_name<T>(), create<T>(none, 8).value(), RectangularRef);
        expect(equalVectors(create<T>(rectangular, 8).value(), RectangularRef)) << std::format("<{}> equal Rectangular vector {} vs. ref: {}", type_name<T>(), create<T>(rectangular, 8).value(), RectangularRef);
        expect(equalVectors(create<T>(hamming, 8).value(), HammingRef)) << std::format("<{}> equal Hamming vector {} vs. ref: {}", type_name<T>(), create<T>(hamming, 8).value(), HammingRef);
        expect(equalVectors(create<T>(hann, 8).value(), HannRef)) << std::format("<{}> equal Hann vector {} vs. ref: {}", type_name<T>(), create<T>(hann, 8).value(), HannRef);
        expect(equalVectors(create<T>(blackman, 8).value(), BlackmanRef)) << std::format("<{}> equal Blackman vvector {} vs. ref: {}", type_name<T>(), create<T>(blackman, 8).value(), BlackmanRef);
        expect(equalVectors(create<T>(blackman_harris, 8).value(), BlackmanHarrisRef)) << std::format("<{}> equal BlackmanHarris vector {} vs. ref: {}", type_name<T>(), create<T>(blackman_harris, 8).value(), BlackmanHarrisRef);
        expect(equalVectors(create<T>(blackman_nuttall, 8).value(), BlackmanNuttallRef)) << std::format("<{}> equal BlackmanNuttall vector {} vs. ref: {}", type_name<T>(), create<T>(blackman_nuttall, 8).value(), BlackmanNuttallRef);
        expect(equalVectors(create<T>(exponential, 8).value(), ExponentialRef)) << std::format("<{}> equal Exponential vector {} vs. ref: {}", type_name<T>(), create<T>(exponential, 8).value(), ExponentialRef);
        expect(equalVectors(create<T>(flat_top, 8).value(), FlatTopRef)) << std::format("<{}> equal FlatTop vector {} vs. ref: {}", type_name<T>(), create<T>(flat_top, 8).value(), FlatTopRef);
        expect(equalVectors(create<T>(nuttall, 8).value(), NuttallRef)) << std::format("<{}> equal Nuttall vector {} vs. ref: {}", type_name<T>(), create<T>(nuttall, 8).value(), NuttallRef);
        expect(equalVectors(create<T>(kaiser, 8).value(), KaiserRef)) << std::format("<{}> equal Kaiser vector {} vs. ref: {}", type_name<T>(), create<T>(kaiser, 8).value(), KaiserRef);
        expect(equalVectors(create<T>(bartlett, 8).value(), BartlettRef)) << std::format("<{}> equal Bartlett vector {} vs. ref: {}", type_name<T>(), create<T>(bartlett, 8).value(), BartlettRef);
        expect(equalVectors(create<T>(welch, 8).value(), WelchRef)) << std::format("<{}> equal Welch vector {} vs. ref: {}", type_name<T>(), create<T>(welch, 8).value(), WelchRef);
        expect(equalVectors(create<T>(parzen, 8).value(), ParzenRef)) << std::format("<{}> equal Parzen vector {} vs. ref: {}", type_name<T>(), create<T>(parzen, 8).value(), ParzenRef);
        expect(equalVectors(create<T>(tukey, 8).value(), TukeyRef)) << std::format("<{}> equal Tukey vector {} vs. ref: {}", type_name<T>(), create<T>(tukey, 8).value(), TukeyRef);
        expect(equalVectors(create<T>(gaussian, 8).value(), GaussianRef)) << std::format("<{}> equal Gaussian vector {} vs. ref: {}", type_name<T>(), create<T>(gaussian, 8).value(), GaussianRef);

        // test zero length
        expect(eq(create<T>(none, 0).value().size(), 0u)) << std::format("<{}> zero size None vectors", type_name<T>());
        expect(eq(create<T>(rectangular, 0).value().size(), 0u)) << std::format("<{}> zero size Rectangular vectors", type_name<T>());
        expect(eq(create<T>(hamming, 0).value().size(), 0u)) << std::format("<{}> zero size Hamming vectors", type_name<T>());
        expect(eq(create<T>(hann, 0).value().size(), 0u)) << std::format("<{}> zero size Hann vectors", type_name<T>());
        expect(eq(create<T>(blackman, 0).value().size(), 0u)) << std::format("<{}> zero size Blackman vectors", type_name<T>());
        expect(eq(create<T>(blackman_harris, 0).value().size(), 0u)) << std::format("<{}> zero size BlackmanHarris vectors", type_name<T>());
        expect(eq(create<T>(blackman_nuttall, 0).value().size(), 0u)) << std::format("<{}> zero size BlackmanNuttall vectors", type_name<T>());
        expect(eq(create<T>(exponential, 0).value().size(), 0u)) << std::format("<{}> zero size Exponential vectors", type_name<T>());
        expect(eq(create<T>(flat_top, 0).value().size(), 0u)) << std::format("<{}> zero size FlatTop vectors", type_name<T>());
        expect(eq(create<T>(nuttall, 0).value().size(), 0u)) << std::format("<{}> zero size Nuttall vectors", type_name<T>());
        expect(eq(create<T>(kaiser, 0).value().size(), 0u)) << std::format("<{}> zero size Kaiser vectors", type_name<T>());
        expect(eq(create<T>(bartlett, 0).value().size(), 0u)) << std::format("<{}> zero size Bartlett vectors", type_name<T>());
        expect(eq(create<T>(welch, 0).value().size(), 0u)) << std::format("<{}> zero size Welch vectors", type_name<T>());
        expect(eq(create<T>(parzen, 0).value().size(), 0u)) << std::format("<{}> zero size Parzen vectors", type_name<T>());
        expect(eq(create<T>(tukey, 0).value().size(), 0u)) << std::format("<{}> zero size Tukey vectors", type_name<T>());
        expect(eq(create<T>(gaussian, 0).value().size(), 0u)) << std::format("<{}> zero size Gaussian vectors", type_name<T>());
    } | std::tuple<float, double>();

    "basic window tests"_test = [](auto& val) {
        const auto& [window, windowName] = val;
        using enum gr::algorithm::window::Type;

        const auto w = create(window, 1024U).value();
        expect(eq(w.size(), 1024U));

        if (window == flat_top || window == blackman || window == nuttall) {
            return; // min max out of [0, 1] by design and/or numerical corner cases
        }
        const auto [min, max] = std::ranges::minmax_element(w);
        expect(ge(*min, 0.f)) << std::format("window {} min value\n", windowName);
        expect(le(*max, 1.f)) << std::format("window {} max value\n", windowName);
    } | magic_enum::enum_entries<gr::algorithm::window::Type>();

    // every window is finite and degenerates to a single unity tap at n == 1; at odd n the center tap is unity,
    // which the high-pass and band-stop deltas depend on: they keep their center tap through the window
    "window shape invariants"_test = []<typename T>() {
        using enum gr::algorithm::window::Type;
        for (const auto& entry : magic_enum::enum_entries<gr::algorithm::window::Type>()) {
            const auto window     = entry.first;
            const auto windowName = entry.second;
            for (const std::size_t n : {1UZ, 2UZ, 3UZ, 64UZ, 65UZ, 1023UZ}) {
                if (window == kaiser && n == 1UZ) {
                    expect(!create<T>(window, 1UZ).has_value()) << "Kaiser rejects n == 1";
                    continue;
                }
                const auto w = create<T>(window, n).value();
                expect(eq(w.size(), n)) << std::format("<{}> {} n={} size", type_name<T>(), windowName, n);
                expect(std::ranges::all_of(w, [](T v) { return std::isfinite(v); })) << std::format("<{}> {} n={} finite", type_name<T>(), windowName, n);
                if (n == 1UZ) {
                    expect(approx(static_cast<double>(w[0]), 1., 1.e-6)) << std::format("<{}> {} single tap is unity", type_name<T>(), windowName);
                }
                if ((n % 2UZ) == 1UZ) {
                    expect(approx(static_cast<double>(w[n / 2UZ]), 1., 1.e-5)) << std::format("<{}> {} n={} center tap is unity", type_name<T>(), windowName, n);
                    expect(le(static_cast<double>(*std::ranges::max_element(w)), 1. + 1.e-5)) << std::format("<{}> {} n={} bounded by unity", type_name<T>(), windowName, n);
                }
            }
        }
    } | std::tuple<float, double>();

    // hann_exp keeps its ordinal, and the window it names is Hann
    "hann_exp names the Hann window"_test = []<typename T>() {
        const auto parsed = magic_enum::enum_cast<gr::algorithm::window::Type>("hann_exp");
        expect(parsed.has_value()) << "hann_exp resolves to a window";
        expect(magic_enum::enum_name(parsed.value()) == std::string_view{"hann_exp"}) << "the name round-trips through the enum";

        for (const std::size_t n : {2UZ, 9UZ, 64UZ, 1023UZ}) {
            const auto aliased = create<T>(parsed.value(), n).value();
            const auto hann    = create<T>(gr::algorithm::window::Type::hann, n).value();
            expect(std::ranges::equal(aliased, hann)) << std::format("<{}> n={} hann_exp coefficients equal Hann", type_name<T>(), n);
        }
    } | std::tuple<float, double>();

    // the second half of every window is the mirrored first half, so its symmetry is bit-exact rather than
    // within a rounding of it: 1 - abs(i - M)/M evaluated at mirrored i is not bit-identical for all n, and a
    // windowed FIR is exactly linear phase only if the window is exactly symmetric
    "window symmetry is bit-exact"_test = []<typename T>() {
        for (const auto& [window, windowName] : magic_enum::enum_entries<gr::algorithm::window::Type>()) {
            for (const std::size_t n : {2UZ, 3UZ, 8UZ, 9UZ, 64UZ, 65UZ, 255UZ, 1023UZ}) {
                const auto w         = create<T>(window, n).value();
                bool       symmetric = true;
                for (std::size_t i = 0UZ; i < n / 2UZ; ++i) {
                    symmetric = symmetric && (w[i] == w[n - 1UZ - i]);
                }
                expect(symmetric) << std::format("<{}> {} n={} is bit-exactly symmetric", type_name<T>(), windowName, n);
            }
        }
    } | std::tuple<float, double>();

    // Bartlett, Welch and Hann are exactly zero at both ends; Parzen's ends are 2/N^3 because its radius
    // divides by N/2 rather than by N - 1, which is what the bound below allows for
    "window endpoints"_test = [] {
        using enum gr::algorithm::window::Type;
        for (const std::size_t n : {3UZ, 9UZ, 64UZ, 1023UZ}) {
            for (const auto window : {bartlett, welch, hann}) {
                const auto w = create<double>(window, n).value();
                expect(eq(w.front(), 0.)) << std::format("{} n={} starts at zero", magic_enum::enum_name(window), n);
                expect(eq(w.back(), 0.)) << std::format("{} n={} ends at zero", magic_enum::enum_name(window), n);
            }
            const auto   parzenWindow = create<double>(parzen, n).value();
            const double expected     = 2. / (static_cast<double>(n) * static_cast<double>(n) * static_cast<double>(n));
            expect(approx(parzenWindow.front() / expected, 1., 1e-9)) << std::format("Parzen n={} ends at 2/N^3 = {:e}, is {:e}", n, expected, parzenWindow.front());
        }
        for (const std::size_t n : {2UZ, 9UZ, 1023UZ}) {
            expect(std::ranges::all_of(create<double>(rectangular, n).value(), [](double v) { return v == 1.; })) << std::format("Rectangular n={} is exactly one everywhere", n);
        }
    };

    // alpha = 0 and alpha = 1 are the endpoints of the taper: both must be reachable and both exact
    "Tukey degenerates to Rectangular and to Hann"_test = [] {
        using enum gr::algorithm::window::Type;
        for (const std::size_t n : {9UZ, 64UZ, 1023UZ}) {
            expect(std::ranges::equal(create<double>(tukey, n, 0.).value(), create<double>(rectangular, n).value())) << std::format("Tukey(0) n={} equals Rectangular bit-exactly", n);
            expect(equalVectors(create<double>(tukey, n, 1.).value(), create<double>(hann, n).value(), 1e-12)) << std::format("Tukey(1) n={} equals Hann", n);
        }
    };

    // the shape parameter is one scalar carrying four different quantities; NaN asks for the window's own default
    "window parameter validation"_test = [] {
        using enum gr::algorithm::window::Type;
        expect(!create<double>(tukey, 64UZ, -0.1).has_value()) << "Tukey alpha below zero";
        expect(!create<double>(tukey, 64UZ, 1.1).has_value()) << "Tukey alpha above one";
        expect(!create<double>(gaussian, 64UZ, 0.).has_value()) << "Gaussian sigma at zero";
        expect(!create<double>(gaussian, 64UZ, 0.51).has_value()) << "Gaussian sigma above one half";
        expect(!create<double>(kaiser, 64UZ, -1.).has_value()) << "Kaiser beta below zero";
        expect(!create<double>(exponential, 64UZ, -1.).has_value()) << "Exponential decay below zero";

        for (const auto& [window, windowName] : magic_enum::enum_entries<gr::algorithm::window::Type>()) {
            expect(create<double>(window, 64UZ).has_value()) << std::format("{} accepts a NaN parameter", windowName);
        }

        for (const auto& [window, windowName] : magic_enum::enum_entries<gr::algorithm::window::Type>()) {
            const double shape = gr::algorithm::window::defaultParameter<double>(window);
            expect(gr::algorithm::window::validateParameter<double>(window, shape).has_value()) << std::format("{} accepts its own default", windowName);
            expect(eq(shape, gr::algorithm::window::detail::defaultParameter<double>(window))) << std::format("{} has one default under both names", windowName);
            expect(std::ranges::equal(create<double>(window, 64UZ).value(), create<double>(window, 64UZ, shape).value())) << std::format("{} with NaN is {} with its default", windowName, windowName);
        }
        const std::expected<void, gr::Error> refused = gr::algorithm::window::validateParameter<double>(tukey, 1.1);
        expect(fatal(!refused.has_value())) << "the public check refuses what create refuses";
        expect(std::ranges::equal(create<double>(kaiser, 64UZ).value(), create<double>(kaiser, 64UZ, 1.6).value())) << "Kaiser defaults to beta = 1.6";
        expect(std::ranges::equal(create<double>(tukey, 64UZ).value(), create<double>(tukey, 64UZ, 0.5).value())) << "Tukey defaults to alpha = 0.5";
        expect(std::ranges::equal(create<double>(gaussian, 64UZ).value(), create<double>(gaussian, 64UZ, 0.4).value())) << "Gaussian defaults to sigma = 0.4";
        expect(std::ranges::equal(create<double>(exponential, 64UZ).value(), create<double>(exponential, 64UZ, 60.).value())) << "Exponential defaults to 60 dB of decay";
        // a shallower decay is a wider window: 20 dB leaves the edges at a tenth, 60 dB at a thousandth
        expect(approx(create<double>(exponential, 65UZ, 20.).value().front(), 0.1, 1e-3)) << "Exponential(20 dB) edge value";
        expect(approx(create<double>(exponential, 65UZ, 60.).value().front(), 0.001, 1e-5)) << "Exponential(60 dB) edge value";
    };

    // sigma is a fraction of the half-length rather than a count of samples, so the shape -- and with it
    // the whole table row -- holds across N.
    "Gaussian sigma is scale invariant"_test = [] {
        using enum gr::algorithm::window::Type;
        const double shortWindow = windowMetrics::peakSidelobeDb(create<double>(gaussian, 255UZ, 0.4).value(), 1UZ << 18);
        const double longWindow  = windowMetrics::peakSidelobeDb(create<double>(gaussian, 1023UZ, 0.4).value(), 1UZ << 18);
        expect(approx(shortWindow, longWindow, 0.5)) << std::format("Gaussian(0.4) peak sidelobe level: {:.2f} dB at N=255 vs {:.2f} dB at N=1023", shortWindow, longWindow);
    };

    "Rectangular ENBW is exactly one"_test = [] {
        for (const std::size_t n : {2UZ, 3UZ, 8UZ, 9UZ, 64UZ, 65UZ, 255UZ, 1023UZ}) {
            expect(eq(windowMetrics::enbw(create<double>(gr::algorithm::window::Type::rectangular, n).value()), 1.)) << std::format("Rectangular n={} ENBW", n);
        }
    };

    // The measured table. Every number is recomputed from the coefficients by the definitions in
    // windowMetrics, which is what catches a coefficient typo: a table carrying only ENBW and the coherent
    // gain would not, since a squared sine has the same mean and mean square as Hann over a whole period.
    // The response is read on a 2^18-point transform, which resolves each tabled level to 0.3 dB.
    "measured window table at N = 1023"_test = [] {
        struct Row {
            gr::algorithm::window::Type window;
            double                      param;
            double                      peakSidelobeDb;
            double                      enbw;
            double                      coherentGain;
            double                      attenuationDb;
        };
        using enum gr::algorithm::window::Type;
        constexpr double        own    = std::numeric_limits<double>::quiet_NaN(); // the window's own default
        static const std::array kTable = std::to_array<Row>({
            //                                PSL dB     ENBW      CG      A dB
            {rectangular, own, /*        */ -13.26, 1.0000, 1.0000, 20.96},
            {bartlett, own, /*           */ -26.52, 1.3346, 0.4995, 26.26},
            {welch, own, /*              */ -21.29, 1.2012, 0.6660, 31.38},
            {hann, own, /*               */ -31.47, 1.5015, 0.4995, 43.94},
            {hamming, own, /*            */ -43.19, 1.3686, 0.5379, 53.40},
            {parzen, own, /*             */ -53.05, 1.9175, 0.3750, 56.64},
            {blackman, own, /*           */ -58.11, 1.7284, 0.4196, 75.29},
            {flat_top, own, /*            */ -76.62, 3.7739, 0.2155, 95.70},
            {blackman_harris, own, /*     */ -92.01, 2.0063, 0.3584, 109.29},
            {nuttall, own, /*            */ -93.32, 2.0232, 0.3554, 111.96},
            {blackman_nuttall, own, /*    */ -98.16, 1.9780, 0.3632, 114.90},
            // Exponential's transform leaves its main lobe without a null bound, so neither figure is an
            // attenuation in the sense the rows above use them: it stays above -49.48 dB out to 38.4 bins, and
            // the windowed sinc's transition band is 330 taps wide. Pinned as a regression anchor.
            {exponential, own, /*        */ -49.48, 3.4626, 0.1445, 47.27},

            {kaiser, 0.0, /*             */ -13.26, 1.0000, 1.0000, 20.96},
            {kaiser, 1.6, /*             */ -16.70, 1.0238, 0.8482, 26.53},
            {kaiser, 3.0, /*             */ -23.76, 1.1372, 0.6837, 36.88},
            {kaiser, 4.0, /*             */ -29.98, 1.2476, 0.6032, 45.36},
            {kaiser, 5.0, /*             */ -36.73, 1.3601, 0.5443, 54.13},
            {kaiser, 6.0, /*             */ -43.81, 1.4682, 0.4996, 63.02},
            {kaiser, 7.0, /*             */ -51.12, 1.5705, 0.4642, 72.00},
            {kaiser, 8.0, /*             */ -58.63, 1.6673, 0.4353, 81.08},
            {kaiser, 9.0, /*             */ -66.30, 1.7593, 0.4112, 90.26},
            {kaiser, 10.0, /*            */ -74.10, 1.8469, 0.3908, 99.44},
            {kaiser, 12.0, /*            */ -89.92, 2.0111, 0.3575, 117.35},
            {kaiser, 14.0, /*            */ -105.90, 2.1632, 0.3315, 135.06},

            // Tukey buys almost nothing in stopband attenuation until alpha is close to one -- 0.0 to 0.75 sits
            // between 21 and 25 dB, because only at exactly 1 does the taper reach the center
            {tukey, 0.0, /*              */ -13.26, 1.0000, 1.0000, 20.96},
            {tukey, 0.1, /*              */ -13.31, 1.0398, 0.9491, 20.99},
            {tukey, 0.25, /*             */ -13.60, 1.1031, 0.8741, 21.15},
            {tukey, 0.5, /*              */ -15.12, 1.2234, 0.7493, 22.03},
            {tukey, 0.75, /*             */ -19.39, 1.3613, 0.6244, 24.89},
            {tukey, 0.9, /*              */ -24.97, 1.4477, 0.5495, 30.05},
            {tukey, 1.0, /*              */ -31.47, 1.5015, 0.4995, 43.94},

            {gaussian, 0.2, /*           */ -128.86, 2.8237, 0.2504, 151.23},
            {gaussian, 0.25, /*          */ -87.74, 2.2592, 0.3130, 106.77},
            {gaussian, 0.3, /*           */ -64.23, 1.8857, 0.3753, 84.59},
            {gaussian, 0.35, /*          */ -52.12, 1.6272, 0.4364, 69.53},
            {gaussian, 0.4, /*           */ -43.30, 1.4468, 0.4947, 59.23},
            {gaussian, 0.5, /*           */ -31.92, 1.2334, 0.5977, 45.37},
        });

        constexpr std::size_t nFft        = 1UZ << 18;
        constexpr double      dbTolerance = 0.3;

        for (const auto& row : kTable) {
            const auto        window = create<double>(row.window, 1023UZ, row.param).value();
            const std::string label  = std::isnan(row.param) ? std::string(magic_enum::enum_name(row.window)) : std::format("{}({})", magic_enum::enum_name(row.window), row.param);
            expect(approx(windowMetrics::enbw(window), row.enbw, 1e-3)) << std::format("{} ENBW", label);
            expect(approx(windowMetrics::coherentGain(window), row.coherentGain, 1e-4)) << std::format("{} coherent gain", label);
            expect(approx(windowMetrics::peakSidelobeDb(window, nFft), row.peakSidelobeDb, dbTolerance)) << std::format("{} peak sidelobe level", label);
            expect(approx(windowMetrics::stopbandAttenuationDb(window, nFft), row.attenuationDb, dbTolerance)) << std::format("{} windowed-sinc stopband attenuation", label);

            // The FIR design header states the same attenuation for the windows whose shape is fixed, and
            // designs lengths from it. Nothing else reads the two tables against each other, and they are
            // written independently, so a row that drifts from the other is caught here.
            if (std::isnan(row.param) && row.window != exponential) {
                expect(approx(gr::filter::fir::design::windowFigures(row.window).value().attenuationDb, row.attenuationDb, dbTolerance)) << std::format("{} attenuation as the FIR design header tables it", label);
            }
        }
    };

    "window corner cases"_test = []<typename T>() {
        static_assert(not magic_enum::enum_cast<gr::algorithm::window::Type>("UnknownWindow", magic_enum::case_insensitive).has_value());
        expect(!create(gr::algorithm::window::Type::kaiser, 1).has_value()) << "invalid Kaiser window size";
        expect(!create(gr::algorithm::window::Type::kaiser, 2, -1.f).has_value()) << "invalid Kaiser window beta";
    } | std::tuple<float, double>();
};

int main() { /* not needed for UT */ }
