#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <random>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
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

    using AllTypesToTest = std::tuple<
        // complex input, same in-out precision
        TestTypes<std::complex<float>, std::complex<float>, FFT>, TestTypes<std::complex<double>, std::complex<double>, FFT>,
        // complex input, different in-out precision
        TestTypes<std::complex<float>, std::complex<double>, FFT>, TestTypes<std::complex<double>, std::complex<float>, FFT>,
        // real input, same in-out precision
        TestTypes<float, std::complex<float>, FFT>, TestTypes<double, std::complex<double>, FFT>,
        // real input, different in-out precision
        TestTypes<float, std::complex<double>, FFT>, TestTypes<double, std::complex<float>, FFT>>;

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

    // Compares each backend with a transform in double precision at long lengths. 2^17 does not split into two equal
    // factors. The error of the native path's twiddle recurrence grows with the length, and its bound is wider.
    "every backend matches a double reference, forward and backward"_test = [] {
        using Cplx = std::complex<float>;
        using Wide = std::complex<double>;
        using gr::algorithm::FftBackend;

        for (const std::size_t n : {4096UZ, 16384UZ, 65536UZ, 1UZ << 17UZ}) {
            const auto              signal = deterministicComplexSignal<Cplx>(n);
            const std::vector<Wide> wide   = asDoubleSpectrum(signal);
            std::vector<Wide>       scaled(n);
            std::ranges::transform(wide, scaled.begin(), [n](const Wide& v) { return v * static_cast<double>(n); });

            gr::algorithm::FFT<Wide, Wide> exact{};
            exact.backend        = FftBackend::PocketFFT;
            const auto reference = exact.compute(wide);

            for (const auto& [backend, bound] : {std::pair{FftBackend::Native, 1.e-3}, std::pair{FftBackend::Simd, 1.e-5}, std::pair{FftBackend::PocketFFT, 2.e-6}, std::pair{FftBackend::FourStep, 1.e-5}}) {
                gr::algorithm::FFT<Cplx, Cplx>                                     forward{};
                gr::algorithm::FFT<Cplx, Cplx, gr::algorithm::Direction::Backward> backward{};
                forward.backend  = backend;
                backward.backend = backend;
                if (backend == FftBackend::FourStep) {
                    forward.threads  = 4UZ;
                    backward.threads = 4UZ;
                }
                expect(forward.resolveBackend(n) == backend) << std::format("n={} backend {} runs", n, static_cast<int>(backend));
                expect(backward.resolveBackend(n) == backend) << std::format("n={} backend {} runs backward", n, static_cast<int>(backend));

                const auto   spectrum      = forward.compute(signal);
                const double forwardError  = relativeL2Error(spectrum, reference);
                const double backwardError = relativeL2Error(backward.compute(spectrum), scaled);
                expect(lt(forwardError, bound)) << std::format("n={} backend {} relative L2 error {}", n, static_cast<int>(backend), forwardError);
                expect(lt(backwardError, 2. * bound)) << std::format("n={} backend {} backward(forward(x)) against N x, relative L2 error {}", n, static_cast<int>(backend), backwardError);
            }
        }
    };

    // One instance per backend runs every length twice: a prime, composite lengths and powers of two. 1024 comes back
    // while its plan is parked. The other lengths outnumber the plans an instance keeps, so theirs are built again.
    // For complex input a backward instance returns N times the input.
    "one instance matches the direct sum at every length"_test = []<typename T>() {
        using InType    = typename T::InType;
        using ValueType = typename T::OutType::value_type;
        using Wide      = std::complex<double>;
        using gr::algorithm::FftBackend;

        constexpr std::array           lengths{1024UZ, 8UZ, 1009UZ, 1024UZ, 100UZ, 1250UZ, 105UZ};
        std::vector<std::vector<Wide>> references;
        std::vector<std::vector<Wide>> scaledInputs;
        for (const std::size_t n : lengths) {
            const auto        signal = deterministicSignal<InType>(n);
            std::vector<Wide> wide(n);
            std::ranges::transform(signal, wide.begin(), [](const InType& v) {
                if constexpr (gr::meta::complex_like<InType>) {
                    return Wide(static_cast<double>(v.real()), static_cast<double>(v.imag()));
                } else {
                    return Wide(static_cast<double>(v), 0.);
                }
            });
            references.push_back(naiveDft(wide));
            std::ranges::transform(wide, wide.begin(), [n](const Wide& v) { return v * static_cast<double>(n); });
            scaledInputs.push_back(std::move(wide));
        }

        const double tolerance = std::is_same_v<ValueType, float> ? 1.e-4 : 1.e-10;
        for (const auto backend : {FftBackend::Native, FftBackend::Simd, FftBackend::PocketFFT, FftBackend::FourStep}) {
            typename T::AlgoType                                                              fft{};
            FFT<typename T::OutType, typename T::OutType, gr::algorithm::Direction::Backward> inverse{};
            fft.backend     = backend;
            inverse.backend = backend;
            for (std::size_t i = 0UZ; i < 2UZ * lengths.size(); ++i) {
                const std::size_t n      = lengths[i % lengths.size()];
                const auto        result = fft.compute(deterministicSignal<InType>(n));
                expect(eq(result.size(), n)) << type_name<T>();
                const double error = relativeL2Error(result, references[i % lengths.size()]);
                expect(lt(error, tolerance)) << std::format("<{}> backend {} n={} relative L2 error {}", type_name<T>(), static_cast<int>(backend), n, error);
                if constexpr (gr::meta::complex_like<InType>) {
                    const double inverseError = relativeL2Error(inverse.compute(result), scaledInputs[i % lengths.size()]);
                    expect(lt(inverseError, 2. * tolerance)) << std::format("<{}> backend {} n={} backward(forward(x)) against N x, relative L2 error {}", type_name<T>(), static_cast<int>(backend), n, inverseError);
                }
            }
        }
    } | AllTypesToTest{};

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

        using Fft                 = gr::algorithm::FFT<Cplx, Cplx>;
        fft.backend               = FftBackend::Auto;
        fft.useSimdFFT            = true;
        fft.threads               = 4UZ;
        const FftBackend threaded = fft.effectiveThreads() > 1UZ ? FftBackend::FourStep : FftBackend::Simd; // one logical CPU never splits
        expect(fft.resolveBackend(Fft::kFourStepMinSize) == threaded) << "Auto splits a long transform over several threads";
        expect(fft.resolveBackend(Fft::kFourStepMinSize / 2UZ) == FftBackend::Simd) << "and a shorter one not";

        fft.backend = FftBackend::FourStep;
        expect(fft.resolveBackend(1250UZ) == FftBackend::PocketFFT) << "the split takes powers of two only";

        fft.threads = 1024UZ;
        expect(le(fft.effectiveThreads(), static_cast<std::size_t>(std::max(1U, std::thread::hardware_concurrency())))) << "no more threads than logical CPUs";

        gr::algorithm::FFT<float, Cplx> realInput{};
        realInput.threads = 4UZ;
        expect(realInput.resolveBackend(1UZ << 20UZ) == FftBackend::Simd) << "real input is never split over threads";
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
    "float magnitude and phase spectra against the C library"_test = [] {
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

                const auto phase = gr::algorithm::fft::computePhaseSpectrum(bins, {}, {.computeHalfSpectrum = half}).value();
                expect(eq(phase.size(), half ? N / 2UZ : N));
                std::size_t phasesOutside = 0UZ;
                std::string firstPhase;
                for (std::size_t k = 0UZ; k < phase.size(); ++k) {
                    const float want = std::atan2(bins[k].imag(), bins[k].real());
                    if (!withinBound(phase[k], want, 8.) && phasesOutside++ == 0UZ) {
                        firstPhase = std::format("bin {} of ({}, {}): {} against {}", k, bins[k].real(), bins[k].imag(), phase[k], want);
                    }
                }
                expect(eq(phasesOutside, 0UZ)) << std::format("N {} half {}: {} phases outside the bound, first {}", N, half, phasesOutside, firstPhase);
            }
            const auto shifted   = gr::algorithm::fft::computeMagnitudeSpectrum(bins, {}, {.shiftSpectrum = true}).value();
            auto       unshifted = gr::algorithm::fft::computeMagnitudeSpectrum(bins).value();
            std::ranges::rotate(unshifted, unshifted.begin() + static_cast<std::ptrdiff_t>(N - N / 2UZ));
            expect(std::ranges::equal(shifted, unshifted, [](float a, float b) { return withinBound(a, b, 0.); })) << std::format("N {}: the shifted spectrum starts at the lowest negative frequency", N);
        }
    };

    "Unwrap Phase tests"_test = [] {
        std::vector<double> phase = {0.2, -1., 2.5, -3.1, 0.9, -0.5, 1.2, 0.8, 1.5, -1.2, -2.7, 0.9, -0.8, -1.4, 0.6, 1.1, -1.9, 0.4, 1.3, -0.7};
        // Output generated with python numpy.unwrap(phase)
        std::vector<double> expOut = {0.2, -1., -3.78318531, -3.1, -5.38318531, -6.78318531, -5.08318531, -5.48318531, -4.78318531, -7.48318531, -8.98318531, -11.66637061, -13.36637061, -13.96637061, -11.96637061, -11.46637061, -14.46637061, -12.16637061, -11.26637061, -13.26637061};
        gr::algorithm::fft::unwrapPhase(phase);
        expect(std::ranges::equal(phase, expOut, [](double l, double r) { return std::abs(l - r) < 1.e-5; })) << "unwrapped phases are equal";
    };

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
                expect(window == flat_top || std::ranges::all_of(w, [](T v) { return v >= T(-1e-6); })) << std::format("<{}> {} n={} not negative", type_name<T>(), windowName, n); // flat top has negative lobes by design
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

    // The measured table. Every number is recomputed from the coefficients by the definitions in
    // windowMetrics, which is what catches a coefficient typo: a table carrying only ENBW and the coherent
    // gain would not, since a squared sine has the same mean and mean square as Hann over a whole period.
    // The response is read on a 2^17-point transform, which resolves each tabled level to 0.3 dB. A transform of 2^16
    // points steps over the narrow first stopband lobe of Bartlett and Parzen and reads the next one.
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
            // hann_exp is the older name of Hann and ignores the parameter. The FIR design has no figures for it. A row
            // with a parameter is not compared with them.
            {magic_enum::enum_cast<gr::algorithm::window::Type>("hann_exp").value(), 0.0, -31.47, 1.5015, 0.4995, 43.94},
            {hamming, own, /*            */ -43.19, 1.3686, 0.5379, 53.40},
            {parzen, own, /*             */ -53.05, 1.9175, 0.3750, 56.64},
            {blackman, own, /*           */ -58.11, 1.7284, 0.4196, 75.29},
            {flat_top, own, /*            */ -76.62, 3.7739, 0.2155, 95.70},
            {blackman_harris, own, /*     */ -92.01, 2.0063, 0.3584, 109.29},
            {nuttall, own, /*            */ -93.32, 2.0232, 0.3554, 111.96},
            {blackman_nuttall, own, /*    */ -98.16, 1.9780, 0.3632, 114.90},

            {kaiser, 6.0, /*             */ -43.81, 1.4682, 0.4996, 63.02},
            {kaiser, 10.0, /*            */ -74.10, 1.8469, 0.3908, 99.44},

            {tukey, 0.0, /*              */ -13.26, 1.0000, 1.0000, 20.96},
            {tukey, 0.5, /*              */ -15.12, 1.2234, 0.7493, 22.03},
            {tukey, 1.0, /*              */ -31.47, 1.5015, 0.4995, 43.94},

            {gaussian, 0.4, /*           */ -43.30, 1.4468, 0.4947, 59.23},
        });

        constexpr std::size_t nFft        = 1UZ << 17;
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
            if (std::isnan(row.param)) {
                expect(approx(gr::filter::fir::design::windowFigures(row.window).value().attenuationDb, row.attenuationDb, dbTolerance)) << std::format("{} attenuation as the FIR design header tables it", label);
            }
        }
    };
};

int main() { /* not needed for UT */ }
