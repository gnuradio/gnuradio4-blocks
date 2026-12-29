#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>
#include <print>
#include <random>
#include <vector>

#include <gnuradio-4.0/algorithm/fourier/SimdFFT.hpp>

template<typename T>
using SimdAllocator = gr::allocator::Aligned<T, gr::algorithm::kSimdFftAlignment>;

boost::ut::suite<"SimdFFT Comprehensive"> _ = [] {
    using namespace boost::ut;
    using namespace gr::algorithm;

    "SimdFFT<T> tests"_test = []<typename T> {
        "invalid transform size detection"_test = [](std::size_t invalidN) {
            expect(!SimdFFT<T, Transform::Real>::canProcessSize(invalidN, Order::Ordered));
            expect(!SimdFFT<T, Transform::Complex>::canProcessSize(invalidN, Order::Ordered) || invalidN == 48); // 48 is OK for complex

            // verify exception thrown
            expect(throws<gr::exception>([&invalidN] {
                SimdFFT<T, Transform::Real>      setup(invalidN);
                std::vector<T, SimdAllocator<T>> in(invalidN);
                std::vector<T, SimdAllocator<T>> out(invalidN);
                setup.transform(forward, ordered, in, out);
            })) << std::format("N={} should throw", invalidN);
        } | std::array{7UZ, 11UZ, 14UZ, 17UZ, 31UZ, 35UZ, 48UZ, 49UZ}; // primes and non-factorable

        "resize refuses a size it cannot process and keeps the former one"_test = [] {
            SimdFFT<T, Transform::Real> setup(64UZ);
            const auto                  refused = setup.resize(17UZ);
            expect(fatal(!refused.has_value())) << "17 does not factor into 2, 3, 4 and 5";
            expect(eq(setup.size(), 64UZ)) << "the former size stays";
            expect(setup.resize(128UZ).has_value());
            expect(eq(setup.size(), 128UZ));
        };
    } | std::tuple{float{} /*, double{}*/};
};

/// the reference spectrum of a real signal, both accumulated in double: bins 0 to N/2 of the unnormalized forward
/// DFT, sum x[i] exp(-2 pi i k / N), which is the convention every SimdFFT direction is unnormalized against
struct RealDftReference {
    std::vector<double>               signal{};
    std::vector<std::complex<double>> spectrum{};
};

RealDftReference realDftReference(std::size_t n) {
    RealDftReference                       reference;
    std::mt19937                           rng(static_cast<unsigned>(n));
    std::uniform_real_distribution<double> noise(-0.25, 0.25);
    reference.signal.resize(n);
    for (std::size_t i = 0UZ; i < n; ++i) {
        const double t      = static_cast<double>(i) / static_cast<double>(n);
        reference.signal[i] = std::sin(2. * std::numbers::pi * 3. * t) + 0.5 * std::cos(2. * std::numbers::pi * 17. * t + 0.3) - 0.25 * std::sin(2. * std::numbers::pi * 41. * t);
        // A constant, a Nyquist term and noise in every bin. The tones alone do not show an error in every pass of the
        // radix-4 kernel.
        reference.signal[i] += 0.2 + (i % 2UZ == 0UZ ? 0.1 : -0.1) + noise(rng);
    }

    std::vector<double> cosTable(n);
    std::vector<double> sinTable(n);
    for (std::size_t j = 0UZ; j < n; ++j) {
        const double angle = -2. * std::numbers::pi * static_cast<double>(j) / static_cast<double>(n);
        cosTable[j]        = std::cos(angle);
        sinTable[j]        = std::sin(angle);
    }

    reference.spectrum.resize(n / 2UZ + 1UZ);
    for (std::size_t k = 0UZ; k < reference.spectrum.size(); ++k) {
        double re = 0.;
        double im = 0.;
        for (std::size_t i = 0UZ; i < n; ++i) {
            const std::size_t j = (i * k) % n; // the angle index, kept exact rather than accumulated
            re += reference.signal[i] * cosTable[j];
            im += reference.signal[i] * sinTable[j];
        }
        reference.spectrum[k] = {re, im};
    }
    return reference;
}

/// Checks one length of the real transform against that direct DFT, on a runtime-sized plan or on a plan of static
/// extent N.
/// Each direction is checked against the reference and not through the other: the forward one bin by bin against the
/// reference spectrum, the backward one against N times the signal that spectrum was taken from, so a pair of errors
/// that cancel in a round trip is still a failure here.
template<std::floating_point T, std::size_t N = std::dynamic_extent>
void checkRealAgainstDft(std::size_t n, const RealDftReference& reference) {
    using namespace boost::ut;
    using namespace gr::algorithm;

    const char* typeName = std::is_same_v<T, float> ? "float" : "double";
    if (!SimdFFT<T, Transform::Real>::canProcessSize(n, Order::Ordered)) {
        expect(false) << std::format("N = {} <{}>: the real transform refuses the length", n, typeName);
        return;
    }
    const double tolerance = std::is_same_v<T, float> ? 1e-4 : 1e-9;

    std::vector<T, SimdAllocator<T>> input(n);
    std::vector<T, SimdAllocator<T>> output(n);
    for (std::size_t i = 0UZ; i < n; ++i) {
        input[i] = static_cast<T>(reference.signal[i]);
    }

    auto plan = []([[maybe_unused]] std::size_t size) {
        if constexpr (N == std::dynamic_extent) {
            return SimdFFT<T, Transform::Real>(size);
        } else {
            return SimdFFT<T, Transform::Real, N>{};
        }
    }(n);
    plan.template transform<Direction::Forward, Order::Ordered>(input, output);

    // the ordered real layout: [0] the DC bin, [1] the Nyquist bin, ([2k], [2k+1]) the k-th bin
    double     numerator   = 0.;
    double     denominator = 0.;
    const auto accumulate  = [&numerator, &denominator](double re, double im, std::complex<double> want) {
        numerator += (re - want.real()) * (re - want.real()) + (im - want.imag()) * (im - want.imag());
        denominator += std::norm(want);
    };
    accumulate(static_cast<double>(output[0]), 0., reference.spectrum[0]);
    accumulate(static_cast<double>(output[1]), 0., reference.spectrum[n / 2UZ]);
    for (std::size_t k = 1UZ; k < n / 2UZ; ++k) {
        accumulate(static_cast<double>(output[2UZ * k]), static_cast<double>(output[2UZ * k + 1UZ]), reference.spectrum[k]);
    }
    const double forwardError = std::sqrt(numerator / denominator);

    std::vector<T, SimdAllocator<T>> spectrum(n);
    std::vector<T, SimdAllocator<T>> reconstructed(n);
    spectrum[0] = static_cast<T>(reference.spectrum[0].real());
    spectrum[1] = static_cast<T>(reference.spectrum[n / 2UZ].real());
    for (std::size_t k = 1UZ; k < n / 2UZ; ++k) {
        spectrum[2UZ * k]       = static_cast<T>(reference.spectrum[k].real());
        spectrum[2UZ * k + 1UZ] = static_cast<T>(reference.spectrum[k].imag());
    }
    plan.template transform<Direction::Backward, Order::Ordered>(spectrum, reconstructed);

    numerator   = 0.;
    denominator = 0.;
    for (std::size_t i = 0UZ; i < n; ++i) {
        const double want = static_cast<double>(n) * reference.signal[i]; // the transforms are unnormalized
        const double got  = static_cast<double>(reconstructed[i]);
        numerator += (got - want) * (got - want);
        denominator += want * want;
    }
    const double backwardError = std::sqrt(numerator / denominator);

    std::println("N = {:5} {:<6}: forward {:.3e}, backward {:.3e}", n, typeName, forwardError, backwardError);
    expect(lt(forwardError, tolerance)) << std::format("N = {} <{}> forward relative error {:.3e}", n, typeName, forwardError);
    expect(lt(backwardError, tolerance)) << std::format("N = {} <{}> backward relative error {:.3e}", n, typeName, backwardError);

    // the unordered layout, through simdReordering, in each direction
    std::vector<T, SimdAllocator<T>> internalOrder(n);
    std::vector<T, SimdAllocator<T>> canonical(n);
    plan.template transform<Direction::Forward, Order::Unordered>(input, internalOrder);
    plan.template simdReordering<Direction::Forward>(internalOrder, canonical);
    // std::max(worst, NaN) returns worst. The lambda counts a NaN as an infinite error.
    const auto largerError = [](double worst, double error) { return std::isnan(error) ? std::numeric_limits<double>::infinity() : std::max(worst, error); };
    double     worst       = 0.;
    for (std::size_t i = 0UZ; i < n; ++i) {
        worst = largerError(worst, std::abs(static_cast<double>(canonical[i]) - static_cast<double>(output[i])));
    }
    expect(lt(worst, tolerance * static_cast<double>(n))) << std::format("N = {} <{}> unordered forward {:.3e}", n, typeName, worst);

    plan.template simdReordering<Direction::Backward>(spectrum, internalOrder);
    plan.template transform<Direction::Backward, Order::Unordered>(internalOrder, canonical);
    worst = 0.;
    for (std::size_t i = 0UZ; i < n; ++i) {
        worst = largerError(worst, std::abs(static_cast<double>(canonical[i]) / static_cast<double>(n) - reference.signal[i]));
    }
    expect(lt(worst, tolerance)) << std::format("N = {} <{}> unordered backward {:.3e}", n, typeName, worst);
}

/// The powers of two, and lengths whose factorization reaches the real radix-3 and radix-5 kernels
boost::ut::suite<"SimdFFT real against a direct DFT"> _realVsDirectDft = [] {
    using namespace boost::ut;

    "powers of two and lengths with a factor 3 or 5"_test = [] {
        for (const std::size_t n : {32UZ, 64UZ, 128UZ, 256UZ, 512UZ, 1024UZ, 2048UZ, 96UZ, 160UZ, 192UZ, 288UZ, 320UZ, 480UZ, 640UZ, 800UZ, 960UZ, 1600UZ, 2400UZ, 3200UZ, 4000UZ}) {
            const RealDftReference reference = realDftReference(n);
            checkRealAgainstDft<float>(n, reference);
            checkRealAgainstDft<double>(n, reference);
        }
    };
};

/// The complex transform against a direct DFT in double, for the lengths that run eight lanes wide on an AVX build
/// (multiples of 64) and for the ones that stay on four lanes. The input is a mix of tones and noise, so that a wrong
/// twiddle or a misplaced lane changes many bins.
struct ComplexDftReference {
    std::vector<std::complex<double>> signal{};
    std::vector<std::complex<double>> spectrum{}; // sum x[i] exp(-2 pi i k / N), unnormalized
};

ComplexDftReference complexDftReference(std::size_t n) {
    ComplexDftReference                    reference;
    std::mt19937                           rng(static_cast<unsigned>(n));
    std::uniform_real_distribution<double> noise(-0.25, 0.25);
    reference.signal.resize(n);
    for (std::size_t i = 0UZ; i < n; ++i) {
        const double t      = static_cast<double>(i) / static_cast<double>(n);
        reference.signal[i] = {std::cos(2. * std::numbers::pi * 5. * t) + 0.5 * std::sin(2. * std::numbers::pi * 23. * t + 0.3) + noise(rng), 0.75 * std::sin(2. * std::numbers::pi * 11. * t) + noise(rng)};
    }
    std::vector<std::complex<double>> twiddle(n);
    for (std::size_t j = 0UZ; j < n; ++j) {
        twiddle[j] = std::polar(1., -2. * std::numbers::pi * static_cast<double>(j) / static_cast<double>(n));
    }
    reference.spectrum.resize(n);
    for (std::size_t k = 0UZ; k < n; ++k) {
        std::complex<double> sum{};
        for (std::size_t i = 0UZ; i < n; ++i) {
            sum += reference.signal[i] * twiddle[(i * k) % n]; // the angle index is exact rather than accumulated
        }
        reference.spectrum[k] = sum;
    }
    return reference;
}

using AlignedFloats = std::vector<float, SimdAllocator<float>>;

/// relative RMS distance between an interleaved float result and a double reference
double relativeError(const AlignedFloats& got, const std::vector<std::complex<double>>& want, double scale = 1.) {
    double numerator   = 0.;
    double denominator = 0.;
    for (std::size_t k = 0UZ; k < want.size(); ++k) {
        const std::complex<double> w = want[k] * scale;
        const std::complex<double> g{static_cast<double>(got[2UZ * k]), static_cast<double>(got[2UZ * k + 1UZ])};
        numerator += std::norm(g - w);
        denominator += std::norm(w);
    }
    return std::sqrt(numerator / denominator);
}

AlignedFloats toFloats(const std::vector<std::complex<double>>& values) {
    AlignedFloats result(2UZ * values.size());
    for (std::size_t k = 0UZ; k < values.size(); ++k) {
        result[2UZ * k]       = static_cast<float>(values[k].real());
        result[2UZ * k + 1UZ] = static_cast<float>(values[k].imag());
    }
    return result;
}

/// Each direction is checked against the reference and not through the other: the forward one bin by bin, the backward
/// one on the reference spectrum against N times the signal it came from. The tolerance is the real cases' float one.
/// The unordered output goes through simdReordering to the canonical order before the comparison.
template<class Fft>
void checkComplexAgainstDft(Fft& plan, std::size_t n, const ComplexDftReference& reference, std::string_view what) {
    using namespace boost::ut;
    using namespace gr::algorithm;
    constexpr double tolerance = 1e-4;

    const AlignedFloats signal   = toFloats(reference.signal);
    const AlignedFloats spectrum = toFloats(reference.spectrum);
    AlignedFloats       out(2UZ * n);
    AlignedFloats       canonical(2UZ * n);

    plan.template transform<Direction::Forward, Order::Ordered>(signal, out);
    const double orderedForward = relativeError(out, reference.spectrum);
    expect(lt(orderedForward, tolerance)) << std::format("{} N = {} ordered forward {:.3e}", what, n, orderedForward);

    plan.template transform<Direction::Backward, Order::Ordered>(spectrum, out);
    const double orderedBackward = relativeError(out, reference.signal, static_cast<double>(n));
    expect(lt(orderedBackward, tolerance)) << std::format("{} N = {} ordered backward {:.3e}", what, n, orderedBackward);

    plan.template transform<Direction::Forward, Order::Unordered>(signal, out);
    plan.template simdReordering<Direction::Forward>(out, canonical);
    const double unorderedForward = relativeError(canonical, reference.spectrum);
    expect(lt(unorderedForward, tolerance)) << std::format("{} N = {} unordered forward {:.3e}", what, n, unorderedForward);

    plan.template simdReordering<Direction::Backward>(spectrum, canonical);
    plan.template transform<Direction::Backward, Order::Unordered>(canonical, out);
    const double unorderedBackward = relativeError(out, reference.signal, static_cast<double>(n));
    expect(lt(unorderedBackward, tolerance)) << std::format("{} N = {} unordered backward {:.3e}", what, n, unorderedBackward);

    // in place, both directions, ordered: the output is the input buffer
    AlignedFloats inPlace = signal;
    plan.template transform<Direction::Forward, Order::Ordered>(inPlace, inPlace);
    const double inPlaceForward = relativeError(inPlace, reference.spectrum);
    expect(lt(inPlaceForward, tolerance)) << std::format("{} N = {} in place forward {:.3e}", what, n, inPlaceForward);
    plan.template transform<Direction::Backward, Order::Ordered>(inPlace, inPlace);
    const double roundTrip = relativeError(inPlace, reference.signal, static_cast<double>(n)); // forward then backward is N times the input
    expect(lt(roundTrip, tolerance)) << std::format("{} N = {} in place round trip {:.3e}", what, n, roundTrip);

    // in place, both directions, unordered: the transform reads and writes one buffer, reordering goes through a second one
    inPlace = signal;
    plan.template transform<Direction::Forward, Order::Unordered>(inPlace, inPlace);
    plan.template simdReordering<Direction::Forward>(inPlace, canonical);
    const double inPlaceUnorderedForward = relativeError(canonical, reference.spectrum);
    expect(lt(inPlaceUnorderedForward, tolerance)) << std::format("{} N = {} in place unordered forward {:.3e}", what, n, inPlaceUnorderedForward);
    plan.template simdReordering<Direction::Backward>(spectrum, inPlace);
    plan.template transform<Direction::Backward, Order::Unordered>(inPlace, inPlace);
    const double inPlaceUnorderedBackward = relativeError(inPlace, reference.signal, static_cast<double>(n));
    expect(lt(inPlaceUnorderedBackward, tolerance)) << std::format("{} N = {} in place unordered backward {:.3e}", what, n, inPlaceUnorderedBackward);

    std::println("N = {:5} {:<9}: ordered {:.2e} / {:.2e}, unordered {:.2e} / {:.2e}, in place {:.2e}, round trip {:.2e}", n, what, orderedForward, orderedBackward, unorderedForward, unorderedBackward, inPlaceForward, roundTrip);
}

/// 64 to 4096 take the wide path where the build has it, 16 to 48 never do
boost::ut::suite<"SimdFFT complex against a direct DFT"> _complexVsDirectDft = [] {
    using namespace boost::ut;
    using namespace gr::algorithm;
    using Fft = SimdFFT<float, Transform::Complex>;

    "dynamic size"_test = [](std::size_t n) {
        const ComplexDftReference reference = complexDftReference(n);
        Fft                       plan(n);
        checkComplexAgainstDft(plan, n, reference, "dynamic");
    } | std::array{16UZ, 32UZ, 48UZ, 64UZ, 80UZ, 96UZ, 128UZ, 160UZ, 192UZ, 320UZ, 576UZ, 960UZ, 1024UZ, 1600UZ, 2048UZ, 4096UZ}; // 576 = 64 * 3^2 and 1600 = 64 * 5^2 give n / 8 a squared radix

    "static extent"_test = []<typename Size> {
        constexpr std::size_t                 n         = Size::value;
        const ComplexDftReference             reference = complexDftReference(n);
        SimdFFT<float, Transform::Complex, n> plan;
        expect(eq(plan.size(), n));
        checkComplexAgainstDft(plan, n, reference, "static");
        if constexpr (SimdFFT<float, Transform::Real>::canProcessSize(n)) { // the real transform refuses 48
            checkRealAgainstDft<float, n>(n, realDftReference(n));
        }
    } | std::tuple<std::integral_constant<std::size_t, 48UZ>, std::integral_constant<std::size_t, 64UZ>, std::integral_constant<std::size_t, 192UZ>, std::integral_constant<std::size_t, 1024UZ>>{};
};

int main() { /* tests are auto-registered */ }
