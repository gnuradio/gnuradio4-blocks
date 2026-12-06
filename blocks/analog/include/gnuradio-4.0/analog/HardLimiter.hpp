#ifndef GNURADIO_HARD_LIMITER_HPP
#define GNURADIO_HARD_LIMITER_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <span>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/Port.hpp>
#include <gnuradio-4.0/meta/simd.hpp>
#include <gnuradio-4.0/meta/utils.hpp>

namespace gr::blocks::analog {

GR_REGISTER_BLOCK(gr::blocks::analog::HardLimiter, [T], [ std::complex<float>, float ])

template<typename T>
requires(gr::meta::complex_like<T> || std::floating_point<T>)
struct HardLimiter : Block<HardLimiter<T>> {
    using Description = Doc<R""(
@brief Scales every complex sample to unit magnitude, leaving only the phase; the signum on a real stream.

A constant-envelope demodulator wants only the phase, and removing the amplitude with no time constant is the point:
an automatic gain control in the same position moves its gain on a schedule of its own, and while a discriminator's
angle is immune to gain, the noise floor it produces between transmissions is not - a rising gain in dead air lifts
noise into a weak signal's range, and a symbol tracker downstream cannot tell the two apart. A fixed limiter has
nothing to drift with.

A sample of exactly zero has no direction and passes through as zero - never a non-finite value - which is what its
phase difference with anything already is. Stateless and 1:1. A finite `std::complex<float>` sample raises no
divide-by-zero or overflow flag. No form can join a `Merge`; the complex forms compute over SIMD vectors.

Each part of a `std::complex<float>` output is within four float steps of the part divided by the exact magnitude. A
`std::complex<float>` sample whose squared magnitude lies outside 1e-30 to 1e30 (a tiny, huge, infinite or NaN one) is
computed in double.

Each part of a `std::complex<double>` output is within three double steps of the part divided by the exact magnitude
when that magnitude lies between the smallest normal and the largest double. A `std::complex<double>` sample whose
squared magnitude lies outside 1e-290 to 1e290 is divided by its magnitude from `std::abs`: a subnormal magnitude loses
digits, and a finite sample whose magnitude exceeds the largest double gives zero.

In both complex forms an infinite or NaN sample gives zero or NaN parts.

The real form gives 1 for a positive sample, -1 for a negative one and +0 for a zero of either sign or a NaN.
)"">;

    PortIn<T>  in;
    PortOut<T> out;

    GR_MAKE_REFLECTABLE(HardLimiter, in, out);

    /// @brief The unit sample of one complex sample outside the vector range: a `std::complex<float>` one with its parts and their squares held in double, a `std::complex<double>` one divided by its magnitude.
    [[nodiscard]] static constexpr T exactUnit(T sample) noexcept
    requires gr::meta::complex_like<T>
    {
        if constexpr (std::same_as<T, std::complex<float>>) {
            const double re  = static_cast<double>(sample.real());
            const double im  = static_cast<double>(sample.imag());
            const double sum = re * re + im * im;
            if (!(sum > 0.0)) {
                return T{};
            }
            const double inverse = 1.0 / std::sqrt(sum);
            return T(static_cast<float>(re * inverse), static_cast<float>(im * inverse));
        } else {
            using P           = typename T::value_type;
            const P magnitude = std::abs(sample);
            return magnitude > P{0} ? sample / magnitude : T{};
        }
    }

    [[nodiscard]] work::Status processBulk(std::span<const T> input, std::span<T> output) noexcept {
        const std::size_t nSamples = std::min(input.size(), output.size());
        if constexpr (gr::meta::complex_like<T>) {
            // Within [kLow, kHigh] the square of the magnitude, formed in the part type, neither overflows nor loses its
            // digits to underflow, and a square root and divide in the part type give the unit sample; a zero, a tiny, a
            // huge, an infinite or a NaN sample takes exactUnit(). Each bound lies more than a factor 2^p inside the normal
            // range of the part type, p being its precision in bits (24 for float, 53 for double). The parts are taken
            // apart a tile at a time so that the square root and the divide run on whole vectors. The clamp of the sum to
            // [kLow, kHigh] keeps a zero, tiny, huge or infinite sum out of the square root and the divide. Each part is
            // held to kPart in magnitude before it is squared. kPart squared lies past kHigh and within the part type: a
            // huge part takes exactUnit(), and no square overflows.
            using P                      = typename T::value_type;
            using V                      = vir::stdx::native_simd<P>;
            constexpr std::size_t kWidth = V::size();
            constexpr std::size_t kTile  = 256UZ;
            static_assert(kTile % kWidth == 0UZ);
            constexpr std::array<P, 3UZ> kRange = [] {
                if constexpr (std::same_as<P, float>) {
                    return std::array<P, 3UZ>{1e-30f, 1e30f, 1e16f};
                } else {
                    return std::array<P, 3UZ>{1e-290, 1e290, 1e146};
                }
            }();
            constexpr P kLow  = kRange[0];
            constexpr P kHigh = kRange[1];
            constexpr P kPart = kRange[2];

            std::array<P, kTile> re;
            std::array<P, kTile> im;
            std::array<P, kTile> unitRe;
            std::array<P, kTile> unitIm;
            for (std::size_t base = 0UZ; base < nSamples; base += kTile) {
                const std::size_t count  = std::min(kTile, nSamples - base);
                const std::size_t padded = (count + kWidth - 1UZ) / kWidth * kWidth;
                for (std::size_t i = 0UZ; i < count; ++i) {
                    re[i] = input[base + i].real();
                    im[i] = input[base + i].imag();
                }
                std::fill(re.begin() + static_cast<std::ptrdiff_t>(count), re.begin() + static_cast<std::ptrdiff_t>(padded), P{1}); // an in-range filler
                std::fill(im.begin() + static_cast<std::ptrdiff_t>(count), im.begin() + static_cast<std::ptrdiff_t>(padded), P{0});
                for (std::size_t i = 0UZ; i < padded; i += kWidth) {
                    const V    r(re.data() + i, vir::stdx::element_aligned);
                    const V    m(im.data() + i, vir::stdx::element_aligned);
                    const V    heldR   = vir::stdx::min(vir::stdx::abs(r), V(kPart));
                    const V    heldM   = vir::stdx::min(vir::stdx::abs(m), V(kPart));
                    const V    sum     = heldR * heldR + heldM * heldM;
                    const auto outside = !(sum >= kLow && sum <= kHigh); // a zero, tiny, huge, infinite or NaN sum
                    const V    inverse = V(P{1}) / vir::stdx::sqrt(vir::stdx::min(vir::stdx::max(sum, V(kLow)), V(kHigh)));
                    V          a       = r * inverse;
                    V          b       = m * inverse;
                    if (vir::stdx::any_of(outside)) {
                        for (std::size_t k = 0UZ; k < kWidth; ++k) {
                            if (outside[k]) {
                                const T unit = exactUnit(T(re[i + k], im[i + k]));
                                a[k]         = unit.real();
                                b[k]         = unit.imag();
                            }
                        }
                    }
                    a.copy_to(unitRe.data() + i, vir::stdx::element_aligned);
                    b.copy_to(unitIm.data() + i, vir::stdx::element_aligned);
                }
                for (std::size_t i = 0UZ; i < count; ++i) {
                    output[base + i] = T(unitRe[i], unitIm[i]);
                }
            }
        } else {
            // The difference of the two comparisons gives +0 for a zero of either sign and for a NaN.
            for (std::size_t i = 0UZ; i < nSamples; ++i) {
                output[i] = static_cast<T>(input[i] > T{0}) - static_cast<T>(input[i] < T{0});
            }
        }
        return work::Status::OK;
    }
};

} // namespace gr::blocks::analog

#endif // GNURADIO_HARD_LIMITER_HPP
