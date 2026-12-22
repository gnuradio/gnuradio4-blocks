#ifndef GNURADIO_MATH_HPP
#define GNURADIO_MATH_HPP

#include <algorithm>
#include <array>
#include <complex>
#include <cstddef>
#include <functional>
#include <limits>
#include <span>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/meta/UncertainValue.hpp>
#include <gnuradio-4.0/meta/simd.hpp>
#include <gnuradio-4.0/meta/utils.hpp>

namespace gr::blocks::math {

namespace detail {
template<typename T>
constexpr T defaultValue() noexcept {
    if constexpr (gr::arithmetic_or_complex_like<T> || gr::UncertainValueLike<T>) {
        return static_cast<T>(1);
    } else if constexpr (std::is_arithmetic_v<T>) {
        return static_cast<T>(1);
    } else {
        return T{};
    }
}

// integral division by zero is undefined (SIGFPE on x86); Divide/DivideConst define it as 0
template<typename T, typename op>
struct SafeOp {
    [[nodiscard]] constexpr T operator()(const T& a, const T& b) const noexcept { return op{}(a, b); }
};

template<std::integral T>
struct SafeOp<T, std::divides<T>> {
    [[nodiscard]] constexpr T operator()(const T& a, const T& b) const noexcept { return b == T{} ? T{} : static_cast<T>(a / b); }
};

// the complex product by components, without the library's recovery of an infinite product from NaN parts
template<gr::meta::complex_like T>
struct SafeOp<T, std::multiplies<T>> {
    [[nodiscard]] constexpr T operator()(const T& a, const T& b) const noexcept { return T(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()); }
};

/// DivideConst and Divide of complex<float> divide over whole spans, through complexFloatQuotients().
template<typename T, typename op>
inline constexpr bool kSpanQuotient = std::same_as<T, std::complex<float>> && std::same_as<op, std::divides<T>>;

/// Divides each dividend by its divisor into quotients, which may be the dividends' own storage; a single divisor
/// serves every dividend. The parts of a tile of 256 samples go into float arrays, and the quotient runs over
/// native_simd<float> lanes: the dividend times the conjugate of the divisor, times the reciprocal of the divisor's
/// squared magnitude. That form holds while the squared magnitude lies between 2^-63 and 2^63 and each part of the
/// product is at most 2^63, the larger at least 2^-63 or the dividend zero. The reciprocal then lies within 2^-63 and
/// 2^63, each part of the quotient within 2^126 and the larger at least 2^-126, a normal float, whatever the rounding
/// of the reciprocal and the product. Any other lane, among them one with a zero, infinite or NaN operand, takes
/// std::divides' quotient.
inline void complexFloatQuotients(std::span<const std::complex<float>> dividends, std::span<const std::complex<float>> divisors, std::span<std::complex<float>> quotients) noexcept {
    using C                      = std::complex<float>;
    using V                      = vir::stdx::native_simd<float>;
    using Limits                 = std::numeric_limits<float>;
    constexpr std::size_t kWidth = V::size();
    constexpr std::size_t kTile  = 256UZ;
    static_assert(kTile % kWidth == 0UZ);
    const bool                           single   = divisors.size() == 1UZ;
    const std::size_t                    nSamples = std::min(dividends.size(), quotients.size());
    alignas(64) std::array<float, kTile> aRe;
    alignas(64) std::array<float, kTile> aIm;
    alignas(64) std::array<float, kTile> bRe;
    alignas(64) std::array<float, kTile> bIm;
    if (single) {
        bRe.fill(divisors[0].real());
        bIm.fill(divisors[0].imag());
    }
    for (std::size_t base = 0UZ; base < nSamples; base += kTile) {
        const std::size_t count  = std::min(kTile, nSamples - base);
        const std::size_t padded = (count + kWidth - 1UZ) / kWidth * kWidth;
        for (std::size_t i = 0UZ; i < count; ++i) {
            aRe[i] = dividends[base + i].real();
            aIm[i] = dividends[base + i].imag();
        }
        if (!single) {
            for (std::size_t i = 0UZ; i < count; ++i) {
                bRe[i] = divisors[base + i].real();
                bIm[i] = divisors[base + i].imag();
            }
        }
        for (std::size_t i = count; i < padded; ++i) { // zero over one, inside the form
            aRe[i] = 0.f;
            aIm[i] = 0.f;
            bRe[i] = 1.f;
            bIm[i] = 0.f;
        }
        for (std::size_t i = 0UZ; i < padded; i += kWidth) {
            const V    ar(aRe.data() + i, vir::stdx::element_aligned);
            const V    ai(aIm.data() + i, vir::stdx::element_aligned);
            const V    br(bRe.data() + i, vir::stdx::element_aligned);
            const V    bi(bIm.data() + i, vir::stdx::element_aligned);
            const V    squared    = br * br + bi * bi;
            const V    re         = ar * br + ai * bi;
            const V    im         = ai * br - ar * bi;
            const V    absRe      = vir::stdx::abs(re);
            const V    absIm      = vir::stdx::abs(im);
            const auto holds      = squared >= V(0x1p-63f) && squared <= V(0x1p63f) && absRe <= V(0x1p63f) && absIm <= V(0x1p63f) && (absRe >= V(0x1p-63f) || absIm >= V(0x1p-63f) || (ar == V(0.f) && ai == V(0.f)));
            const V    reciprocal = V(1.f) / vir::stdx::max(squared, V(Limits::min())); // finite for every lane
            V          qRe        = re * reciprocal;
            V          qIm        = im * reciprocal;
            if (!vir::stdx::all_of(holds)) {
                for (std::size_t k = 0UZ; k < kWidth; ++k) {
                    if (!holds[k]) {
                        const C quotient = C(aRe[i + k], aIm[i + k]) / C(bRe[i + k], bIm[i + k]);
                        qRe[k]           = quotient.real();
                        qIm[k]           = quotient.imag();
                    }
                }
            }
            qRe.copy_to(aRe.data() + i, vir::stdx::element_aligned);
            qIm.copy_to(aIm.data() + i, vir::stdx::element_aligned);
        }
        for (std::size_t i = 0UZ; i < count; ++i) {
            quotients[base + i] = C(aRe[i], aIm[i]);
        }
    }
}

template<typename T, typename op>
inline constexpr bool kMultiplicative = std::same_as<op, std::multiplies<T>> || std::same_as<op, std::divides<T>>;

/// A complex constant factor rotates the carrier by its argument. Its block drops `phase_est`.
template<typename T, typename op>
using ConstOpDroppedKeys = std::conditional_t<kMultiplicative<T, op> && gr::meta::complex_like<T>, DroppedTagKeys<"phase_est">, DroppedTagKeys<>>;

/// A product or a quotient of two streams mixes their carriers. Its block drops `freq_est` and `phase_est`.
template<typename T, typename op>
using MultiPortOpDroppedKeys = std::conditional_t<kMultiplicative<T, op>, DroppedTagKeys<"freq_est", "phase_est">, DroppedTagKeys<>>;
} // namespace detail

GR_REGISTER_BLOCK("gr::blocks::math::AddConst", gr::blocks::math::AddConst, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])
GR_REGISTER_BLOCK("gr::blocks::math::SubtractConst", gr::blocks::math::SubtractConst, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])
GR_REGISTER_BLOCK("gr::blocks::math::MultiplyConst", gr::blocks::math::MultiplyConst, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])
GR_REGISTER_BLOCK("gr::blocks::math::DivideConst", gr::blocks::math::DivideConst, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])

template<typename T, typename op>
struct MathOpImpl : Block<MathOpImpl<T, op>, detail::ConstOpDroppedKeys<T, op>> {
    using Description = Doc<R""(@brief Applies the constant `value` to each sample: out = in + value, in - value, in * value or in / value.

    DivideConst computes a complex<float> quotient in float while the magnitude of `value` lies between about 3.3e-10
    and 3.0e9 and the product of the two magnitudes between about 1.5e-19 and 9.2e18. Each part of such a quotient lies
    within 4 float epsilons of the quotient's magnitude, and a zero sample gives zero. Any other quotient, among them
    those of an infinite or NaN operand, is std::divides', at the cost of the scalar division. DivideConst of
    complex<float> divides whole spans and cannot join a `Merge`.
    )"">;

    PortIn<T>  in{};
    PortOut<T> out{};

    struct Settings {
        T value = detail::defaultValue<T>();

        GR_MAKE_REFLECTABLE(Settings, value);
    } settings;

    GR_MAKE_REFLECTABLE(MathOpImpl, in, out, settings);

    template<gr::meta::t_or_simd<T> V>
    [[nodiscard]] constexpr V processOne(const V& a) const noexcept
    requires(!detail::kSpanQuotient<T, op>)
    {
        if constexpr (std::same_as<op, std::divides<T>> && std::integral<T>) {
            if (settings.value == T{}) {
                return V{};
            }
        }
        if constexpr (gr::meta::any_simd<V, T>) {
            if constexpr (std::same_as<op, std::multiplies<T>>) {
                return a * settings.value;
            } else if constexpr (std::same_as<op, std::divides<T>>) {
                return a / settings.value;
            } else if constexpr (std::same_as<op, std::plus<T>>) {
                return a + settings.value;
            } else if constexpr (std::same_as<op, std::minus<T>>) {
                return a - settings.value;
            } else {
                static_assert(gr::meta::always_false<T>, "unknown op");
                return V{};
            }
        } else { // non-simd branch
            return detail::SafeOp<T, op>{}(a, settings.value);
        }
    }

    // the complex<float> quotient runs over a whole span: complexFloatQuotients() computes it on SIMD lanes
    [[nodiscard]] gr::work::Status processBulk(std::span<const T> input, std::span<T> output) const noexcept
    requires(detail::kSpanQuotient<T, op>)
    {
        const T divisor = settings.value;
        detail::complexFloatQuotients(input, std::span<const T>(&divisor, 1UZ), output);
        return gr::work::Status::OK;
    }

    // DivideConst refuses a zero value: every quotient would be infinite, NaN or, for an integral type, undefined
    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if constexpr (std::same_as<op, std::divides<T>>) {
            if (s.value == T{}) {
                return gr::Refused(s.value, "zero");
            }
        }
        return {};
    }
};

template<typename T>
using AddConst = MathOpImpl<T, std::plus<T>>;
template<typename T>
using SubtractConst = MathOpImpl<T, std::minus<T>>;
template<typename T>
using MultiplyConst = MathOpImpl<T, std::multiplies<T>>;
template<typename T>
using DivideConst = MathOpImpl<T, std::divides<T>>;

GR_REGISTER_BLOCK("gr::blocks::math::Add", gr::blocks::math::Add, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])
GR_REGISTER_BLOCK("gr::blocks::math::Subtract", gr::blocks::math::Subtract, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])
GR_REGISTER_BLOCK("gr::blocks::math::Multiply", gr::blocks::math::Multiply, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])
GR_REGISTER_BLOCK("gr::blocks::math::Divide", gr::blocks::math::Divide, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])

template<typename T, typename op>
requires gr::arithmetic_or_complex_like<gr::meta::fundamental_base_value_type_t<T>>
struct MathOpMultiPortImpl : Block<MathOpMultiPortImpl<T, op>, detail::MultiPortOpDroppedKeys<T, op>> {
    using Description = Doc<R""(@brief Math block combining multiple inputs into a single output with a given operation

    Depending on the operator op this block computes:
    - Multiply: out = in_1 * in_2 * in_3 * ...
    - Divide: out = in_1 / in_2 / in_3 / ...
    - Add: out = in_1 + in_2 + in_3 + ...
    - Subtract: out = in_1 - in_2 - in_3 - ...

    For integral types, division by a zero divisor yields 0. A complex product is taken by components, without C's
    recovery of an infinite product from NaN parts. Divide computes a complex<float> quotient in float while the
    divisor's magnitude lies between about 3.3e-10 and 3.0e9 and the product of the two magnitudes between about 1.5e-19
    and 9.2e18. Each part of such a quotient lies within 4 float epsilons of the quotient's magnitude, and a zero
    dividend gives zero. Any other quotient, among them those of a zero, infinite or NaN operand, is std::divides', at
    the cost of the scalar division.
    )"">;

    // ports
    // The input vector starts at the default `n_inputs`. `applySettings` resizes it only when the value changes.
    std::vector<PortIn<T>> in = std::vector<PortIn<T>>(1UZ);
    PortOut<T>             out;

    // settings
    struct Settings {
        Annotated<gr::Size_t, Doc<"input count">, Limits<Min<1U>, Max<32U>>, PortCountFor<"in">> n_inputs = 1U;

        GR_MAKE_REFLECTABLE(Settings, n_inputs);
    } settings;

    GR_MAKE_REFLECTABLE(MathOpMultiPortImpl, in, out, settings);

    void applySettings(const Settings& s) { in.resize(s.n_inputs); }

    template<gr::InputSpanLike TInSpan>
    gr::work::Status processBulk(const std::span<TInSpan>& ins, gr::OutputSpanLike auto& sout) const {
        if (ins.size() == 1UZ) {
            std::copy(ins[0].begin(), ins[0].end(), sout.begin());
            return gr::work::Status::OK;
        }
        if constexpr (detail::kSpanQuotient<T, op>) {
            const std::span<T> quotients(std::ranges::data(sout), std::ranges::size(sout));
            const auto         stream = [&ins](std::size_t n) { return std::span<const T>(std::ranges::data(ins[n]), std::ranges::size(ins[n])); };
            detail::complexFloatQuotients(stream(0UZ), stream(1UZ), quotients);
            for (std::size_t n = 2; n < ins.size(); n++) {
                detail::complexFloatQuotients(quotients, stream(n), quotients);
            }
        } else {
            std::transform(ins[0].begin(), ins[0].end(), ins[1].begin(), sout.begin(), detail::SafeOp<T, op>{});
            for (std::size_t n = 2; n < ins.size(); n++) {
                std::transform(sout.begin(), sout.end(), ins[n].begin(), sout.begin(), detail::SafeOp<T, op>{});
            }
        }
        return gr::work::Status::OK;
    }
};

template<typename T>
using Add = MathOpMultiPortImpl<T, std::plus<T>>;
template<typename T>
using Subtract = MathOpMultiPortImpl<T, std::minus<T>>;
template<typename T>
using Multiply = MathOpMultiPortImpl<T, std::multiplies<T>>;
template<typename T>
using Divide = MathOpMultiPortImpl<T, std::divides<T>>;

} // namespace gr::blocks::math

#endif // GNURADIO_MATH_HPP
