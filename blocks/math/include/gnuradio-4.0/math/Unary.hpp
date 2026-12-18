#ifndef GNURADIO_MATH_UNARY_HPP
#define GNURADIO_MATH_UNARY_HPP

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <tuple>
#include <type_traits>
#include <utility>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/algorithm/math/Atan2.hpp>
#include <gnuradio-4.0/meta/Attributes.hpp>
#include <gnuradio-4.0/meta/simd_math.hpp>
#include <gnuradio-4.0/meta/utils.hpp>

#include <vir/simd_bit.h>

namespace gr::blocks::math {

namespace unary {

/// converts `value` to `R`
template<typename R, typename U>
[[nodiscard]] GR_ALWAYS_INLINE constexpr R narrow(const U& value) noexcept {
    if constexpr (std::same_as<R, U>) {
        return value;
    } else {
        return static_cast<R>(value);
    }
}

/// the unsigned type that holds an integer `T` modulo 2^N, at least as wide as `unsigned int`; a narrower unsigned
/// type would promote to `int` and its products would overflow
template<std::integral T>
using wrap_t = decltype(std::make_unsigned_t<T>{} + 0U);

/// a simd vector of integers
template<typename V>
concept integral_simd = meta::any_simd<V> && std::integral<typename V::value_type>;

/// `-x`; an integer result is taken modulo 2^N
template<typename V>
[[nodiscard]] GR_ALWAYS_INLINE constexpr V negate(const V& x) noexcept {
    if constexpr (integral_simd<V>) {
        using U = vir::stdx::rebind_simd_t<wrap_t<typename V::value_type>, V>;
        return vir::stdx::static_simd_cast<V>(U(0) - vir::stdx::static_simd_cast<U>(x));
    } else if constexpr (std::is_integral_v<V>) {
        using U = wrap_t<V>;
        return static_cast<V>(U{0} - static_cast<U>(x));
    } else {
        return -x;
    }
}

/// `y * scale + offset`; an integer result is taken modulo 2^N
template<typename V, typename S>
[[nodiscard]] constexpr V affine(const V& y, const S& scale, const S& offset) noexcept {
    if constexpr (integral_simd<V>) {
        using E = wrap_t<typename V::value_type>;
        using U = vir::stdx::rebind_simd_t<E, V>;
        return vir::stdx::static_simd_cast<V>(vir::stdx::static_simd_cast<U>(y) * U(static_cast<E>(scale)) + U(static_cast<E>(offset)));
    } else if constexpr (std::is_integral_v<V>) {
        using U = wrap_t<V>;
        return static_cast<V>(static_cast<U>(y) * static_cast<U>(scale) + static_cast<U>(offset));
    } else {
        return narrow<V>(y * scale + offset);
    }
}

/*
 * The tag keys a `Unary` block drops. A block with a real output forwards every key. A block with a complex output
 * drops `phase_est`, as `Negate` and a complex `scale` rotate the carrier. An operation that changes the carrier
 * frequency f sets `kChangesFrequency`, and its complex blocks also drop `freq_est`: `Conjugate` and `Reciprocal`
 * give -f, `Square` gives 2f and `Power` gives nf.
 */
template<typename op>
inline constexpr bool kChangesFrequency = requires { requires op::kChangesFrequency; };

template<typename op, typename R>
using DroppedKeys = std::conditional_t<!meta::complex_like<R>, DroppedTagKeys<>, std::conditional_t<kChangesFrequency<op>, DroppedTagKeys<"freq_est", "phase_est">, DroppedTagKeys<"phase_est">>>;

/// the ports of a `Unary` block: `in` of the input type and `out` of the result type
template<typename Derived, typename T, typename R, typename TDropped = DroppedTagKeys<>>
struct Ports : Block<Derived, TDropped> {
    using Block<Derived, TDropped>::Block;

    PortIn<T>  in;
    PortOut<R> out;

    GR_MAKE_REFLECTABLE(Ports, in, out);
};

template<typename op, typename Derived, typename T, typename R>
struct ports_of {
    using type = Ports<Derived, T, R, DroppedKeys<op, R>>;
};

template<typename op, typename Derived, typename T, typename R>
requires requires { typename op::template ports<Derived, T, R>; }
struct ports_of<op, Derived, T, R> {
    using type = typename op::template ports<Derived, T, R>;
};

/// the settings of a `Unary` block: `scale` and `offset` of the result type
template<typename R>
struct AffineSettings {
    Annotated<R, Doc<"result scale">>  scale  = R(1);
    Annotated<R, Doc<"result offset">> offset = R{};

    GR_MAKE_REFLECTABLE(AffineSettings, scale, offset);
};

/// the settings of `Power`: its integer exponent `n`, `scale` and `offset`
template<typename R>
struct PowerSettings {
    Annotated<std::int32_t, Doc<"exponent">> n      = 2;
    Annotated<R, Doc<"result scale">>        scale  = R(1);
    Annotated<R, Doc<"result offset">>       offset = R{};

    GR_MAKE_REFLECTABLE(PowerSettings, n, scale, offset);
};

template<typename op, typename R>
struct settings_of {
    using type = AffineSettings<R>;
};

template<typename op, typename R>
requires requires { typename op::template settings<R>; }
struct settings_of<op, R> {
    using type = typename op::template settings<R>;
};

/*
 * An operation is a type with:
 * - `template<typename T> using result`, the output type for the input type `T`;
 * - `kSimd`, true when `apply` takes a `vir::stdx::simd` of an arithmetic input type;
 * - optionally `kSimdFloatOnly`, true when only the float block takes simd vectors: a block of any other type calls
 *   `apply` once per sample;
 * - optionally `kElementary`, true for one of core's elementary functions: with vir-simd's own simd types
 *   (`kLaneByLaneSimd`), only its float block takes simd vectors;
 * - `static apply(x, block)`, the function of one sample or of one simd vector. An `apply` that takes simd vectors is
 *   declared `GR_ALWAYS_INLINE`, as are `narrow` and `negate`: g++ calls a function of a wide vector out of line when
 *   more than one function calls it, and the vector loop of `processBulk` then passes every vector through memory.
 *   `affine` runs only at a scale or offset other than the identity and stays a call, which keeps Clang inlining the
 *   loop's body;
 * - `Description`, the documentation of the blocks it makes;
 * - optionally `kChangesFrequency`, true when the operation changes the frequency of a complex carrier;
 * - optionally `template<typename Derived, typename T, typename R> using ports`, the ports of its blocks, `Ports`
 *   when absent. A `ports` type passes `DroppedKeys<op, R>` to `Block`;
 * - optionally `template<typename R> using settings`, the settings of its blocks, `AffineSettings` when absent. A
 *   `settings` type holds `scale` and `offset`;
 * - optionally, with `kSpanLoop<op>` set (below), either `lanes(re, im)`, the function of the real and the imaginary
 *   parts of a complex sample on simd vectors of float lanes, or `tile(re, im, out)`, the same function on spans of the
 *   parts of at most 256 samples. The span loop calls `tile` when there is one and `lanes` otherwise;
 * - optionally `lanes(x, block)` for a complex result: from the parts of complex samples, the parts of the results and
 *   a mask of the lanes that hold them, with `kSpanLoop<op>` set.
 */

/// the float lanes of the span loop of an operation with `lanes`
using FloatVector = vir::stdx::native_simd<float>;

/// the double lanes of the span loop of an operation with a complex result, as many as `FloatVector` has
using DoubleVector = vir::stdx::rebind_simd_t<double, FloatVector>;

/// true for an operation whose `std::complex<float>` blocks run `op::tile` or `op::lanes` over the whole span; set for
/// the operation type alone, so an operation derived from it keeps the per-sample path until it sets `kSpanLoop` for itself
template<typename op>
inline constexpr bool kSpanLoop = false;

/// true when a block of an operation with `kSpanLoop` runs the span loop at its present settings: always, or as the
/// operation's `spanLoop(block)` says
template<typename op, typename B>
[[nodiscard]] constexpr bool spanLoopFor(const B& block) noexcept {
    if constexpr (requires { op::spanLoop(block); }) {
        return op::spanLoop(block);
    } else {
        return true;
    }
}

/// true for an operation whose double blocks call the C library per sample: their vector form is slower than it
template<typename op>
inline constexpr bool kDoubleScalar = requires { requires op::kSimdFloatOnly; };

/// true for an operation that is one of core's elementary functions (`gr::meta::exp` and the others)
template<typename op>
inline constexpr bool kElementaryFunction = requires { requires op::kElementary; };

/// true where `vir::stdx` is vir-simd's own implementation (`VIR_HAVE_VIR_SIMD`), as under Clang: vir/simd.h takes
/// libstdc++'s <experimental/simd> only under GCC. Those simd types compute an operation, and the simd library's math
/// functions, one lane at a time.
inline constexpr bool kLaneByLaneSimd =
#if defined(VIR_HAVE_VIR_SIMD)
    true;
#else
    false;
#endif

/// the lanes of the simd vectors the real blocks compute on: a copy of the width core's `Block::dispatchProcessing`
/// gives a const `processOne` that takes simd vectors (`kMaxProcessOneWidth` in Block.hpp), four native vectors, at
/// most 16 lanes under Clang with vir-simd's own types
template<typename T>
inline constexpr std::size_t kVectorWidth = std::min(
#if defined(__clang__) && defined(VIR_HAVE_VIR_SIMD)
    16UZ,
#else
    static_cast<std::size_t>(vir::stdx::simd_abi::max_fixed_size<double>),
#endif
    meta::simdize<std::tuple<T>>::size() * 4UZ);

/// `output[i] = f(x)` over vectors `x` of `kWidth` lanes loaded from the input, then the remaining samples in vectors of
/// half as many lanes and fewer, down to one
template<std::size_t kWidth, typename T, typename R, typename F>
void overLoadedVectors(std::span<const T> input, std::span<R> output, const F& f) noexcept {
    using V       = vir::stdx::simd<T, vir::stdx::simd_abi::deduce_t<T, kWidth>>;
    std::size_t i = 0UZ;
    for (; i + kWidth <= input.size(); i += kWidth) {
        f(V(input.data() + i, vir::stdx::element_aligned)).copy_to(output.data() + i, vir::stdx::element_aligned);
    }
    if constexpr (kWidth > 1UZ) {
        overLoadedVectors<kWidth / 2UZ>(input.subspan(i), output.subspan(i), f);
    }
}

/// `output[i] = f(x)` over vectors `x` of `kVectorWidth<T>` lanes, then the remaining samples in vectors of half as many
/// lanes and fewer, down to one. With libstdc++'s simd this is the scheduler's loop for a `processOne` that takes simd
/// vectors; with vir-simd's own types a vector loaded from the input directly is faster than that loop's tuple load.
/// `f` is taken by value: g++ keeps its captures in registers, where through a reference it reloads them for every
/// vector.
template<typename T, typename R, typename F>
void overVectors(std::span<const T> input, std::span<R> output, F f) noexcept {
    if constexpr (kLaneByLaneSimd) {
        overLoadedVectors<kVectorWidth<T>>(input, output, f);
    } else {
        constexpr auto    kWidth   = meta::cw<kVectorWidth<T>>;
        const auto        spans    = std::tuple{input};
        const std::size_t nSamples = input.size();
        std::size_t       i        = 0UZ;
        for (; i + kWidth <= nSamples; i += kWidth) {
            simdize_tuple_load_and_apply(kWidth, spans, i, f).copy_to(output.data() + i, vir::stdx::element_aligned);
        }
        simd_epilogue(kWidth, [&](auto width) {
            if (i + width <= nSamples) {
                simdize_tuple_load_and_apply(width, spans, i, f).copy_to(output.data() + i, vir::stdx::element_aligned);
                i += width;
            }
        });
    }
}

/// `output[i] = op::lanes(re, im)` of `input[i]`, the parts taken apart a tile at a time. The last vector of a span is
/// padded with zeros and only its filled lanes are stored, so each output is the same at any span length and offset.
/// An operation with `tile` takes the span in its place and must give each sample the same value at any length and
/// offset.
template<typename op>
void overParts(std::span<const std::complex<float>> input, std::span<float> output) noexcept {
    constexpr std::size_t kWidth = FloatVector::size();
    constexpr std::size_t kTile  = 256UZ;
    static_assert(kTile % kWidth == 0UZ);
    std::array<float, kTile> re;
    std::array<float, kTile> im;
    const std::size_t        nSamples = std::min(input.size(), output.size());
    for (std::size_t base = 0UZ; base < nSamples; base += kTile) {
        const std::size_t count  = std::min(kTile, nSamples - base);
        const std::size_t padded = (count + kWidth - 1UZ) / kWidth * kWidth;
        for (std::size_t i = 0UZ; i < count; ++i) {
            re[i] = input[base + i].real();
            im[i] = input[base + i].imag();
        }
        if constexpr (requires(std::span<const float> parts, std::span<float> result) { op::tile(parts, parts, result); }) {
            op::tile(std::span<const float>(re).first(count), std::span<const float>(im).first(count), output.subspan(base, count));
        } else {
            std::fill(re.begin() + static_cast<std::ptrdiff_t>(count), re.begin() + static_cast<std::ptrdiff_t>(padded), 0.f);
            std::fill(im.begin() + static_cast<std::ptrdiff_t>(count), im.begin() + static_cast<std::ptrdiff_t>(padded), 0.f);
            for (std::size_t i = 0UZ; i < padded; i += kWidth) {
                const FloatVector result = op::lanes(FloatVector(re.data() + i, vir::stdx::element_aligned), FloatVector(im.data() + i, vir::stdx::element_aligned));
                if (i + kWidth <= count) {
                    result.copy_to(output.data() + base + i, vir::stdx::element_aligned);
                } else {
                    std::array<float, kWidth> last;
                    result.copy_to(last.data(), vir::stdx::element_aligned);
                    std::copy_n(last.begin(), std::min(count - i, kWidth), output.begin() + static_cast<std::ptrdiff_t>(base + i));
                }
            }
        }
    }
}

/// complex samples in simd lanes: the real parts and the imaginary parts
template<typename V>
struct Parts {
    V re;
    V im;
};

/// the parts of complex float samples, as `overComplexParts` hands them to an operation
using ComplexVector = Parts<FloatVector>;

/// the parts widened to double
[[nodiscard]] inline Parts<DoubleVector> widen(const ComplexVector& x) noexcept { return {vir::stdx::static_simd_cast<DoubleVector>(x.re), vir::stdx::static_simd_cast<DoubleVector>(x.im)}; }

/// the parts rounded to float
[[nodiscard]] inline ComplexVector narrow(const Parts<DoubleVector>& x) noexcept { return {vir::stdx::static_simd_cast<FloatVector>(x.re), vir::stdx::static_simd_cast<FloatVector>(x.im)}; }

/// `a * b` by components
[[nodiscard]] inline Parts<DoubleVector> multiply(const Parts<DoubleVector>& a, const Parts<DoubleVector>& b) noexcept { return {a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re}; }

/// `1 / x` by components
[[nodiscard]] inline Parts<DoubleVector> reciprocal(const Parts<DoubleVector>& x) noexcept {
    const DoubleVector norm = x.re * x.re + x.im * x.im;
    return {(x.re + DoubleVector(0) * x.im) / norm, (DoubleVector(0) * x.re - x.im) / norm};
}

/// true for a part that is zero or within the range of normal floats
[[nodiscard]] inline auto normalPart(const DoubleVector& part) noexcept {
    const DoubleVector magnitude = vir::stdx::abs(part);
    return magnitude == DoubleVector(0) || (magnitude >= DoubleVector(std::numeric_limits<float>::min()) && magnitude <= DoubleVector(std::numeric_limits<float>::max()));
}

/// the result of an operation in double lanes rounded to float, and the lanes that hold it: those where each part of
/// the sample and of the result is zero or within the range of normal floats
[[nodiscard]] inline auto heldResult(const Parts<DoubleVector>& x, const Parts<DoubleVector>& y) noexcept { return std::pair{narrow(y), normalPart(x.re) && normalPart(x.im) && normalPart(y.re) && normalPart(y.im)}; }

/// `output[i]` from `op::lanes(x, block)` of `input[i]`, the parts taken apart a tile at a time: `lanes` returns the
/// result and a mask of the lanes it holds, and a sample whose lane it does not hold takes `op::apply` instead. The last
/// vector of a span is padded with ones.
template<typename op, typename B>
void overComplexParts(std::span<const std::complex<float>> input, std::span<std::complex<float>> output, const B& block) noexcept {
    constexpr std::size_t kWidth = FloatVector::size();
    constexpr std::size_t kTile  = 256UZ;
    static_assert(kTile % kWidth == 0UZ);
    std::array<float, kTile>       re;
    std::array<float, kTile>       im;
    std::array<std::size_t, kTile> fallback;
    const std::size_t              nSamples = std::min(input.size(), output.size());
    for (std::size_t base = 0UZ; base < nSamples; base += kTile) {
        const std::size_t count  = std::min(kTile, nSamples - base);
        const std::size_t padded = (count + kWidth - 1UZ) / kWidth * kWidth;
        for (std::size_t i = 0UZ; i < count; ++i) {
            re[i] = input[base + i].real();
            im[i] = input[base + i].imag();
        }
        std::fill(re.begin() + static_cast<std::ptrdiff_t>(count), re.begin() + static_cast<std::ptrdiff_t>(padded), 1.f);
        std::fill(im.begin() + static_cast<std::ptrdiff_t>(count), im.begin() + static_cast<std::ptrdiff_t>(padded), 0.f);
        std::size_t nFallback = 0UZ;
        for (std::size_t i = 0UZ; i < padded; i += kWidth) {
            const auto [y, keep] = op::lanes(ComplexVector{FloatVector(re.data() + i, vir::stdx::element_aligned), FloatVector(im.data() + i, vir::stdx::element_aligned)}, block);
            y.re.copy_to(re.data() + i, vir::stdx::element_aligned);
            y.im.copy_to(im.data() + i, vir::stdx::element_aligned);
            if (!vir::stdx::all_of(keep)) {
                for (std::size_t k = 0UZ; k < kWidth; ++k) {
                    if (!keep[k]) {
                        fallback[nFallback++] = i + k;
                    }
                }
            }
        }
        for (std::size_t i = 0UZ; i < count; ++i) {
            output[base + i] = std::complex<float>(re[i], im[i]);
        }
        for (std::size_t k = 0UZ; k < nFallback; ++k) {
            output[base + fallback[k]] = op::apply(input[base + fallback[k]], block);
        }
    }
}

struct Negate {
    using Description = Doc<"@brief Negates each sample.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static constexpr V apply(const V& x, const B& /*block*/) noexcept {
        return negate(x);
    }
};

/// the absolute value of a real sample; the magnitude of a complex one
struct Abs {
    using Description = Doc<R""(@brief Outputs the absolute value of each sample, and the magnitude of a complex sample.

For `std::complex<float>` the magnitude is within 2 ulp of the exact value where each part is at most 2^63 (about
9.2e18) and one is at least 2^-63 (about 1.1e-19), or both are zero; the block squares and sums those parts in float.
The block squares and sums the parts of any other sample in double and rounds the square root to float: a magnitude
from the smallest subnormal up to the largest float is within 1 ulp, and one that rounds past the largest float is
+inf. An infinite part gives +inf, also beside a NaN; a NaN part beside a finite one gives NaN. A sample whose
magnitude is at most the largest float raises no overflow, invalid or divide-by-zero exception.
)"">;
    template<typename T>
    using result                = meta::fundamental_base_value_type_t<T>;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static auto apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            if constexpr (std::is_unsigned_v<typename V::value_type>) {
                return x;
            } else if constexpr (integral_simd<V>) {
                V result                = x;
                where(x < V(0), result) = negate(x);
                return result;
            } else {
                return vir::stdx::abs(x);
            }
        } else if constexpr (std::is_unsigned_v<V>) {
            return x;
        } else if constexpr (std::is_integral_v<V>) {
            return x < V{0} ? negate(x) : x;
        } else {
            return narrow<meta::fundamental_base_value_type_t<V>>(std::abs(x));
        }
    }

    /// the bits of a float less its sign
    static constexpr std::uint32_t kMagnitudeBits = 0x7fff'ffffU;

    /// true for the magnitude bits `a` and `b` of two parts where each part is at most 2^63 and one is at least 2^-63,
    /// or both are zero; the float sum of their squares is then zero or a normal float. A NaN or an infinite part fails
    /// it.
    template<typename U>
    [[nodiscard]] static constexpr auto ordinaryParts(const U& a, const U& b) noexcept {
        const U largest(std::bit_cast<std::uint32_t>(0x1p63f));
        const U smallest(std::bit_cast<std::uint32_t>(0x1p-63f));
        return a <= largest && b <= largest && (a >= smallest || b >= smallest || (a | b) == U(0U));
    }

    // A vector of ordinary samples takes the float form. Any other vector computes both forms and each lane takes the
    // form of its own sample: the float form for an ordinary sample, with the parts of the other lanes set to zero, and
    // the double form for the rest. In double a float part squared neither overflows nor underflows and the sum of two
    // squares is rounded once. A sample's magnitude does not depend on its neighbors.
    [[nodiscard]] static FloatVector lanes(const FloatVector& re, const FloatVector& im) noexcept {
        using U             = vir::stdx::rebind_simd_t<std::uint32_t, FloatVector>;
        const U    reBits   = vir::simd_bit_cast<U>(re);
        const U    imBits   = vir::simd_bit_cast<U>(im);
        const auto ordinary = ordinaryParts(reBits & U(kMagnitudeBits), imBits & U(kMagnitudeBits));
        if (vir::stdx::all_of(ordinary)) {
            return vir::stdx::sqrt(re * re + im * im);
        }
        using D                     = vir::stdx::rebind_simd_t<double, FloatVector>;
        const D           x         = vir::stdx::static_simd_cast<D>(re);
        const D           y         = vir::stdx::static_simd_cast<D>(im);
        FloatVector       magnitude = vir::stdx::static_simd_cast<FloatVector>(vir::stdx::sqrt(x * x + y * y));
        const FloatVector infinity(std::numeric_limits<float>::infinity());
        where(vir::stdx::abs(re) == infinity || vir::stdx::abs(im) == infinity, magnitude) = infinity;

        U keep(0U);
        where(ordinary, keep)        = U(0xffff'ffffU);
        const FloatVector ordinaryRe = vir::simd_bit_cast<FloatVector>(reBits & keep);
        const FloatVector ordinaryIm = vir::simd_bit_cast<FloatVector>(imBits & keep);
        const U           fast       = vir::simd_bit_cast<U>(vir::stdx::sqrt(ordinaryRe * ordinaryRe + ordinaryIm * ordinaryIm));
        return vir::simd_bit_cast<FloatVector>((fast & keep) | (vir::simd_bit_cast<U>(magnitude) & ~keep));
    }
};

template<>
inline constexpr bool kSpanLoop<Abs> = true;

struct Conjugate {
    using Description = Doc<"@brief Outputs the complex conjugate of each sample.">;
    template<typename T>
    using result                            = T;
    static constexpr bool kSimd             = false;
    static constexpr bool kChangesFrequency = true;
    template<typename V, typename B>
    [[nodiscard]] static constexpr V apply(const V& x, const B& /*block*/) noexcept {
        return std::conj(x);
    }
};

struct Square {
    using Description = Doc<"@brief Outputs the square of each sample.">;
    template<typename T>
    using result                            = T;
    static constexpr bool kSimd             = true;
    static constexpr bool kChangesFrequency = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static constexpr V apply(const V& x, const B& /*block*/) noexcept {
        return x * x;
    }
};

struct Reciprocal {
    using Description = Doc<"@brief Outputs the reciprocal of each sample, and 0 for a zero sample.">;
    template<typename T>
    using result                            = T;
    static constexpr bool kSimd             = true;
    static constexpr bool kChangesFrequency = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static constexpr V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            V reciprocal                 = V(1) / x;
            where(x == V(0), reciprocal) = V(0);
            return reciprocal;
        } else {
            return x == V{} ? V{} : V(1) / x;
        }
    }
    // The parts are widened to double, where the squared magnitude of a float sample neither overflows nor underflows,
    // and the quotient is rounded to float once. A zero sample's lane takes 1 as its real part, divides 1 by 1 in place
    // of 0 by 0 and sets its result to zero; it raises no exception.
    template<typename B>
    [[nodiscard]] static auto lanes(const ComplexVector& x, const B& /*block*/) noexcept {
        const Parts<DoubleVector> d       = widen(x);
        const auto                zero    = d.re == DoubleVector(0) && d.im == DoubleVector(0);
        Parts<DoubleVector>       divisor = d;
        where(zero, divisor.re)           = DoubleVector(1);
        Parts<DoubleVector> y             = reciprocal(divisor);
        where(zero, y.re)                 = DoubleVector(0);
        where(zero, y.im)                 = DoubleVector(0);
        return heldResult(d, y);
    }
};

template<>
inline constexpr bool kSpanLoop<Reciprocal> = true;

struct Power {
    using Description = Doc<"@brief Raises each sample to the integer power n. A negative n gives infinity for a real zero sample and (inf, NaN) for a complex one.">;
    template<typename T>
    using result                            = T;
    static constexpr bool kSimd             = true;
    static constexpr bool kChangesFrequency = true;
    template<typename R>
    using settings = PowerSettings<R>;
    /// `x` to the power `|n|` by repeated squaring, `power` holding one and `multiply` the product
    template<typename V, typename F>
    [[nodiscard]] static constexpr V raise(const V& x, std::int32_t n, V power, const F& multiply) noexcept {
        std::uint32_t exponent = n < 0 ? 0U - static_cast<std::uint32_t>(n) : static_cast<std::uint32_t>(n);
        V             base     = x;
        while (exponent != 0U) {
            if ((exponent & 1U) != 0U) {
                power = multiply(power, base);
            }
            base = multiply(base, base);
            exponent >>= 1U;
        }
        return power;
    }
    template<typename V, typename B>
    [[nodiscard]] static constexpr V apply(const V& x, const B& block) noexcept {
        const V power = raise(x, block.settings.n.value, V(1), [](const V& a, const V& b) { return a * b; });
        return block.settings.n.value < 0 ? V(1) / power : power;
    }
    // A simd vector keeps its own loop: through `raise` g++ copies each wide vector through the stack.
    template<typename V, typename B>
    requires meta::any_simd<V>
    [[nodiscard]] GR_ALWAYS_INLINE static constexpr V apply(const V& x, const B& block) noexcept {
        const std::int32_t n        = block.settings.n.value;
        std::uint32_t      exponent = n < 0 ? 0U - static_cast<std::uint32_t>(n) : static_cast<std::uint32_t>(n);
        V                  base     = x;
        V                  power    = V(1);
        while (exponent != 0U) {
            if ((exponent & 1U) != 0U) {
                power = power * base;
            }
            base = base * base;
            exponent >>= 1U;
        }
        return n < 0 ? V(1) / power : power;
    }
    // At n = 0, 1 and 2 the per-sample loop measured faster than the span loop on x86-64.
    template<typename B>
    [[nodiscard]] static constexpr bool spanLoop(const B& block) noexcept {
        return block.settings.n.value < 0 || block.settings.n.value > 2;
    }
    // The parts are widened to double and the products and the reciprocal taken there, each part of the result
    // rounded to float once.
    template<typename B>
    [[nodiscard]] static auto lanes(const ComplexVector& x, const B& block) noexcept {
        const Parts<DoubleVector> d     = widen(x);
        const Parts<DoubleVector> power = raise(d, block.settings.n.value, Parts<DoubleVector>{DoubleVector(1), DoubleVector(0)}, multiply);
        return heldResult(d, block.settings.n.value < 0 ? reciprocal(power) : power);
    }
};

template<>
inline constexpr bool kSpanLoop<Power> = true;

struct DegToRad {
    using Description = Doc<"@brief Converts each sample from degrees to radians.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static constexpr V apply(const V& x, const B& /*block*/) noexcept {
        using F = meta::fundamental_base_value_type_t<V>;
        return (x / F(180)) * std::numbers::pi_v<F>;
    }
};

struct RadToDeg {
    using Description = Doc<"@brief Converts each sample from radians to degrees.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static constexpr V apply(const V& x, const B& /*block*/) noexcept {
        using F = meta::fundamental_base_value_type_t<V>;
        return (x / std::numbers::pi_v<F>)*F(180);
    }
};

struct Sign {
    using Description = Doc<"@brief Outputs -1, 0 or +1 by the sign of each sample. A NaN sample stays NaN.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static constexpr V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            V sign                = x;
            where(x > V(0), sign) = V(1);
            where(x < V(0), sign) = V(-1);
            return sign;
        } else {
            return x > V(0) ? V(1) : (x < V(0) ? V(-1) : x);
        }
    }
};

struct Sqrt {
    using Description = Doc<"@brief Outputs the square root of each sample, and NaN for a negative sample.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return vir::stdx::sqrt(x);
        } else {
            return std::sqrt(x);
        }
    }
};

struct Exp {
    using Description = Doc<"@brief Outputs e raised to each sample, within 2 ulp of the exact value.">;
    template<typename T>
    using result                      = T;
    static constexpr bool kSimd       = true;
    static constexpr bool kElementary = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::exp(x);
        } else {
            return std::exp(x);
        }
    }
};

struct Log {
    using Description = Doc<"@brief Outputs the natural logarithm of each sample.">;
    template<typename T>
    using result                         = T;
    static constexpr bool kSimd          = true;
    static constexpr bool kElementary    = true;
    static constexpr bool kSimdFloatOnly = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::log(x);
        } else {
            return std::log(x);
        }
    }
};

struct Log10 {
    using Description = Doc<"@brief Outputs the base-10 logarithm of each sample. With scale 10 the output is the power in dB.">;
    template<typename T>
    using result                         = T;
    static constexpr bool kSimd          = true;
    static constexpr bool kElementary    = true;
    static constexpr bool kSimdFloatOnly = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::log10(x);
        } else {
            return std::log10(x);
        }
    }
};

struct Log2 {
    using Description = Doc<"@brief Outputs the base-2 logarithm of each sample.">;
    template<typename T>
    using result                         = T;
    static constexpr bool kSimd          = true;
    static constexpr bool kElementary    = true;
    static constexpr bool kSimdFloatOnly = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::log2(x);
        } else {
            return std::log2(x);
        }
    }
};

struct Sin {
    using Description = Doc<"@brief Outputs the sine of each sample, in radians.">;
    template<typename T>
    using result                         = T;
    static constexpr bool kSimd          = true;
    static constexpr bool kElementary    = true;
    static constexpr bool kSimdFloatOnly = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::sin(x);
        } else {
            return std::sin(x);
        }
    }
};

struct Cos {
    using Description = Doc<"@brief Outputs the cosine of each sample, in radians.">;
    template<typename T>
    using result                         = T;
    static constexpr bool kSimd          = true;
    static constexpr bool kElementary    = true;
    static constexpr bool kSimdFloatOnly = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::cos(x);
        } else {
            return std::cos(x);
        }
    }
};

struct Tan {
    using Description = Doc<"@brief Outputs the tangent of each sample, in radians.">;
    template<typename T>
    using result                         = T;
    static constexpr bool kSimd          = true;
    static constexpr bool kElementary    = true;
    static constexpr bool kSimdFloatOnly = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::tan(x);
        } else {
            return std::tan(x);
        }
    }
};

struct Atan {
    using Description = Doc<"@brief Outputs the arc tangent of each sample, in radians.">;
    template<typename T>
    using result                         = T;
    static constexpr bool kSimd          = true;
    static constexpr bool kElementary    = true;
    static constexpr bool kSimdFloatOnly = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::atan(x);
        } else {
            return std::atan(x);
        }
    }
};

struct Sinh {
    using Description = Doc<"@brief Outputs the hyperbolic sine of each sample, within 2 ulp of the exact value.">;
    template<typename T>
    using result                      = T;
    static constexpr bool kSimd       = true;
    static constexpr bool kElementary = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::sinh(x);
        } else {
            return std::sinh(x);
        }
    }
};

struct Cosh {
    using Description = Doc<"@brief Outputs the hyperbolic cosine of each sample, within 2 ulp of the exact value.">;
    template<typename T>
    using result                      = T;
    static constexpr bool kSimd       = true;
    static constexpr bool kElementary = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::cosh(x);
        } else {
            return std::cosh(x);
        }
    }
};

struct Tanh {
    using Description = Doc<"@brief Outputs the hyperbolic tangent of each sample, within 2 ulp of the exact value.">;
    template<typename T>
    using result                      = T;
    static constexpr bool kSimd       = true;
    static constexpr bool kElementary = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return gr::meta::tanh(x);
        } else {
            return std::tanh(x);
        }
    }
};

struct Floor {
    using Description = Doc<"@brief Rounds each sample down to an integer value.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            // libstdc++'s simd can give +0 where the result is -0: floor, ceil and round for float on x86 without
            // SSE4.1, as in ceil(-0.25), and round with SSE4.1 or AVX. Each result has the sign of x, so copysign
            // restores it.
            return vir::stdx::copysign(vir::stdx::floor(x), x);
        } else {
            return std::floor(x);
        }
    }
};

struct Ceil {
    using Description = Doc<"@brief Rounds each sample up to an integer value.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return vir::stdx::copysign(vir::stdx::ceil(x), x);
        } else {
            return std::ceil(x);
        }
    }
};

struct Round {
    using Description = Doc<"@brief Rounds each sample to the nearest integer value, halves away from zero.">;
    template<typename T>
    using result                = T;
    static constexpr bool kSimd = true;
    template<typename V, typename B>
    [[nodiscard]] GR_ALWAYS_INLINE static V apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::any_simd<V>) {
            return vir::stdx::copysign(vir::stdx::round(x), x);
        } else {
            return std::round(x);
        }
    }
};

/// re*re + im*im of a complex sample; x*x of a real one
struct MagnitudeSquared {
    using Description = Doc<"@brief Outputs the squared magnitude of each complex sample.">;
    template<typename T>
    using result                = meta::fundamental_base_value_type_t<T>;
    static constexpr bool kSimd = false;
    template<typename V, typename B>
    [[nodiscard]] static constexpr meta::fundamental_base_value_type_t<V> apply(const V& x, const B& /*block*/) noexcept {
        if constexpr (meta::complex_like<V>) {
            return x.real() * x.real() + x.imag() * x.imag();
        } else {
            return x * x;
        }
    }
};

/// the argument of a complex sample in radians, in [-pi, pi]; 0 or pi for a real one
struct Angle {
    using Description = Doc<R""(@brief Outputs the angle of each complex sample, in radians.

For `std::complex<float>` the angle is `gr::math::scaledAtan2` of the parts: within 2 ulp of the exact value with g++
and within 4 ulp with clang. Zeros, infinities and NaN give the C library's results: a zero sample gives 0 with the
sign of its imaginary part, or +-pi when its real part is -0.
)"">;
    template<typename T>
    using result                = meta::fundamental_base_value_type_t<T>;
    static constexpr bool kSimd = false;
    template<typename V, typename B>
    [[nodiscard]] static meta::fundamental_base_value_type_t<V> apply(const V& x, const B& /*block*/) noexcept {
        return narrow<meta::fundamental_base_value_type_t<V>>(std::arg(x));
    }
    /// one call over the parts of up to 256 samples: simd lanes with g++, a loop that clang vectorizes
    static void tile(std::span<const float> re, std::span<const float> im, std::span<float> out) noexcept { gr::math::scaledAtan2<float>(im, re, out, 1.f); }
};

template<>
inline constexpr bool kSpanLoop<Angle> = true;

struct Real {
    using Description = Doc<"@brief Outputs the real part of each complex sample.">;
    template<typename T>
    using result                = meta::fundamental_base_value_type_t<T>;
    static constexpr bool kSimd = false;
    template<typename V, typename B>
    [[nodiscard]] static constexpr meta::fundamental_base_value_type_t<V> apply(const V& x, const B& /*block*/) noexcept {
        return narrow<meta::fundamental_base_value_type_t<V>>(std::real(x));
    }
};

struct Imag {
    using Description = Doc<"@brief Outputs the imaginary part of each complex sample.">;
    template<typename T>
    using result                = meta::fundamental_base_value_type_t<T>;
    static constexpr bool kSimd = false;
    template<typename V, typename B>
    [[nodiscard]] static constexpr meta::fundamental_base_value_type_t<V> apply(const V& x, const B& /*block*/) noexcept {
        return narrow<meta::fundamental_base_value_type_t<V>>(std::imag(x));
    }
};

} // namespace unary

/**
 * @brief One input, one output: `out = op(in) * scale + offset`, sample by sample.
 *
 * `in` has the type `T`. `out` has the result type of `op`, which is `T` or the real type of a complex `T`. The
 * block forwards every tag key, less the keys of `unary::DroppedKeys<op, R>`.
 *
 * `scale` and `offset` have the output type. At 1 and 0 the output is `op(in)` exactly. Integer results of `Negate`,
 * `Abs` and the scale and offset step wrap in the type: the lowest value of a signed type negates to itself. No
 * other operation is registered for an integer type.
 *
 * Every block runs through `processBulk`, so none can be a member of a `Merge`. A real block whose operation takes simd
 * vectors computes on them; `Reciprocal`, `Abs` and `Angle` of `std::complex<float>`, and `Power` of it at an n
 * outside 0 to 2, take the parts of a span apart and compute in simd lanes or a vectorized loop; the other blocks
 * compute one sample at a time.
 *
 * The float blocks of `Exp`, `Log`, `Log10`, `Log2`, `Sin`, `Cos`, `Tan`, `Atan`, `Sinh`, `Cosh` and `Tanh`, and the
 * double blocks of `Exp`, `Sinh`, `Cosh` and `Tanh`, take simd vectors and are within 2 ulp of the exact value. The
 * other double blocks call the C library, as do those four with vir-simd's own simd types (`unary::kLaneByLaneSimd`).
 *
 * `Reciprocal` of `std::complex<float>`, and `Power` of it at an n outside 0 to 2, compute a sample in double and round
 * it to float once, within one float step of the exact result, the step taken at the result's magnitude.
 */
template<typename op, typename T>
struct Unary : unary::ports_of<op, Unary<op, T>, T, typename op::template result<T>>::type {
    using R           = typename op::template result<T>;
    using Description = typename op::Description;

    using Settings = typename unary::settings_of<op, R>::type;

    Settings settings;

    GR_MAKE_REFLECTABLE(Unary, settings);

    static_assert(std::same_as<typename Unary::DroppedTagKeysControl, unary::DroppedKeys<op, R>>, "the ports of an operation pass unary::DroppedKeys<op, R> to Block");

    static constexpr bool kSimdPath = op::kSimd && std::is_arithmetic_v<T> && std::same_as<T, R> && (std::same_as<T, float> || (!unary::kDoubleScalar<op> && !(unary::kElementaryFunction<op> && unary::kLaneByLaneSimd)));
    static constexpr bool kSpanPath = unary::kSpanLoop<op> && std::same_as<T, std::complex<float>>;

    bool _affine = false; // scale or offset differs from the identity

    void applySettings(const Settings& s) { _affine = s.scale.value != R(1) || s.offset.value != R{}; }

    [[nodiscard]] work::Status processBulk(std::span<const T> input, std::span<R> output) const noexcept {
        const std::size_t nSamples = std::min(input.size(), output.size());
        const auto        in       = input.first(nSamples);
        const auto        out      = output.first(nSamples);
        if constexpr (kSpanPath) {
            if (unary::spanLoopFor<op>(*this)) {
                if constexpr (meta::complex_like<R>) {
                    unary::overComplexParts<op>(in, out, *this);
                } else {
                    unary::overParts<op>(in, out);
                }
                if (_affine) {
                    for (R& y : out) {
                        y = applyAffine(y);
                    }
                }
                return work::Status::OK;
            }
        } else if constexpr (kSimdPath) {
            unary::overVectors(in, out, [this](const auto& x) {
                const auto y = op::apply(x, *this);
                return _affine ? unary::affine(y, settings.scale.value, settings.offset.value) : y;
            });
            return work::Status::OK;
        }
        for (std::size_t i = 0UZ; i < nSamples; ++i) {
            out[i] = one(in[i]);
        }
        return work::Status::OK;
    }

private:
    /// `op(x) * scale + offset` of one sample; a complex product by components, without the library's NaN and infinity
    /// recovery
    [[nodiscard]] constexpr R one(const T& x) const noexcept {
        const R y = op::apply(x, *this);
        if (!_affine) {
            return y;
        }
        return applyAffine(y);
    }

    /// `y * scale + offset`
    [[nodiscard]] constexpr R applyAffine(const R& y) const noexcept {
        if constexpr (meta::complex_like<R>) {
            const R& s = settings.scale.value;
            return R(y.real() * s.real() - y.imag() * s.imag(), y.real() * s.imag() + y.imag() * s.real()) + settings.offset.value;
        } else {
            return unary::affine(y, settings.scale.value, settings.offset.value);
        }
    }
};

GR_REGISTER_BLOCK("gr::blocks::math::Negate", gr::blocks::math::Negate, [T], [ int16_t, int32_t, float, double, std::complex<float> ])
template<typename T>
using Negate = Unary<unary::Negate, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Abs", gr::blocks::math::Abs, [T], [ uint8_t, int16_t, int32_t, float, double, std::complex<float> ])
template<typename T>
using Abs = Unary<unary::Abs, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Conjugate", gr::blocks::math::Conjugate, [T], [std::complex<float>])
template<typename T>
using Conjugate = Unary<unary::Conjugate, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Square", gr::blocks::math::Square, [T], [ float, double, std::complex<float> ])
template<typename T>
using Square = Unary<unary::Square, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Sqrt", gr::blocks::math::Sqrt, [T], [ float, double ])
template<typename T>
using Sqrt = Unary<unary::Sqrt, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Reciprocal", gr::blocks::math::Reciprocal, [T], [ float, double, std::complex<float> ])
template<typename T>
using Reciprocal = Unary<unary::Reciprocal, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Exp", gr::blocks::math::Exp, [T], [ float, double ])
template<typename T>
using Exp = Unary<unary::Exp, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Log", gr::blocks::math::Log, [T], [ float, double ])
template<typename T>
using Log = Unary<unary::Log, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Log10", gr::blocks::math::Log10, [T], [ float, double ])
template<typename T>
using Log10 = Unary<unary::Log10, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Log2", gr::blocks::math::Log2, [T], [ float, double ])
template<typename T>
using Log2 = Unary<unary::Log2, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Sin", gr::blocks::math::Sin, [T], [ float, double ])
template<typename T>
using Sin = Unary<unary::Sin, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Cos", gr::blocks::math::Cos, [T], [ float, double ])
template<typename T>
using Cos = Unary<unary::Cos, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Tan", gr::blocks::math::Tan, [T], [ float, double ])
template<typename T>
using Tan = Unary<unary::Tan, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Atan", gr::blocks::math::Atan, [T], [ float, double ])
template<typename T>
using Atan = Unary<unary::Atan, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Sinh", gr::blocks::math::Sinh, [T], [ float, double ])
template<typename T>
using Sinh = Unary<unary::Sinh, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Cosh", gr::blocks::math::Cosh, [T], [ float, double ])
template<typename T>
using Cosh = Unary<unary::Cosh, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Tanh", gr::blocks::math::Tanh, [T], [ float, double ])
template<typename T>
using Tanh = Unary<unary::Tanh, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Power", gr::blocks::math::Power, [T], [ float, double, std::complex<float> ])
template<typename T>
using Power = Unary<unary::Power, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Floor", gr::blocks::math::Floor, [T], [ float, double ])
template<typename T>
using Floor = Unary<unary::Floor, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Ceil", gr::blocks::math::Ceil, [T], [ float, double ])
template<typename T>
using Ceil = Unary<unary::Ceil, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Round", gr::blocks::math::Round, [T], [ float, double ])
template<typename T>
using Round = Unary<unary::Round, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Sign", gr::blocks::math::Sign, [T], [ float, double ])
template<typename T>
using Sign = Unary<unary::Sign, T>;

GR_REGISTER_BLOCK("gr::blocks::math::DegToRad", gr::blocks::math::DegToRad, [T], [ float, double ])
template<typename T>
using DegToRad = Unary<unary::DegToRad, T>;

GR_REGISTER_BLOCK("gr::blocks::math::RadToDeg", gr::blocks::math::RadToDeg, [T], [ float, double ])
template<typename T>
using RadToDeg = Unary<unary::RadToDeg, T>;

GR_REGISTER_BLOCK("gr::blocks::math::MagnitudeSquared", gr::blocks::math::MagnitudeSquared, [T], [std::complex<float>])
template<typename T>
using MagnitudeSquared = Unary<unary::MagnitudeSquared, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Angle", gr::blocks::math::Angle, [T], [std::complex<float>])
template<typename T>
using Angle = Unary<unary::Angle, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Real", gr::blocks::math::Real, [T], [std::complex<float>])
template<typename T>
using Real = Unary<unary::Real, T>;

GR_REGISTER_BLOCK("gr::blocks::math::Imag", gr::blocks::math::Imag, [T], [std::complex<float>])
template<typename T>
using Imag = Unary<unary::Imag, T>;

} // namespace gr::blocks::math

#endif // GNURADIO_MATH_UNARY_HPP
