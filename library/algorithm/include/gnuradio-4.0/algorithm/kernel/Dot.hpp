#ifndef GNURADIO_ALGORITHM_KERNEL_DOT_HPP
#define GNURADIO_ALGORITHM_KERNEL_DOT_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

#include <gnuradio-4.0/meta/Attributes.hpp>

#include <vir/simd.h>

#if defined(__AVX__) || defined(__FMA__)
#include <immintrin.h>
#endif

// MSVC evaluates every operand of an #if, and __has_builtin is not an operator it knows (C4067), so the test is nested
// under the compiler check instead of joined to it with &&
#if defined(__clang__)
#if __has_builtin(__builtin_elementwise_fma)
#define GR_POLYPHASE_HAS_ELEMENTWISE_FMA 1
#endif
#endif

// MSVC does not recognise [[gnu::noinline]] (C5030) and spells it as a declspec; the same choice as core's
// GR_SUBNORMAL_NOINLINE
#if defined(_MSC_VER) && !defined(__clang__)
#define GR_POLYPHASE_NOINLINE __declspec(noinline)
#else
#define GR_POLYPHASE_NOINLINE [[gnu::noinline]]
#endif

/**
 * @brief The dot products of the filters, resamplers and correlators: a tap bank and two entries over it.
 *
 * A `TapBank` holds one or more arms of equal length, and a second copy of each arm rearranged so that one vector load
 * gives the taps the next group of samples meets. Two entries read it:
 *
 * - `dotStrided(bank, arm, x, stride, count, y)`: `count` outputs of one arm, output `j` against the run at
 *   `x + j * stride` samples. A filter, a decimator, a polyphase branch and a correlator take this entry.
 * - `dotArms<K>(bank, firstArm, x, y)`: one run against `K` adjacent arms, the blend of an arbitrary resampler or a
 *   fractional delay.
 *
 * `dotStrided` takes one of two forms. A pass computes up to eight outputs in one walk over the rearranged arm, each
 * output in its own vector, and reduces each output's lanes at the end. Outputs in lanes put consecutive outputs side by
 * side in a vector: a tap is broadcast and meets the next sample values, and every lane sums its own output over the
 * taps in index order, with no reduction. Outputs in lanes serve real taps on `float` and `std::complex<float>` samples
 * over runs one sample apart, as a filter or a decimator's phase reads them.
 *
 * The sample and tap types are `float`, `double` and their complex forms, in any pair.
 */
namespace gr::filter {

/// @brief The sample types a polyphase branch's dot product is written for.
template<typename T>
concept PolyphaseSample = std::is_same_v<T, float> || std::is_same_v<T, double> || std::is_same_v<T, std::complex<float>> || std::is_same_v<T, std::complex<double>>;

/**
 * @brief The tap types, which are the same set as the sample types.
 *
 * A real-valued tap set belongs in a real tap type. A complex container of real values costs four
 * real multiplies a tap for two multiplies of arithmetic, and the type is the only thing that tells
 * the kernel which of the two it has.
 */
template<typename T>
concept PolyphaseTap = PolyphaseSample<T>;

namespace detail {

template<typename T>
struct PolyphaseScalar {
    using type = T;
};

template<typename T>
struct PolyphaseScalar<std::complex<T>> {
    using type = T;
};

/**
 * @brief The lanes, the accumulator count and the output type of one `(sample, tap)` combination.
 *
 * `kAcc` counts the real multiplies a tap costs, `1 : 2 : 2 : 4` over the four combinations, with
 * real taps the cheapest. The unroll is `8 / kAcc`, so one step drives eight independent
 * accumulator chains in every combination. That count determines the throughput: a single running
 * sum measures the latency of a dependent add chain instead, the same cost per tap in all four
 * combinations and an order of magnitude above the unrolled real-tap form.
 */
template<typename TSample, typename TTap>
struct PolyphaseTraits {
    using SampleValue = typename PolyphaseScalar<TSample>::type;
    using TapValue    = typename PolyphaseScalar<TTap>::type;
    using Value       = std::common_type_t<SampleValue, TapValue>;

    static constexpr std::size_t kSampleLanes = sizeof(TSample) / sizeof(SampleValue);
    static constexpr std::size_t kTapLanes    = sizeof(TTap) / sizeof(TapValue);
    static constexpr std::size_t kAcc         = kSampleLanes * kTapLanes;
    static constexpr std::size_t kBlock       = 8UZ / kAcc;

    using Output = std::conditional_t<kAcc == 1UZ, Value, std::complex<Value>>;
};

/**
 * @brief One branch's dot product, in a reduction tree fixed by @p n alone.
 *
 * `kBlock` taps a step into `kBlock * kAcc` independent lanes, a scalar tail of fewer than `kBlock`,
 * and a lane reduction in index order. All three depend on the branch length alone,
 * so the same input gives the same bits under any chunking.
 *
 * Both sides are flat interleaved reals rather than `std::complex` objects because a shifted-span
 * loop over complex objects does not vectorize. The four products a complex tap needs are four
 * independent accumulations that combine once at the end rather than per tap.
 */
template<typename TSample, typename TTap>
[[nodiscard]] inline typename PolyphaseTraits<TSample, TTap>::Output polyphaseDot(const typename PolyphaseTraits<TSample, TTap>::TapValue* h, const typename PolyphaseTraits<TSample, TTap>::SampleValue* x, std::size_t n) noexcept {
    using Traits = PolyphaseTraits<TSample, TTap>;
    using Value  = typename Traits::Value;
    using Output = typename Traits::Output;

    constexpr std::size_t kSampleLanes = Traits::kSampleLanes;
    constexpr std::size_t kTapLanes    = Traits::kTapLanes;
    constexpr std::size_t kAcc         = Traits::kAcc;
    constexpr std::size_t kBlock       = Traits::kBlock;

    Value             acc[kBlock * kAcc]{};
    const std::size_t bulk = n - (n % kBlock);
    for (std::size_t r = 0UZ; r < bulk; r += kBlock) {
        for (std::size_t b = 0UZ; b < kBlock; ++b) {
            for (std::size_t t = 0UZ; t < kTapLanes; ++t) {
                const Value w = static_cast<Value>(h[kTapLanes * (r + b) + t]);
                for (std::size_t s = 0UZ; s < kSampleLanes; ++s) {
                    acc[b * kAcc + t * kSampleLanes + s] += w * static_cast<Value>(x[kSampleLanes * (r + b) + s]);
                }
            }
        }
    }

    Value tail[kAcc]{};
    for (std::size_t r = bulk; r < n; ++r) {
        for (std::size_t t = 0UZ; t < kTapLanes; ++t) {
            const Value w = static_cast<Value>(h[kTapLanes * r + t]);
            for (std::size_t s = 0UZ; s < kSampleLanes; ++s) {
                tail[t * kSampleLanes + s] += w * static_cast<Value>(x[kSampleLanes * r + s]);
            }
        }
    }

    Value sum[kAcc];
    for (std::size_t u = 0UZ; u < kAcc; ++u) {
        Value s = acc[u];
        for (std::size_t b = 1UZ; b < kBlock; ++b) {
            s += acc[b * kAcc + u];
        }
        sum[u] = s + tail[u];
    }

    if constexpr (kAcc == 1UZ) {
        return sum[0];
    } else if constexpr (kAcc == 2UZ) {
        return Output{sum[0], sum[1]};
    } else {
        return Output{sum[0] - sum[3], sum[1] + sum[2]};
    }
}

// Clang 17 to 20 warn that returning a vector wider than the target's registers changes the ABI. Every function
// below that returns one is forced inline and leaves no call.
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wpsabi"
#endif

/**
 * @brief The vector of a polyphase step and its operations, each in the form its compiler needs.
 *
 * Under Clang the vector is the compiler's own vector extension: Clang's vectorizer regroups vir's own `vir::stdx`, an
 * array of scalars, across a pass's outputs rather than along their lanes, which measured up to 2.3 times the time of
 * computing the outputs one at a time. Built by GCC with libstdc++ on x86, an eight-float vector that is one native
 * register takes the instruction directly: the library's `fma` is a per-element fallback there, and its lane generator
 * is assembled from scalar loads in some instantiations. Every other vector and target takes `vir::stdx`. All are
 * forced inline: left as a call, a vector of several registers goes through memory every step, at over twice the time.
 */
struct PolyphaseVector {
    /// @brief Whether the target evaluates a fused multiply-add of `float` in hardware.
    static constexpr bool kHardwareFmaFloat =
#if defined(FP_FAST_FMAF) || defined(__FMA__) || defined(__ARM_FEATURE_FMA)
        true;
#else
        false;
#endif

    /// @brief The same for `double`, which a core with a single-precision unit only leaves to a library call.
    static constexpr bool kHardwareFmaDouble =
#if defined(FP_FAST_FMA) || defined(__FMA__) || (defined(__ARM_FEATURE_FMA) && defined(__ARM_FP) && (__ARM_FP & 8))
        true;
#else
        false;
#endif

    template<typename T>
    static constexpr bool kHardwareFma = std::is_same_v<T, float> ? kHardwareFmaFloat : kHardwareFmaDouble;

    /// @brief `kLanes` values of @p Value as one vector.
#if defined(__clang__)
    template<typename Value, std::size_t kLanes>
    using Of = Value __attribute__((vector_size(kLanes * sizeof(Value))));
    template<typename V>
    using Element = std::remove_cvref_t<decltype(std::declval<V&>()[0])>;
#else
    template<typename Value, std::size_t kLanes>
    using Of = vir::stdx::simd<Value, vir::stdx::simd_abi::deduce_t<Value, kLanes>>;
    template<typename V>
    using Element = typename V::value_type;
#endif

    template<typename V>
    [[nodiscard]] GR_ALWAYS_INLINE static V zero() noexcept {
#if defined(__clang__)
        return V{};
#else
        return V(Element<V>{});
#endif
    }

    /// @brief The vector's lanes from @p p, each converted to the vector's value type.
    template<typename V, typename T>
    [[nodiscard]] GR_ALWAYS_INLINE static V load(const T* p) noexcept {
        V v;
#if defined(__clang__)
        if constexpr (std::is_same_v<T, Element<V>>) {
            __builtin_memcpy(&v, p, sizeof(V));
        } else {
            for (std::size_t i = 0UZ; i < sizeof(V) / sizeof(Element<V>); ++i) {
                v[i] = static_cast<Element<V>>(p[i]);
            }
        }
#else
        v.copy_from(p, vir::stdx::element_aligned);
#endif
        return v;
    }

    /**
     * @brief The vector's lanes from @p p, read as one unaligned vector of the compiler's own type.
     *
     * For runs that start one value apart step after step. GCC compiles `load` of them on the Cortex-A72 into pairs of
     * integer loads kept on the stack between steps; RealToComplex at 831 taps took 1.2 times as long with them.
     * MSVC has no such type and takes `load`.
     */
    template<typename V>
    [[nodiscard]] GR_ALWAYS_INLINE static V loadRun(const Element<V>* p) noexcept {
#if defined(_MSC_VER) && !defined(__clang__)
        return load<V>(p);
#else
        using U [[gnu::vector_size(sizeof(V)), gnu::aligned(alignof(Element<V>)), gnu::may_alias]] = Element<V>;
        static_assert(sizeof(U) == sizeof(V));
        const U u = *reinterpret_cast<const U*>(p);
        V       v;
        __builtin_memcpy(static_cast<void*>(&v), &u, sizeof(V));
        return v;
#endif
    }

    /// @brief The first @p m lanes from @p p and zeros after them; nothing past `p + m` is read.
    template<typename V>
    [[nodiscard]] GR_ALWAYS_INLINE static V loadFirst(const Element<V>* p, std::size_t m) noexcept {
#if defined(__clang__)
        V v{};
        for (std::size_t i = 0UZ; i < m; ++i) {
            v[i] = p[i];
        }
        return v;
#else
        return V([&](auto i) { return i < m ? p[i] : Element<V>{}; });
#endif
    }

    /// @brief @p w in every lane.
    template<typename V>
    [[nodiscard]] GR_ALWAYS_INLINE static V broadcast(Element<V> w) noexcept {
#if defined(__clang__)
        V v;
        for (std::size_t i = 0UZ; i < sizeof(V) / sizeof(Element<V>); ++i) {
            v[i] = w;
        }
        return v;
#else
        return V(w);
#endif
    }

    template<typename V>
    GR_ALWAYS_INLINE static void store(const V& v, Element<V>* p) noexcept {
#if defined(__clang__)
        __builtin_memcpy(p, &v, sizeof(V));
#else
        v.copy_to(p, vir::stdx::element_aligned);
#endif
    }

    /**
     * @brief `a * b + c`, never a library call.
     *
     * A scalar, a Clang vector, and an eight-float vector on x86 built by GCC with libstdc++ are fused where the target
     * has a fused multiply-add in hardware. Any other vector is a multiply and an add, which the compiler fuses where its
     * contraction setting allows.
     */
    template<typename V>
    [[nodiscard]] GR_ALWAYS_INLINE static V multiplyAdd(const V& a, const V& b, const V& c) noexcept {
        if constexpr (std::is_arithmetic_v<V>) {
            if constexpr (kHardwareFma<V>) {
                return std::fma(a, b, c);
            } else {
                return a * b + c;
            }
        } else {
#if defined(GR_POLYPHASE_HAS_ELEMENTWISE_FMA)
            if constexpr (kHardwareFma<Element<V>>) {
                return __builtin_elementwise_fma(a, b, c);
            }
#elif defined(__FMA__) && defined(__GLIBCXX__)
            if constexpr (requires {
                              static_cast<__m256>(a);
                              V(__m256{});
                          }) {
                return V(_mm256_fmadd_ps(static_cast<__m256>(a), static_cast<__m256>(b), static_cast<__m256>(c)));
            }
#endif
            return a * b + c;
        }
    }

    /// @brief The four values at @p p twice over, `p[0..3], p[0..3]`, as one eight-lane vector.
    template<typename V, typename T>
    [[nodiscard]] GR_ALWAYS_INLINE static V repeatedRun(const T* p) noexcept {
#if defined(__clang__)
        V v;
        for (std::size_t i = 0UZ; i < 8UZ; ++i) {
            v[i] = static_cast<Element<V>>(p[i % 4UZ]);
        }
        return v;
#else
#if defined(__AVX__) && defined(__GLIBCXX__)
        if constexpr (std::is_same_v<T, float> && std::is_same_v<typename V::value_type, float> && requires { V(__m256{}); }) {
            const __m128 run = _mm_loadu_ps(p);
            return V(_mm256_insertf128_ps(_mm256_castps128_ps256(run), run, 1));
        }
#endif
        return V([&](auto i) { return static_cast<typename V::value_type>(p[i % 4UZ]); });
#endif
    }
};

/**
 * @brief The lane map of a polyphase step: which tap and which sample each of its eight lanes multiplies.
 *
 * The lanes are `polyphaseDot`'s accumulators reordered so that a step's samples are one contiguous run. With real
 * taps the run is eight sample values, lane for lane. With complex taps it is four values, met once by the real parts
 * of the taps and once by the imaginary parts. Each lane sums the same products in the same order as its
 * `polyphaseDot` accumulator.
 */
template<typename TSample, typename TTap>
struct PolyphaseLanes {
    using Traits = PolyphaseTraits<TSample, TTap>;

    static constexpr std::size_t kSampleLanes = Traits::kSampleLanes;
    static constexpr std::size_t kTapLanes    = Traits::kTapLanes;
    static constexpr std::size_t kBlock       = Traits::kBlock;
    static constexpr std::size_t kLanes       = kBlock * Traits::kAcc;
    static constexpr std::size_t kRun         = kLanes / kTapLanes; /// sample values a step reads

    /// @brief The offset of lane @p i's tap value from the step's first tap value.
    [[nodiscard]] static constexpr std::size_t tap(std::size_t i) noexcept { return kTapLanes * ((i % kRun) / kSampleLanes) + i / kRun; }
    /// @brief The lane holding `polyphaseDot`'s accumulator `b * kAcc + u`.
    [[nodiscard]] static constexpr std::size_t lane(std::size_t b, std::size_t u) noexcept { return (u / kSampleLanes) * kRun + b * kSampleLanes + u % kSampleLanes; }
};

/**
 * @brief The most outputs of a branch one pass computes: eight where `native_simd<Value>` holds four lanes or more, else four.
 *
 * Eight outputs of `double` at `x86-64-v3` keep some accumulators in memory, but four leave real pairs on branches of
 * about 40 taps below `kPolyphasePassWork`, at up to 1.5 times the time.
 */
template<typename Value>
inline constexpr std::size_t kPolyphaseOutputs = vir::stdx::native_simd<Value>::size() >= 4UZ ? 8UZ : 4UZ;

/// @brief The size of a pass that repays its call against `polyphaseDot`, as outputs times steps times `kAcc`.
inline constexpr std::size_t kPolyphasePassWork = 32UZ;

/**
 * @brief @p kOutputs dot products of one branch, against the sample runs at @p x, in `polyphaseDot`'s tree.
 *
 * A step loads `kLanes` taps once from @p arranged, the branch's taps in lane order, and meets them with each output's
 * samples in one multiply-add. The tail of fewer than `kBlock` taps reads @p h, the branch as stored.
 *
 * Kept out of line, so that its register allocation does not depend on its caller; inlined, it measured the same.
 */
template<typename TSample, typename TTap, std::size_t kOutputs>
GR_POLYPHASE_NOINLINE void polyphaseDotLanes(const typename PolyphaseTraits<TSample, TTap>::TapValue* h, const typename PolyphaseTraits<TSample, TTap>::Value* arranged, const typename PolyphaseTraits<TSample, TTap>::SampleValue* const* x, std::size_t n, typename PolyphaseTraits<TSample, TTap>::Output* out) noexcept {
    using Traits = PolyphaseTraits<TSample, TTap>;
    using Lanes  = PolyphaseLanes<TSample, TTap>;
    using Value  = typename Traits::Value;
    using Output = typename Traits::Output;
    using V      = PolyphaseVector::Of<Value, Lanes::kLanes>;

    constexpr std::size_t kSampleLanes = Traits::kSampleLanes;
    constexpr std::size_t kTapLanes    = Traits::kTapLanes;
    constexpr std::size_t kAcc         = Traits::kAcc;
    constexpr std::size_t kBlock       = Traits::kBlock;

    // Each accumulator has a constant index, which lets the compiler keep it in a register where the target has enough.
    // The index lambdas are forced inline: Clang otherwise calls one every step, with the accumulators in memory.
    std::array<V, kOutputs> acc;
    const auto each = [&]<typename F> GR_LAMBDA_ALWAYS_INLINE(F&& f) { [&]<std::size_t... K> GR_LAMBDA_ALWAYS_INLINE(std::index_sequence<K...>) { (f(std::integral_constant<std::size_t, K>{}), ...); }(std::make_index_sequence<kOutputs>{}); };
    each([&] GR_LAMBDA_ALWAYS_INLINE(auto k) { acc[k] = PolyphaseVector::zero<V>(); });

    const std::size_t bulk = n - (n % kBlock);
    const Value*      next = arranged;
    for (std::size_t r = 0UZ; r < bulk; r += kBlock) {
        const V w = PolyphaseVector::load<V>(next);
        next += Lanes::kLanes;
        each([&] GR_LAMBDA_ALWAYS_INLINE(auto k) {
            const auto* run = x[k] + kSampleLanes * r;
            V           s;
            if constexpr (Lanes::kRun == Lanes::kLanes) {
                s = PolyphaseVector::load<V>(run);
            } else {
                static_assert(Lanes::kRun == 4UZ);
                s = PolyphaseVector::repeatedRun<V>(run);
            }
            acc[k] = PolyphaseVector::multiplyAdd(w, s, acc[k]);
        });
    }

    std::array<Value, kOutputs * Lanes::kLanes> lanes;
    each([&] GR_LAMBDA_ALWAYS_INLINE(auto k) { PolyphaseVector::store(acc[k], lanes.data() + k * Lanes::kLanes); });

    for (std::size_t k = 0UZ; k < kOutputs; ++k) {
        Value tail[kAcc]{};
        for (std::size_t r = bulk; r < n; ++r) {
            for (std::size_t t = 0UZ; t < kTapLanes; ++t) {
                const Value w = static_cast<Value>(h[kTapLanes * r + t]);
                for (std::size_t s = 0UZ; s < kSampleLanes; ++s) {
                    Value& a = tail[t * kSampleLanes + s];
                    a        = PolyphaseVector::multiplyAdd(w, static_cast<Value>(x[k][kSampleLanes * r + s]), a);
                }
            }
        }

        Value sum[kAcc];
        for (std::size_t u = 0UZ; u < kAcc; ++u) {
            Value s = lanes[k * Lanes::kLanes + Lanes::lane(0UZ, u)];
            for (std::size_t b = 1UZ; b < kBlock; ++b) {
                s += lanes[k * Lanes::kLanes + Lanes::lane(b, u)];
            }
            sum[u] = s + tail[u];
        }

        if constexpr (kAcc == 1UZ) {
            out[k] = sum[0];
        } else if constexpr (kAcc == 2UZ) {
            out[k] = Output{sum[0], sum[1]};
        } else {
            out[k] = Output{sum[0] - sum[3], sum[1] + sum[2]};
        }
    }
}

/**
 * @brief @p kArms dot products of one sample run at @p x against @p kArms branches, `arranged + a * stride`, in lane order.
 *
 * The sibling of `polyphaseDotLanes` for one output that blends several branches over the same window, as an arbitrary
 * resampler's interpolation does. A step loads its samples once and meets them with each branch's taps in one
 * multiply-add into that branch's one accumulator vector. The tail of fewer than `kBlock` taps reads @p h, the branches
 * as stored `hStride` apart, and the lanes reduce in index order. The tree depends on @p n.
 */
template<typename TSample, typename TTap, std::size_t kArms>
GR_POLYPHASE_NOINLINE void polyphaseDotArms(const typename PolyphaseTraits<TSample, TTap>::TapValue* h, std::size_t hStride, const typename PolyphaseTraits<TSample, TTap>::Value* arranged, std::size_t stride, const typename PolyphaseTraits<TSample, TTap>::SampleValue* x, std::size_t n, typename PolyphaseTraits<TSample, TTap>::Output* out) noexcept {
    using Traits = PolyphaseTraits<TSample, TTap>;
    using Lanes  = PolyphaseLanes<TSample, TTap>;
    using Value  = typename Traits::Value;
    using Output = typename Traits::Output;
    using V      = PolyphaseVector::Of<Value, Lanes::kLanes>;

    constexpr std::size_t kSampleLanes = Traits::kSampleLanes;
    constexpr std::size_t kTapLanes    = Traits::kTapLanes;
    constexpr std::size_t kAcc         = Traits::kAcc;
    constexpr std::size_t kBlock       = Traits::kBlock;

    std::array<V, kArms> acc;
    const auto each = [&]<typename F> GR_LAMBDA_ALWAYS_INLINE(F&& f) { [&]<std::size_t... K> GR_LAMBDA_ALWAYS_INLINE(std::index_sequence<K...>) { (f(std::integral_constant<std::size_t, K>{}), ...); }(std::make_index_sequence<kArms>{}); };
    each([&] GR_LAMBDA_ALWAYS_INLINE(auto k) { acc[k] = PolyphaseVector::zero<V>(); });

    const std::size_t steps = n / kBlock;
    for (std::size_t q = 0UZ; q < steps; ++q) {
        const auto* run = x + kSampleLanes * q * kBlock;
        V           s;
        if constexpr (Lanes::kRun == Lanes::kLanes) {
            s = PolyphaseVector::load<V>(run);
        } else {
            static_assert(Lanes::kRun == 4UZ);
            s = PolyphaseVector::repeatedRun<V>(run);
        }
        each([&] GR_LAMBDA_ALWAYS_INLINE(auto a) { acc[a] = PolyphaseVector::multiplyAdd(PolyphaseVector::load<V>(arranged + a * stride + q * Lanes::kLanes), s, acc[a]); });
    }

    std::array<Value, kArms * Lanes::kLanes> lanes;
    each([&] GR_LAMBDA_ALWAYS_INLINE(auto k) { PolyphaseVector::store(acc[k], lanes.data() + k * Lanes::kLanes); });

    const std::size_t bulk = steps * kBlock;
    for (std::size_t a = 0UZ; a < kArms; ++a) {
        Value tail[kAcc]{};
        for (std::size_t r = bulk; r < n; ++r) {
            for (std::size_t t = 0UZ; t < kTapLanes; ++t) {
                const Value w = static_cast<Value>(h[a * hStride * kTapLanes + kTapLanes * r + t]);
                for (std::size_t s = 0UZ; s < kSampleLanes; ++s) {
                    Value& v = tail[t * kSampleLanes + s];
                    v        = PolyphaseVector::multiplyAdd(w, static_cast<Value>(x[kSampleLanes * r + s]), v);
                }
            }
        }

        Value sum[kAcc];
        for (std::size_t u = 0UZ; u < kAcc; ++u) {
            Value s{};
            for (std::size_t b = 0UZ; b < kBlock; ++b) {
                s += lanes[a * Lanes::kLanes + Lanes::lane(b, u)];
            }
            sum[u] = s + tail[u];
        }

        if constexpr (kAcc == 1UZ) {
            out[a] = sum[0];
        } else if constexpr (kAcc == 2UZ) {
            out[a] = Output{sum[0], sum[1]};
        } else {
            out[a] = Output{sum[0] - sum[3], sum[1] + sum[2]};
        }
    }
}

/// @brief Whether `dotStrided` takes outputs in lanes over runs one sample apart: real taps on `float` and
/// `std::complex<float>` samples.
template<typename TSample, typename TTap>
inline constexpr bool kOutputLanes = std::is_same_v<TTap, float> && (std::is_same_v<TSample, float> || std::is_same_v<TSample, std::complex<float>>);

/**
 * @brief Outputs `j` to `count` in blocks of @p kChains vectors, each lane the running sum of one output. Returns
 * @p count, or @p j where fewer than one block's outputs exist.
 *
 * The last block ends at @p count and computes again the outputs it shares with the block before it.
 * A short remainder then costs one block: a block's time follows the latency of its chains, which hardly depends on
 * how many there are.
 */
template<typename TSample, typename TTap, std::size_t kChains>
GR_ALWAYS_INLINE std::size_t outputLanesBlocks(const typename PolyphaseTraits<TSample, TTap>::TapValue* h, const typename PolyphaseTraits<TSample, TTap>::SampleValue* x, std::size_t n, std::size_t j, std::size_t count, typename PolyphaseTraits<TSample, TTap>::Output* y) noexcept {
    using Traits = PolyphaseTraits<TSample, TTap>;
    using Value  = typename Traits::Value;

    constexpr std::size_t kSampleLanes = Traits::kSampleLanes;
    constexpr std::size_t kWidth       = std::max(vir::stdx::native_simd<Value>::size(), kSampleLanes);
    constexpr std::size_t kOutputs     = kChains * kWidth / kSampleLanes;
    using V                            = PolyphaseVector::Of<Value, kWidth>;

    const auto each = [&]<typename F> GR_LAMBDA_ALWAYS_INLINE(F&& f) { [&]<std::size_t... C> GR_LAMBDA_ALWAYS_INLINE(std::index_sequence<C...>) { (f(std::integral_constant<std::size_t, C>{}), ...); }(std::make_index_sequence<kChains>{}); };

    if (count < kOutputs) {
        return j;
    }
    for (; j < count; j += kOutputs) {
        j = std::min(j, count - kOutputs);
        std::array<V, kChains> acc;
        each([&] GR_LAMBDA_ALWAYS_INLINE(auto c) { acc[c] = PolyphaseVector::zero<V>(); });
        const auto* run = x + kSampleLanes * j;
        for (std::size_t t = 0UZ; t < n; ++t) {
            const V w = PolyphaseVector::broadcast<V>(static_cast<Value>(h[t]));
            each([&] GR_LAMBDA_ALWAYS_INLINE(auto c) { acc[c] = PolyphaseVector::multiplyAdd(w, PolyphaseVector::loadRun<V>(run + c * kWidth), acc[c]); });
            run += kSampleLanes;
        }
        Value* out = nullptr;
        if constexpr (kSampleLanes == 1UZ) {
            out = y + j;
        } else {
            out = reinterpret_cast<Value*>(y + j); // an output's two lanes are its parts, in the order std::complex keeps them
        }
        each([&] GR_LAMBDA_ALWAYS_INLINE(auto c) { PolyphaseVector::store(acc[c], out + c * kWidth); });
    }
    return count;
}

/**
 * @brief @p count dot products of the @p n real taps at @p h, output `j` against the run at `x + j` samples, with the
 * outputs side by side in the vector lanes.
 *
 * A step broadcasts one tap and meets it with eight vectors of consecutive sample values. A call of fewer outputs than
 * eight vectors hold takes one vector at a time, and fewer than one vector holds takes one vector of which only those
 * lanes are read. In all three, an output is summed over the taps in index order by the multiply-add of one vector type.
 */
template<typename TSample, typename TTap>
GR_POLYPHASE_NOINLINE void dotOutputLanes(const typename PolyphaseTraits<TSample, TTap>::TapValue* h, const typename PolyphaseTraits<TSample, TTap>::SampleValue* x, std::size_t n, std::size_t count, typename PolyphaseTraits<TSample, TTap>::Output* y) noexcept {
    using Traits = PolyphaseTraits<TSample, TTap>;
    using Value  = typename Traits::Value;

    constexpr std::size_t kSampleLanes = Traits::kSampleLanes;
    constexpr std::size_t kWidth       = std::max(vir::stdx::native_simd<Value>::size(), kSampleLanes);
    using V                            = PolyphaseVector::Of<Value, kWidth>;

    std::size_t j = outputLanesBlocks<TSample, TTap, 8UZ>(h, x, n, 0UZ, count, y);
    if (j < count) {
        j = outputLanesBlocks<TSample, TTap, 1UZ>(h, x, n, j, count, y);
    }
    if (j < count) { // fewer outputs than one vector holds: one vector, only their lanes read
        const std::size_t values = kSampleLanes * (count - j);
        const auto*       run    = x + kSampleLanes * j;
        V                 acc    = PolyphaseVector::zero<V>();
        for (std::size_t t = 0UZ; t < n; ++t) {
            acc = PolyphaseVector::multiplyAdd(PolyphaseVector::broadcast<V>(static_cast<Value>(h[t])), PolyphaseVector::loadFirst<V>(run, values), acc);
            run += kSampleLanes;
        }
        std::array<Value, kWidth> lanes;
        PolyphaseVector::store(acc, lanes.data());
        Value* out = nullptr;
        if constexpr (kSampleLanes == 1UZ) {
            out = y + j;
        } else {
            out = reinterpret_cast<Value*>(y + j);
        }
        std::copy_n(lanes.begin(), values, out);
    }
}

#if defined(__clang__)
#pragma clang diagnostic pop
#endif

} // namespace detail

/**
 * @brief Taps cut into arms of equal length.
 *
 * Tap `k` of an arm multiplies sample `k` of the run it is applied to, so a convolution passes its taps reversed. The
 * bank keeps the taps and a rearranged copy for the vector loads, built at construction.
 */
template<typename TSample, typename TTap>
requires PolyphaseSample<TSample> && PolyphaseTap<TTap>
class TapBank {
    using Traits = detail::PolyphaseTraits<TSample, TTap>;
    using Lanes  = detail::PolyphaseLanes<TSample, TTap>;

public:
    using TapValue = typename Traits::TapValue;
    using Value    = typename Traits::Value;

    TapBank() = default;

    /// @brief @p taps cut into arms of @p armLength taps, arm-major; a remainder short of a whole arm is dropped.
    TapBank(std::span<const TTap> taps, std::size_t armLength) : _armLength(armLength), _taps(taps.begin(), taps.end()) {
        const std::size_t arms  = armLength == 0UZ ? 0UZ : taps.size() / armLength;
        const std::size_t steps = armLength / Traits::kBlock;
        _armLanes               = steps * Lanes::kLanes;
        _arranged.assign(arms * _armLanes, Value{});
        const TapValue* const flat = reinterpret_cast<const TapValue*>(_taps.data());
        for (std::size_t a = 0UZ; a < arms; ++a) {
            for (std::size_t q = 0UZ; q < steps; ++q) {
                for (std::size_t i = 0UZ; i < Lanes::kLanes; ++i) {
                    _arranged[a * _armLanes + q * Lanes::kLanes + i] = static_cast<Value>(flat[Traits::kTapLanes * (a * armLength + q * Traits::kBlock) + Lanes::tap(i)]);
                }
            }
        }
    }

    /// @brief One arm of all of @p taps.
    explicit TapBank(std::span<const TTap> taps) : TapBank(taps, taps.size()) {}

    [[nodiscard]] std::size_t armLength() const noexcept { return _armLength; }
    /// @brief Arm @p arm as given, as interleaved values.
    [[nodiscard]] const TapValue* taps(std::size_t arm) const noexcept { return reinterpret_cast<const TapValue*>(_taps.data()) + Traits::kTapLanes * arm * _armLength; }

private:
    template<typename S, typename H>
    friend void dotStrided(const TapBank<S, H>& bank, std::size_t arm, const typename detail::PolyphaseTraits<S, H>::SampleValue* x, std::size_t stride, std::size_t count, typename detail::PolyphaseTraits<S, H>::Output* y) noexcept;
    template<std::size_t kArms, typename S, typename H>
    friend void dotArms(const TapBank<S, H>& bank, std::size_t firstArm, const typename detail::PolyphaseTraits<S, H>::SampleValue* x, typename detail::PolyphaseTraits<S, H>::Output* y) noexcept;

    /// @brief The values between two arms of the rearranged copy.
    [[nodiscard]] std::size_t armLanes() const noexcept { return _armLanes; }
    /// @brief Arm @p arm's whole steps in lane order.
    [[nodiscard]] const Value* arranged(std::size_t arm) const noexcept { return _arranged.data() + arm * _armLanes; }

    std::size_t        _armLength = 0UZ;
    std::size_t        _armLanes  = 0UZ;
    std::vector<TTap>  _taps;
    std::vector<Value> _arranged;
};

/**
 * @brief @p count outputs of arm @p arm, output `j` the dot product against the run at `x + j * stride` samples.
 *
 * Runs one sample apart of a `kOutputLanes` pair take the outputs in the vector lanes. Every other call takes passes of
 * `kPolyphaseOutputs` outputs, then passes of one output.
 */
template<typename TSample, typename TTap>
void dotStrided(const TapBank<TSample, TTap>& bank, std::size_t arm, const typename detail::PolyphaseTraits<TSample, TTap>::SampleValue* x, std::size_t stride, std::size_t count, typename detail::PolyphaseTraits<TSample, TTap>::Output* y) noexcept {
    if constexpr (detail::kOutputLanes<TSample, TTap>) {
        if (stride == 1UZ) {
            detail::dotOutputLanes<TSample, TTap>(bank.taps(arm), x, bank.armLength(), count, y);
            return;
        }
    }
    using Traits                = detail::PolyphaseTraits<TSample, TTap>;
    constexpr std::size_t kPass = detail::kPolyphaseOutputs<typename Traits::Value>;
    const std::size_t     step  = Traits::kSampleLanes * stride;

    std::array<const typename Traits::SampleValue*, kPass> runs{};
    std::size_t                                            j = 0UZ;
    for (; j + kPass <= count; j += kPass) {
        for (std::size_t k = 0UZ; k < kPass; ++k) {
            runs[k] = x + step * (j + k);
        }
        detail::polyphaseDotLanes<TSample, TTap, kPass>(bank.taps(arm), bank.arranged(arm), runs.data(), bank.armLength(), y + j);
    }
    for (; j < count; ++j) {
        runs[0] = x + step * j;
        detail::polyphaseDotLanes<TSample, TTap, 1UZ>(bank.taps(arm), bank.arranged(arm), runs.data(), bank.armLength(), y + j);
    }
}

/// @brief The dot products of the run at @p x against the @p kArms arms from @p firstArm, one pass over the run.
template<std::size_t kArms, typename TSample, typename TTap>
void dotArms(const TapBank<TSample, TTap>& bank, std::size_t firstArm, const typename detail::PolyphaseTraits<TSample, TTap>::SampleValue* x, typename detail::PolyphaseTraits<TSample, TTap>::Output* y) noexcept {
    detail::polyphaseDotArms<TSample, TTap, kArms>(bank.taps(firstArm), bank.armLength(), bank.arranged(firstArm), bank.armLanes(), x, bank.armLength(), y);
}

} // namespace gr::filter

#undef GR_POLYPHASE_NOINLINE
#undef GR_POLYPHASE_HAS_ELEMENTWISE_FMA

#endif // GNURADIO_ALGORITHM_KERNEL_DOT_HPP
