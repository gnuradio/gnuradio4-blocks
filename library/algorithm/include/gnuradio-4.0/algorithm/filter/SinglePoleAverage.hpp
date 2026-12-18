#ifndef GNURADIO_ALGORITHM_FILTER_SINGLE_POLE_AVERAGE_HPP
#define GNURADIO_ALGORITHM_FILTER_SINGLE_POLE_AVERAGE_HPP

#include <array>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <limits>
#include <span>
#include <type_traits>
#include <utility>

#include <vir/simd.h>

#include <gnuradio-4.0/meta/utils.hpp>

namespace gr::filter {

namespace detail {

/// @brief Lane operations on interleaved complex floats, a native vector at a time: I on the even lanes, Q on the odd.
struct InterleavedLanes {
    using V                             = vir::stdx::native_simd<float>;
    static constexpr std::size_t kWidth = V::size();

    /// True where a vector holds whole samples and a held group's 32 floats are whole vectors. The lane forms run only
    /// there; elsewhere, as on a target whose native vector is one float, the sample-by-sample forms run.
    static constexpr bool kPaired = kWidth % 2UZ == 0UZ && 32UZ % kWidth == 0UZ;

    [[nodiscard]] static V pairs(float even, float odd) noexcept {
        return V([&](auto lane) { return static_cast<std::size_t>(lane) % 2UZ == 0UZ ? even : odd; });
    }
    [[nodiscard]] static V load(const float* p) noexcept { return V(p, vir::stdx::element_aligned); }
    static void            store(const V& v, float* p) noexcept { v.copy_to(p, vir::stdx::element_aligned); }

    /// Each even lane on itself and on the odd lane after it: the I of each sample on both its lanes.
    [[nodiscard]] static V evenOnBoth(const V& v) noexcept {
        return V([&](auto lane) { return v[static_cast<std::size_t>(lane) & ~std::size_t{1}]; });
    }

    /// The sums of the even lanes and of the odd lanes.
    [[nodiscard]] static std::array<float, 2UZ> pairSums(const V& v) noexcept {
        std::array<float, kWidth> lanes;
        v.copy_to(lanes.data(), vir::stdx::element_aligned);
        std::array<float, 2UZ> sums{};
        for (std::size_t lane = 0UZ; lane < kWidth; ++lane) {
            sums[lane % 2UZ] += lanes[lane];
        }
        return sums;
    }
};

} // namespace detail

/**
 * @brief The single-pole average `e = alpha * x + (1 - alpha) * e` of a real or complex stream, kept in `double`.
 *
 * `subtract()` writes each sample less the average updated with it: a high-pass with its zero at DC, which removes an
 * offset. `average()` writes the average itself. Both update the same estimate, which starts at zero. `alpha` lies in
 * (0, 1], and the time constant is `1/alpha - 1` samples. The estimate runs in `double`, since in `float` the factor
 * `1 - alpha` rounds to 1 once `1/alpha` reaches `2^25`, and the recursion then integrates its input.
 *
 * The kernel solves eight samples at a time. With `p = 1 - alpha`, the estimate after sample `k` of a group is
 * `p^(k+1) * (e + sum over j <= k of alpha * p^-(j+1) * x[j])`, an inclusive prefix sum. Only the estimate carried from
 * one group to the next is serial. The estimate carried between groups differs from the recursion's by about ten
 * `double` roundings of the signal. A `float` output differs from the recursion's by less than one float rounding of
 * the signal, and where the stream is split into calls can change which outputs differ. Where `(1 - alpha)^8` lies
 * below `2^-256` the kernel runs the recursion one sample at a time. So it does for a group of `double` or
 * `complex<double>` samples that holds a NaN or infinite sample, or in which the carried estimate plus a weighted sum
 * passes the largest `double` although the estimate fits.
 *
 * `subtractHeld()` takes `std::complex<float>` samples `kHeldGroup` at a time. Over a group it subtracts the estimate
 * held at the group's start, and moves the estimate to the group's end by the group's weighted sum,
 * `p^G * e + sum over j of alpha * p^(G-1-j) * x[j]` with `G = kHeldGroup`, formed in float and added in double. The
 * estimate moves once a group. The samples of a group share one estimate and run at the vector width. An output
 * differs from the recursion's by the estimate's movement over the group, at most `alpha * kHeldGroup` times the
 * largest distance of a sample of the group from the estimate at its start. The form is used where that factor is at
 * most `2^-17`, a time constant of at least `2^21 - 1` samples, where every weight of the group is a normal `float`,
 * `alpha` of about `2^-126` or more, and where the native `float` vector holds an even number of lanes, at most 32
 * (`holdsGroups()`); elsewhere `subtractHeld()` is `subtract()`. A group whose weighted sum is not finite runs one
 * sample at a time.
 *
 * `subtractExchanged()` is `subtract()` on the stream with the two components of every sample exchanged, reading the
 * samples in place of a separate pass. A sample with a NaN or infinite component leaves the estimate unchanged, and
 * its output uses the held estimate. A component of the estimate below the smallest normal `double` is set to zero. A
 * silent input then takes the estimate to an exact zero and keeps it out of the subnormal range, where every operation
 * is slow.
 */
template<typename T>
requires(std::floating_point<T> || gr::meta::complex_like<T>)
class SinglePoleAverage {
    using Real = decltype(std::real(std::declval<T>()));

    static constexpr std::size_t kWidth    = sizeof(T) / sizeof(Real); // components per sample
    static constexpr std::size_t kBlock    = 8UZ;                      // samples solved together
    static constexpr std::size_t kCount    = kBlock * kWidth;          // components solved together
    static constexpr bool        kHeldForm = std::same_as<T, std::complex<float>>;
    using Lanes                            = detail::InterleavedLanes;

public:
    using value_type    = T;
    using estimate_type = std::conditional_t<kWidth == 2UZ, std::complex<double>, double>;

    SinglePoleAverage() noexcept { configure(1.0); }

    /// Sets the weight of each new sample and keeps the estimate. Returns false and changes nothing for an `alpha`
    /// outside (0, 1].
    [[nodiscard]] bool setAlpha(double alpha) noexcept {
        if (!(alpha > 0.0 && alpha <= 1.0)) {
            return false;
        }
        configure(alpha);
        return true;
    }

    [[nodiscard]] double alpha() const noexcept { return _alpha; }

    [[nodiscard]] estimate_type estimate() const noexcept {
        if constexpr (kWidth == 2UZ) {
            return {_real, _imag};
        } else {
            return _real;
        }
    }

    /// Sets the estimate to zero.
    void reset() noexcept {
        _real = 0.0;
        _imag = 0.0;
    }

    /// Writes each sample of @p in less the estimate updated with it to @p out, which holds at least as many samples.
    /// @p out may be @p in itself.
    void subtract(std::span<const T> in, std::span<T> out) noexcept { run<true>(in, out); }

    /// Writes the estimate updated with each sample of @p in to @p out, which holds at least as many samples. @p out
    /// may be @p in itself.
    void average(std::span<const T> in, std::span<T> out) noexcept { run<false>(in, out); }

    /// As `subtract()` on the samples of @p in with their two components exchanged, in the one pass. Complex streams only.
    void subtractExchanged(std::span<const T> in, std::span<T> out) noexcept
    requires(kWidth == 2UZ)
    {
        run<true, true>(in, out);
    }

    /// The samples a held group spans.
    static constexpr std::size_t kHeldGroup = 16UZ;
    static_assert(2UZ * kHeldGroup == 32UZ, "InterleavedLanes::kPaired counts the floats of a held group");

    /// True where `subtractHeld()` holds the estimate over groups: `alpha * kHeldGroup` at most `2^-17`, every weight of a
    /// group a normal `float`, on a target whose native `float` vector holds an even number of lanes, at most 32.
    [[nodiscard]] bool holdsGroups() const noexcept { return _holds; }

    /// As `subtract()`, with the estimate held over each group of `kHeldGroup` samples and moved once a group, where
    /// `holdsGroups()`: a time constant of at least `2^21 - 1` samples and below about `2^126`. An output then differs
    /// from `subtract()`'s by at most `alpha * kHeldGroup`, `2^-17` or less, times the largest distance of a sample of
    /// its group from the estimate at the group's start. Elsewhere it is `subtract()`. `std::complex<float>` streams
    /// only.
    void subtractHeld(std::span<const T> in, std::span<T> out) noexcept
    requires(kHeldForm)
    {
        if (!_holds) {
            subtract(in, out);
            return;
        }
        const auto*       x     = static_cast<const float*>(static_cast<const void*>(in.data()));
        auto*             y     = static_cast<float*>(static_cast<void*>(out.data()));
        const std::size_t whole = in.size() / kHeldGroup * kHeldGroup;
        for (std::size_t start = 0UZ; start < whole; start += kHeldGroup) {
            const float*                 xg = x + 2UZ * start;
            float*                       yg = y + 2UZ * start;
            const std::array<float, 2UZ> e  = heldEstimate();
            std::array<float, 2UZ>       sum;
            if (!heldSum(xg, sum)) {
                for (std::size_t k = 0UZ; k < kHeldGroup; ++k) {
                    out[start + k] = step<true>(in[start + k]);
                }
                continue;
            }
            const Lanes::V held = Lanes::pairs(e[0], e[1]);
            for (std::size_t j = 0UZ; j < 2UZ * kHeldGroup; j += Lanes::kWidth) {
                Lanes::store(Lanes::load(xg + j) - held, yg + j);
            }
            advanceHeld(sum);
        }
        for (std::size_t i = whole; i < in.size(); ++i) {
            out[i] = step<true>(in[i]);
        }
    }

    /// The estimate as the held form subtracts it, I and Q in float.
    [[nodiscard]] std::array<float, 2UZ> heldEstimate() const noexcept
    requires(kHeldForm)
    {
        return {static_cast<float>(_real), static_cast<float>(_imag)};
    }

    /// The weighted sum of the `kHeldGroup` interleaved samples at @p x, I and Q, into @p sum. False, with no estimate
    /// changed, where the sum is not finite: that group runs one sample at a time.
    [[nodiscard]] bool heldSum(const float* x, std::array<float, 2UZ>& sum) const noexcept
    requires(kHeldForm)
    {
        Lanes::V acc(0.f);
        for (std::size_t j = 0UZ; j < 2UZ * kHeldGroup; j += Lanes::kWidth) {
            acc += Lanes::load(_heldWeight.data() + j) * Lanes::load(x + j);
        }
        sum = Lanes::pairSums(acc);
        return std::isfinite(sum[0]) && std::isfinite(sum[1]);
    }

    /// Moves the estimate over one held group whose weighted sum `heldSum()` gave.
    void advanceHeld(const std::array<float, 2UZ>& sum) noexcept
    requires(kHeldForm)
    {
        _real = flushed(_groupDecay * _real + static_cast<double>(sum[0]));
        _imag = flushed(_groupDecay * _imag + static_cast<double>(sum[1]));
    }

    /// One sample less the estimate updated with it, as `subtract()` gives it.
    [[nodiscard]] T subtractOne(T sample) noexcept { return step<true>(sample); }

    /// Exchanges the two components of the estimate, to follow a stream whose components are now exchanged. Complex
    /// streams only.
    void exchange() noexcept
    requires(kWidth == 2UZ)
    {
        std::swap(_real, _imag);
    }

private:
    double                              _alpha         = 1.0;
    double                              _oneMinusAlpha = 0.0;
    double                              _real          = 0.0;
    double                              _imag          = 0.0;
    bool                                _blocked       = false; ///< whole groups are solved together, off for alpha near 1
    std::array<double, kBlock>          _weight{};              ///< alpha * (1 - alpha)^-(k+1), read only while _blocked
    std::array<double, kBlock>          _decay{};               ///< (1 - alpha)^(k+1)
    bool                                _holds      = false;    ///< subtractHeld() holds the estimate over groups
    double                              _groupDecay = 0.0;      ///< (1 - alpha)^kHeldGroup, read only while _holds
    std::array<float, 2UZ * kHeldGroup> _heldWeight{};          ///< alpha * (1 - alpha)^(G-1-j) on both components of sample j

    void configure(double alpha) noexcept {
        _alpha         = alpha;
        _oneMinusAlpha = 1.0 - alpha;
        double power   = 1.0;
        for (std::size_t k = 0UZ; k < kBlock; ++k) {
            power *= _oneMinusAlpha;
            _decay[k] = power;
        }
        _holds = kHeldForm && Lanes::kPaired && alpha * static_cast<double>(kHeldGroup) <= 0x1p-17;
        if (_holds) {
            double decay = 1.0;
            for (std::size_t j = kHeldGroup; j-- > 0UZ;) {
                _heldWeight[2UZ * j] = _heldWeight[2UZ * j + 1UZ] = static_cast<float>(alpha * decay);
                decay *= _oneMinusAlpha;
            }
            _groupDecay = decay;
            // below the smallest normal float a weight loses its digits, and at alpha 1e-50 rounds to zero and stops the
            // estimate: such an alpha takes the recursion, whose weights are double
            _holds = _heldWeight[0] >= std::numeric_limits<float>::min();
        }
        _blocked = power >= 0x1p-256; // weights below 2^256 keep the sums of finite floats finite
        if (!_blocked) {
            return; // no group reads the weights; at alpha 1 every decay is zero
        }
        for (std::size_t k = 0UZ; k < kBlock; ++k) {
            _weight[k] = alpha / _decay[k];
        }
    }

    template<bool kResidual, bool kExchange = false>
    void run(std::span<const T> in, std::span<T> out) noexcept {
        const std::size_t blocked = _blocked ? in.size() / kBlock * kBlock : 0UZ;
        for (std::size_t start = 0UZ; start < blocked; start += kBlock) {
            solveBlock<kResidual, kExchange>(in.data() + start, out.data() + start);
        }
        for (std::size_t i = blocked; i < in.size(); ++i) {
            out[i] = step<kResidual, kExchange>(in[i]);
        }
    }

    template<bool kResidual, bool kExchange = false>
    [[nodiscard]] T step(T sample) noexcept {
        if constexpr (kWidth == 2UZ) {
            const double real     = static_cast<double>(kExchange ? sample.imag() : sample.real());
            const double imag     = static_cast<double>(kExchange ? sample.real() : sample.imag());
            const double nextReal = _alpha * real + _oneMinusAlpha * _real;
            const double nextImag = _alpha * imag + _oneMinusAlpha * _imag;
            if (std::isfinite(nextReal) && std::isfinite(nextImag)) {
                _real = flushed(nextReal);
                _imag = flushed(nextImag);
            }
            return kResidual ? T(static_cast<Real>(real - _real), static_cast<Real>(imag - _imag)) : T(static_cast<Real>(_real), static_cast<Real>(_imag));
        } else {
            const double real     = static_cast<double>(sample);
            const double nextReal = _alpha * real + _oneMinusAlpha * _real;
            if (std::isfinite(nextReal)) {
                _real = flushed(nextReal);
            }
            return static_cast<T>(kResidual ? real - _real : _real);
        }
    }

    /// Solves the recursion for `kBlock` samples from the estimate before them, by the prefix sum the class describes.
    template<bool kResidual, bool kExchange>
    void solveBlock(const T* input, T* output) noexcept {
        const auto*                x = static_cast<const Real*>(static_cast<const void*>(input));
        auto*                      y = static_cast<Real*>(static_cast<void*>(output));
        std::array<double, kCount> value; // the input in double
        std::array<double, kCount> sum;
        for (std::size_t j = 0UZ; j < kCount; ++j) {
            value[j] = static_cast<double>(x[kExchange ? j ^ 1UZ : j]);
            sum[j]   = _weight[j / kWidth] * value[j];
        }
        // One running pass per component. A form that copies the sums and adds a shifted copy runs several times slower
        // under g++, which keeps the copy in memory and reloads vector stores it has just made.
        for (std::size_t j = kWidth; j < kCount; ++j) {
            sum[j] += sum[j - kWidth];
        }
        if constexpr (std::same_as<Real, double>) {
            // Nothing is written until every value of the group is known to be finite: the carried estimate plus a sum can
            // pass the largest double where the scaled total would not, in any value of the group. That group runs one
            // sample at a time, as does one with a NaN or infinite sample.
            const std::array<double, 2UZ> start{_real, _imag};
            bool                          finite = true;
            for (std::size_t j = 0UZ; j < kCount; ++j) {
                sum[j] = _decay[j / kWidth] * (start[j % kWidth] + sum[j]);
                finite &= std::abs(sum[j]) <= std::numeric_limits<double>::max(); // false for a NaN
            }
            if (!finite) {
                for (std::size_t k = 0UZ; k < kBlock; ++k) {
                    output[k] = step<kResidual, kExchange>(input[k]);
                }
                return;
            }
            for (std::size_t j = 0UZ; j < kCount; ++j) {
                y[j] = static_cast<Real>(kResidual ? value[j] - sum[j] : sum[j]);
            }
        } else {
            // The sums of float samples stay below 2^384 and the estimate, a mean of float samples, below 2^128, so the
            // estimate plus a sum cannot overflow. The last sum of each component shows a NaN or infinite sample, which
            // holds the estimate.
            if (!std::isfinite(sum[kCount - kWidth]) || !std::isfinite(sum[kCount - 1UZ])) {
                for (std::size_t k = 0UZ; k < kBlock; ++k) {
                    output[k] = step<kResidual, kExchange>(input[k]);
                }
                return;
            }
            const std::array<double, 2UZ> start{_real, _imag};
            for (std::size_t j = 0UZ; j < kCount; ++j) {
                sum[j] = _decay[j / kWidth] * (start[j % kWidth] + sum[j]);
                y[j]   = static_cast<Real>(kResidual ? value[j] - sum[j] : sum[j]);
            }
        }
        _real = flushed(sum[kCount - kWidth]);
        if constexpr (kWidth == 2UZ) {
            _imag = flushed(sum[kCount - 1UZ]);
        }
    }

    [[nodiscard]] static constexpr double flushed(double value) noexcept { return std::abs(value) < std::numeric_limits<double>::min() ? 0.0 : value; }
};

} // namespace gr::filter

#endif // GNURADIO_ALGORITHM_FILTER_SINGLE_POLE_AVERAGE_HPP
