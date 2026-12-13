#ifndef GNURADIO_ALGORITHM_CHANNEL_IQ_IMBALANCE_CORRECTOR_HPP
#define GNURADIO_ALGORITHM_CHANNEL_IQ_IMBALANCE_CORRECTOR_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <tuple>
#include <utility>

#include <gnuradio-4.0/algorithm/filter/SinglePoleAverage.hpp>
#include <gnuradio-4.0/meta/Attributes.hpp>

namespace gr::channel {

/**
 * @brief Estimates the gain and phase imbalance between the I and Q arms of a complex stream from the stream itself,
 * and corrects it.
 *
 * The model is a receiver whose Q arm gives `Q = g * (Q0 * cos(phi) - I0 * sin(phi))` for an I arm `I = I0`, where `I0`
 * and `Q0` have equal power and no correlation. With `P_I = E[I^2]`, `P_Q = E[Q^2]` and `C = E[I*Q]`, the correction
 * writes `I' = I` and `Q' = k * (Q - c * I)`, with `c = C/P_I` and `k = sqrt(P_I/(P_Q - C^2/P_I))`: two components of
 * equal power and no correlation. Only an imbalance that does not depend on frequency is corrected.
 *
 * The averages come from the first difference of the stream, `x[n] - x[n-1]`. The difference carries the same
 * imbalance and no DC. It weighs content at frequency `f` by `4 * sin^2(pi * f / fs)`: a signal close to zero
 * frequency, such as a carrier or an AM station tuned to the center, barely enters the estimate. Over each run of
 * `kRun` samples the kernel sums the squares and the product of the difference. At the run's end the averages move
 * toward the run's means by `1 - exp(-kRun / tau)`, with `tau` the time constant in samples, and the coefficients
 * follow. Each run is corrected with the coefficients of the runs before it. Until the first run ends, the output
 * equals the input. The averages start at zero. The coefficients are ratios, and the first run already sets them.
 * Each `process()` call returns the number of runs it completed.
 *
 * For `float` the correction reads the interleaved samples a native vector at a time, I on the even lanes and Q on the
 * odd, where that vector holds an even number of lanes, at most 32; elsewhere it runs sample by sample. `processHeld()`
 * subtracts a `SinglePoleAverage`'s held estimate and corrects in one pass over each group of samples.
 *
 * The correction reaches at most 3 dB of gain and 10 degrees of phase, and a larger estimate is corrected to that
 * limit. `gainDb()` and `phaseDeg()` return the estimate itself. A run with a NaN or infinite sample leaves the
 * averages and the coefficients unchanged. A run of silence, or one with an arm silent, leaves the averages and the
 * coefficients unchanged.
 *
 * The estimate assumes circular content, as noise and most band content are. A strong real-valued signal at the
 * center whose difference spreads across the band, such as a fast BPSK or one with unfiltered symbol steps, biases
 * it. The correction then adds an image of its own. The limit bounds that image: on a receiver with no imbalance of
 * its own it stays at or below -14.3 dBc.
 */
template<std::floating_point R = float>
class IqImbalanceCorrector {
public:
    using Sample = std::complex<R>;

    static constexpr std::size_t kRun = 1024UZ; ///< samples per update of the estimate

    IqImbalanceCorrector() noexcept { std::ignore = setTimeConstant(1.0e5); }

    /// Sets the time constant of the averages in samples and keeps the estimate. Returns false and changes nothing for
    /// a value that gives a run no weight: zero, negative, infinite or NaN.
    [[nodiscard]] bool setTimeConstant(double samples) noexcept {
        const double step = -std::expm1(-static_cast<double>(kRun) / samples);
        if (!(samples > 0.0) || !(step > 0.0)) {
            return false;
        }
        _timeConstant = samples;
        _step         = step;
        return true;
    }

    [[nodiscard]] double timeConstant() const noexcept { return _timeConstant; }

    /// Writes @p in, corrected, to @p out, which holds at least as many samples and does not overlap @p in, and adds
    /// the stream to the estimate.
    std::size_t process(std::span<const Sample> in, std::span<Sample> out) noexcept {
        return run<false>(in, out, [](std::span<const Sample>, std::span<Sample>) {});
    }

    /// Corrects the samples @p prepare writes and adds @p in to the estimate. For each segment of the call,
    /// `prepare(inSegment, outSegment)` writes the samples to correct into `outSegment`, and the correction then
    /// rewrites them in place while they are in cache: a step such as DC removal runs between the estimate's input and
    /// the correction. @p out holds at least as many samples as @p in and does not overlap it.
    template<typename Prepare>
    std::size_t process(std::span<const Sample> in, std::span<Sample> out, Prepare&& prepare) {
        return run<true>(in, out, std::forward<Prepare>(prepare));
    }

    /// Removes DC with @p dc and corrects the samples in one pass: as `process()` with `dc.subtractHeld()` as the step
    /// before the correction. @p out holds at least as many samples as @p in and does not overlap it. `float` only.
    std::size_t processHeld(std::span<const Sample> in, std::span<Sample> out, gr::filter::SinglePoleAverage<Sample>& dc) noexcept
    requires(std::same_as<R, float>)
    {
        if (!dc.holdsGroups()) {
            return process(in, out, [&dc](std::span<const Sample> raw, std::span<Sample> base) { dc.subtract(raw, base); });
        }
        std::size_t updates = 0UZ;
        for (std::size_t start = 0UZ; start < in.size();) {
            const std::size_t count = std::min(kRun - _at, in.size() - start);
            correctHeld(in.subspan(start, count), out.subspan(start, count), dc);
            start += count;
            _at += count;
            if (_at == kRun) {
                update();
                ++updates;
            }
        }
        return updates;
    }

    /// As `process()` on the stream with the two components of every sample exchanged, in the one pass: the output and
    /// the estimate are of the exchanged samples.
    std::size_t processExchanged(std::span<const Sample> in, std::span<Sample> out) noexcept {
        return run<false, true>(in, out, [](std::span<const Sample>, std::span<Sample>) {});
    }

    /// As `process()` with a `prepare` on the stream with the two components of every sample exchanged. `prepare`
    /// receives the samples as they lie and writes the exchanged samples to correct.
    template<typename Prepare>
    std::size_t processExchanged(std::span<const Sample> in, std::span<Sample> out, Prepare&& prepare) {
        return run<true, true>(in, out, std::forward<Prepare>(prepare));
    }

    /// Follows a stream whose I and Q are now exchanged: swaps the two arms in the averages, the run's sums and the
    /// last sample, and derives the coefficients again. The gain of Q against I becomes its reciprocal, and `C`, so the
    /// quadrature error, stays.
    void exchange() noexcept {
        std::swap(_sum[0], _sum[1]);
        std::swap(_moment[0], _moment[1]);
        std::swap(_last[0], _last[1]);
        derive();
    }

    /// Marks a gap in the stream: the next sample is not differenced against the last one seen.
    void markDiscontinuity() noexcept { _primed = false; }

    /// Sets the averages to zero, the correction to none and the run to its start.
    void reset() noexcept {
        _at     = 0UZ;
        _sum    = {};
        _moment = {};
        _scale  = R(1);
        _shear  = R(0);
        _primed = false;
    }

    /// The gain of Q against I, `10 * log10(P_Q / P_I)`, zero before the first estimate.
    [[nodiscard]] double gainDb() const noexcept {
        const auto [powerI, powerQ, product] = _moment;
        return powerI > 0.0 && powerQ > 0.0 ? 10.0 * std::log10(powerQ / powerI) : 0.0;
    }

    /// The quadrature error `phi` in degrees, `asin(-C / (sqrt(P_I) * sqrt(P_Q)))`, zero before the first estimate.
    [[nodiscard]] double phaseDeg() const noexcept {
        const auto [powerI, powerQ, product] = _moment;
        if (!(powerI > 0.0 && powerQ > 0.0)) {
            return 0.0;
        }
        return std::asin(std::clamp(-product / (std::sqrt(powerI) * std::sqrt(powerQ)), -1.0, 1.0)) * 180.0 / std::numbers::pi;
    }

    /// The coefficients the next sample is corrected with: `Q' = scale * Q + shear * I`, where `scale` is `k` and
    /// `shear` is `-k * c`.
    [[nodiscard]] R scale() const noexcept { return _scale; }
    [[nodiscard]] R shear() const noexcept { return _shear; }

private:
    static constexpr std::size_t kLanes = 8UZ;
    using Lanes                         = gr::filter::detail::InterleavedLanes;

    /// The run's sums in vector lanes and the correction's lane constants. `squares` adds each lane's squared
    /// difference, I on the even lanes and Q on the odd; `products` adds each lane's difference times the next lane's,
    /// I*Q of one sample on the even lanes, while the odd lanes, which pair a Q with the next sample's I, are left out.
    struct LaneSums {
        Lanes::V                     squares  = Lanes::V(0.f);
        Lanes::V                     products = Lanes::V(0.f);
        std::array<float, 3UZ>       single{};
        Lanes::V                     keep;  ///< 1 on I, scale on Q
        Lanes::V                     cross; ///< 0 on I, shear on Q
        typename Lanes::V::mask_type quadrature;
        float                        scale;
        float                        shear;

        LaneSums(float s, float h) : keep(Lanes::pairs(1.f, s)), cross(Lanes::pairs(0.f, h)), quadrature(Lanes::pairs(0.f, 1.f) > Lanes::V(0.f)), scale(s), shear(h) {}

        /// One sample: the difference of x against prev, the correction of base into y.
        GR_ALWAYS_INLINE void one(const float* x, const float* prev, const float* base, float* y) noexcept {
            const float diffI = x[0] - prev[0];
            const float diffQ = x[1] - prev[1];
            single[0] += diffI * diffI;
            single[1] += diffQ * diffQ;
            single[2] += diffI * diffQ;
            const float baseI = base[0];
            const float baseQ = base[1];
            y[0]              = baseI;
            y[1]              = scale * baseQ + shear * baseI;
        }

        /// A vector of floats: the difference `diff` of the samples against the ones before them, `next` the
        /// difference one lane over (only its even lanes, the Q of each sample, are read), the correction of `base`
        /// into y. `before` is the vector one float before `base`; only its odd lanes, the I of each sample, are read.
        GR_ALWAYS_INLINE void lanes(const Lanes::V& diff, const Lanes::V& next, const Lanes::V& base, const Lanes::V& before, float* y) noexcept {
            squares += diff * diff;
            products += diff * next;
            Lanes::V corrected                      = base;
            vir::stdx::where(quadrature, corrected) = keep * base + cross * before;
            Lanes::store(corrected, y);
        }

        /// `lanes()` on the samples at x against prev, two floats back. Reads one float past the vector at both.
        GR_ALWAYS_INLINE void lanes(const float* x, const float* prev, const Lanes::V& base, const Lanes::V& before, float* y) noexcept { lanes(Lanes::load(x) - Lanes::load(prev), Lanes::load(x + 1UZ) - Lanes::load(prev + 1UZ), base, before, y); }

        void addTo(std::array<double, 3UZ>& sum) const noexcept {
            const std::array<float, 2UZ> square  = Lanes::pairSums(squares);
            const std::array<float, 2UZ> product = Lanes::pairSums(products);
            sum[0] += static_cast<double>(square[0] + single[0]);
            sum[1] += static_cast<double>(square[1] + single[1]);
            sum[2] += static_cast<double>(product[0] + single[2]);
        }
    };

    /// `correct()` for `float` samples in vector lanes. With `kExchange` the lanes are loaded exchanged: an even lane
    /// from one float over and an odd lane from one float back, two loads and a blend.
    template<bool kInPlace, bool kExchange>
    void correctLanes(const float* x, float* y, std::size_t count) noexcept {
        constexpr std::size_t kI     = kExchange ? 1UZ : 0UZ; // offset of the I component in a sample of x
        constexpr std::size_t kQ     = 1UZ - kI;
        const auto            sample = [x](std::size_t at) { return std::array<float, 2UZ>{x[at + kI], x[at + kQ]}; };
        LaneSums              sums(_scale, _shear);
        const std::size_t     size = count * 2UZ;
        {
            const std::array<float, 2UZ> head = sample(0UZ);
            const float                  first[2]{_primed ? _last[0] : head[0], _primed ? _last[1] : head[1]}; // the first sample after a gap adds nothing
            sums.one(head.data(), first, kInPlace ? y : head.data(), y);
        }
        std::size_t at = 2UZ;
        for (; at + Lanes::kWidth < size; at += Lanes::kWidth) {
            if constexpr (kExchange) {
                const Lanes::V here                     = Lanes::load(x + at);
                const Lanes::V past                     = Lanes::load(x + at - 2UZ);
                Lanes::V       now                      = Lanes::load(x + at + 1UZ);
                Lanes::V       then                     = Lanes::load(x + at - 1UZ);
                vir::stdx::where(sums.quadrature, now)  = then;
                vir::stdx::where(sums.quadrature, then) = at >= 3UZ ? Lanes::load(x + at - 3UZ) : backOne(x);
                if constexpr (kInPlace) {
                    const Lanes::V base = Lanes::load(y + at);
                    sums.lanes(now - then, here - past, base, Lanes::evenOnBoth(base), y + at);
                } else {
                    sums.lanes(now - then, here - past, now, here, y + at);
                }
            } else if constexpr (kInPlace) {
                // the I of each sample is copied onto its Q lane in registers: a load one float back from y would span
                // the vector just stored there, and wait for that store
                const Lanes::V base = Lanes::load(y + at);
                sums.lanes(x + at, x + at - 2UZ, base, Lanes::evenOnBoth(base), y + at);
            } else {
                sums.lanes(x + at, x + at - 2UZ, Lanes::load(x + at), Lanes::load(x + at - 1UZ), y + at);
            }
        }
        for (; at < size; at += 2UZ) {
            const std::array<float, 2UZ> value = sample(at);
            const std::array<float, 2UZ> prev  = sample(at - 2UZ);
            sums.one(value.data(), prev.data(), kInPlace ? y + at : value.data(), y + at);
        }
        sums.addTo(_sum);
        _last   = sample(size - 2UZ);
        _primed = true;
    }

    /// The vector one float before x, its first lane zero, for the first vector of a call.
    [[nodiscard]] static Lanes::V backOne(const float* x) noexcept {
        std::array<float, Lanes::kWidth> lanes{};
        std::copy_n(x, Lanes::kWidth - 1UZ, lanes.begin() + 1);
        return Lanes::load(lanes.data());
    }

    /// One segment of `processHeld()`: per held group, the DC average's weighted sum, then the samples less the held
    /// estimate straight into the correction; samples outside whole groups one at a time.
    void correctHeld(std::span<const Sample> in, std::span<Sample> out, gr::filter::SinglePoleAverage<Sample>& dc) noexcept {
        constexpr std::size_t kGroup = gr::filter::SinglePoleAverage<Sample>::kHeldGroup;
        const auto*           x      = static_cast<const float*>(static_cast<const void*>(in.data()));
        auto*                 y      = static_cast<float*>(static_cast<void*>(out.data()));
        const std::size_t     count  = in.size();
        LaneSums              sums(_scale, _shear);
        const auto            single = [&](std::size_t k, const float* prev) {
            const Sample base = dc.subtractOne(in[k]);
            const float  pair[2]{base.real(), base.imag()};
            sums.one(x + 2UZ * k, prev, pair, y + 2UZ * k);
        };
        const float first[2] = {_primed ? _last[0] : x[0], _primed ? _last[1] : x[1]};
        single(0UZ, first);
        std::size_t at = 1UZ; // samples; a group reads one float past its end
        for (; at + kGroup < count; at += kGroup) {
            const float*           xg = x + 2UZ * at;
            float*                 yg = y + 2UZ * at;
            std::array<float, 2UZ> groupSum;
            if (!dc.heldSum(xg, groupSum)) {
                for (std::size_t k = at; k < at + kGroup; ++k) {
                    single(k, x + 2UZ * k - 2UZ);
                }
                continue;
            }
            const std::array<float, 2UZ> e       = dc.heldEstimate();
            const Lanes::V               held    = Lanes::pairs(e[0], e[1]);
            const Lanes::V               heldOff = Lanes::pairs(e[1], e[0]); // the estimate one lane over
            for (std::size_t j = 0UZ; j < 2UZ * kGroup; j += Lanes::kWidth) {
                sums.lanes(xg + j, xg + j - 2UZ, Lanes::load(xg + j) - held, Lanes::load(xg + j - 1UZ) - heldOff, yg + j);
            }
            dc.advanceHeld(groupSum);
        }
        for (; at < count; ++at) {
            single(at, x + 2UZ * at - 2UZ);
        }
        sums.addTo(_sum);
        _last   = {x[2UZ * count - 2UZ], x[2UZ * count - 1UZ]};
        _primed = true;
    }

    static constexpr double kGainLimit = 1.9952623149688795;  // 10^(3/10): the power ratio of 3 dB
    static constexpr double kSineLimit = 0.17364817766693033; // sin(10 degrees)

    double                  _timeConstant = 0.0;
    double                  _step         = 0.0; ///< 1 - exp(-kRun / tau), the weight of a run
    std::size_t             _at           = 0UZ; ///< samples into the current run
    std::array<double, 3UZ> _sum{};              ///< the current run's sums of dI^2, dQ^2 and dI*dQ
    std::array<double, 3UZ> _moment{};           ///< the averages P_I, P_Q and C
    R                       _scale = R(1);
    R                       _shear = R(0);
    std::array<R, 2UZ>      _last{};         ///< the last sample seen
    bool                    _primed = false; ///< `_last` holds a sample to difference against

    template<bool kPrepared, bool kExchange = false, typename Prepare>
    std::size_t run(std::span<const Sample> in, std::span<Sample> out, [[maybe_unused]] Prepare&& prepare) {
        std::size_t updates = 0UZ;
        for (std::size_t start = 0UZ; start < in.size();) {
            const std::size_t count = std::min(kRun - _at, in.size() - start);
            if constexpr (kPrepared) {
                prepare(in.subspan(start, count), out.subspan(start, count));
            }
            correct<kPrepared, kExchange>(static_cast<const R*>(static_cast<const void*>(in.data() + start)), static_cast<R*>(static_cast<void*>(out.data() + start)), count);
            start += count;
            _at += count;
            if (_at == kRun) {
                update();
                ++updates;
            }
        }
        return updates;
    }

    /// Writes `count` interleaved samples corrected with the held coefficients to `y`: the samples `x` with `kInPlace`
    /// false, and the samples `y` holds on entry with it true. With `kExchange`, `x` is read with the two components of
    /// every sample exchanged. Adds the squares and the product of the first
    /// differences of `x` to the run's sums, in eight lanes each, added in double.
    template<bool kInPlace, bool kExchange>
    void correct(const R* x, R* y, std::size_t count) noexcept {
        const std::size_t size = count * 2UZ;
        if (size == 0UZ) {
            return;
        }
        if constexpr (std::same_as<R, float> && Lanes::kPaired) {
            correctLanes<kInPlace, kExchange>(x, y, count);
            return;
        }
        const R               scale = _scale;
        const R               shear = _shear;
        std::array<R, kLanes> squareI{};
        std::array<R, kLanes> squareQ{};
        std::array<R, kLanes> cross{};
        constexpr std::size_t kI  = kExchange ? 1UZ : 0UZ; // offset of the I component in a sample of x
        constexpr std::size_t kQ  = kExchange ? 0UZ : 1UZ;
        const auto            one = [&](std::size_t at, R lastI, R lastQ) {
            const R valueI = x[at + kI];
            const R valueQ = x[at + kQ];
            const R diffI  = valueI - lastI;
            const R diffQ  = valueQ - lastQ;
            squareI[0] += diffI * diffI;
            squareQ[0] += diffQ * diffQ;
            cross[0] += diffI * diffQ;
            const R baseI = kInPlace ? y[at] : valueI;
            const R baseQ = kInPlace ? y[at + 1UZ] : valueQ;
            y[at]         = baseI;
            y[at + 1UZ]   = scale * baseQ + shear * baseI;
        };
        one(0UZ, _primed ? _last[0] : x[kI], _primed ? _last[1] : x[kQ]); // the first sample after a gap adds nothing
        std::size_t at = 2UZ;
        for (; at + 2UZ * kLanes <= size; at += 2UZ * kLanes) {
            std::array<R, kLanes> valueI;
            std::array<R, kLanes> valueQ;
            std::array<R, kLanes> lastI;
            std::array<R, kLanes> lastQ;
            std::array<R, kLanes> baseI;
            std::array<R, kLanes> baseQ;
            for (std::size_t k = 0UZ; k < kLanes; ++k) {
                valueI[k] = x[at + 2UZ * k + kI];
                valueQ[k] = x[at + 2UZ * k + kQ];
                lastI[k]  = x[at + 2UZ * k - 2UZ + kI];
                lastQ[k]  = x[at + 2UZ * k - 2UZ + kQ];
                baseI[k]  = kInPlace ? y[at + 2UZ * k] : valueI[k];
                baseQ[k]  = kInPlace ? y[at + 2UZ * k + 1UZ] : valueQ[k];
            }
            for (std::size_t k = 0UZ; k < kLanes; ++k) {
                const R diffI = valueI[k] - lastI[k];
                const R diffQ = valueQ[k] - lastQ[k];
                squareI[k] += diffI * diffI;
                squareQ[k] += diffQ * diffQ;
                cross[k] += diffI * diffQ;
                y[at + 2UZ * k]       = baseI[k];
                y[at + 2UZ * k + 1UZ] = scale * baseQ[k] + shear * baseI[k];
            }
        }
        for (; at < size; at += 2UZ) {
            one(at, x[at - 2UZ + kI], x[at - 2UZ + kQ]);
        }
        for (std::size_t k = 0UZ; k < kLanes; ++k) {
            _sum[0] += static_cast<double>(squareI[k]);
            _sum[1] += static_cast<double>(squareQ[k]);
            _sum[2] += static_cast<double>(cross[k]);
        }
        _last   = {x[size - 2UZ + kI], x[size - 2UZ + kQ]};
        _primed = true;
    }

    /// Moves the averages one run toward the run's means and derives the coefficients, the gain ratio held within
    /// `kGainLimit` and the phase's sine within `kSineLimit`.
    void update() noexcept {
        const std::array<double, 3UZ> sum = _sum;
        _sum                              = {};
        _at                               = 0UZ;
        if (!std::isfinite(sum[0] + sum[1] + sum[2])) {
            return;
        }
        // a silent arm carries no imbalance, and decaying the averages through a long silence would take them into
        // the subnormal range, where their ratios lose all precision
        if (!(sum[0] > 0.0) || !(sum[1] > 0.0)) {
            return;
        }
        for (std::size_t m = 0UZ; m < sum.size(); ++m) {
            _moment[m] = flushed(_moment[m] + _step * (sum[m] / static_cast<double>(kRun) - _moment[m]));
        }
        derive();
    }

    /// Derives the coefficients from the averages, the gain ratio held within `kGainLimit` and the phase's sine within
    /// `kSineLimit`. Leaves them as they are while an average is not above zero.
    void derive() noexcept {
        const auto [powerI, powerQ, product] = _moment;
        if (!(powerI > 0.0) || !(powerQ > 0.0)) {
            return;
        }
        const double ratio = std::clamp(powerQ / powerI, 1.0 / kGainLimit, kGainLimit);
        const double sine  = std::clamp(product / (std::sqrt(powerI) * std::sqrt(powerQ)), -kSineLimit, kSineLimit);
        const double scale = 1.0 / std::sqrt(ratio * (1.0 - sine * sine));
        _scale             = static_cast<R>(scale);
        _shear             = static_cast<R>(-scale * sine * std::sqrt(ratio));
    }

    [[nodiscard]] static constexpr double flushed(double value) noexcept { return std::abs(value) < std::numeric_limits<double>::min() ? 0.0 : value; }
};

} // namespace gr::channel

#endif // GNURADIO_ALGORITHM_CHANNEL_IQ_IMBALANCE_CORRECTOR_HPP
