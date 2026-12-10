#ifndef GNURADIO_ALGORITHM_POLYPHASE_CHANNELIZER_HPP
#define GNURADIO_ALGORITHM_POLYPHASE_CHANNELIZER_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <format>
#include <numbers>
#include <source_location>
#include <span>
#include <vector>

#include <initializer_list>
#include <numeric>
#include <ranges>
#include <string>
#include <utility>

#include <gnuradio-4.0/Message.hpp>
#include <gnuradio-4.0/algorithm/filter/FilterDesign.hpp>
#include <gnuradio-4.0/algorithm/fourier/fft.hpp>

namespace gr::filter {

namespace detail {

/// The prototype zero-padded to a whole number of branches. Both banks index the padded length.
[[nodiscard]] inline std::vector<float> padToBranches(std::span<const float> prototype, std::size_t channels) {
    const std::size_t  length = ((prototype.size() + channels - 1UZ) / channels) * channels;
    std::vector<float> padded(std::max(length, channels), 0.f);
    std::ranges::copy(prototype, padded.begin());
    return padded;
}

} // namespace detail

/// @brief The family a channelizer prototype is designed in: a root-Nyquist pulse, a Kaiser lowpass, or a boxcar.
enum class ChannelizerPrototype : std::uint8_t { root_nyquist, lowpass, boxcar };

/// @brief A designed channelizer prototype and what it was measured to deliver, at unit DC gain.
struct ChannelizerDesign {
    std::vector<float> taps;                 ///< as designed or as supplied; the bank pads them to a whole number of branches
    int                designLength = 0;     ///< the length of `taps`
    std::size_t        span         = 0UZ;   ///< channel spacings the prototype covers
    double             stopbandDb   = 0.0;   ///< worst level from the stop edge to Nyquist, relative to unit DC gain
    double             rippleDb     = 0.0;   ///< peak to trough from DC to the pass edge
    bool               ok           = false; ///< false only for a lowpass design that misses its target
};

namespace detail {

/// @brief `fir::design::detail::scanEdges` on the design grid, as a pair of stopband peak and passband ripple, in dB.
[[nodiscard]] inline std::pair<double, double> channelizerEdgeScan(const std::vector<float>& taps, double passEdge, double stopEdge) {
    const gr::filter::fir::design::LowpassScan scan = gr::filter::fir::design::detail::scanEdges(taps, passEdge, stopEdge);
    return {scan.stopbandDb, scan.rippleDb};
}

} // namespace detail

/**
 * @brief Designs a channelizer prototype and returns it with its measured stopband and ripple.
 *
 * The lowpass length is the shortest that meets `attenuationDb` and `maxRippleDb`. `root_nyquist` covers `span`
 * channel spacings, and its squared responses sum flat across the bank. `lowpass` is a Kaiser cut off at half a
 * spacing. `boxcar` is M taps of 1/M.
 *
 * @param channels       M
 * @param family         the prototype family
 * @param attenuationDb  the stopband target of the lowpass search
 * @param transition     excess bandwidth in channel spacings: the lowpass transition width or the root-Nyquist rolloff
 * @param maxRippleDb    the passband ripple limit of the lowpass search
 * @param span           channel spacings the root-Nyquist prototype covers, 2 to `maxSpan`
 * @param oversample     the commutator stride the bank runs, which sets the alias edge
 * @param maxSpan        the longest root-Nyquist span; `maxSpan * channels` also floors the lowpass search's cap
 *
 * A parameter outside its range is an error.
 */
[[nodiscard]] inline std::expected<ChannelizerDesign, gr::Error> designChannelizerPrototype(std::size_t channels, ChannelizerPrototype family, double attenuationDb, double transition, std::size_t span = 16UZ, std::size_t oversample = 1UZ, double maxRippleDb = 0.1, std::size_t maxSpan = 64UZ, std::source_location location = std::source_location::current()) {
    if (channels < 2UZ) {
        return std::unexpected(gr::Error(std::format("gr::filter::designChannelizerPrototype: {} channels; at least two", channels), location));
    }
    if (!(transition > 0.) || !(transition < 1.)) {
        return std::unexpected(gr::Error(std::format("gr::filter::designChannelizerPrototype: transition is a fraction of the channel spacing and must lie in (0, 1), got {}", transition), location));
    }
    if (!(attenuationDb > 0.)) {
        return std::unexpected(gr::Error(std::format("gr::filter::designChannelizerPrototype: attenuation_db must be positive, got {}", attenuationDb), location));
    }
    if (family == ChannelizerPrototype::root_nyquist && (span < 2UZ || span > maxSpan)) {
        return std::unexpected(gr::Error(std::format("gr::filter::designChannelizerPrototype: span is {}; the range is 2 to {}", span, maxSpan), location));
    }

    // Decimating by channels/oversample folds every multiple of oversample/channels onto baseband, so that is where
    // energy starts aliasing into a channel's own passband. The stop edge is a property of the stride, not only of
    // the channel count: oversampling by two moves it a whole spacing further out, where a prototype is far lower.
    const double spacing  = 1. / static_cast<double>(channels);
    const double passEdge = 0.5 * (1. - transition) * spacing;
    const double stopEdge = std::min(0.5, static_cast<double>(oversample) * spacing - passEdge);

    ChannelizerDesign out;
    switch (family) {
    case ChannelizerPrototype::boxcar:
        out.taps = std::vector<float>(channels, 1.f / static_cast<float>(channels));
        out.span = 1UZ;
        break;
    case ChannelizerPrototype::root_nyquist:
        // The root-Nyquist length is `span` spacings; `stopbandDb` reports what it achieves.
        out.span = span;
        {
            std::expected<std::vector<float>, gr::Error> taps = gr::filter::fir::design::rootRaisedCosine(span * channels - 1UZ, static_cast<double>(channels), transition, 1., location);
            if (!taps) {
                return std::unexpected(taps.error());
            }
            out.taps = std::move(*taps);
        }
        break;
    case ChannelizerPrototype::lowpass: {
        const auto build    = [&](std::size_t n) { return gr::filter::fir::design::kaiserLowpass(n, 0.5 * spacing, attenuationDb); };
        const auto delivers = [&](std::size_t n) {
            const auto [stopbandDb, rippleDb] = detail::channelizerEdgeScan(build(n), passEdge, stopEdge);
            return stopbandDb <= -attenuationDb && rippleDb <= maxRippleDb;
        };
        // The shortest length is found by bisection. The upper bound is at least 1024 taps and four times the estimate.
        std::size_t       use = gr::filter::fir::design::kaiserLength(attenuationDb, stopEdge - passEdge) | 1UZ;
        const std::size_t cap = std::max({maxSpan * channels, 4UZ * use, 1024UZ});
        while (use < cap && !delivers(use)) {
            use = std::min(cap, 2UZ * use) | 1UZ;
        }
        std::size_t low = 5UZ;
        while (low + 2UZ <= use) {
            const std::size_t mid = ((low + use) / 2UZ) | 1UZ;
            if (mid >= use) {
                break;
            }
            if (delivers(mid)) {
                use = mid;
            } else {
                low = mid + 2UZ;
            }
        }
        out.taps = build(use);
        out.span = (out.taps.size() + channels - 1UZ) / channels;
        break;
    }
    }

    out.designLength                       = static_cast<int>(out.taps.size());
    std::tie(out.stopbandDb, out.rippleDb) = detail::channelizerEdgeScan(out.taps, passEdge, stopEdge);
    // Only the lowpass family has a target. `ok` is false only for a lowpass that misses it.
    out.ok = family != ChannelizerPrototype::lowpass || (out.stopbandDb <= -attenuationDb && out.rippleDb <= maxRippleDb);
    return out;
}

/**
 * @brief Measures a supplied prototype on the terms a designed one is measured.
 *
 * `ok` is true. The figures are relative to the prototype's DC gain. Leading and trailing zero taps are left out of
 * the scan. The scan assumes a symmetric prototype. An asymmetric one is measured by its symmetric part, the mean of each
 * tap and its mirror.
 *
 * Fewer than two channels, an empty prototype or one with no DC gain is an error.
 */
[[nodiscard]] inline std::expected<ChannelizerDesign, gr::Error> measureChannelizerPrototype(std::span<const float> taps, std::size_t channels, double transition, std::size_t oversample = 1UZ, std::source_location location = std::source_location::current()) {
    if (channels < 2UZ) {
        return std::unexpected(gr::Error(std::format("gr::filter::measureChannelizerPrototype: {} channels; at least two", channels), location));
    }
    if (taps.empty()) {
        return std::unexpected(gr::Error("gr::filter::measureChannelizerPrototype: the prototype is empty", location));
    }
    const auto   first  = std::ranges::find_if(taps, [](float tap) { return tap != 0.f; });
    const auto   last   = std::ranges::find_if(taps | std::views::reverse, [](float tap) { return tap != 0.f; }).base();
    const double dcGain = first < last ? std::accumulate(first, last, 0.0, [](double sum, float tap) { return sum + static_cast<double>(tap); }) : 0.0;
    if (!(std::abs(dcGain) > 0.0) || !std::isfinite(dcGain)) {
        return std::unexpected(gr::Error("gr::filter::measureChannelizerPrototype: the taps have no DC gain", location));
    }

    const double spacing  = 1. / static_cast<double>(channels);
    const double passEdge = 0.5 * (1. - transition) * spacing;
    const double stopEdge = std::min(0.5, static_cast<double>(oversample) * spacing - passEdge);

    const std::span<const float> trimmed(first, last);
    std::vector<float>           normalized(trimmed.size());
    std::ranges::transform(trimmed, normalized.begin(), [dcGain](float tap) { return static_cast<float>(static_cast<double>(tap) / dcGain); });

    ChannelizerDesign out;
    out.taps                               = std::vector<float>(taps.begin(), taps.end());
    out.designLength                       = static_cast<int>(out.taps.size());
    out.span                               = (out.taps.size() + channels - 1UZ) / channels;
    std::tie(out.stopbandDb, out.rippleDb) = detail::channelizerEdgeScan(normalized, passEdge, stopEdge);
    out.ok                                 = true;
    return out;
}

/**
 * @brief The analysis half of a polyphase filter bank: one stream in, `M` channels out.
 *
 * Channel `k` is the input mixed down by `exp(-j*2*pi*k*n/M)`, filtered by the prototype and decimated by the
 * commutator's stride `S = M / oversample`:
 *
 *     y_k[n] = exp(-j*2*pi*k*n*S/M) * sum_r exp(+j*2*pi*k*r/M) * v_r[n]
 *     v_r[n] = sum_j h[j*M + r] * x[n*S - j*M - r]
 *
 * The inner sum is a branch filter and the outer one an unnormalized inverse discrete Fourier transform across the
 * branches. The newest input sample belongs to branch zero, and the branch index counts backwards through the step's
 * samples.
 *
 * Critically sampled, the leading phase is one at every step. Oversampled by two, the leading phase is `(-1)^k`.
 *
 * Channel `k` is centered at `k*fs/M`, with indices above `M/2` reading as the negative frequencies in the usual
 * transform order.
 */
namespace detail {
/// exp(sign*j*2*pi*m/M) for m in [0, M), each entry rounded once from double
template<std::floating_point F>
[[nodiscard]] inline std::vector<std::complex<F>> twiddleTable(std::size_t nChannels, double sign) {
    constexpr double             twoPi = 2. * std::numbers::pi_v<double>;
    std::vector<std::complex<F>> table(nChannels);
    for (std::size_t m = 0UZ; m < nChannels; ++m) {
        const double angle = sign * twoPi * static_cast<double>(m) / static_cast<double>(nChannels);
        table[m]           = std::complex<F>(static_cast<F>(std::cos(angle)), static_cast<F>(std::sin(angle)));
    }
    return table;
}
} // namespace detail

template<std::floating_point F>
struct PolyphaseChannelizer {
    using Complex = std::complex<F>;

    /// The widest bank accepted.
    static constexpr std::size_t kMaxChannels = 256UZ;

    std::vector<float>   _prototype{}; ///< zero-padded to a whole number of branches
    std::vector<F>       _lanes{};     ///< each prototype tap twice, once for each part of the sample it meets
    std::vector<Complex> _history{};   ///< the last N input samples, newest first, stored twice
    std::vector<Complex> _branch{};    ///< v_r for the current step
    std::vector<Complex> _twiddle{};   ///< exp(-j*2*pi*m/M), built when the bank is configured
    std::size_t          _channels   = 1UZ;
    std::size_t          _oversample = 1UZ;
    std::size_t          _length     = 1UZ; ///< N, the padded prototype length
    std::size_t          _position   = 0UZ; ///< slot holding the newest input; walks backwards
    std::size_t          _phase      = 0UZ; ///< (n*S) mod M

    gr::algorithm::FFT<Complex, Complex, gr::algorithm::Direction::Backward> _inverse{};

    /**
     * @brief Sizes the bank and installs its prototype.
     *
     * @param nChannels  M, 2 to kMaxChannels
     * @param prototype  the lowpass every branch is cut from; zero-padded to a multiple of M
     * @param oversample 1 for critical sampling, 2 for a commutator stride of M/2
     *
     * A parameter outside its range returns an error that names it, and the bank is unchanged.
     */
    [[nodiscard]] std::expected<void, gr::Error> configure(std::size_t nChannels, std::span<const float> prototype, std::size_t oversample = 1UZ, std::source_location location = std::source_location::current()) {
        if (nChannels < 2UZ || nChannels > kMaxChannels) {
            return std::unexpected(gr::Error(std::format("gr::filter::PolyphaseChannelizer: {} channels; the range is 2 to {}", nChannels, kMaxChannels), location));
        }
        if (oversample != 1UZ && oversample != 2UZ) {
            return std::unexpected(gr::Error(std::format("gr::filter::PolyphaseChannelizer: oversample is 1 or 2, got {}", oversample), location));
        }
        if (oversample == 2UZ && (nChannels % 2UZ) != 0UZ) {
            return std::unexpected(gr::Error(std::format("gr::filter::PolyphaseChannelizer: an oversampled bank needs an even channel count, got {}", nChannels), location));
        }
        if (prototype.empty()) {
            return std::unexpected(gr::Error("gr::filter::PolyphaseChannelizer: the prototype is empty", location));
        }

        _channels   = nChannels;
        _oversample = oversample;
        _prototype  = detail::padToBranches(prototype, nChannels);
        _length     = _prototype.size();
        _lanes.resize(2UZ * _length);
        for (std::size_t i = 0UZ; i < _length; ++i) {
            _lanes[2UZ * i]       = static_cast<F>(_prototype[i]);
            _lanes[2UZ * i + 1UZ] = static_cast<F>(_prototype[i]);
        }
        _history.assign(2UZ * _length, Complex{});
        _branch.assign(nChannels, Complex{});
        _twiddle = detail::twiddleTable<F>(nChannels, -1.);
        _inverse = {};
        reset();
        return {};
    }

    void reset() noexcept {
        std::ranges::fill(_history, Complex{});
        _position = 0UZ;
        _phase    = 0UZ;
    }

    [[nodiscard]] std::size_t            channels() const noexcept { return _channels; }
    [[nodiscard]] std::size_t            oversample() const noexcept { return _oversample; }
    [[nodiscard]] std::size_t            stride() const noexcept { return _channels / _oversample; }
    [[nodiscard]] std::size_t            prototypeLength() const noexcept { return _length; }
    [[nodiscard]] std::span<const float> prototype() const noexcept { return _prototype; }

    /// Accepts one input sample.
    void push(Complex sample) noexcept {
        _position                     = _position == 0UZ ? _length - 1UZ : _position - 1UZ;
        _history[_position]           = sample;
        _history[_position + _length] = sample;
    }

    /**
     * @brief Consumes `stride()` input samples and writes one sample per channel.
     *
     * @param input  at least `stride()` samples, oldest first
     * @param out    at least `channels()` slots
     */
    void step(std::span<const Complex> input, std::span<Complex> out) {
        const std::size_t nChannels = _channels;
        const std::size_t advance   = stride();
        for (std::size_t i = 0UZ; i < advance; ++i) {
            push(input[i]);
        }

        // `_branch` is read as 2M values of F: value i is part i % 2 of branch i / 2. Row j of `_lanes` holds tap j*M + r
        // of each branch r, and row j of the window holds the samples those taps multiply. Each value sums its column
        // over the rows in order. The loop sums eight values over all rows before it stores them.
        const std::size_t width  = 2UZ * nChannels;
        const std::size_t rows   = _length / nChannels;
        const F* const    taps   = _lanes.data();
        const F* const    window = reinterpret_cast<const F*>(_history.data() + _position);
        F* const          sums   = reinterpret_cast<F*>(_branch.data());
        std::size_t       i      = 0UZ;
        for (; i + 8UZ <= width; i += 8UZ) {
            std::array<F, 8UZ> sum{};
            for (std::size_t j = 0UZ; j < rows; ++j) {
                const F* h = taps + j * width + i;
                const F* x = window + j * width + i;
                for (std::size_t t = 0UZ; t < 8UZ; ++t) {
                    sum[t] += h[t] * x[t];
                }
            }
            std::ranges::copy(sum, sums + i);
        }
        for (; i < width; ++i) {
            F sum{};
            for (std::size_t j = 0UZ; j < rows; ++j) {
                sum += taps[j * width + i] * window[j * width + i];
            }
            sums[i] = sum;
        }

        _inverse.compute(_branch, out.first(nChannels));

        if (_phase != 0UZ) {                 // critical sampling never reaches this: the commutator advances a whole M
            if (2UZ * _phase == nChannels) { // oversampled by two, the only phase besides zero
                for (std::size_t k = 1UZ; k < nChannels; k += 2UZ) {
                    out[k] = -out[k]; // exp(-j*pi*k) is (-1)^k, so the odd channels change sign
                }
            } else {
                std::size_t index = 0UZ; // k*_phase mod M, stepped by _phase
                for (std::size_t k = 0UZ; k < nChannels; ++k) {
                    out[k] *= _twiddle[index];
                    index += _phase;
                    if (index >= nChannels) {
                        index -= nChannels;
                    }
                }
            }
        }
        _phase = (_phase + advance) % nChannels;
    }
};

/**
 * @brief The synthesis half: `M` channel streams in, one stream out, the transpose of the analysis bank.
 *
 * Each step takes one sample per channel, undoes the analysis bank's leading phase, transforms across channels, and
 * adds the result into an overlap-add line the prototype spans; the `stride()` oldest samples of that line are then
 * complete and leave. A synthesizer fed an analyzer's channels reproduces the input delayed by `(N-1)/S` steps and
 * scaled by the cascade gain the prototype gives it.
 */
template<std::floating_point F>
struct PolyphaseSynthesizer {
    using Complex = std::complex<F>;

    static constexpr std::size_t kMaxChannels = PolyphaseChannelizer<F>::kMaxChannels;

    std::vector<float>   _prototype{};
    std::vector<F>       _lanes{};       ///< entries 2i and 2i+1 hold tap N-1-i divided by M, the weight of line sample i
    std::vector<Complex> _channelIn{};   ///< the step's channel samples, phase undone
    std::vector<Complex> _branch{};      ///< u_r for the current step
    std::vector<Complex> _reversed{};    ///< u_(M-1-q) at q, the branch outputs in the order a row of the line meets them
    std::vector<Complex> _twiddle{};     ///< exp(+j*2*pi*m/M), built when the bank is configured
    std::vector<Complex> _accumulator{}; ///< twice N: the overlap-add line, oldest first, from `_origin`
    std::size_t          _channels   = 1UZ;
    std::size_t          _oversample = 1UZ;
    std::size_t          _length     = 1UZ;
    std::size_t          _origin     = 0UZ; ///< index in `_accumulator` of the line's oldest sample
    std::size_t          _phase      = 0UZ;

    gr::algorithm::FFT<Complex, Complex> _forward{};

    /// @brief Sizes the bank and installs its prototype, on the ranges of `PolyphaseChannelizer::configure`.
    [[nodiscard]] std::expected<void, gr::Error> configure(std::size_t nChannels, std::span<const float> prototype, std::size_t oversample = 1UZ, std::source_location location = std::source_location::current()) {
        if (nChannels < 2UZ || nChannels > kMaxChannels) {
            return std::unexpected(gr::Error(std::format("gr::filter::PolyphaseSynthesizer: {} channels; the range is 2 to {}", nChannels, kMaxChannels), location));
        }
        if (oversample != 1UZ && oversample != 2UZ) {
            return std::unexpected(gr::Error(std::format("gr::filter::PolyphaseSynthesizer: oversample is 1 or 2, got {}", oversample), location));
        }
        if (oversample == 2UZ && (nChannels % 2UZ) != 0UZ) {
            return std::unexpected(gr::Error(std::format("gr::filter::PolyphaseSynthesizer: an oversampled bank needs an even channel count, got {}", nChannels), location));
        }
        if (prototype.empty()) {
            return std::unexpected(gr::Error("gr::filter::PolyphaseSynthesizer: the prototype is empty", location));
        }

        _channels   = nChannels;
        _oversample = oversample;
        _prototype  = detail::padToBranches(prototype, nChannels);
        _length     = _prototype.size();
        _channelIn.assign(nChannels, Complex{});
        _branch.assign(nChannels, Complex{});
        _reversed.assign(nChannels, Complex{});
        _twiddle = detail::twiddleTable<F>(nChannels, 1.);
        _accumulator.assign(2UZ * _length, Complex{});
        const F scale = static_cast<F>(1. / static_cast<double>(nChannels));
        _lanes.resize(2UZ * _length);
        for (std::size_t i = 0UZ; i < _length; ++i) {
            _lanes[2UZ * i]       = scale * static_cast<F>(_prototype[_length - 1UZ - i]);
            _lanes[2UZ * i + 1UZ] = _lanes[2UZ * i];
        }
        _forward = {};
        reset();
        return {};
    }

    void reset() noexcept {
        std::ranges::fill(_accumulator, Complex{});
        _origin = 0UZ;
        _phase  = 0UZ;
    }

    [[nodiscard]] std::size_t            channels() const noexcept { return _channels; }
    [[nodiscard]] std::size_t            oversample() const noexcept { return _oversample; }
    [[nodiscard]] std::size_t            stride() const noexcept { return _channels / _oversample; }
    [[nodiscard]] std::size_t            prototypeLength() const noexcept { return _length; }
    [[nodiscard]] std::span<const float> prototype() const noexcept { return _prototype; }

    /// The steps of output that are still inside the prototype when the last channel sample arrives.
    [[nodiscard]] std::size_t pipelineDelay() const noexcept { return (_length - 1UZ) / stride(); }

    /**
     * @brief Consumes one sample per channel and writes `stride()` output samples, oldest first.
     */
    void step(std::span<const Complex> channelsIn, std::span<Complex> out) {
        const std::size_t nChannels = _channels;
        const std::size_t advance   = stride();

        if (_phase == 0UZ) {
            std::ranges::copy(channelsIn.first(nChannels), _channelIn.begin());
        } else {
            std::size_t index = 0UZ; // k*_phase mod M, stepped by _phase
            for (std::size_t k = 0UZ; k < nChannels; ++k) {
                _channelIn[k] = channelsIn[k] * _twiddle[index];
                index += _phase;
                if (index >= nChannels) {
                    index -= nChannels;
                }
            }
        }
        _forward.compute(_channelIn, _branch);

        // The line moves to the front of the buffer when its last sample would lie past the end, about once in N/S
        // steps. Every sample past the line's end is zero.
        if (_origin + _length > _accumulator.size()) {
            const auto from = _accumulator.begin() + static_cast<std::ptrdiff_t>(_origin);
            const auto kept = std::ranges::copy(from, _accumulator.end(), _accumulator.begin()).out;
            std::ranges::fill(kept, _accumulator.end(), Complex{});
            _origin = 0UZ;
        }

        // Line sample i = b*M + q adds tap N-1-i times branch output M-1-q. Value t of line row b therefore takes value t
        // of `_reversed`.
        std::ranges::reverse_copy(_branch, _reversed.begin());
        const std::size_t width  = 2UZ * nChannels;
        const std::size_t rows   = _length / nChannels;
        const F* const    taps   = _lanes.data();
        const F* const    branch = reinterpret_cast<const F*>(_reversed.data());
        F* const          line   = reinterpret_cast<F*>(_accumulator.data() + _origin);
        for (std::size_t b = 0UZ; b < rows; ++b) {
            F* const       row = line + b * width;
            const F* const tap = taps + b * width;
            std::size_t    t   = 0UZ;
            for (; t + 8UZ <= width; t += 8UZ) {
                std::array<F, 8UZ> sum;
                std::array<F, 8UZ> weight;
                std::copy_n(row + t, 8UZ, sum.begin());
                std::copy_n(tap + t, 8UZ, weight.begin());
                for (std::size_t u = 0UZ; u < 8UZ; ++u) {
                    sum[u] += weight[u] * branch[t + u];
                }
                std::ranges::copy(sum, row + t);
            }
            for (; t < width; ++t) {
                row[t] += tap[t] * branch[t];
            }
        }

        const auto oldest = _accumulator.begin() + static_cast<std::ptrdiff_t>(_origin);
        std::ranges::copy(oldest, oldest + static_cast<std::ptrdiff_t>(advance), out.begin());
        _origin += advance;

        _phase = (_phase + advance) % nChannels;
    }
};

} // namespace gr::filter

#endif // GNURADIO_ALGORITHM_POLYPHASE_CHANNELIZER_HPP
