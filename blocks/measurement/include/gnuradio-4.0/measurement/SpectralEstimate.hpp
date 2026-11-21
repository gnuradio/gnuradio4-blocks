#ifndef GNURADIO_MEASUREMENT_SPECTRAL_ESTIMATE_HPP
#define GNURADIO_MEASUREMENT_SPECTRAL_ESTIMATE_HPP

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <expected>
#include <format>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/MemoryAllocators.hpp>
#include <gnuradio-4.0/Port.hpp>
#include <gnuradio-4.0/algorithm/fourier/SpectralCalibration.hpp>
#include <gnuradio-4.0/algorithm/fourier/fft.hpp>
#include <gnuradio-4.0/algorithm/fourier/window.hpp>
#include <gnuradio-4.0/annotated.hpp>

#include <gnuradio-4.0/meta/MagicEnum.hpp>

namespace gr::blocks::measurement {

/// @brief How WelchPsd accumulates a record's segments: their mean, or each bin's largest density.
enum class AccumulationMode : std::uint8_t { mean, max_hold };

namespace detail {

/// @brief The values a spectral block computes on, and the setting values the hop and the window shape follow from.
struct SpectralSettings {
    std::size_t                 fftSize          = 1024UZ;
    std::size_t                 hop              = 512UZ;
    std::size_t                 nAverages        = 1UZ;
    bool                        maxHold          = false;
    gr::algorithm::window::Type windowType       = gr::algorithm::window::Type::hann;
    float                       windowShape      = 0.f;
    float                       sampleRate       = 1.f;
    double                      centerFrequency  = 0.;
    bool                        oneRecordPerCall = true;
    std::string                 windowName{};
    std::string                 signalName{};
    double                      overlap     = 0.5; ///< the `overlap` setting, which sets the hop at a `hop` setting of 0
    gr::Size_t                  hopSetting  = 0U;  ///< the `hop` setting
    float                       windowParam = 0.f; ///< the `window_param` setting, before the window's default applies
};

/// @brief The segmenting, windowing and power accumulation of both spectral blocks.
///
/// The window grid starts at sample zero of the stream, and each segment starts one hop after the previous one. A
/// record's `sample_start` is therefore an index into the whole stream. Any chunking of the same input gives the same
/// records. Segments accumulate in power, and a record holds the density `SpectralCalibration.hpp` defines.
///
/// A hop larger than the transform leaves a gap between segments. The accumulator skips the samples in the gap and
/// counts them into the stream position.
template<typename T>
struct SegmentAccumulator {
    using Real     = float;
    using Spectrum = std::complex<Real>;

    static constexpr bool kRealInput = std::is_same_v<T, Real>;

    /// A real input uses the real-to-complex transform. The windowed segment has the input's element type.
    using Windowed = std::conditional_t<kRealInput, Real, Spectrum>;

    std::size_t fftSize   = 1024UZ;
    std::size_t hop       = 512UZ;
    std::size_t nAverages = 16UZ;
    bool        maxHold   = false;
    Real        shape     = std::numeric_limits<Real>::quiet_NaN(); ///< the window's shape parameter, stated in the record

    std::vector<Real>                       window{};
    gr::algorithm::fft::SpectralScale<Real> scale{};
    gr::algorithm::FFT<Windowed, Spectrum>  transform{};

    std::vector<T>                                                                            pending{};  ///< input samples held until they fill a segment
    std::vector<Windowed, gr::allocator::Aligned<Windowed, gr::algorithm::kSimdFftAlignment>> windowed{}; ///< one windowed segment, the transform's input; aligned to `kSimdFftAlignment` so `FFT::compute` takes its zero-copy path on the input
    std::vector<Spectrum, gr::allocator::Aligned<Spectrum, gr::algorithm::kSimdFftAlignment>> spectrum{}; ///< the transform's output
    std::vector<Real>                                                                         accumulator{};
    std::vector<Real>                                                                         hold{}; ///< one segment's density, compared bin by bin in max_hold mode

    std::size_t   segments      = 0UZ;  ///< segments in the accumulator, reported as `n_averaged`
    std::size_t   skipping      = 0UZ;  ///< samples to skip before the next segment starts, when hop > fftSize
    std::uint64_t streamAt      = 0ULL; ///< stream index of the first sample in `pending`
    std::uint64_t recordStartAt = 0ULL; ///< stream index of the first segment in the accumulator
    std::uint64_t gridStart     = 0ULL; ///< stream index where the current window grid starts, stated in the record

    /// Wall-clock seconds the record in progress has cost so far, on `steady_clock`. The sum covers the windowing,
    /// the transform and the accumulation of each segment.
    double costSeconds = 0.;

    SegmentAccumulator() = default;

    /// @brief An accumulator built for `settings` at the start of a stream. A window the settings cannot build throws
    /// `gr::exception`.
    explicit SegmentAccumulator(const SpectralSettings& settings) {
        if (std::expected<void, gr::Error> configured = configure(settings); !configured) {
            throw gr::exception(configured.error().message, configured.error().sourceLocation);
        }
    }

    [[nodiscard]] std::size_t bins() const noexcept { return kRealInput ? fftSize / 2UZ + 1UZ : fftSize; }

    /// @brief True when the next segment completes a record.
    [[nodiscard]] bool completesRecord() const noexcept { return segments + 1UZ >= nAverages; }

    /// @brief The window `settings` name at @p length samples; a shape the window refuses, or a Kaiser window of one
    /// sample, is an error.
    [[nodiscard]] static std::expected<std::vector<Real>, gr::Error> windowFor(const SpectralSettings& settings, std::size_t length) { return gr::algorithm::window::create<Real>(settings.windowType, length, settings.windowShape); }

    /// @brief Builds the transform, the window and the buffers for a transform length. The stream position and the
    /// grid start are left to the caller. A window it cannot build is the error and changes nothing.
    [[nodiscard]] std::expected<void, gr::Error> resize(const SpectralSettings& settings) {
        std::expected<std::vector<Real>, gr::Error> shaped = windowFor(settings, settings.fftSize);
        if (!shaped) {
            return std::unexpected(shaped.error());
        }
        resizeWith(settings, std::move(*shaped));
        return {};
    }

    /// @brief Builds for a transform length at the start of a stream. The stream position and the grid start are zero.
    /// It returns the window's error with nothing changed.
    [[nodiscard]] std::expected<void, gr::Error> configure(const SpectralSettings& settings) {
        std::expected<std::vector<Real>, gr::Error> shaped = windowFor(settings, settings.fftSize);
        if (!shaped) {
            return std::unexpected(shaped.error());
        }
        pending.clear();
        streamAt  = 0ULL;
        gridStart = 0ULL;
        resizeWith(settings, std::move(*shaped));
        return {};
    }

    /// @brief Changes the transform length while a stream runs.
    ///
    /// `pending` and the stream position are kept, and `sample_start` continues on the same stream. The accumulation
    /// in progress is dropped, and a record never mixes two transform lengths. The new grid starts at the current
    /// stream position, and `gridStart` records it. The gap left by the old grid is dropped. On a window error nothing
    /// changes.
    [[nodiscard]] std::expected<void, gr::Error> rebuild(const SpectralSettings& settings) {
        std::expected<std::vector<Real>, gr::Error> shaped = windowFor(settings, settings.fftSize);
        if (!shaped) {
            return std::unexpected(shaped.error());
        }
        skipping  = 0UZ;
        gridStart = streamAt;
        resizeWith(settings, std::move(*shaped));
        return {};
    }

    /// @brief Sets the parameters that may change while the block runs, and drops the accumulation in progress.
    ///
    /// A record never mixes two windows. `pending` and `streamAt` are kept. The grid stays where it is unless the hop
    /// changes. A refused window leaves the accumulator as it was.
    [[nodiscard]] std::expected<void, gr::Error> reconfigure(const SpectralSettings& settings) {
        std::expected<std::vector<Real>, gr::Error> shaped = windowFor(settings, fftSize);
        if (!shaped) {
            return std::unexpected(shaped.error());
        }
        adopt(settings, std::move(*shaped));
        return {};
    }

    /// @brief `resize` with the window already built at `settings.fftSize`.
    void resizeWith(const SpectralSettings& settings, std::vector<Real> shaped) {
        fftSize   = settings.fftSize;
        transform = gr::algorithm::FFT<Windowed, Spectrum>{};
        windowed.assign(fftSize, Windowed{});
        spectrum.assign(fftSize, Spectrum{});
        adopt(settings, std::move(shaped));
    }

    /// @brief `reconfigure` with the window already built at the transform length.
    void adopt(const SpectralSettings& settings, std::vector<Real> shaped) {
        if (settings.hop != hop) {
            // A new hop starts a new grid at the current stream position. The gap left by the old hop is dropped. An
            // unchanged hop keeps the gap and the grid start.
            skipping  = 0UZ;
            gridStart = streamAt;
        }
        hop       = settings.hop;
        nAverages = settings.nAverages;
        maxHold   = settings.maxHold;
        shape     = settings.windowShape;
        window    = std::move(shaped);
        scale     = gr::algorithm::fft::spectralScale(std::span<const Real>(window), settings.sampleRate);
        hold.assign(bins(), Real{0});
        restart();
    }

    /// @brief Drops the accumulation in progress. The stream position, the grid and any gap still to skip are kept.
    void restart() {
        accumulator.assign(bins(), Real{0});
        segments      = 0UZ;
        recordStartAt = streamAt;
    }

    /// @brief Clears the stream position, the grid start and the accumulation for a new run.
    void reset() {
        pending.clear();
        streamAt  = 0ULL;
        gridStart = 0ULL;
        skipping  = 0UZ;
        restart();
    }

    /// @brief Writes `count` samples of `src`, windowed from window index `at`, to `windowed` from the same index.
    void windowRun(const T* src, std::size_t at, std::size_t count) {
        for (std::size_t k = 0UZ; k < count; ++k) {
            if constexpr (kRealInput) {
                windowed[at + k] = src[k] * window[at + k];
            } else {
                windowed[at + k] = Spectrum(src[k].real() * window[at + k], src[k].imag() * window[at + k]);
            }
        }
    }

    /// @brief Folds one segment into the accumulator and adds its cost to `costSeconds`. The segment is the first
    /// `fftSize` samples of `first` followed by `second`, so a segment that straddles two buffers needs no copy.
    /// The caller advances the grid with `advanceGrid`.
    void accumulateSegment(std::span<const T> first, std::span<const T> second) {
        const auto started = std::chrono::steady_clock::now();
        if (segments == 0UZ) {
            recordStartAt = streamAt;
            costSeconds   = 0.;
        }
        const std::size_t head = std::min(first.size(), fftSize);
        windowRun(first.data(), 0UZ, head);
        windowRun(second.data(), head, fftSize - head);
        transform.compute(windowed, std::span<Spectrum>(spectrum));

        if (maxHold) {
            // A NaN bin stays NaN until the record is taken, as it does in the mean.
            std::ranges::fill(hold, Real{0});
            gr::algorithm::fft::accumulatePowerSpectrum(std::span<const Spectrum>(spectrum), scale.density, kRealInput, std::span<Real>(hold));
            for (std::size_t k = 0UZ; k < accumulator.size(); ++k) {
                accumulator[k] = (segments == 0UZ || std::isnan(hold[k]) || hold[k] > accumulator[k]) ? hold[k] : accumulator[k];
            }
        } else {
            gr::algorithm::fft::accumulatePowerSpectrum(std::span<const Spectrum>(spectrum), scale.density, kRealInput, std::span<Real>(accumulator));
        }
        ++segments;

        costSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    }

    /// @brief Advances the grid by one hop from a segment that was folded with `held` samples on hand. The part of
    /// the hop beyond them becomes `skipping`, and the caller consumes it without copying. Returns the samples the
    /// grid moved over.
    std::size_t advanceGrid(std::size_t held) noexcept {
        const std::size_t advance = std::min(hop, held);
        streamAt += advance;
        skipping = hop - advance;
        return advance;
    }

    /// @brief The segments no record carries yet: the segments in the accumulator, and the whole segments that
    /// `pending` and `unread` further input samples hold on the grid.
    [[nodiscard]] std::size_t segmentsLeft(std::size_t unread) const noexcept {
        // A gap still to skip leaves `pending` empty and comes first in the unread samples.
        const std::size_t held = pending.size() + (unread > skipping ? unread - skipping : 0UZ);
        return segments + (held >= fftSize ? (held - fftSize) / hop + 1UZ : 0UZ);
    }

    /// @brief The record the accumulator holds, averaged over its segments, and an empty accumulator.
    [[nodiscard]] std::vector<Real> take() {
        std::vector<Real> values = accumulator;
        if (!maxHold && segments > 1UZ) {
            const Real divisor = static_cast<Real>(segments);
            for (Real& value : values) {
                value /= divisor;
            }
        }
        if constexpr (!kRealInput) { // a two-sided axis runs from negative to positive frequency, and the halves swap
            std::rotate(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2UZ), values.end());
        }
        accumulator.assign(bins(), Real{0});
        segments = 0UZ;
        return values;
    }
};

/// @brief The work done by one `processBulk` or `processEpilogue` call.
struct Progress {
    std::size_t taken      = 0UZ;   ///< input samples consumed, buffered or skipped
    std::size_t made       = 0UZ;   ///< records written to the output span
    bool        outputFull = false; ///< the call stopped for lack of a free output slot
};

/**
 * @brief Folds the input span into the accumulator and writes each record it completes to the output span.
 *
 * A sample is consumed once it is taken for a segment or skipped as part of a gap. A segment inside the span is
 * windowed straight from it. `pending` ends the call holding the consumed samples the next segment still needs. While
 * the output span has no free slot, the sample that completes a record stays in the input span. The last sample of the
 * span stays as well when the accumulator holds a segment or that sample completes one. The end of the stream then
 * finds a free slot for the partial record. With `oneRecordPerCall` set, the call returns after its first record.
 */
template<typename T, typename Emit>
[[nodiscard]] Progress foldSegments(SegmentAccumulator<T>& core, InputSpanLike auto& inSpan, OutputSpanLike auto& outSpan, bool oneRecordPerCall, Emit&& emit) {
    Progress          progress{};
    const std::size_t offer    = inSpan.size();
    const std::size_t buffered = core.pending.size(); // the samples that come before the span
    const T*          input    = inSpan.data();
    std::size_t       from     = 0UZ; // the next segment's first sample, counted over `pending` and the span together

    // `pending` becomes the consumed samples from `from` on.
    const auto settle = [&] {
        const T* tail = input + (from > buffered ? from - buffered : 0UZ);
        if (from < buffered) {
            core.pending.erase(core.pending.begin(), core.pending.begin() + static_cast<std::ptrdiff_t>(from));
            core.pending.insert(core.pending.end(), input, input + progress.taken);
        } else {
            core.pending.assign(tail, input + progress.taken);
        }
    };

    for (;;) {
        const bool        full = progress.made == outSpan.size();
        const std::size_t held = buffered + progress.taken - from;
        if (held >= core.fftSize) {
            if (full && core.completesRecord()) {
                progress.outputFull = true;
                settle();
                return progress;
            }
            if (from < buffered) {
                core.accumulateSegment(std::span<const T>(core.pending.data() + from, buffered - from), std::span<const T>(input, progress.taken));
            } else {
                core.accumulateSegment({}, std::span<const T>(input + (from - buffered), progress.taken - (from - buffered)));
            }
            from += core.advanceGrid(held);
            if (core.segments >= core.nAverages) {
                outSpan[progress.made] = emit();
                ++progress.made;
                if (oneRecordPerCall) {
                    settle();
                    return progress;
                }
            }
            continue;
        }
        const std::size_t limit = (full && core.segments > 0UZ && offer > 0UZ) ? offer - 1UZ : offer;
        if (progress.taken >= limit) {
            progress.outputFull = progress.taken < offer;
            settle();
            return progress;
        }
        if (core.skipping > 0UZ) {
            // The gap of a hop above `fftSize`. It is consumed through the port and counted into the stream position
            // without a copy.
            const std::size_t drop = std::min(core.skipping, limit - progress.taken);
            core.skipping -= drop;
            core.streamAt += drop;
            progress.taken += drop;
            from += drop;
            continue;
        }
        std::size_t take = std::min(core.fftSize - held, limit - progress.taken);
        if (full && held + take == core.fftSize && (core.completesRecord() || progress.taken + take == offer)) {
            --take;
            progress.outputFull = true;
        }
        progress.taken += take;
        if (progress.outputFull) {
            settle();
            return progress;
        }
    }
}

/// @brief The status of a `processBulk` call: `OK` when it moved anything, and otherwise what it lacked.
[[nodiscard]] inline work::Status statusOf(const Progress& progress) noexcept {
    if (progress.made > 0UZ || progress.taken > 0UZ) {
        return work::Status::OK;
    }
    return progress.outputFull ? work::Status::INSUFFICIENT_OUTPUT_ITEMS : work::Status::INSUFFICIENT_INPUT_ITEMS;
}

/// @brief The fraction of a segment the next segment shares. Zero when the hop is at least the transform length.
[[nodiscard]] inline double overlapAt(std::size_t fftSize, std::size_t hop) noexcept { return hop >= fftSize ? 0.0 : 1.0 - static_cast<double>(hop) / static_cast<double>(fftSize); }

/// @brief Seconds of wall clock since a steady-clock reading.
[[nodiscard]] inline double secondsSince(std::chrono::steady_clock::time_point since) noexcept { return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count(); }

/// @brief Builds the density record of both spectral blocks.
template<typename Real>
[[nodiscard]] DataSet<Real> makeSpectralRecord(std::vector<Real> values, Real sampleRate, double centerFrequency, std::size_t fftSize, bool oneSided, std::uint64_t sampleStart, std::size_t nAveraged, bool maxHold, std::size_t hop, Real enbwBins, std::string_view windowName, Real windowParam, std::uint64_t gridStart, std::string_view signalName) {
    DataSet<Real> ds;
    const auto    bins = values.size();

    ds.extents = {static_cast<std::int32_t>(bins)};
    ds.layout  = gr::LayoutRight{};

    ds.axis_names = {"Frequency"};
    ds.axis_units = {"Hz"};
    ds.axis_values.resize(1UZ);
    ds.axis_values[0UZ].resize(bins);

    const Real binWidth = sampleRate / static_cast<Real>(fftSize);
    const Real offset   = oneSided ? Real{0} : static_cast<Real>(bins / 2UZ) * binWidth;
    for (std::size_t k = 0UZ; k < bins; ++k) {
        ds.axis_values[0UZ][k] = static_cast<Real>(k) * binWidth - offset;
    }

    ds.signal_names      = {std::string(signalName)};
    ds.signal_quantities = {"PowerSpectralDensity"};
    // Linear power per hertz, relative to unit power. `10*log10(value)` is dBFS/Hz. Band integrals and further averages
    // use the linear form.
    ds.signal_units  = {"1/Hz"};
    ds.signal_values = std::move(values);
    ds.signal_ranges.resize(1UZ);

    ds.meta_information.resize(1UZ);
    ds.meta_information[0UZ] = property_map{
        {std::pmr::string("sample_rate"), pmt::Value(sampleRate)},
        // The frequency in hertz at the axis's zero. The axis itself stays at baseband.
        {std::pmr::string("center_frequency"), pmt::Value(centerFrequency)},
        {std::pmr::string("sample_start"), pmt::Value(sampleStart)},
        {std::pmr::string("n_averaged"), pmt::Value(static_cast<std::uint64_t>(nAveraged))},
        // The accumulation mode, 'mean' or 'max_hold'. A 'max_hold' record holds each bin's largest density over its
        // segments.
        {std::pmr::string("mode"), pmt::Value(std::string(maxHold ? "max_hold" : "mean"))},
        // The fraction each segment shares with the next. Overlapping segments are correlated, and the number of
        // independent segments is then smaller than `n_averaged`.
        {std::pmr::string("overlap"), pmt::Value(overlapAt(fftSize, hop))},
        // The samples the grid advances between segments. Above `fft_size`, the record covers `fft_size / hop` of
        // the stream.
        {std::pmr::string("hop"), pmt::Value(static_cast<std::uint64_t>(hop))},
        {std::pmr::string("enbw_bins"), pmt::Value(enbwBins)},
        {std::pmr::string("window"), pmt::Value(std::string(windowName))},
        // The shape parameter the window was built with, after the default is applied. Kaiser at beta 1.6 and Kaiser
        // at beta 6.76 differ in sidelobe level and in noise bandwidth.
        {std::pmr::string("window_param"), pmt::Value(windowParam)},
        {std::pmr::string("fft_size"), pmt::Value(static_cast<std::uint64_t>(fftSize))},
        // The stream index where the current window grid starts. It is zero until `fft_size` or the hop in force
        // changes during a run. Such a change starts a new grid at the current stream position.
        {std::pmr::string("grid_start"), pmt::Value(gridStart)},
        {std::pmr::string("one_sided"), pmt::Value(oneSided)},
        // A full-scale complex tone has unit power. A full-scale real sine has half of it.
        {std::pmr::string("level_reference"), pmt::Value(std::string("unit power"))},
    };
    ds.timing_events.resize(1UZ);
    ds.timestamp = 0;
    return ds;
}

/// @brief Writes a record's computing cost under the key `compute_seconds`, in seconds of wall clock.
///
/// The figure covers the windowing, the transform and the power accumulation of every segment in the record, and the
/// assembly of the record. Time between work calls is excluded. The value is a `double`.
template<typename Real>
inline void stateComputeSeconds(DataSet<Real>& ds, double seconds) {
    ds.meta_information[0UZ].insert_or_assign(std::pmr::string("compute_seconds"), pmt::Value(seconds));
}

/// The transform lengths both blocks accept. A record holds `bins` values and `bins` axis points, `8 * bins` bytes,
/// and 32 MiB at the largest length. The accumulator holds about `36 * fft_size` bytes for a complex stream.
inline constexpr gr::Size_t kMinFftSize = 64U;
inline constexpr gr::Size_t kMaxFftSize = 4194304U;

/// @brief The hop `overlap` implies for a transform of `size` samples, at least one sample.
[[nodiscard]] inline std::size_t hopFor(std::size_t size, double overlap) noexcept { return std::max(1UZ, static_cast<std::size_t>(std::llround(static_cast<double>(size) * (1.0 - overlap)))); }

/// @brief The hop in force. A non-zero `hop` setting is the hop. A zero setting takes the hop `overlap` implies. A
/// hop above `size` leaves a gap between segments.
[[nodiscard]] inline std::size_t hopFrom(std::size_t size, double overlap, gr::Size_t hopSetting) noexcept { return hopSetting == 0U ? hopFor(size, overlap) : static_cast<std::size_t>(hopSetting); }

/// @brief The shape parameter the window is built with: the setting, or the window's default when the setting is 0.
/// Returns the window's refusal of a value its type does not accept.
///
/// A window whose parameter is legitimately zero has a type of its own. Kaiser at beta 0 is the rectangular window.
[[nodiscard]] inline std::expected<float, std::string> windowParamFor(gr::algorithm::window::Type windowType, float param) {
    const float shape = param == 0.f ? gr::algorithm::window::defaultParameter<float>(windowType) : param;
    if (const std::expected<void, gr::Error> valid = gr::algorithm::window::validateParameter<float>(windowType, shape); !valid) {
        return std::unexpected(valid.error().message);
    }
    return shape;
}

/// @brief The values a spectral block computes on, read from the block's settings @p s. The hop in force and the window
/// shape follow from them; the check has refused a window shape the window refuses.
template<typename TSettings>
[[nodiscard]] SpectralSettings spectralSettings(const TSettings& s) {
    SpectralSettings spectral;
    spectral.fftSize          = static_cast<std::size_t>(s.fft_size.value);
    spectral.overlap          = s.overlap;
    spectral.hopSetting       = s.hop;
    spectral.sampleRate       = s.sample_rate;
    spectral.centerFrequency  = s.center_frequency;
    spectral.windowType       = s.window;
    spectral.windowName       = std::string(magic_enum::enum_name(spectral.windowType));
    spectral.windowParam      = s.window_param;
    spectral.signalName       = s.signal_name.value;
    spectral.oneRecordPerCall = s.one_record_per_call;
    if constexpr (requires { s.n_averages; }) {
        spectral.nAverages = static_cast<std::size_t>(s.n_averages.value);
        spectral.maxHold   = s.mode == AccumulationMode::max_hold;
    }
    spectral.hop         = hopFrom(spectral.fftSize, spectral.overlap, spectral.hopSetting);
    spectral.windowShape = windowParamFor(spectral.windowType, spectral.windowParam).value_or(gr::algorithm::window::defaultParameter<float>(spectral.windowType));
    return spectral;
}

/// @brief True when `next` changes the hop, the averaging or the window shape @p core computes with.
template<typename T>
[[nodiscard]] bool changesEstimate(const SpectralSettings& next, const SegmentAccumulator<T>& core) noexcept {
    return next.hop != core.hop || next.nAverages != core.nAverages || next.maxHold != core.maxHold || next.windowShape != core.shape;
}

} // namespace detail

GR_REGISTER_BLOCK(gr::blocks::measurement::WelchPsd, [T], [ float, std::complex<float> ])

/**
 * @brief Welch's averaged periodogram: one calibrated power spectral density record per `n_averages` segments.
 *
 * The block measures the spectrum of a sample stream. It cuts the stream into windowed segments of `fft_size` samples,
 * transforms each segment and averages the segment powers. Each record it emits is one spectrum, for display or for a
 * block that reads density records.
 *
 * The input is a stream of `float` or `std::complex<float>` samples. The output is one `DataSet` per `n_averages`
 * segments. Its one signal is linear power per hertz relative to unit power, and `10*log10(value)` is dBFS/Hz. A
 * full-scale complex tone integrates to 0 dBFS, and a full-scale real sine to -3.01 dBFS. A tone's power is its peak
 * density times `enbw_bins` times the bin width. The frequency axis is in hertz at baseband. It runs from 0 to half the
 * sample rate for a real input and is centered on 0 for a complex input. A record that holds a NaN sample reads NaN in
 * every bin. The output carries no input tag.
 *
 * The record's metadata states `sample_rate`, `center_frequency`, `fft_size`, `window`, the shape in force as
 * `window_param`, `enbw_bins`, `hop`, `overlap`, `one_sided` and `level_reference`. `sample_start` is the stream index
 * of the record's first segment, and `n_averaged` counts its segments. `mode` is 'mean' or 'max_hold'. `grid_start` is
 * the stream index where the current segment grid starts. `compute_seconds` is the wall-clock time the record cost.
 *
 * `fft_size` sets the transform length, and the bin width is `sample_rate / fft_size`. `window` names the window.
 * `window_param` sets the shape of the Kaiser (beta), Tukey (alpha), Gaussian (sigma) and Exponential (decay in dB)
 * windows, and zero selects the window's default. The block refuses a shape the window in force does not accept:
 * a negative Kaiser beta or Exponential decay, a Tukey alpha outside [0, 1] or a Gaussian sigma outside (0, 0.5]. A
 * change of `window` alone is refused when the shape in force does not suit the new window. `hop` sets the samples
 * between segment starts, and at zero the hop follows `overlap`. A hop above `fft_size` skips the samples between
 * segments, and `sample_start` still counts them. In `mean` mode a record holds the average of its segments. In
 * `max_hold` mode each bin holds its largest density. `center_frequency` is the frequency at the axis's zero.
 * `one_record_per_call` limits a work call to one hop of input and one record.
 *
 * Every setting can change while the block runs. A change to `fft_size`, the window, its shape, the hop, `n_averages`,
 * `mode` or `sample_rate` drops the segments of the record in progress and keeps the buffered samples. A change to
 * `fft_size` or to the hop also starts a new segment grid at the current stream position. A change to
 * `center_frequency` or `signal_name` applies to the next record. At the end of the stream the block emits the partial
 * record.
 *
 * `nDroppedSegments()` counts the segments left at the end of the stream, or at a stop request, without a free output
 * slot for their record.
 */
template<typename T>
requires(std::is_same_v<T, float> || std::is_same_v<T, std::complex<float>>)
struct WelchPsd : Block<WelchPsd<T>, NoTagPropagation> {
    using Description = Doc<R""(
@brief Computes Welch's averaged power spectral density of a real or complex stream.

Each DataSet record averages the power of n_averages windowed segments, or holds each bin's largest value in max_hold
mode. Values are linear power per hertz, where a full-scale complex tone has unit power. The record states the
settings it was computed with, the stream index of its first segment and its computing cost. It passes no input tag on.
)"">;
    using Real        = float;

    PortIn<T>                     in;
    PortOut<DataSet<Real>, Async> out;

    struct Settings {
        Annotated<gr::Size_t, Visible, Doc<"FFT size">, Limits<Min<detail::kMinFftSize>, Max<detail::kMaxFftSize>>> fft_size            = 1024U;
        Annotated<gr::algorithm::window::Type, Visible, Doc<gr::algorithm::window::TypeNames>>                      window              = gr::algorithm::window::Type::hann;
        Annotated<float, Visible, Doc<"window parameter (0 = default)">>                                            window_param        = 0.f;
        Annotated<double, Visible, Doc<"segment overlap">, Limits<Min<0.0>, Under<1.0>>>                            overlap             = 0.5;
        Annotated<gr::Size_t, Visible, Unit<"samples">, Doc<"hop (0 = from overlap)">>                              hop                 = 0U;
        Annotated<gr::Size_t, Visible, Doc<"segments per record">, Limits<Min<1U>>>                                 n_averages          = 16U;
        Annotated<AccumulationMode, Visible, Doc<"accumulation mode">>                                              mode                = AccumulationMode::mean;
        Annotated<float, Visible, Unit<"Hz">, Doc<"sample rate">, Limits<Over<0.f>>>                                sample_rate         = 1.f;
        Annotated<std::string, Doc<"signal name">>                                                                  signal_name         = std::string("psd");
        Annotated<double, Visible, Unit<"Hz">, Doc<"center frequency">>                                             center_frequency    = 0.;
        Annotated<bool, Visible, Doc<"one record per call">>                                                        one_record_per_call = true;

        GR_MAKE_REFLECTABLE(Settings, fft_size, window, window_param, overlap, hop, n_averages, mode, sample_rate, signal_name, center_frequency, one_record_per_call);
    } settings;

    GR_MAKE_REFLECTABLE(WelchPsd, in, out, settings);

    detail::SegmentAccumulator<T> _core{};
    bool                          _flushed = false;
    std::atomic<std::uint64_t>    _droppedSegments{0ULL};

    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if (!std::has_single_bit(s.fft_size.value)) {
            return gr::Refused(s.fft_size, "not a power of 2");
        }
        if (const std::expected<float, std::string> shape = detail::windowParamFor(s.window.value, s.window_param.value); !shape) {
            return gr::Refused(s.window_param, shape.error());
        }
        return {};
    }

    void applySettings(const Settings& s) {
        const detail::SpectralSettings next = detail::spectralSettings(s);
        // past a new fft_size the derived hop and shape are compared: an overlap move under a stated hop changes nothing
        if (s.fft_size.changed()) {
            // A new transform length drops the accumulation in progress and keeps `pending` and the stream position.
            if (std::expected<void, gr::Error> rebuilt = _core.rebuild(next); !rebuilt) {
                this->fail(s.fft_size, rebuilt.error().message);
                return;
            }
        } else if (s.window.changed() || s.sample_rate.changed() || detail::changesEstimate(next, _core)) {
            if (std::expected<void, gr::Error> reconfigured = _core.reconfigure(next); !reconfigured) {
                this->fail(s.window, reconfigured.error().message);
                return;
            }
        }
        capInput();
    }

    /// @brief Limits the input span to the hop in force when `one_record_per_call` is on. A hop is the least input one
    /// record needs.
    void capInput() { in.max_samples = settings.one_record_per_call ? _core.hop : std::numeric_limits<std::size_t>::max(); }

    void start() {
        _core.reset();
        _flushed = false;
        _droppedSegments.store(0ULL, std::memory_order_relaxed);
        capInput();
    }

    /// @brief Whole segments the end of the stream held, buffered or in the trailing input, that no record carries for
    /// lack of a free output slot. Callable from any thread.
    [[nodiscard]] std::uint64_t nDroppedSegments() const noexcept { return _droppedSegments.load(std::memory_order_relaxed); }

    /// @brief Folds input into the accumulator and emits every record it completes. A call that moves nothing returns
    /// `INSUFFICIENT_OUTPUT_ITEMS` when it waits on the output and `INSUFFICIENT_INPUT_ITEMS` otherwise.
    [[nodiscard]] work::Status processBulk(InputSpanLike auto& inSpan, OutputSpanLike auto& outSpan) {
        const detail::Progress progress = detail::foldSegments(_core, inSpan, outSpan, settings.one_record_per_call.value, [this] { return emit(); });
        outSpan.publish(progress.made);
        std::ignore = inSpan.consume(progress.taken);
        return detail::statusOf(progress);
    }

    /// @brief At the end of the stream, folds in any trailing samples and emits the accumulation in progress. The
    /// segments left without a free output slot are counted in `nDroppedSegments()`.
    [[nodiscard]] work::Status processEpilogue(InputSpanLike auto& inSpan, OutputSpanLike auto& outSpan) {
        detail::Progress progress = detail::foldSegments(_core, inSpan, outSpan, false, [this] { return emit(); });
        if (!_flushed && _core.segments > 0UZ && progress.made < outSpan.size()) {
            outSpan[progress.made] = emit();
            ++progress.made;
            _flushed = true;
        }
        outSpan.publish(progress.made);
        _droppedSegments.fetch_add(_core.segmentsLeft(inSpan.size() - progress.taken), std::memory_order_relaxed);
        return work::Status::OK;
    }

private:
    [[nodiscard]] DataSet<Real> emit() {
        const auto          assembly = std::chrono::steady_clock::now();
        const double        folded   = _core.costSeconds;
        const std::size_t   averaged = _core.segments;
        const std::uint64_t startAt  = _core.recordStartAt;

        DataSet<Real> record = detail::makeSpectralRecord<Real>(_core.take(), settings.sample_rate.value, settings.center_frequency.value, _core.fftSize, detail::SegmentAccumulator<T>::kRealInput, startAt, averaged, _core.maxHold, _core.hop, _core.scale.enbwBins, std::string(magic_enum::enum_name(settings.window.value)), _core.shape, _core.gridStart, settings.signal_name.value);
        detail::stateComputeSeconds(record, folded + detail::secondsSince(assembly));
        return record;
    }
};

GR_REGISTER_BLOCK(gr::blocks::measurement::Spectrogram, [T], [ float, std::complex<float> ])

/**
 * @brief A spectrogram: one calibrated power spectral density record per windowed transform.
 *
 * The block works as `WelchPsd` does with one segment per record. Each record is one row in time, and successive rows
 * start one hop apart. It takes the same input, emits the same record fields and has the same settings except
 * `n_averages` and `mode`. Each row states `n_averaged` 1 and `mode` 'mean', and its `sample_start` is the stream index
 * of its segment.
 *
 * A setting change keeps every buffered sample, and the next row is computed on the new settings. A change to
 * `fft_size` or to the hop starts a new grid at the current stream position, as in `WelchPsd`. The end of the stream
 * emits no partial row. The output carries no input tag.
 *
 * `nDroppedSegments()` counts the rows left at the end of the stream, or at a stop request, without a free output slot.
 */
template<typename T>
requires(std::is_same_v<T, float> || std::is_same_v<T, std::complex<float>>)
struct Spectrogram : Block<Spectrogram<T>, NoTagPropagation> {
    using Description = Doc<R""(
@brief Computes a spectrogram: one power spectral density record per windowed transform.

Rows start one hop apart, and each row carries the stream index of its segment. Values are calibrated as in WelchPsd.
It passes no input tag on.
)"">;
    using Real        = float;

    PortIn<T>                     in;
    PortOut<DataSet<Real>, Async> out;

    struct Settings {
        Annotated<gr::Size_t, Visible, Doc<"FFT size">, Limits<Min<detail::kMinFftSize>, Max<detail::kMaxFftSize>>> fft_size            = 1024U;
        Annotated<gr::algorithm::window::Type, Visible, Doc<gr::algorithm::window::TypeNames>>                      window              = gr::algorithm::window::Type::hann;
        Annotated<float, Visible, Doc<"window parameter (0 = default)">>                                            window_param        = 0.f;
        Annotated<double, Visible, Doc<"segment overlap">, Limits<Min<0.0>, Under<1.0>>>                            overlap             = 0.5;
        Annotated<gr::Size_t, Visible, Unit<"samples">, Doc<"hop (0 = from overlap)">>                              hop                 = 0U;
        Annotated<float, Visible, Unit<"Hz">, Doc<"sample rate">, Limits<Over<0.f>>>                                sample_rate         = 1.f;
        Annotated<std::string, Doc<"signal name">>                                                                  signal_name         = std::string("spectrogram");
        Annotated<double, Visible, Unit<"Hz">, Doc<"center frequency">>                                             center_frequency    = 0.;
        Annotated<bool, Visible, Doc<"one row per call">>                                                           one_record_per_call = true;

        GR_MAKE_REFLECTABLE(Settings, fft_size, window, window_param, overlap, hop, sample_rate, signal_name, center_frequency, one_record_per_call);
    } settings;

    GR_MAKE_REFLECTABLE(Spectrogram, in, out, settings);

    detail::SegmentAccumulator<T> _core{};
    std::atomic<std::uint64_t>    _droppedSegments{0ULL};

    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if (!std::has_single_bit(s.fft_size.value)) {
            return gr::Refused(s.fft_size, "not a power of 2");
        }
        if (const std::expected<float, std::string> shape = detail::windowParamFor(s.window.value, s.window_param.value); !shape) {
            return gr::Refused(s.window_param, shape.error());
        }
        return {};
    }

    void applySettings(const Settings& s) {
        const detail::SpectralSettings next = detail::spectralSettings(s);
        // other changes compare the derived values, so a stated hop leaves an overlap move without effect
        if (s.fft_size.changed()) {
            if (std::expected<void, gr::Error> rebuilt = _core.rebuild(next); !rebuilt) {
                this->fail(s.fft_size, rebuilt.error().message);
                return;
            }
        } else if (s.window.changed() || s.sample_rate.changed() || detail::changesEstimate(next, _core)) {
            if (std::expected<void, gr::Error> reconfigured = _core.reconfigure(next); !reconfigured) {
                this->fail(s.window, reconfigured.error().message);
                return;
            }
        }
        capInput();
    }

    /// @brief Limits the input span to the hop in force, as `WelchPsd` does.
    void capInput() { in.max_samples = settings.one_record_per_call ? _core.hop : std::numeric_limits<std::size_t>::max(); }

    void start() {
        _core.reset();
        _droppedSegments.store(0ULL, std::memory_order_relaxed);
        capInput();
    }

    /// @brief Whole segments the end of the stream held that no row carries for lack of a free output slot, counted as
    /// `WelchPsd::nDroppedSegments()` counts them. Callable from any thread.
    [[nodiscard]] std::uint64_t nDroppedSegments() const noexcept { return _droppedSegments.load(std::memory_order_relaxed); }

    /// @brief Folds input and emits a row per segment, as `WelchPsd::processBulk` does. A call that moves nothing
    /// reports why.
    [[nodiscard]] work::Status processBulk(InputSpanLike auto& inSpan, OutputSpanLike auto& outSpan) {
        const detail::Progress progress = detail::foldSegments(_core, inSpan, outSpan, settings.one_record_per_call.value, [this] { return emit(); });
        outSpan.publish(progress.made);
        std::ignore = inSpan.consume(progress.taken);
        return detail::statusOf(progress);
    }

    /// @brief At the end of the stream, emits a row for each whole segment the block holds or any trailing samples
    /// complete, and counts the rows left without a free output slot.
    [[nodiscard]] work::Status processEpilogue(InputSpanLike auto& inSpan, OutputSpanLike auto& outSpan) {
        const detail::Progress progress = detail::foldSegments(_core, inSpan, outSpan, false, [this] { return emit(); });
        outSpan.publish(progress.made);
        _droppedSegments.fetch_add(_core.segmentsLeft(inSpan.size() - progress.taken), std::memory_order_relaxed);
        return work::Status::OK;
    }

private:
    [[nodiscard]] DataSet<Real> emit() {
        const auto          assembly = std::chrono::steady_clock::now();
        const double        folded   = _core.costSeconds;
        const std::uint64_t startAt  = _core.recordStartAt;

        DataSet<Real> record = detail::makeSpectralRecord<Real>(_core.take(), settings.sample_rate.value, settings.center_frequency.value, _core.fftSize, detail::SegmentAccumulator<T>::kRealInput, startAt, 1UZ, false, _core.hop, _core.scale.enbwBins, std::string(magic_enum::enum_name(settings.window.value)), _core.shape, _core.gridStart, settings.signal_name.value);
        detail::stateComputeSeconds(record, folded + detail::secondsSince(assembly));
        return record;
    }
};

} // namespace gr::blocks::measurement

#endif // GNURADIO_MEASUREMENT_SPECTRAL_ESTIMATE_HPP
