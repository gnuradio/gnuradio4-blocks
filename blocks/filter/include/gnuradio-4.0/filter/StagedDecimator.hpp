#ifndef GNURADIO_STAGED_DECIMATOR_HPP
#define GNURADIO_STAGED_DECIMATOR_HPP

#include <algorithm>
#include <array>
#include <complex>
#include <concepts>
#include <cstdint>
#include <format>
#include <limits>
#include <optional>
#include <print>
#include <span>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/Port.hpp>
#include <gnuradio-4.0/annotated.hpp>

#include <gnuradio-4.0/algorithm/filter/HalfbandCascade.hpp>
#include <gnuradio-4.0/algorithm/filter/PolyphaseResampler.hpp>

#include <gnuradio-4.0/filter/TagDelay.hpp>

namespace gr::blocks::filter {

GR_REGISTER_BLOCK(gr::blocks::filter::StagedDecimator, [T], [ float, std::complex<float> ])

template<typename T>
requires(std::same_as<T, float> || std::same_as<T, std::complex<float>>)
struct StagedDecimator : Block<StagedDecimator<T>, Resampling<1UZ, 1UZ, false>> {
    using TParent     = Block<StagedDecimator<T>, Resampling<1UZ, 1UZ, false>>;
    using Description = Doc<R""(
@brief Decimates by `D` as a ladder of stages rather than as one filter, at a fraction of the multiplies.

`D = 2^k * m` runs as `k` halving stages followed by the odd part, every stage given the same passband in hertz rather
than the same fraction of its own rate, so the length migrates to the last stage. `factor_odd` splits the odd part
into primes and `max_odd_factor` bounds the closing stage. Measured: about 4.5x a single filter at `D = 64` and
`passband_width = 0.90`.

`passband_width` is a fraction of the output rate, not a frequency, so the block needs no `sample_rate` setting and
originates no rate tag; a forwarded `sample_rate` tag is divided by `D`, so downstream reads the rate of the stream
this block hands it. `D = 1` designs no taps and is a bit-exact pass-through. Changing `decimation` or any design parameter
rebuilds the ladder, with a discontinuity at the seam; only a `decimation` change moves the tag map's origin, a
redesign at the same rate leaving the alignment alone.

Each tag moves with all its keys by the ladder's delay `d`. A tag on input `i` leaves on output `round((i + d) / D)`.
Over real samples `d` is `groupDelaySamples()`. Over complex samples the halving stages run as a halfband cascade. The
cascade samples each halving's output one sample of that stage's input rate early. For `k` halvings `d` is then
`groupDelaySamples()` less `2^k - 1`. A tag keeps the output it was given when it crossed, through any later rebuild. A
tag whose output lies past the stream's last output leaves at the end-of-stream index, one past that output.

`passband_width` is a fraction of the output rate, not of the input rate, and not a frequency. `ripple_db` is the budget
of the whole cascade, divided evenly among the stages. `factor_odd` factors the odd part into primes, largest first;
otherwise one polyphase stage takes it, which gains nothing at a decimation of 25. An odd factor above `max_odd_factor`
is still placed in one stage, with a warning.
)"">;

    PortIn<T>  in;
    PortOut<T> out;

    struct Settings {
        Annotated<gr::Size_t, Doc<"decimation">, Visible, Limits<Min<1U>>>              decimation     = 1U;
        Annotated<float, Doc<"passband width">, Visible, Limits<Over<0.f>, Under<1.f>>> passband_width = 0.8f;
        Annotated<float, Unit<"dB">, Doc<"per-stage stopband target">>                  attenuation_db = 85.f;
        Annotated<float, Unit<"dB">, Doc<"cascade ripple budget">>                      ripple_db      = 0.05f;
        Annotated<bool, Doc<"odd part factoring">>                                      factor_odd     = true;
        Annotated<gr::Size_t, Doc<"largest odd stage factor">>                          max_odd_factor = 25U;

        GR_MAKE_REFLECTABLE(Settings, decimation, passband_width, attenuation_db, ripple_db, factor_odd, max_odd_factor);
    } settings;

    GR_MAKE_REFLECTABLE(StagedDecimator, in, out, settings);

    static constexpr bool kHalfbandKernel = std::same_as<T, std::complex<float>>;

    gr::filter::StagedDecimatorDesign              _design;
    std::optional<gr::filter::HalfbandCascade>     _cascade;
    std::vector<gr::filter::PolyphaseResampler<T>> _tail;
    std::uint64_t                                  _decimation = 1ULL;
    std::uint64_t                                  _inOrigin   = 0ULL;
    std::uint64_t                                  _outOrigin  = 0ULL;
    std::uint64_t                                  _twiceDelay = 0ULL; /// the path's delay in half input samples, which the tags move by
    bool                                           _live       = false;
    bool                                           _reorigin   = false;
    std::vector<T>                                 _front;
    std::vector<T>                                 _back;
    detail::TagDelayLine                           _tags;

    // a ladder takes tens of milliseconds to design, so the apply hook designs once and fails one no ladder meets
    void applySettings(const Settings& s) {
        const bool rateChanged = _live && s.decimation.changed();
        const bool redesign    = s.decimation.changed() || s.passband_width.changed() || s.attenuation_db.changed() || s.ripple_db.changed() || s.factor_odd.changed() || s.max_odd_factor.changed();
        if (redesign && !rebuild()) { // only the design shows it
            this->fail(s.attenuation_db, kNoLadder);
            return;
        }
        _reorigin = _reorigin || rateChanged;
    }

    void start() {
        if (!rebuild()) {
            throw gr::exception(kNoLadder);
        }
        _tags.reset();
        _inOrigin  = 0ULL;
        _outOrigin = 0ULL;
        _reorigin  = false;
    }

    [[nodiscard]] std::size_t stages() const noexcept { return _design.stages.size(); }

    [[nodiscard]] std::span<const float> stageTaps(std::size_t stage) const noexcept { return std::span<const float>(_design.stages[stage].taps); }

    [[nodiscard]] std::size_t stageDecimation(std::size_t stage) const noexcept { return _design.stages[stage].decimation; }

    /// @brief Multiplies per input sample summed over the ladder, counting a halfband stage at only the taps the cascade evaluates.
    [[nodiscard]] double macsPerInput() const noexcept { return _design.macsPerInput; }

    /// @brief The stopband of the least attenuated stage, which bounds the cascade's alias rejection.
    [[nodiscard]] double worstStopbandDb() const noexcept { return _design.worstStopbandDb; }

    [[nodiscard]] double rippleSumDb() const noexcept { return _design.rippleSumDb; }

    /// @brief `sum over stages of ((N_i - 1)/2) * p_{i-1}` input samples, the design's delay and the delay of the real-sample path.
    [[nodiscard]] std::uint64_t groupDelaySamples() const noexcept { return _design.groupDelaySamples; }

    static constexpr const char* kNoLadder = "too high for a ladder at this ripple_db";

    /// Builds the ladder the settings name; false, changing nothing, when no ladder meets them.
    [[nodiscard]] bool rebuild() {
        // the settings' limits hold the decimation at one or more and the passband width inside (0, 1), and the ladder
        // leaves every stage room for such a passband
        gr::filter::StagedDecimatorDesign design = gr::filter::designStagedDecimator(static_cast<std::size_t>(settings.decimation), static_cast<double>(settings.passband_width), static_cast<double>(settings.attenuation_db), static_cast<double>(settings.ripple_db), settings.factor_odd, static_cast<std::size_t>(settings.max_odd_factor)).value();
        if (!design.ok) {
            return false;
        }
        _design = std::move(design);
        if (_design.oversizedOddFactor != 0UZ) {
            std::println(stderr, "gr::blocks::filter::StagedDecimator: a decimation of {} leaves an odd factor of {} above max_odd_factor ({}) — placed anyway, in one long closing stage", settings.decimation.value, _design.oversizedOddFactor, settings.max_odd_factor.value);
        }

        _cascade.reset();
        _tail.clear();

        if constexpr (kHalfbandKernel) {
            std::vector<std::vector<float>> halvings;
            for (const gr::filter::DecimatorStage& stage : _design.stages) {
                if (stage.halfband) {
                    halvings.push_back(stage.taps);
                }
            }
            if (!halvings.empty()) {
                _cascade.emplace(std::span<const std::vector<float>>(halvings));
                _cascade->primeWithSilence();
            }
        }

        for (const gr::filter::DecimatorStage& stage : _design.stages) {
            if (kHalfbandKernel && stage.halfband) {
                continue;
            }
            _tail.emplace_back(1UZ, stage.decimation, std::span<const float>(stage.taps));
        }

        std::uint64_t delay = _design.groupDelaySamples;
        if constexpr (kHalfbandKernel) {
            for (const gr::filter::DecimatorStage& stage : _design.stages) {
                if (stage.halfband) {
                    delay -= stage.stride; // the cascade samples a halving's output one sample of its input rate early
                }
            }
        }

        _decimation = settings.decimation;
        _twiceDelay = 2ULL * delay;
        _live       = true;
        _front.clear();
        _back.clear();

        this->input_chunk_size  = static_cast<gr::Size_t>(settings.decimation);
        this->output_chunk_size = 1U;
        return true;
    }

    /**
     * @brief Place each input tag with all its keys on the output that carries its input sample's energy, from the
     * current phase origin.
     *
     * Input `i` maps to output `round((i + d) / D)`, where `d` is the path's delay. A half rounds up. The map uses the
     * total decimation `D` in one step. A tag whose output a later call makes is held for that call. A tag is placed
     * once, when it crosses, under the delay and the decimation in force then. A later rebuild leaves every held tag
     * where it is. Tags leave in the order they arrived. A tag held past the stream's last output leaves at the
     * end-of-stream index.
     *
     * This replaces the framework's forwarding rather than adjusting it, and it is also where a `decimation` change takes
     * its new origin: the change is applied on the settings path, between calls, where neither absolute offset is
     * knowable. A `sample_rate` tag is divided by the total decimation as it is taken in, so a tag that crossed before a
     * rate change carries the ratio that was in force when it crossed.
     */
    template<typename TInputSpans, typename TOutputSpans>
    void forwardTags(TInputSpans& inputSpans, TOutputSpans& outputSpans, std::size_t processedIn) {
        if (_reorigin) {
            gr::for_each_reader_span(
                [this](auto& span) {
                    if (span.isSync && span.isConnected) {
                        _inOrigin = static_cast<std::uint64_t>(span.streamIndex);
                    }
                },
                inputSpans);
            gr::for_each_writer_span(
                [this](auto& span) {
                    if (span.isSync && span.isConnected) {
                        _outOrigin = static_cast<std::uint64_t>(span.streamIndex);
                    }
                },
                outputSpans);
            _reorigin = false;
        }

        gr::for_each_reader_span(
            [processedIn, this](auto& span) {
                if (!span.isSync || !span.isConnected) {
                    return;
                }
                _tags.take(span, processedIn, [this](std::uint64_t at, property_map& tag) {
                    this->scaleSampleRateByChunkRatio(tag); // the ratio in force where the tag crossed, not where it is published
                    return _outOrigin + detail::mapDelayedOffset(at - _inOrigin, 1ULL, _decimation, _twiceDelay);
                });
            },
            inputSpans);

        gr::for_each_writer_span(
            [processedIn, this](auto& span) {
                if (!span.isSync || !span.isConnected) {
                    return;
                }
                const std::size_t made = detail::TagDelayLine::outputsToMake(processedIn / static_cast<std::size_t>(_decimation), span.size(), 1UZ);
                if (made > 0UZ) { // a call that makes nothing publishes nothing
                    _tags.release(span, made, false);
                }
            },
            outputSpans);
    }

    /// @brief Make as many of the outputs of the stream's last input as the output span holds, and publish every held
    /// tag, at the end-of-stream index for a tag past the last output.
    template<InputSpanLike TInput, OutputSpanLike TOutput>
    [[nodiscard]] work::Status processEpilogue(TInput& input, TOutput& output) {
        if (detail::dropAtStop(*this, _tags, output)) {
            return work::Status::OK;
        }
        const std::size_t outputs = std::min(input.size() / static_cast<std::size_t>(_decimation), output.size());
        if (outputs > 0UZ) {
            std::ignore = processBulk(std::span<const T>(input.data(), outputs * static_cast<std::size_t>(_decimation)), std::span<T>(output.data(), outputs));
        }
        _tags.takeRemainder(this->in, static_cast<std::uint64_t>(input.streamIndex) + static_cast<std::uint64_t>(input.size()), [this](property_map& tag) { this->scaleSampleRateByChunkRatio(tag); });
        _tags.release(output, outputs, true);
        output.publish(outputs);
        return work::Status::OK;
    }

    [[nodiscard]] work::Status processBulk(std::span<const T> input, std::span<T> output) {
        std::span<const T> stream = input;

        if constexpr (kHalfbandKernel) {
            if (_cascade) {
                _front.clear();
                _cascade->push(input, _front);
                stream = std::span<const T>(_front);
            }
        }

        for (std::size_t i = 0UZ; i < _tail.size(); ++i) {
            const std::size_t made = _tail[i].outputsFor(stream.size());
            if (i + 1UZ == _tail.size() && made == output.size()) {
                std::ignore = _tail[i].process(stream, output);
                return work::Status::OK;
            }
            _back.resize(made);
            std::ignore = _tail[i].process(stream, std::span<T>(_back));
            _front.swap(_back);
            stream = std::span<const T>(_front);
        }

        if (stream.size() != output.size()) {
            throw gr::exception(std::format("{} input samples yield {} outputs, not the {} reserved", input.size(), stream.size(), output.size()));
        }
        std::ranges::copy(stream, output.begin());
        return work::Status::OK;
    }
};

} // namespace gr::blocks::filter

#endif // GNURADIO_STAGED_DECIMATOR_HPP
