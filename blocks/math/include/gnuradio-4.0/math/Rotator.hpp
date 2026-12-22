#ifndef GNURADIO_ROTATOR_HPP
#define GNURADIO_ROTATOR_HPP

#include <cassert>
#include <complex>
#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/Port.hpp>
#include <gnuradio-4.0/algorithm/signal/LanePhasor.hpp>
#include <gnuradio-4.0/annotated.hpp>
#include <gnuradio-4.0/meta/utils.hpp>
#include <numbers>
#include <optional>
#include <tuple>

namespace gr::blocks::math {

GR_REGISTER_BLOCK(gr::blocks::math::Rotator, [T], [std::complex<float>])

template<gr::meta::complex_like T>
struct Rotator : gr::Block<Rotator<T>> {
    using value_type  = typename T::value_type;
    using Description = Doc<R""(
@brief Rotator block shifts complex input samples by a given incremental phase every sample,
       thus effectively performing a frequency translation.

A host sets the relative `frequency_shift` in Hz for a given 'sample_rate' in Hz (N.B sample_rate is normalized to
'1' by default), and reads the rotation in force as the status value `phase_increment` in radians per sample.
Setting `initial_phase` restarts the rotation at that phase; a change of `frequency_shift` or `sample_rate` keeps the
running phase.
A `gr:frequency` key on a passing tag is retuned by the same shift, so it keeps describing the center of the stream it
is attached to.
 )"">;

    PortIn<T>  in;
    PortOut<T> out;

    struct Settings {
        Annotated<float, Doc<"sample rate">, Unit<"Hz">, Limits<Over<0.f>>> sample_rate     = 1.f;
        Annotated<float, Doc<"frequency shift">, Unit<"Hz">>                frequency_shift = 0.0f;
        Annotated<value_type, Unit<"rad">, Doc<"initial phase">>            initial_phase{0};

        GR_MAKE_REFLECTABLE(Settings, sample_rate, frequency_shift, initial_phase);
    } settings;

    struct Status {
        Annotated<value_type, Unit<"rad">, Doc<"phase increment per sample">> phase_increment{0};

        GR_MAKE_REFLECTABLE(Status, phase_increment);
    } status;

    // the rotation of the next sample; 1024 samples between exact seeds hold the phase of 'complex<float>' to about
    // 3e-6 rad
    gr::signal::LanePhasor<value_type, 1024UZ> _phasor;

    GR_MAKE_REFLECTABLE(Rotator, in, out, settings, status);

    void applySettings(const Settings& s) {
        status.phase_increment = value_type(2) * static_cast<value_type>(std::numbers::pi_v<float> * s.frequency_shift / s.sample_rate);

        // the phase of the last sample carries across a settings change, unless `initial_phase` changed; the next
        // sample is one new increment past it
        const double lastPhase = s.initial_phase.changed() ? static_cast<double>(s.initial_phase) : _phasor.phase() - _phasor.increment();
        const double increment = static_cast<double>(status.phase_increment);
        _phasor.configure(increment, lastPhase + increment);
    }

    // rotating by 'frequency_shift' moves the spectrum, so the center frequency a passing tag announces moves by the
    // same amount in the opposite direction: what sits at the output's zero frequency arrived at -'frequency_shift'.
    template<typename TInputSpans, typename TOutputSpans>
    void forwardTags(TInputSpans& inputSpans, TOutputSpans& outputSpans, std::size_t /*processedIn*/) {
        const auto forward = [this, &outputSpans](const property_map& map, std::size_t offset) {
            property_map forwarded = this->filterAndSubstituteTag(map);
            forwarded.erase(static_cast<std::pmr::string>(gr::tag::END_OF_STREAM));
            if (forwarded.empty()) {
                return;
            }
            retuneCenterFrequency(forwarded);
            gr::for_each_writer_span([&forwarded, offset](auto& outSpan) { outSpan.publishTag(forwarded, offset); }, outputSpans);
        };
        gr::for_each_reader_span(
            [&forward](auto& inSpan) {
                if (!inSpan.isSync || !inSpan.isConnected) {
                    return;
                }
                if (inSpan.size() == 0UZ) {
                    // the end of the stream: every tag from the read position on leaves at the end-of-stream index
                    for (const auto& [relIndex, tagMapRef] : inSpan.tags()) {
                        if (relIndex >= 0) {
                            forward(tagMapRef.get(), 0UZ);
                        }
                    }
                    return;
                }
                // a tag behind the read position left with the previous chunk
                for (const auto& [relIndex, tagMapRef] : inSpan.tags(inSpan.size())) {
                    if (relIndex >= 0) {
                        forward(tagMapRef.get(), static_cast<std::size_t>(relIndex));
                    }
                }
            },
            inputSpans);
    }

    void retuneCenterFrequency(property_map& tagMap) const noexcept {
        auto it = tagMap.find(gr::tag::FREQUENCY.key());
        if (it == tagMap.end()) {
            return;
        }
        if (const double* asDouble = it->second.template get_if<double>(); asDouble != nullptr) {
            it->second = *asDouble - static_cast<double>(settings.frequency_shift.value);
        } else if (const float* asFloat = it->second.template get_if<float>(); asFloat != nullptr) {
            it->second = *asFloat - settings.frequency_shift.value;
        }
    }

    [[nodiscard]] work::Status processBulk(std::span<const T> input, std::span<T> output) noexcept {
        assert(output.size() >= input.size());
        _phasor.mix(input, output);
        return work::Status::OK;
    }

    // the entry point for callers that rotate one sample at a time. A block offers the framework
    // exactly one process function, so this cannot be called 'processOne' beside 'processBulk'; it
    // runs the same recurrence, and one call advances the phase as one element of a bulk call does.
    [[nodiscard]] T rotateOne(const T& inSample) noexcept {
        T outSample{};
        std::ignore = processBulk(std::span<const T>(&inSample, 1UZ), std::span<T>(&outSample, 1UZ));
        return outSample;
    }
};

} // namespace gr::blocks::math

#endif // GNURADIO_ROTATOR_HPP
