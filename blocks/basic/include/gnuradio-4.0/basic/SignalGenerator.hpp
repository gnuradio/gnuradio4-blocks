#ifndef GNURADIO_SIGNAL_GENERATOR_HPP
#define GNURADIO_SIGNAL_GENERATOR_HPP

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/BlockingSync.hpp>

#include <gnuradio-4.0/algorithm/signal/SignalGeneratorCore.hpp>

namespace gr::blocks::basic {

using namespace gr;

namespace signal_generator {
using Type = gr::signal::SignalType; // same enum, reused from algorithm core
using enum Type;
constexpr auto                                 TypeList  = magic_enum::enum_values<Type>();
inline static constexpr gr::meta::fixed_string TypeNames = "[Const, Sin, Cos, Square, Saw, Triangle, FastSin, FastCos, UniformNoise, TriangularNoise, GaussianNoise]";

} // namespace signal_generator

GR_REGISTER_BLOCK(gr::blocks::basic::SignalGenerator, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])

template<typename T>
struct SignalGenerator : Block<SignalGenerator<T>>, BlockingSync<SignalGenerator<T>> {
    using Description = Doc<R""(@brief generates signal waveforms: sine, cosine, square, saw, triangle, constant, fast sine/cosine, and noise.

Operating modes:
  clk_in connected: generates one sample per clock input sample
  clk_in disconnected: free-running mode synchronised to wall-clock time

The first sample after a start or a change of `sample_rate` carries a `gr:sample_rate` tag.

Signal types (A = amplitude, f = tone_frequency, P = phase, O = offset):
  Sin/Cos:          A * sin/cos(2π·f·t + P) + O  (each sample's phase from the sample count, no drift)
  FastSin/FastCos:  A * sin/cos(2π·f·t + P) + O  (recursive phasor re-seeded from an exact phase on a fixed cadence: faster than Sin/Cos, phase error bounded)
  Constant:         A + O
  Square/Saw/Triangle: standard periodic waveforms
  UniformNoise:     uniform random in [-A, +A) + O
  TriangularNoise:  triangular random in [-A, +A) + O
  GaussianNoise:    Gaussian N(0, A²) + O
)"">;

    PortIn<std::uint8_t, Optional> clk_in;
    PortOut<T>                     out;

    Annotated<float, "sample_rate", Visible, Doc<"sample rate">>                                                               sample_rate    = 1000.f;
    Annotated<gr::Size_t, "chunk_size", Visible, Doc<"samples per update in free-running mode">>                               chunk_size     = 100;
    Annotated<signal_generator::Type, "signal_type", Visible, Doc<"see signal_generator::Type">>                               signal_type    = signal_generator::Type::Sin;
    Annotated<float, "tone_frequency", Visible, Unit<"Hz">, Doc<"frequency of the generated waveform, not a stream property">> tone_frequency = 1.f;
    Annotated<float, "amplitude", Visible>                                                                                     amplitude      = 1.f;
    Annotated<float, "offset", Visible>                                                                                        offset         = 0.f;
    Annotated<float, "phase", Visible, Doc<"in rad">>                                                                          phase          = 0.f;
    Annotated<std::uint64_t, "seed", Visible, Doc<"PRNG seed for noise types (0 = fixed default for reproducibility)">>        seed           = 0ULL;

    GR_MAKE_REFLECTABLE(SignalGenerator, clk_in, out, sample_rate, chunk_size, signal_type, tone_frequency, amplitude, offset, phase, seed);

    gr::signal::SignalGeneratorCore<T> _core;
    bool                               _rateOwed{true}; // true until a published sample states the current rate

    // ~Block() invokes stop() for a block that is still active, and by then the timer state the mixin's stop()
    // waits on has been released: the active states have to be left here, while the derived object still stands.
    ~SignalGenerator() {
        if (lifecycle::isActive(this->state())) {
            std::ignore = this->changeStateTo(lifecycle::State::REQUESTED_STOP);
        }
        this->stopTimerAndJoin();
    }

    void start() {
        _core.configure(signal_type.value, tone_frequency, sample_rate, phase, amplitude, offset, seed);
        _core.reset();
        _rateOwed = true;
        this->blockingSyncStart();
    }

    void stop() { this->blockingSyncStop(); }

    void settingsChanged(const property_map& /*old_settings*/, const property_map& newSettings) {
        _core.configure(signal_type.value, tone_frequency, sample_rate, phase, amplitude, offset, seed);
        if (newSettings.contains("sample_rate")) {
            _rateOwed = true;
        }
    }

    work::Status processBulk(InputSpanLike auto& input, OutputSpanLike auto& output) {
        const auto nSamples = this->syncSamples(input, output);
        if (nSamples == 0) {
            std::ignore = input.consume(0);
            output.publish(0);
            return work::Status::INSUFFICIENT_INPUT_ITEMS;
        }

        _core.fill(std::span<T>(std::ranges::data(output), nSamples));
        if (_rateOwed) {
            output.publishTag(property_map{{std::pmr::string(tag::SAMPLE_RATE.key()), sample_rate.value}}, 0UZ);
            _rateOwed = false;
        }

        std::ignore = input.consume(this->isFreeRunning() ? 0 : nSamples);
        output.publish(nSamples);
        return work::Status::OK;
    }

    [[nodiscard]] T generateSample() noexcept { return _core.generateSample(); }
};

} // namespace gr::blocks::basic

#endif // GNURADIO_SIGNAL_GENERATOR_HPP
