#ifndef GNURADIO_FFT_HPP
#define GNURADIO_FFT_HPP

#include <execution>
#include <expected>
#include <format>
#include <optional>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/HistoryBuffer.hpp>

#include <gnuradio-4.0/algorithm/fourier/fft.hpp>
#include <gnuradio-4.0/algorithm/fourier/fft_common.hpp>
#include <gnuradio-4.0/algorithm/fourier/window.hpp>

namespace gr::blocks::fourier {

using namespace gr;

template<typename T>
struct OutputDataSet {
    using type = DataSet<T>;
};

template<gr::meta::complex_like T>
struct OutputDataSet<T> {
    using type = DataSet<typename T::value_type>;
};

GR_REGISTER_BLOCK("gr::blocks::fourier::FFT", gr::blocks::fourier::FFT, [T], [float])

template<typename T, typename U = OutputDataSet<T>::type, template<typename, typename, auto...> typename FourierAlgorithm = gr::algorithm::FFT>
requires((gr::meta::complex_like<T> || std::floating_point<T>) && (std::is_same_v<U, DataSet<float>> || std::is_same_v<U, DataSet<double>>))
struct FFT : Block<FFT<T, U, FourierAlgorithm>, BackwardTagPropagation, Resampling<1024LU, 1LU>> {
    using Description = Doc<R""(@brief Performs a (Fast) Fourier Transform (FFT) on the given input data.

The FFT block is capable of performing Fourier Transform computations on real or complex data,
and populates a DataSet with the results, including real, imaginary, magnitude, and phase
spectrum of the signal. The DataSet holds the magnitude, phase, real and imaginary signals in that order.
With `outputPhase` false the block skips the phase spectrum and the DataSet holds the magnitude, real and
imaginary signals. A change applies from the next frame.
For details see:
 * https://en.wikipedia.org/wiki/Fourier_transform
 * https://en.wikipedia.org/wiki/Discrete-time_Fourier_transform
 * https://en.wikipedia.org/wiki/Fast_Fourier_transform

On the choice of window (mathematically aka. apodisation) functions
(SA = Side-lobe Attenuation (near ... far), FR = Frequency Resolution, MR = Magnitude Response):
 * None (0):
   - SA: ~13 ... 40 dB | FR: Narrow (finest distinction between frequencies) | MR: Large ripple.
   - No window applied, same as Rectangular
 * Rectangular (1):
   - SA: ~13 ... 40 dB | FR: Narrow | MR: Large ripple.
   - No window applied, same as None
 * Hamming (2):
   - SA: ~41 ... 60 dB | FR: Moderate | MR: ~0.019% ripple.
   - Balanced between frequency resolution and side-lobe attenuation.
   - Best for: General purpose.
 * Hann (3, default):
   - SA: ~31 ... 105 dB | FR: Narrower than Hamming | MR: ~0.036% ripple.
   - Good frequency resolution, relatively low side-lobe.
   - Best for: Spectral analysis, especially when resolving closely spaced frequencies or for
     ensuring minimal leakage when multiple signals are present. This makes it an ideal default
     choice for most applications.
 * Blackman (4):
   - SA: ~58 ... 80 dB | FR: Wider than Hamming | MR: ~0.002% ripple.
   - Reduced leakage at the expense of a wider main-lobe.
 * Nuttall (5):
   - SA: ~64 ... 90 dB | FR: Wider than Blackman | MR: ~0.001% ripple.
   - Very low side-lobe but reduced frequency resolution.
   - Best for: Spectral purity.
 * BlackmanHarris (6):
   - SA: ~67 ... 92 dB | FR: Similar to Blackman | MR: ~0.0002% ripple.
   - High side-lobe attenuation, lesser frequency resolution than Hamming.
 * BlackmanNuttall (7):
   - SA: ~65 ... 88 dB | FR: Similar to Blackman | MR: ~0.0001% ripple.
   - Blend of Blackman & Nuttall properties.
 * FlatTop (8):
   - SA: ~44 ... 70 dB | FR: Widest among all | MR: Very precise (minimal ripple).
   - Precision amplitude measurements but poor frequency resolution.
   - Best for: Precise amplitude measurements.
 * Exponential (9):
   - SA: Variable | FR: Moderate | MR: Variable.
   - Best for: signals with decaying amplitudes.
 * Kaiser (10):
   - SA: Adjustable | FR: Adjustable | MR: Variable.
   - Customizable side-lobe attenuation and frequency resolution trade-off.
   - Best for: Custom trade-offs between SA and FR.
 * Bartlett (11):
   - SA: ~27 dB peak side-lobe, -12 dB/octave roll-off | FR: Wider than Rectangular | ENBW 1.33.
   - Triangular taper, exactly zero at both ends, non-negative transform.
 * Welch (12):
   - SA: ~21 dB peak side-lobe, -12 dB/octave roll-off | FR: Narrower than Bartlett | ENBW 1.20.
   - Parabolic taper. Best for: keeping resolution when only mild leakage control is needed.
 * Parzen (13):
   - SA: ~53 dB peak side-lobe, -24 dB/octave roll-off | FR: Wider than Blackman | ENBW 1.92.
   - Piecewise-cubic B-spline taper, non-negative transform.
 * Tukey (14):
   - SA: ~13 dB (alpha 0) ... ~31 dB (alpha 1) | FR: Adjustable | ENBW 1.00 ... 1.50.
   - Cosine-tapered rectangle; alpha is the tapered fraction of the length, default 0.5.
   - Best for: a flat passband with softened edges.
 * Gaussian (15):
   - SA: ~32 dB (sigma 0.5) ... ~129 dB (sigma 0.2) | FR: Adjustable | ENBW 1.23 ... 2.82.
   - sigma is a fraction of the half-length, default 0.4.
   - Best for: joint time-frequency compactness.

@tparam T type of the input signal.
@tparam U type of the output data (presently limited to DataSet<float> and DataSet<double>)
@tparam FourierAlgorithm the specific algorithm used to perform the Fourier Transform.
)"">;
    using value_type  = U::value_type;
    using InDataType  = std::conditional_t<gr::meta::complex_like<T>, std::complex<value_type>, value_type>;
    using OutDataType = std::complex<value_type>;

    PortIn<T>                         in{};
    PortOut<U, RequiredSamples<1, 1>> out{};

    FourierAlgorithm<T, std::complex<typename U::value_type>> _fftImpl{};
    std::vector<value_type>                                   _window = gr::algorithm::window::create<value_type>(gr::algorithm::window::Type::hann, 1024U).value(); // Hann takes no parameter and any length

    // settings
    struct Settings {
        Annotated<gr::Size_t, Doc<"FFT size">>                                        fftSize{1024U};
        Annotated<gr::algorithm::window::Type, Doc<gr::algorithm::window::TypeNames>> window = gr::algorithm::window::Type::hann;
        Annotated<bool, Doc<"decibel output">>                                        outputInDb{false};
        Annotated<bool, Doc<"phase in degrees">>                                      outputInDeg{false};
        Annotated<bool, Doc<"phase unwrapping">>                                      unwrapPhase{false};
        Annotated<bool, Doc<"phase output">>                                          outputPhase{true};
        Annotated<float, Doc<"sample rate">, Unit<"Hz">>                              sample_rate = 1.f;
        Annotated<std::string, Visible>                                               signal_name = "unknown signal";
        Annotated<std::string, Visible, Doc<"signal unit">>                           signal_unit = "a.u.";
        Annotated<float, Doc<"physical minimum">>                                     signal_min  = -std::numeric_limits<float>::max();
        Annotated<float, Doc<"physical maximum">>                                     signal_max  = +std::numeric_limits<float>::max();

        GR_MAKE_REFLECTABLE(Settings, fftSize, window, outputInDb, outputInDeg, unwrapPhase, outputPhase, sample_rate, signal_name, signal_unit, signal_min, signal_max);
    } settings;

    struct Status {
        std::string algorithm = gr::meta::type_name<FourierAlgorithm<T, std::complex<typename U::value_type>>>();

        GR_MAKE_REFLECTABLE(Status, algorithm);
    } status;

    GR_MAKE_REFLECTABLE(FFT, in, out, settings, status);

    // semi-private caching vectors (need to be public for unit-test) -> TODO: move to FFT implementations, casting from T -> U::value_type should be done there
    std::vector<InDataType>  _inData             = std::vector<InDataType>(settings.fftSize, 0);
    std::vector<OutDataType> _outData            = std::vector<OutDataType>(settings.fftSize, 0);
    std::vector<value_type>  _magnitudeSpectrum  = std::vector<value_type>(gr::meta::complex_like<T> ? settings.fftSize.value : (1U + settings.fftSize.value / 2U), 0);
    std::vector<value_type>  _phaseSpectrum      = std::vector<value_type>(gr::meta::complex_like<T> ? settings.fftSize.value : (1U + settings.fftSize.value / 2U), 0);
    constexpr static bool    computeFullSpectrum = gr::meta::complex_like<T>;

    // settings-invariant part of the output DataSet, rebuilt only when settings change
    U    _dataSetSkeleton{};
    bool _dataSetSkeletonDirty{true};

    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if (s.fftSize.value == 0U) { // the transform of no samples has no spectrum
            return gr::Refused(s.fftSize, std::format("not above 0: {}", s.fftSize.value));
        }
        // a Kaiser window needs two samples
        if (s.window.value == gr::algorithm::window::Type::kaiser && s.fftSize.value == 1U) {
            return gr::Refused(s.fftSize, std::format("not above 1 when window is kaiser: {}", s.fftSize.value));
        }
        return {};
    }

    void applySettings(const Settings& s) noexcept {
        _dataSetSkeletonDirty = true;

        const bool resize = s.fftSize.changed() || s.window.changed();
        if (!resize) {
            // do need to only handle interdependent settings -> can early return
            return;
        }

        const std::size_t                                 newSize = s.fftSize;
        std::expected<std::vector<value_type>, gr::Error> window  = gr::algorithm::window::create<value_type>(s.window, newSize);
        if (!window) {
            this->fail(s.fftSize, window.error().message);
            this->fail(s.window, window.error().message);
            return;
        }
        in.max_samples         = newSize;
        in.min_samples         = newSize;
        this->input_chunk_size = newSize;
        _window                = std::move(*window);

        // N.B. this should become part of the Fourier transform implementation
        _inData.resize(s.fftSize, 0);
        _outData.resize(newSize, 0);
        _magnitudeSpectrum.resize(computeFullSpectrum ? newSize : (newSize / 2), 0);
        _phaseSpectrum.resize(computeFullSpectrum ? newSize : (newSize / 2), 0);
    }

    [[nodiscard]] constexpr work::Status processBulk(std::span<const T> input, std::span<U> output) {
        if constexpr (std::is_same_v<T, InDataType>) {
            std::copy_n(input.begin(), settings.fftSize, _inData.begin());
        } else {
            std::ranges::transform(input.begin(), input.end(), _inData.begin(), [](const T c) { return static_cast<InDataType>(c); });
        }

        // apply window function
        for (std::size_t i = 0U; i < settings.fftSize; i++) {
            if constexpr (gr::meta::complex_like<T>) {
                _inData[i].real(_inData[i].real() * _window[i]);
                _inData[i].imag(_inData[i].imag() * _window[i]);
            } else {
                _inData[i] *= _window[i];
            }
        }

        _fftImpl.compute(_inData, std::span<OutDataType>(_outData));

        std::expected<std::vector<value_type>, gr::Error> magnitude = gr::algorithm::fft::computeMagnitudeSpectrum(_outData, std::move(_magnitudeSpectrum), algorithm::fft::ConfigMagnitude{.computeHalfSpectrum = !computeFullSpectrum, .outputInDb = settings.outputInDb, .shiftSpectrum = true});
        if (!magnitude) {
            this->emitErrorMessage("processBulk", magnitude.error());
            return work::Status::ERROR;
        }
        _magnitudeSpectrum = std::move(*magnitude);
        if (settings.outputPhase) {
            std::expected<std::vector<value_type>, gr::Error> phase = gr::algorithm::fft::computePhaseSpectrum(_outData, std::move(_phaseSpectrum), algorithm::fft::ConfigPhase{.computeHalfSpectrum = !computeFullSpectrum, .outputInDeg = settings.outputInDeg, .unwrapPhase = settings.unwrapPhase, .shiftSpectrum = true});
            if (!phase) {
                this->emitErrorMessage("processBulk", phase.error());
                return work::Status::ERROR;
            }
            _phaseSpectrum = std::move(*phase);
        }

        createDataset(output[0]);

        return work::Status::OK;
    }

    // (re-)creates the DataSet skeleton: everything but the per-frame values, ranges and timestamp
    void rebuildDataSetSkeleton() {
        const std::size_t N{_magnitudeSpectrum.size()};
        const std::size_t nSignals = settings.outputPhase ? 4UZ : 3UZ;

        U& ds        = _dataSetSkeleton;
        ds           = U{};
        ds.timestamp = 0;

        ds.extents = {static_cast<int32_t>(N)};
        ds.layout  = gr::LayoutRight{}; // row-major

        // define x-axis (N.B. only one dependent axis <-> nSignals x 1D DataSets)
        ds.axis_names = {"Frequency"};
        ds.axis_units = {"Hz"};
        ds.axis_values.resize(ds.nDimensions());
        ds.axis_values[0UZ].resize(N);

        auto const freqWidth = static_cast<value_type>(settings.sample_rate) / static_cast<value_type>(settings.fftSize);
        if constexpr (gr::meta::complex_like<T>) { // complex-valued FFT output: symmetric spectrum [-fs/2, +fs/2]
            auto const freqOffset = static_cast<value_type>(N / 2) * freqWidth;
            std::ranges::transform(std::views::iota(0UZ, N), std::ranges::begin(ds.axisValues(0UZ)), [freqWidth, freqOffset](const auto i) { return static_cast<value_type>(i) * freqWidth - freqOffset; });
        } else { // real-valued FFT output: [DC (0), +fs/2] (only upper half, negative is a point-symmetric copy)
            std::ranges::transform(std::views::iota(0UZ, N), std::ranges::begin(ds.axisValues(0UZ)), [freqWidth](const auto i) { return static_cast<value_type>(i) * freqWidth; });
        }

        // define nSignals and allocate the required storage space
        ds.signal_names      = {std::format("Magnitude({})", settings.signal_name), std::format("Phase({})", settings.signal_name), std::format("Re(FFT({}))", settings.signal_name), std::format("Im(FFT({}))", settings.signal_name)};
        ds.signal_quantities = {"Magnitude(FFT)", "Phase(FFT)", "Re(FFT)", "Im(FFT)"};
        ds.signal_units      = {std::format("{}/√Hz", settings.signal_unit), "rad", std::format("Re{}", settings.signal_unit) /* real part */, std::format("Im{}", settings.signal_unit) /* imaginary part */};
        if (!settings.outputPhase) {
            ds.signal_names.erase(std::next(ds.signal_names.begin()));
            ds.signal_quantities.erase(std::next(ds.signal_quantities.begin()));
            ds.signal_units.erase(std::next(ds.signal_units.begin()));
        }
        assert(ds.signal_names.size() == nSignals);
        assert(ds.signal_quantities.size() == nSignals);
        assert(ds.signal_units.size() == nSignals);

        ds.signal_values.resize(nSignals * N);
        ds.signal_ranges.resize(nSignals);

        // setup storage and populate timing events and basic additional meta-information that is not already stored for each signal
        const auto& meta_info = property_map{                                                                    //
            {std::pmr::string("sample_rate"), pmt::Value(settings.sample_rate)},                                 //
            {std::pmr::string("window"), pmt::Value(std::string(magic_enum::enum_name(settings.window.value)))}, //
            {std::pmr::string("output_in_db"), pmt::Value(settings.outputInDb)},                                 //
            {std::pmr::string("output_in_deg"), pmt::Value(settings.outputInDeg)},                               //
            {std::pmr::string("unwrap_phase"), pmt::Value(settings.unwrapPhase)},                                //
            {std::pmr::string("output_phase"), pmt::Value(settings.outputPhase)},                                //
            {std::pmr::string("input_chunk_size"), pmt::Value(this->input_chunk_size)},                          //
            {std::pmr::string("output_chunk_size"), gr::pmt::Value(this->output_chunk_size)},                    //
            {std::pmr::string("stride"), gr::pmt::Value(this->stride)}};

        ds.meta_information.resize(nSignals);
        for (std::size_t i = 0UZ; i < nSignals; i++) {
            ds.meta_information[i] = meta_info;
        }

        ds.timing_events.resize(nSignals);
        // TODO: propagation of timing events is missing
    }

    constexpr void createDataset(U& ds) {
        const std::size_t N{_magnitudeSpectrum.size()};
        const std::size_t nSignals = settings.outputPhase ? 4UZ : 3UZ;
        const std::size_t reIndex  = nSignals - 2UZ;
        const std::size_t imIndex  = nSignals - 1UZ;

        if (_dataSetSkeletonDirty || _dataSetSkeleton.signal_values.size() != nSignals * N) {
            rebuildDataSetSkeleton();
            _dataSetSkeletonDirty = false;
        }

        ds           = _dataSetSkeleton; // copy-assign, so a recycled 'ds' re-uses its storage
        ds.timestamp = 0;

        assert(_magnitudeSpectrum.size() == ds.signalValues(0UZ).size());
        std::copy_n(_magnitudeSpectrum.begin(), N, ds.signalValues(0UZ).begin());
        if (settings.outputPhase) {
            assert(_phaseSpectrum.size() == ds.signalValues(1UZ).size());
            std::copy_n(_phaseSpectrum.begin(), N, ds.signalValues(1UZ).begin());
        }

        if constexpr (gr::meta::complex_like<T>) { // complex in -> complex-out FFT
            assert(_outData.size() == ds.signalValues(reIndex).size());
            assert(_outData.size() == ds.signalValues(imIndex).size());
            std::ranges::transform(_outData, ds.signalValues(reIndex).begin(), [](const auto& c) { return std::real(c); });
            std::ranges::transform(_outData, ds.signalValues(imIndex).begin(), [](const auto& c) { return std::imag(c); });
        } else { // handle real-valued FFT -- only the upper half (positive frequencies) are relevant, negative are a copy and/or inverted (for imaginary part)
            auto fftUpperHalf = std::span{_outData}.last(N);
            assert(fftUpperHalf.size() == ds.signalValues(reIndex).size());
            assert(fftUpperHalf.size() == ds.signalValues(imIndex).size());
            std::ranges::transform(fftUpperHalf, ds.signalValues(reIndex).begin(), [](const auto& c) { return std::real(c); });
            std::ranges::transform(fftUpperHalf, ds.signalValues(imIndex).begin(), [](const auto& c) { return std::imag(c); });
        }

        for (std::size_t i = 0; i < nSignals; i++) {
            const auto mm       = std::minmax_element(std::next(ds.signal_values.begin(), static_cast<std::ptrdiff_t>(i * N)), std::next(ds.signal_values.begin(), static_cast<std::ptrdiff_t>((i + 1U) * N)));
            ds.signal_ranges[i] = {*mm.first, *mm.second};
        }
    }
};

template<typename T>
using DefaultFFT = FFT<T, typename OutputDataSet<T>::type, gr::algorithm::FFT>;

} // namespace gr::blocks::fourier

#endif // GNURADIO_FFT_HPP
