#include <algorithm>
#include <cmath>
#include <numbers>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetEstimators.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetHelper.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetMath.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetUtils.hpp>
#include <gnuradio-4.0/meta/UnitTestHelper.hpp>

#include <gnuradio-4.0/algorithm/fourier/fft.hpp>

#include <gnuradio-4.0/testing/TagMonitors.hpp>

#include <gnuradio-4.0/fourier/fft.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

template<typename T>
std::vector<T> generateSineSample(std::size_t N, float sample_rate, float frequency, float amplitude) {
    std::vector<T> signal(N);
    for (std::size_t i = 0; i < N; i++) {
        if constexpr (gr::meta::complex_like<T>) { // generate complex-valued sine wave -> should appear above 0 Hz (no negative component)
            float phase = 2.f * std::numbers::pi_v<float> * frequency * static_cast<float>(i) / sample_rate;
            signal[i]   = {static_cast<typename T::value_type>(amplitude * std::sin(phase)), static_cast<typename T::value_type>(-amplitude * std::cos(phase))};
        } else { // generate real-valued sine wave -> should appear above 0 Hz
            signal[i] = static_cast<T>(amplitude * std::sin(2.f * std::numbers::pi_v<float> * frequency * static_cast<float>(i) / sample_rate));
        }
    }
    return signal;
}

template<typename TInput, typename TOutput>
struct TestTypes {
    using InType  = TInput;
    using OutType = TOutput;
};

const boost::ut::suite<"Fourier Transforms"> fftTests = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::fourier;
    using namespace boost::ut::reflection;

    using AllTypesToTest = std::tuple<
        // complex input, same in-out precision
        TestTypes<std::complex<float>, DataSet<float>>, TestTypes<std::complex<double>, DataSet<double>>,
        // real input, same in-out precision
        TestTypes<float, DataSet<float>>, TestTypes<double, DataSet<double>>>;

    "FFT processBulk tests"_test = []<typename T>() {
        using InType    = T::InType;
        using OutType   = T::OutType;
        using ValueType = typename OutType::value_type;

        constexpr gr::Size_t N{256};
        constexpr float      sample_rate{1.f};
        constexpr float      testFrequency{0.1f * sample_rate};
        FFT<InType, OutType> fftBlock({{"fftSize", N}, {"sample_rate", sample_rate}, {"outputInDb", true}});
        fftBlock.init(fftBlock.progress);

        expect(eq(fftBlock.status.algorithm, gr::meta::type_name<algorithm::FFT<InType, std::complex<typename OutType::value_type>>>()));

        std::vector<InType>  signal = generateSineSample<InType>(N, sample_rate, testFrequency, 1.f);
        std::vector<OutType> v{OutType()};
        std::span<OutType>   outSpan(v);

        expect(gr::work::Status::OK == fftBlock.processBulk(signal, outSpan));
        std::expected<void, gr::Error> dsCheck = dataset::checkConsistency(v[0], std::format("TestDataSet({} -> {})", gr::meta::type_name<InType>(), gr::meta::type_name<OutType>()));
        expect(dsCheck.has_value()) << [&] { return std::format("unexpected: {}", dsCheck.error()); } << fatal;

        // check for DataSet equality
        const auto& dataSet = v[0];

        const ValueType tolerance = ValueType(0.0001);

        const auto N_mag = fftBlock._magnitudeSpectrum.size();
        auto const freq  = static_cast<ValueType>(sample_rate) / static_cast<ValueType>(fftBlock.settings.fftSize);
        expect(ge(dataSet.axisValues(0UZ).size(), dataSet.signalValues(0UZ).size())) << std::format("<{}> DataSet axis size {} vs. signal size {}", type_name<T>(), dataSet.axisValues(0UZ).size(), dataSet.signalValues(0UZ).size());
        expect(ge(dataSet.signalValues(0UZ).size(), N_mag)) << std::format("<{}> DataSet signal length {} vs. magnitude size {}", type_name<T>(), dataSet.signalValues(0UZ).size(), N_mag);
        if (N_mag == fftBlock.settings.fftSize) { // complex input
            expect(approx(dataSet.axisValues(0UZ).front(), -(static_cast<ValueType>(N_mag) / ValueType(2.f)) * freq, tolerance)) << std::format("<{}> equal DataSet frequency[0]", type_name<T>());
            expect(approx(dataSet.axisValues(0UZ).back(), (static_cast<ValueType>(N_mag) / ValueType(2.f) - ValueType(1.f)) * freq, tolerance)) << std::format("<{}> equal DataSet frequency[0]", type_name<T>());
        } else { // real input
            expect(approx(dataSet.axisValues(0UZ).front(), 0 * freq, tolerance)) << std::format("<{}> equal DataSet frequency[0]", type_name<T>());
            expect(approx(dataSet.axisValues(0UZ).back(), (static_cast<ValueType>(N_mag) - ValueType(1.f)) * freq, tolerance)) << std::format("<{}> equal DataSet frequency[0]", type_name<T>());
        };

        expect(gr::test::eq_collections(dataSet.signalValues(0UZ), fftBlock._magnitudeSpectrum)) << std::format("<{}> equal DataSet magnitude", type_name<T>());
        expect(gr::test::eq_collections(dataSet.signalValues(1UZ), fftBlock._phaseSpectrum)) << std::format("<{}> equal DataSet phase", type_name<T>());
        // the transform holds a negative frequency at its bin plus fftSize
        std::vector<ValueType> re(N_mag);
        std::vector<ValueType> im(N_mag);
        for (std::size_t i = 0UZ; i < N_mag; ++i) {
            const auto bin   = std::lround(dataSet.axisValues(0UZ)[i] / freq);
            const auto value = fftBlock._outData[static_cast<std::size_t>(bin < 0 ? bin + static_cast<long>(N) : bin)];
            re[i]            = value.real();
            im[i]            = value.imag();
        }
        expect(gr::test::eq_collections(dataSet.signalValues(2UZ), re)) << std::format("<{}> real part at each axis frequency", type_name<T>());
        expect(gr::test::eq_collections(dataSet.signalValues(3UZ), im)) << std::format("<{}> imaginary part at each axis frequency", type_name<T>());

        for (std::size_t i = 0UZ; i < dataSet.size(); i++) {
            const auto [min, max] = std::ranges::minmax_element(dataSet.signalValues(i));
            expect(approx(*min, dataSet.signalRange(i).min, tolerance)) << std::format("signal '{}' min mismatch: LHS={} vs RHS={}", dataSet.signalName(i), *min, dataSet.signalRange(i).min);
            expect(approx(*max, dataSet.signalRange(i).max, tolerance)) << std::format("signal '{}' max mismatch: LHS={} vs RHS={}", dataSet.signalName(i), *max, dataSet.signalRange(i).max);
        }

        // check for matching test frequency peak
        ValueType peak = gr::dataset::estimators::getLocationMaximumGaussInterpolated(dataSet).value(); // the whole spectrum, never empty
        expect(approx(peak, ValueType(testFrequency), ValueType(1) / ValueType(N_mag))) << "detected test frequency mismatch";

        // plot magnitude spectrum
        std::println("\nplot magnitude spectrum for case: {}->{}", gr::meta::type_name<InType>(), gr::meta::type_name<OutType>());
        expect(gr::dataset::draw(dataSet, {.chart_width = 130UZ, .chart_height = 28UZ}, 0UZ).has_value());
    } | AllTypesToTest{};

    "FFT phase setting"_test = []<typename T>() {
        using InType  = T::InType;
        using OutType = T::OutType;

        constexpr gr::Size_t      N{64};
        const std::vector<InType> signal = generateSineSample<InType>(N, 1.f, 0.1f, 1.f);
        const auto                frame  = [&signal](FFT<InType, OutType>& block) {
            std::vector<OutType> v{OutType()};
            expect(gr::work::Status::OK == block.processBulk(signal, std::span<OutType>(v)));
            return v[0];
        };

        FFT<InType, OutType> withPhase({{"fftSize", N}});
        withPhase.init(withPhase.progress);
        const OutType on = frame(withPhase);
        expect(eq(on.size(), 4UZ));
        expect(on.signal_quantities == std::vector<std::string>{"Magnitude(FFT)", "Phase(FFT)", "Re(FFT)", "Im(FFT)"});
        expect(gr::test::eq_collections(on.signalValues(1UZ), withPhase._phaseSpectrum)) << "the second signal is the phase spectrum";
        expect(std::ranges::any_of(withPhase._phaseSpectrum, [](auto phase) { return phase != 0; })) << "the phase spectrum is computed";

        FFT<InType, OutType> withoutPhase({{"fftSize", N}, {"outputPhase", false}});
        withoutPhase.init(withoutPhase.progress);
        const OutType off = frame(withoutPhase);
        expect(dataset::checkConsistency(off, "phase off").has_value());
        expect(eq(off.size(), 3UZ));
        expect(off.signal_quantities == std::vector<std::string>{"Magnitude(FFT)", "Re(FFT)", "Im(FFT)"});
        expect(eq(off.signal_values.size(), 3UZ * withoutPhase._magnitudeSpectrum.size()));
        expect(gr::test::eq_collections(off.signalValues(0UZ), on.signalValues(0UZ))) << "the magnitude stays the first signal";
        expect(gr::test::eq_collections(off.signalValues(1UZ), on.signalValues(2UZ))) << "the real part follows the magnitude";
        expect(gr::test::eq_collections(off.signalValues(2UZ), on.signalValues(3UZ))) << "the imaginary part follows the real part";
        expect(std::ranges::all_of(withoutPhase._phaseSpectrum, [](auto phase) { return phase == 0; })) << "the phase spectrum is not computed";

        expect(gr::testing::setAndApply(withoutPhase, {{"outputPhase", true}}).empty());
        const OutType back = frame(withoutPhase);
        expect(eq(back.size(), 4UZ)) << "the next frame after the change carries the phase";
        expect(gr::test::eq_collections(back.signalValues(1UZ), on.signalValues(1UZ)));
    } | AllTypesToTest{};

    "a tone in an FFT of odd size is at its frequency in every signal"_test = [] {
        using C                      = std::complex<float>;
        constexpr std::size_t N      = 5UZ;
        constexpr float       kPhase = 0.5f;
        std::vector<C>        tone(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            tone[i] = std::polar(1.f, 2.f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(N) + kPhase);
        }

        FFT<C> block({{"fftSize", static_cast<gr::Size_t>(N)}, {"window", std::string("rectangular")}, {"sample_rate", static_cast<float>(N)}});
        block.init(block.progress);
        std::vector<gr::DataSet<float>> records(1UZ);
        expect(gr::work::Status::OK == block.processBulk(tone, std::span(records)));

        const gr::DataSet<float>& record = records[0];
        const auto                axis   = record.axisValues(0UZ);
        const auto                at     = static_cast<std::size_t>(std::ranges::distance(axis.begin(), std::ranges::find_if(axis, [](float hz) { return std::abs(hz - 1.f) < 0.01f; })));
        expect(fatal(lt(at, N))) << "the axis has the tone's 1 Hz";
        expect(approx(record.signalValues(0UZ)[at], 1.f, 1e-5f)) << "magnitude";
        expect(approx(record.signalValues(1UZ)[at], kPhase, 1e-5f)) << "phase";
        expect(approx(record.signalValues(2UZ)[at], static_cast<float>(N) * std::cos(kPhase), 1e-4f)) << "real part";
        expect(approx(record.signalValues(3UZ)[at], static_cast<float>(N) * std::sin(kPhase), 1e-4f)) << "imaginary part";
    };

    "FFT block types tests"_test = [] {
        static_assert(std::is_same_v<FFT<std::complex<float>>::value_type, float>, "output type must be float");
        static_assert(std::is_same_v<FFT<std::complex<double>>::value_type, double>, "output type must be float");
        static_assert(std::is_same_v<FFT<float>::value_type, float>, "output type must be float");
        static_assert(std::is_same_v<FFT<double>::value_type, double>, "output type must be float");
        static_assert(std::is_same_v<FFT<std::complex<float>, gr::DataSet<double>>::value_type, double>, "output type must be double");
        static_assert(std::is_same_v<FFT<float, gr::DataSet<double>>::value_type, double>, "output type must be double");
        expect(!gr::testing::initRefused<FFT<float>>({{"outputInDeg", true}, {"unwrapPhase", true}, {"signal_name", std::string("x")}, {"signal_unit", std::string("V")}, {"signal_min", -1.f}, {"signal_max", 1.f}})) << "the phase form and the signal description are taken";
    };

    "FFT flow graph example"_test = [] {
        // This test checks how the FFT block works if one creates and destroys several fft blocks in different graph flows
        using namespace boost::ut;
        using Scheduler = gr::scheduler::Simple<>;
        gr::Graph flow1;
        auto&     source1  = flow1.emplaceBlock<gr::blocks::testing::TagSource<float, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"mark_tag", false}});
        auto&     fftBlock = flow1.emplaceBlock<FFT<float>>({{"fftSize", static_cast<gr::Size_t>(16)}});
        expect(flow1.connect<"out", "in">(source1, fftBlock).has_value());
        Scheduler sched1;
        ;
        if (auto ret = sched1.exchange(std::move(flow1)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }

        // run 2 times to check potential memory problems
        for (int i = 0; i < 2; i++) {
            gr::Graph flow2;
            auto&     source2 = flow2.emplaceBlock<gr::blocks::testing::TagSource<float, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"mark_tag", false}});
            auto&     fft2    = flow2.emplaceBlock<FFT<float>>({{"fftSize", static_cast<gr::Size_t>(16)}});
            expect(flow2.connect<"out", "in">(source2, fft2).has_value());
            Scheduler sched2;
            ;
            if (auto ret = sched2.exchange(std::move(flow2)); !ret) {
                throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
            }
            expect(sched2.runAndWait().has_value());
            expect(eq(source2._nSamplesProduced, source2.settings.n_samples_max));
        }
        expect(sched1.runAndWait().has_value());
        expect(eq(source1._nSamplesProduced, source1.settings.n_samples_max));
    };

    "window function tests"_test = []<typename T>() {
        using InType  = T::InType;
        using OutType = T::OutType;

        FFT<InType, OutType> fftBlock{};

        using value_type = OutType::value_type;
        constexpr value_type tolerance{value_type(0.00001)};

        constexpr gr::Size_t N{8};
        for (const auto& [window, windowName] : magic_enum::enum_entries<gr::algorithm::window::Type>()) {
            expect(gr::testing::setAndApply(fftBlock, {{"fftSize", N}, {"window", std::string(windowName)}}).empty());

            std::vector<InType> signal(N);
            if constexpr (gr::meta::complex_like<InType>) {
                typename InType::value_type i = 0.;
                std::ranges::generate(signal.begin(), signal.end(), [&i] {
                    i = i + static_cast<typename InType::value_type>(1.);
                    return InType(i, i);
                });
            } else {
                std::iota(signal.begin(), signal.end(), 1.);
            }
            std::vector<OutType> resultingDataSets(1);
            expect(gr::work::Status::OK == fftBlock.processBulk(signal, resultingDataSets));

            expect(eq(fftBlock.settings.fftSize, N)) << std::format("<{}> equal fft size", type_name<T>());
            expect(eq(fftBlock._window.size(), N)) << std::format("<{}> equal window vector size", type_name<T>());
            expect(fftBlock.settings.window.value == window) << std::format("<{}> equal window function", type_name<T>());

            std::vector<value_type> windowFunc = gr::algorithm::window::create<value_type>(window, N).value();
            for (std::size_t i = 0; i < N; i++) {
                if constexpr (gr::meta::complex_like<InType>) {
                    const auto expValue = static_cast<value_type>(signal[i].real()) * windowFunc[i];
                    expect(approx(fftBlock._inData[i].real(), expValue, tolerance)) << std::format("<{}> equal complex.real", type_name<T>());
                    expect(approx(fftBlock._inData[i].imag(), expValue, tolerance)) << std::format("<{}> equal complex.imag", type_name<T>());
                } else {
                    const value_type expValue = static_cast<value_type>(signal[i]) * static_cast<value_type>(windowFunc[i]);
                    expect(approx(fftBlock._inData[i], expValue, tolerance)) << std::format("<{}> equal fft", type_name<T>());
                }
            }
        }
    } | AllTypesToTest{};

    "a window the transform length cannot hold, or no transform length, is refused, naming fftSize, and keeps the window in place"_test = [] {
        FFT<float> fftBlock{};
        expect(fatal(gr::testing::setAndApply(fftBlock, {{"fftSize", gr::Size_t{512U}}}).empty()));
        const std::size_t before     = fftBlock._window.size();
        const std::size_t minimumWas = fftBlock.in.min_samples;
        expect(fatal(eq(before, 512UZ)));

        // a Kaiser window needs two samples at least
        const auto refused = fftBlock.set({{"fftSize", gr::Size_t{1U}}, {"window", std::string("kaiser")}});
        expect(fatal(!refused.has_value())) << "the call is refused";
        expect(fatal(eq(refused.error().size(), 1UZ)));
        expect(eq(refused.error()[0].key, std::string("fftSize")));
        expect(eq(fftBlock._window.size(), before)) << "the window keeps its length";
        expect(eq(static_cast<std::size_t>(fftBlock.in.min_samples), minimumWas)) << "and the input keeps its minimum";

        const auto empty = fftBlock.set({{"fftSize", gr::Size_t{0U}}});
        expect(fatal(!empty.has_value())) << "the transform of no samples is refused";
        expect(fatal(eq(empty.error().size(), 1UZ)));
        expect(eq(empty.error()[0].key, std::string("fftSize")));
    };
};

int main() { /* not needed for UT */ }
