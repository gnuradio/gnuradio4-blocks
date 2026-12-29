#include <boost/ut.hpp>
#include <cmath>
#include <concepts>
#include <limits>
#include <print>
#include <random>
#include <span>
#include <string>
#include <vector>

#include <gnuradio-4.0/filter/FrequencyEstimator.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

namespace {
auto generateTestSignal = [](float trueFreq, float fs, float noise, std::size_t numSamples) {
    std::vector<float>                    samples(numSamples);
    std::mt19937                          gen(42); // Fixed seed for unit-test reproducibility
    std::uniform_real_distribution<float> dist(-0.5f, 0.5f);
    double                                phase = 0.; // in float, the rounding of the sum shifts the frequency by up to 0.05 Hz
    for (std::size_t i = 0UZ; i < numSamples; ++i) {
        phase += 2. * std::numbers::pi * static_cast<double>(trueFreq) / static_cast<double>(fs);
        samples[i] = static_cast<float>(std::sin(phase)) + noise * dist(gen);
    }
    return samples;
};

template<typename EstimatorType, typename ProcessFunc>
void testFrequencyEstimator(EstimatorType& estimator, ProcessFunc processFunc, std::span<const float> testFrequencies, float sample_rate, std::size_t numSamples, float noiseAmp, float tolerance) {
    using namespace boost::ut;

    std::vector<float> frequencyTrue;
    std::vector<float> frequencyEstimates;
    std::vector<float> deviations;

    for (float trueFreq : testFrequencies) {
        estimator.reset();

        auto samples = generateTestSignal(trueFreq, sample_rate, noiseAmp, numSamples);
        processFunc(samples, frequencyTrue, frequencyEstimates, trueFreq);
        if (frequencyEstimates.empty()) {
            continue;
        }

        float estimatedFreq = frequencyEstimates.back();
        float deviation     = std::abs(estimatedFreq - trueFreq);
        deviations.push_back(deviation);

        expect(approx(estimatedFreq, trueFreq, tolerance)) << std::format("Estimator {}: Estimated {:.6f} Hz vs true frequency {:.6f} Hz - diff: {:.6f} Hz", gr::meta::type_name<EstimatorType>(), estimatedFreq, trueFreq, estimatedFreq - trueFreq);
    }

    if (!deviations.empty()) {
        float maxDeviation = *std::ranges::max_element(deviations);
        if (maxDeviation > tolerance) {
            std::println("Frequency estimates for {} exceed tolerance of {:.6f} Hz (max deviation: {:.6f} Hz):\ntrue [Hz], estimated [Hz], deviation [Hz]", gr::meta::type_name<EstimatorType>(), tolerance, maxDeviation);
            for (std::size_t i = 0UZ; i < frequencyEstimates.size(); ++i) {
                std::println("{:.4f}, {:.4f}, {:.6f}", frequencyTrue[i], frequencyEstimates[i], std::abs(frequencyEstimates[i] - frequencyTrue[i]));
            }
        } else {
            std::println("{:100} - max deviation: {:.6f} Hz vs. tolerance: {:.6f} Hz", gr::meta::type_name<EstimatorType>(), maxDeviation, tolerance);
        }
    } else {
        std::println("No frequency estimates were generated for {}.", gr::meta::type_name<EstimatorType>());
    }
}

} // namespace

const boost::ut::suite<"FrequencyEstimatorTests"> FrequencyEstimatorTests = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::filter;

    constexpr static std::array<float, 3> testFrequencies{49.9f, 50.0f, 51.0f};

    "Frequency Estimator - Time Domain"_test = [] {
        constexpr float       sample_rate = 1000.0f; // 1 kHz sampling - 20x oversampling for 50 Hz
        constexpr std::size_t numSamples  = 128UZ;   // ~6.4 periods at 50 Hz, sufficient for 3-period averaging
        constexpr float       noiseAmp    = 0.01f;   // 1% noise - typical for clean power systems
        constexpr float       tolerance   = 0.03f;   // 30 mHz tolerance - meets grid monitoring requirements

        FrequencyEstimatorTimeDomain<float> estimator;
        expect(estimator.set({{"sample_rate", sample_rate}, {"n_periods", 3U}, {"f_min", 45.f}, {"f_expected", 50.f}, {"f_max", 55.f}}).has_value());
        estimator.reset();

        // processing function using processOne
        auto processFunc = [&estimator](const std::vector<float>& samples, std::vector<float>& frequencyTrue, std::vector<float>& frequencyEstimates, float trueFreq) {
            for (const auto& sample : samples) {
                float freqEstimate = estimator.processOne(sample);
                frequencyTrue.push_back(trueFreq);
                frequencyEstimates.push_back(freqEstimate);
            }
        };

        testFrequencyEstimator(estimator, processFunc, testFrequencies, sample_rate, numSamples, noiseAmp, tolerance);
    };

    "Frequency Estimator - Time Domain refuses a lowpass it cannot design and names f_max"_test = [] {
        FrequencyEstimatorTimeDomain<float> estimator;
        expect(fatal(estimator.set({{"sample_rate", 1000.f}, {"f_max", 55.f}}).has_value()));

        // a NaN passes the comparison with the sample rate and reaches the design, which refuses it
        const auto notANumber = estimator.set({{"f_max", std::numeric_limits<float>::quiet_NaN()}});
        expect(fatal(!notANumber.has_value()));
        expect(fatal(eq(notANumber.error().size(), 1UZ)));
        expect(eq(notANumber.error()[0].key, std::string("f_max")));
    };

    "Frequency Estimator - Time Domain Decimating"_test = [] {
        constexpr float       sample_rate = 1000.0f; // 1 kHz sampling
        constexpr std::size_t numSamples  = 1280UZ;  // Multiple of expected chunk size (128 * 10)
        constexpr float       noiseAmp    = 0.01f;   // 1% noise level
        constexpr float       tolerance   = 0.03f;   // 30 mHz tolerance

        FrequencyEstimatorTimeDomainDecimating<float> estimator;
        expect(estimator.set({{"sample_rate", sample_rate}, {"n_periods", 3U}, {"f_min", 45.f}, {"f_expected", 50.f}, {"f_max", 55.f}}).has_value());
        estimator.reset();

        // processing function using processBulk
        auto processFunc = [&estimator](const std::vector<float>& samples, std::vector<float>& frequencyTrue, std::vector<float>& frequencyEstimates, float trueFreq) {
            std::size_t chunkSize = estimator.input_chunk_size;
            std::size_t numChunks = samples.size() / chunkSize;

            for (std::size_t i = 0UZ; i < numChunks; ++i) {
                std::span<const float> inputChunk(samples.data() + i * chunkSize, chunkSize);
                float                  outputFrequency;
                std::span<float>       outputChunk(&outputFrequency, 1);
                expect(estimator.processBulk(inputChunk, outputChunk) == work::Status::OK);
                frequencyTrue.push_back(trueFreq);
                frequencyEstimates.push_back(outputFrequency);
            }
        };

        testFrequencyEstimator(estimator, processFunc, testFrequencies, sample_rate, numSamples, noiseAmp, tolerance);
    };

    "Frequency Estimator - Frequency Domain"_test = [] {
        constexpr float       sample_rate = 1000.0f; // 1 kHz sampling
        constexpr std::size_t numSamples  = 4100UZ;  // Slightly more than 4096 FFT size for settling
        constexpr float       noiseAmp    = 0.01f;   // 1% noise level
        // the FFT bins are 0.244 Hz apart; without the interpolation 49.9 Hz is 0.095 Hz off
        constexpr float tolerance = 0.03f;

        FrequencyEstimatorFrequencyDomain<float> estimator;
        expect(estimator.set({{"sample_rate", sample_rate}, {"f_min", 45.f}, {"f_expected", 50.f}, {"f_max", 55.f}, {"min_fft_size", 4096U}}).has_value());
        estimator.reset();

        // Processing function using processOne
        auto processFunc = [&estimator](const std::vector<float>& samples, std::vector<float>& frequencyTrue, std::vector<float>& frequencyEstimates, float trueFreq) {
            std::size_t i = 0UZ;
            for (const auto& sample : samples) {
                float freqEstimate = estimator.processOne(sample);
                if (i > estimator.settings.min_fft_size) {
                    frequencyTrue.push_back(trueFreq);
                    frequencyEstimates.push_back(freqEstimate);
                }
                ++i;
            }
        };

        testFrequencyEstimator(estimator, processFunc, testFrequencies, sample_rate, numSamples, noiseAmp, tolerance);
    };

    // The registry entry is generated from each registration's own argument pack, so a graph that names
    // one of these blocks gets that instantiation; the public alias has to expand to the same one for the
    // two to be one block rather than two types sharing a name.
    static_assert(std::same_as<FrequencyEstimatorTimeDomainDecimating<float>, FrequencyEstimatorTimeDomain<float, gr::BackwardTagPropagation, gr::Resampling<10U>>>);
    static_assert(std::same_as<FrequencyEstimatorFrequencyDomainDecimating<float>, FrequencyEstimatorFrequencyDomain<float, gr::BackwardTagPropagation, gr::Resampling<10U>>>);

    "Frequency Estimator - Frequency Domain Decimating"_test = [] {
        constexpr float       sample_rate = 1000.0f; // 1 kHz sampling
        constexpr std::size_t numSamples  = 40960UZ; // 10x FFT size for multiple chunks
        constexpr float       noiseAmp    = 0.01f;   // 1% noise level
        constexpr float       tolerance   = 0.03f;   // as in the case above

        FrequencyEstimatorFrequencyDomainDecimating<float> estimator;
        expect(estimator.set({{"sample_rate", sample_rate}, {"f_min", 45.f}, {"f_expected", 50.f}, {"f_max", 55.f}, {"min_fft_size", 4096U}, {"input_chunk_size", 4096U}}).has_value());
        estimator.reset();

        auto processFunc = [&estimator](const std::vector<float>& samples, std::vector<float>& frequencyTrue, std::vector<float>& frequencyEstimates, float trueFreq) {
            std::size_t chunkSize = estimator.input_chunk_size;
            std::size_t numChunks = samples.size() / chunkSize;

            for (std::size_t i = 0UZ; i < numChunks; ++i) {
                std::span<const float> inputChunk(samples.data() + i * chunkSize, chunkSize);
                float                  outputFrequency;
                std::span<float>       outputChunk(&outputFrequency, 1);
                expect(estimator.processBulk(inputChunk, outputChunk) == work::Status::OK);
                frequencyTrue.push_back(trueFreq);
                frequencyEstimates.push_back(outputFrequency);
            }
        };

        testFrequencyEstimator(estimator, processFunc, testFrequencies, sample_rate, numSamples, noiseAmp, tolerance);
    };
};

auto generateIQTestSignals(float freq, float fs, float ampRatio, float phaseShift, float dcOffset, float noise, std::size_t numSamples) {
    std::vector<float>                    ref(numSamples), resp(numSamples);
    std::mt19937                          gen(42);
    std::uniform_real_distribution<float> dist(-0.5f, 0.5f);

    const float omega = 2.f * std::numbers::pi_v<float> * freq / fs;
    for (std::size_t i = 0UZ; i < numSamples; ++i) {
        const float t = static_cast<float>(i);
        ref[i]        = std::sin(omega * t) + dcOffset + noise * dist(gen);
        resp[i]       = ampRatio * std::sin(omega * t + phaseShift) + dcOffset + noise * dist(gen);
    }
    return std::make_pair(ref, resp);
}

const boost::ut::suite<"IQDemodulator"> iqDemodulatorTests = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::filter;

    // test parameters: {carrier_freq, sample_rate} - must satisfy Nyquist: freq < fs/2
    struct TestCase {
        float freq;
        float fs;
    };

    "IQDemodulator basic amplitude/phase extraction"_test = [] {
        "frequency sweep"_test =
            [](TestCase tc) {
                "phase unit"_test = [tc](PhaseUnit phaseUnit) {
                    const float           fs         = tc.fs;
                    const float           freq       = tc.freq;
                    constexpr float       ampRatio   = 0.8f;  // response 80% of reference
                    constexpr float       phaseShift = 0.5f;  // ~28.6 degrees leading
                    constexpr float       dcOffset   = 0.1f;  // 10% DC offset
                    constexpr float       noise      = 0.01f; // 1% noise
                    constexpr std::size_t chunkSize  = 512U;  // not the default of the type, 1024
                    constexpr std::size_t numChunks  = 200U;
                    constexpr std::size_t numSamples = chunkSize * numChunks;
                    const bool            invert     = phaseUnit == PhaseUnit::degrees; // degrees run with the phase inverted

                    auto [refSignal, respSignal] = generateIQTestSignals(freq, fs, ampRatio, phaseShift, dcOffset, noise, numSamples);

                    IQDemodulator<float, Resampling<1024U, 1U, false>> demod;
                    expect(demod.set({{"sample_rate", fs}, {"f_high_pass", 100.f}, {"f_low_pass", 10000.f}, {"phase_unit", std::string(gr::meta::enumName(phaseUnit).value_or(""))}, {"invert_phase", invert}, {"input_chunk_size", static_cast<gr::Size_t>(chunkSize)}}).has_value());
                    demod.start();

                    std::vector<float> ampOut(numChunks);
                    std::vector<float> phaseOut(numChunks);
                    std::vector<float> freqOut(numChunks);

                    auto status = demod.processBulk(std::span{refSignal}, std::span{respSignal}, std::span{ampOut}, std::span{phaseOut}, std::span{freqOut});
                    expect(status == work::Status::OK);

                    constexpr std::size_t settleChunks = 40UZ; // skip the first 40 outputs to allow HP and LP to settle
                    float                 ampSum       = 0.f;
                    float                 phaseSum     = 0.f;
                    float                 freqSum      = 0.f;
                    std::size_t           count        = 0UZ;
                    for (std::size_t i = settleChunks; i < numChunks; ++i) {
                        ampSum += ampOut[i];
                        phaseSum += phaseOut[i];
                        freqSum += freqOut[i];
                        ++count;
                    }
                    const float ampMean   = ampSum / static_cast<float>(count);
                    const float phaseMean = phaseSum / static_cast<float>(count);
                    const float freqMean  = freqSum / static_cast<float>(count);

                    // tolerances: amplitude within 5%, phase within 0.1 rad (~6 deg), frequency within 5%
                    expect(approx(ampMean, ampRatio, 0.05f)) << std::format("amplitude deviation: {} vs. expected {}", ampMean, ampRatio);
                    if (phaseUnit == PhaseUnit::degrees) {
                        const float expectedDeg = -phaseShift * 180.f / std::numbers::pi_v<float>;
                        expect(approx(phaseMean, expectedDeg, 3.0f)) << std::format("phase deviation: {}° vs. expected {}°", phaseMean, expectedDeg);
                    } else {
                        expect(approx(phaseMean, phaseShift, 0.1f)) << std::format("phase deviation: {} rad vs. expected {} rad", phaseMean, phaseShift);
                    }
                    expect(approx(freqMean, freq, 0.05f * freq)) << std::format("frequency deviation: {} vs. expected {}", freqMean, freq);
                } | std::vector{PhaseUnit::radians, PhaseUnit::degrees};
            } |
            std::vector<TestCase>{
                {100e3f, 1e6f},  // 100 kHz carrier at 1 MHz sample rate (10x oversampling)
                {5e6f, 62.5e6f}, // 5 MHz carrier at 62.5 MHz sample rate (12.5x oversampling)
                {200e3f, 1e6f}   // 200 kHz carrier at 1 MHz sample rate (5x oversampling)
            };
    };

    "IQDemodulator zero/near-zero amplitude inputs"_test = [] {
        // simulates ADC failure mode or disconnected signal
        constexpr float       fs         = 1e6f;
        constexpr std::size_t chunkSize  = 256U;
        constexpr std::size_t numChunks  = 50U;
        constexpr std::size_t numSamples = chunkSize * numChunks;

        // generate zero-amplitude signals
        std::vector<float> ref(numSamples, 0.f);
        std::vector<float> resp(numSamples, 0.f);

        IQDemodulator<float, Resampling<256U, 1U, false>> demod;
        expect(demod.set({{"sample_rate", fs}, {"f_high_pass", 100.f}, {"f_low_pass", 10000.f}, {"input_chunk_size", static_cast<gr::Size_t>(chunkSize)}}).has_value());
        demod.start();

        std::vector<float> ampOut(numChunks), phaseOut(numChunks), freqOut(numChunks);
        auto               status = demod.processBulk(ref, resp, ampOut, phaseOut, freqOut);
        expect(status == work::Status::OK);

        const auto finite = [](float v) { return std::isfinite(v); };
        expect(std::ranges::all_of(ampOut, [](float v) { return v == 0.f; })) << "the amplitude is zero without a signal";
        expect(std::ranges::all_of(phaseOut, finite)) << "the phase is finite";
        expect(std::ranges::all_of(freqOut, finite)) << "the frequency is finite";
    };

    "IQDemodulator frequency sweep 0.1-5 MHz"_test = [](DerivativeMethod derivative_method) {
        constexpr float       fs           = 62.5e6f; // 62.5 MHz sample rate
        constexpr float       f_start      = 0.1e6f;  // 0.1 MHz start
        constexpr float       f_end        = 5.0e6f;  // 5 MHz end
        constexpr float       sweepTime    = 0.02f;   // 20 ms sweep
        constexpr float       ampRatio     = 0.85f;   // response amplitude
        constexpr float       phaseShift   = 0.4f;    // phase shift (radians)
        constexpr float       noise        = 0.01f;   // 1% noise
        constexpr std::size_t chunkSize    = 1024U;
        constexpr std::size_t numSamples   = static_cast<std::size_t>(fs * sweepTime);
        constexpr std::size_t numChunks    = numSamples / chunkSize;
        constexpr std::size_t settleChunks = 20UZ; // ~0.33 ms settling

        std::mt19937                          gen(42);
        std::uniform_real_distribution<float> dist(-0.5f, 0.5f);

        // generate linear frequency sweep with noise
        std::vector<float> refSignal(numSamples), respSignal(numSamples);
        std::vector<float> trueFreq(numChunks); // true frequency at each chunk

        float phase = 0.f;
        for (std::size_t i = 0UZ; i < numSamples; ++i) {
            const float t     = static_cast<float>(i) / fs;
            const float freq  = f_start + (f_end - f_start) * t / sweepTime; // linear chirp
            const float omega = 2.f * std::numbers::pi_v<float> * freq;

            phase += omega / fs; // instantaneous phase increment
            if (phase > 2.f * std::numbers::pi_v<float>) {
                phase -= 2.f * std::numbers::pi_v<float>;
            }

            refSignal[i]  = std::sin(phase) + noise * dist(gen);
            respSignal[i] = ampRatio * std::sin(phase + phaseShift) + noise * dist(gen);

            // record true frequency at chunk boundaries
            if (i % chunkSize == 0 && i / chunkSize < numChunks) {
                trueFreq[i / chunkSize] = freq;
            }
        }

        IQDemodulator<float, Resampling<1024U, 1U, false>> demod;
        expect(demod.set({{"sample_rate", fs}, {"f_high_pass", 1000.f}, {"f_low_pass", 10000.f}, {"input_chunk_size", static_cast<gr::Size_t>(chunkSize)}, {"derivative_method", std::string(gr::meta::enumName(derivative_method).value_or(""))}}).has_value()); // low HP for 0.1 MHz carrier; 10 kHz LP bandwidth
        demod.start();

        std::vector<float> ampOut(numChunks), phaseOut(numChunks), freqOut(numChunks);
        auto               status = demod.processBulk(refSignal, respSignal, ampOut, phaseOut, freqOut);
        expect(status == work::Status::OK);

        // compute statistics after settling
        float       ampSum = 0.f, ampMin = std::numeric_limits<float>::max(), ampMax = std::numeric_limits<float>::lowest();
        float       phaseSum   = 0.f;
        float       freqErrMax = 0.f, freqErrSum = 0.f;
        std::size_t count = 0UZ;

        for (std::size_t i = settleChunks; i < numChunks; ++i) {
            ampSum += ampOut[i];
            ampMin = std::min(ampMin, ampOut[i]);
            ampMax = std::max(ampMax, ampOut[i]);

            phaseSum += phaseOut[i];

            // frequency error (relative to true instantaneous frequency)
            const float freqErr = std::abs(freqOut[i] - trueFreq[i]);
            freqErrSum += freqErr;
            freqErrMax = std::max(freqErrMax, freqErr);
            ++count;
        }

        const float ampMean     = ampSum / static_cast<float>(count);
        const float phaseMean   = phaseSum / static_cast<float>(count);
        const float freqErrMean = freqErrSum / static_cast<float>(count);

        // amplitude should track input ratio within 10%
        expect(approx(ampMean, ampRatio, 0.1f)) << "sweep amplitude mean:" << ampMean;
        expect(ampMin > 0.6f * ampRatio) << "sweep amplitude min:" << ampMin;
        expect(ampMax < 1.4f * ampRatio) << "sweep amplitude max:" << ampMax;

        // phase should track within 0.05 rad (~3°); a derivative delay one sample too short gives 0.18 rad
        expect(approx(phaseMean, phaseShift, 0.05f)) << "sweep phase mean:" << phaseMean;

        // frequency tracking: all methods should achieve similar accuracy after gain correction
        const float f_center = (f_start + f_end) / 2.f;
        expect(freqErrMean < 0.02f * f_center) << "sweep freq mean error:" << freqErrMean;
        expect(freqErrMax < 0.05f * f_center) << "sweep freq max error:" << freqErrMax;
    } | std::vector<DerivativeMethod>{DerivativeMethod::symmetric_difference, DerivativeMethod::savitzky_golay5, DerivativeMethod::savitzky_golay7};

    "a block type that fixes the derivative method refuses another"_test = [] {
        IQDemodulatorFixed<float, DerivativeMethod::savitzky_golay5> demod;
        expect(demod.settings.derivative_method == DerivativeMethod::savitzky_golay5);
        const auto refused = gr::testing::setAndApply(demod, {{"derivative_method", std::string("symmetric_difference")}});
        expect(fatal(eq(refused.size(), 1UZ)));
        expect(eq(std::string(refused.front().key), std::string("derivative_method")));
    };
};

int main() { return 0; /* not needed for UT */ }
