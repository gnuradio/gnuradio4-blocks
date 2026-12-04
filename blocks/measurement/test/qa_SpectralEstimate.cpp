#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <print>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <boost/ut.hpp>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetAxis.hpp>
#include <gnuradio-4.0/measurement/SpectralEstimate.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

namespace qa_spectral {

using gr::blocks::measurement::Spectrogram;
using gr::blocks::measurement::WelchPsd;
using CF = std::complex<float>;

constexpr std::size_t kFft        = 256UZ;
constexpr float       kSampleRate = 48000.f;

/// Emits a fixed sequence in bursts of a stated size, then ends the stream.
template<typename T>
struct BurstSource : gr::Block<BurstSource<T>> {
    gr::PortOut<T> out;

    std::vector<T> samples{};
    std::size_t    burst = 4096UZ;
    std::size_t    at    = 0UZ;

    GR_MAKE_REFLECTABLE(BurstSource, out);

    [[nodiscard]] gr::work::Status processBulk(gr::OutputSpanLike auto& outSpan) {
        if (at >= samples.size()) {
            outSpan.publish(0UZ);
            this->requestStop();
            return gr::work::Status::DONE;
        }
        const std::size_t take = std::min({burst, samples.size() - at, outSpan.size()});
        std::copy_n(samples.begin() + static_cast<std::ptrdiff_t>(at), take, outSpan.begin());
        at += take;
        outSpan.publish(take);
        return gr::work::Status::OK;
    }
};

/// Keeps every record of a run.
struct RecordSink : gr::Block<RecordSink> {
    gr::PortIn<gr::DataSet<float>, gr::Async> in;

    std::vector<gr::DataSet<float>> records{};

    GR_MAKE_REFLECTABLE(RecordSink, in);

    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& inSpan) {
        records.insert(records.end(), inSpan.begin(), inSpan.end());
        std::ignore = inSpan.consume(inSpan.size());
        return gr::work::Status::OK;
    }
};

/// Takes one record on every `period`-th call. A period above one is a consumer slower than the block under test.
struct SlowSink : gr::Block<SlowSink> {
    gr::PortIn<gr::DataSet<float>, gr::Async> in;

    std::size_t                     period = 1UZ;
    std::size_t                     calls  = 0UZ;
    std::vector<gr::DataSet<float>> records{};

    GR_MAKE_REFLECTABLE(SlowSink, in);

    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& inSpan) {
        ++calls;
        if (inSpan.size() == 0UZ || calls % period != 0UZ) {
            std::ignore = inSpan.consume(0UZ);
            return gr::work::Status::INSUFFICIENT_INPUT_ITEMS;
        }
        records.push_back(inSpan[0UZ]);
        std::ignore = inSpan.consume(1UZ);
        return gr::work::Status::OK;
    }
};

[[nodiscard]] std::vector<CF> tone(std::size_t count, double binsPerFft, std::size_t fftSize, float amplitude = 1.f) {
    std::vector<CF>  data(count);
    constexpr double twoPi = 2. * std::numbers::pi;
    for (std::size_t k = 0UZ; k < count; ++k) {
        const double phase = twoPi * binsPerFft * static_cast<double>(k) / static_cast<double>(fftSize);
        data[k]            = CF(amplitude * static_cast<float>(std::cos(phase)), amplitude * static_cast<float>(std::sin(phase)));
    }
    return data;
}

/// @brief Seeded standard normal pairs, the parts of a complex white-noise sample.
struct GaussianNoise {
    std::uint64_t state = 0x243f6a8885a308d3ULL;

    [[nodiscard]] double uniform() {
        state ^= state << 13U;
        state ^= state >> 7U;
        state ^= state << 17U;
        return (static_cast<double>(state >> 11U) + 0.5) / static_cast<double>(1ULL << 53U);
    }

    [[nodiscard]] CF operator()() {
        const double radius = std::sqrt(-2. * std::log(uniform()));
        const double angle  = 2. * std::numbers::pi * uniform();
        return CF(static_cast<float>(radius * std::cos(angle)), static_cast<float>(radius * std::sin(angle)));
    }
};

[[nodiscard]] double metaNumber(const gr::DataSet<float>& record, std::string_view key, double fallback = -1.) {
    if (record.meta_information.empty()) {
        return fallback;
    }
    const auto& map = record.meta_information[0UZ];
    const auto  it  = map.find(std::pmr::string(key));
    if (it == map.end()) {
        return fallback;
    }
    if (const auto* asU64 = it->second.template get_if<std::uint64_t>()) {
        return static_cast<double>(*asU64);
    }
    if (const auto* asFloat = it->second.template get_if<float>()) {
        return static_cast<double>(*asFloat);
    }
    if (const auto* asDouble = it->second.template get_if<double>()) {
        return *asDouble;
    }
    return fallback;
}

[[nodiscard]] std::string metaString(const gr::DataSet<float>& record, std::string_view key) {
    if (record.meta_information.empty()) {
        return {};
    }
    const auto it = record.meta_information[0UZ].find(std::pmr::string(key));
    if (it == record.meta_information[0UZ].end() || !it->second.is_string()) {
        return {};
    }
    return it->second.value_or(std::string());
}

/// @brief Stages `changes` on a started block and applies them. Returns each key the spectral estimate block refused or failed, with its reason.
template<typename TBlock>
[[nodiscard]] gr::property_map refusedByLimits(TBlock& block, gr::property_map changes) {
    gr::property_map refused;
    for (const gr::settings::Rejection& entry : gr::testing::setAndApply(block, std::move(changes))) {
        refused.insert_or_assign(gr::property_map::key_type{entry.key}, entry.reason);
    }
    return refused;
}

/// @brief Initializes a block's settings and starts it, as a scheduler does before the first work call.
template<typename TBlock>
void startBlock(TBlock& block) {
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    block.start();
}

/// @brief Runs one source-through-block-into-sink graph and returns the records the sink took.
template<typename TBlock, typename T>
[[nodiscard]] std::vector<gr::DataSet<float>> collect(gr::property_map settings, std::vector<T> samples, std::size_t burst) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<BurstSource<T>>();
    auto&     block  = graph.emplaceBlock<TBlock>(std::move(settings));
    auto&     sink   = graph.emplaceBlock<RecordSink>();
    source.samples   = std::move(samples);
    source.burst     = burst;

    if (!graph.connect<"out", "in">(source, block).has_value() || !graph.connect<"out", "in">(block, sink).has_value()) {
        return {};
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value()) {
        return {};
    }
    std::ignore = scheduler.runAndWait(); // the source ends the stream
    return sink.records;
}

/// @brief Runs a stream through `TBlock` into a sink that takes one record on every `period`-th call, and returns the
/// number of records the sink took.
template<typename TBlock>
[[nodiscard]] std::size_t recordsBehindSlowSink(gr::property_map settings, std::vector<CF> samples, std::size_t period) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<BurstSource<CF>>();
    auto&     block  = graph.emplaceBlock<TBlock>(std::move(settings));
    auto&     sink   = graph.emplaceBlock<SlowSink>();
    source.samples   = std::move(samples);
    sink.period      = period;

    if (!graph.connect<"out", "in">(source, block).has_value() || !graph.connect<"out", "in">(block, sink).has_value()) {
        return 0UZ;
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value()) {
        return 0UZ;
    }
    std::ignore = scheduler.runAndWait();
    return sink.records.size();
}

/// @brief The variance of a record's bins over the square of their mean. For white noise the bins are independent
/// draws of one distribution, and the figure is the estimator's relative variance.
[[nodiscard]] double relativeVariance(const gr::DataSet<float>& record) {
    const auto& values = record.signal_values;
    double      mean   = 0.;
    for (const float value : values) {
        mean += static_cast<double>(value);
    }
    mean /= static_cast<double>(values.size());

    double variance = 0.;
    for (const float value : values) {
        const double deviation = static_cast<double>(value) - mean;
        variance += deviation * deviation;
    }
    variance /= static_cast<double>(values.size() - 1UZ);
    return variance / (mean * mean);
}

} // namespace qa_spectral

const boost::ut::suite<"SpectralEstimate"> spectralTests = [] {
    using namespace boost::ut;
    using namespace qa_spectral;

    // A full-scale tone on bin 32 under a Kaiser window. The density at the peak times the stated noise bandwidth is
    // the tone's power, and so is the density summed over the band.
    "a record states a tone's power, its axis and the settings that made it"_test = [] {
        const auto check = []<typename T>(const std::vector<T>& samples, double power, bool onePerCall) {
            const gr::property_map settings{{"fft_size", gr::Size_t{kFft}}, {"n_averages", gr::Size_t{4U}}, {"overlap", 0.5}, {"sample_rate", kSampleRate}, {"window", std::string("kaiser")}, {"window_param", 6.76f}, {"center_frequency", 435.5e6}, {"one_record_per_call", onePerCall}};
            const auto             records  = collect<WelchPsd<T>, T>(settings, samples, 4096UZ);
            const bool             oneSided = std::is_same_v<T, float>;
            const std::size_t      bins     = oneSided ? kFft / 2UZ + 1UZ : kFft;
            const double           binWidth = static_cast<double>(kSampleRate) / static_cast<double>(kFft);
            expect(fatal(ge(records.size(), 2UZ)));
            for (const auto& record : records) {
                expect(fatal(eq(record.signal_values.size(), bins) && eq(record.axis_values.at(0UZ).size(), bins)));
                const auto&  axis = record.axis_values[0UZ];
                const auto   peak = static_cast<std::size_t>(std::ranges::max_element(record.signal_values) - record.signal_values.begin());
                const double sum  = std::accumulate(record.signal_values.begin(), record.signal_values.end(), 0.);
                expect(approx(gr::dataset::axisCast<double>(axis[peak]), 32. * binWidth, 1e-2)) << "the tone's frequency on the axis";
                expect(approx(gr::dataset::axisCast<double>(axis.front()), oneSided ? 0. : -0.5 * static_cast<double>(kSampleRate), 1e-2));
                expect(approx(gr::dataset::axisCast<double>(axis[1UZ] - axis[0UZ]), binWidth, 1e-2));
                expect(approx(sum * binWidth, power, 1e-3 * power)) << "the band holds the tone's power";
                expect(approx(static_cast<double>(record.signal_values[peak]) * metaNumber(record, "enbw_bins") * binWidth, power, 3e-3 * power)) << "and so does the peak, through the noise bandwidth";
                expect(approx(metaNumber(record, "overlap"), 0.5, 1e-9));
                expect(eq(metaNumber(record, "fft_size"), static_cast<double>(kFft)));
                expect(eq(metaNumber(record, "sample_rate"), static_cast<double>(kSampleRate)));
                expect(eq(metaNumber(record, "center_frequency"), 435.5e6));
                expect(approx(metaNumber(record, "window_param"), 6.76, 1e-5));
                expect(approx(metaNumber(record, "enbw_bins"), 1.55087, 1e-4)) << "N sum(w^2)/sum(w)^2 at beta 6.76";
                expect(eq(metaString(record, "window"), std::string("kaiser")));
                expect(eq(metaString(record, "level_reference"), std::string("unit power")));
                expect(eq(record.axis_units.at(0UZ), std::string("Hz")) && eq(record.signal_units.at(0UZ), std::string("1/Hz")));
            }
            expect(eq(metaNumber(records.front(), "n_averaged"), 4.) && eq(metaNumber(records.front(), "sample_start"), 0.));
        };
        const std::vector<CF> samples = tone(kFft * 16UZ, 32., kFft);
        std::vector<float>    real(samples.size());
        std::ranges::transform(samples, real.begin(), [](CF sample) { return sample.real(); });
        for (const bool onePerCall : {true, false}) {
            check(samples, 1., onePerCall);
            check(real, 0.5, onePerCall);
        }
    };

    "a window parameter outside the window's range is refused"_test = [] {
        const auto refused = [](gr::property_map settings) {
            settings.insert({std::pmr::string("sample_rate"), gr::pmt::Value(kSampleRate)});
            WelchPsd<CF> block(std::move(settings));
            if (const auto first = block.check({}); !first.has_value()) {
                throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
            }
        };
        expect(throws([&] { refused({{"window", std::string("gaussian")}, {"window_param", 0.9f}}); })) << "a Gaussian sigma is a fraction of the half-length";
        expect(throws([&] { refused({{"window", std::string("tukey")}, {"window_param", 2.0f}}); })) << "a Tukey alpha is a fraction";
        expect(throws([&] { refused({{"window", std::string("kaiser")}, {"window_param", -1.0f}}); })) << "a Kaiser beta is not negative";
        expect(nothrow([&] { refused({{"window", std::string("hann")}, {"window_param", 3.0f}}); })) << "a window without a parameter ignores one, as the library does";
    };

    "settings that cannot describe a measurement are refused"_test = [] {
        const auto refused = [](gr::property_map settings) {
            settings.insert({std::pmr::string("sample_rate"), gr::pmt::Value(kSampleRate)});
            WelchPsd<CF> block(std::move(settings));
            if (const auto first = block.check({}); !first.has_value()) {
                throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
            }
        };
        expect(throws([&] { refused({{"mode", std::string("median")}}); })) << "a mode the accumulation has no rule for";
        expect(throws([&] { refused({{"window", std::string("Gaussian2")}}); })) << "a window the vocabulary has no name for";

        // values outside the declared limits
        const std::vector<std::pair<gr::property_map, std::string_view>> outside{
            {{{"fft_size", gr::Size_t{100U}}}, "a transform length that is not a power of two"},
            {{{"fft_size", gr::Size_t{32U}}}, "below the stated floor"},
            {{{"overlap", 1.0}}, "a segment cannot wholly overlap its successor"},
            {{{"overlap", -0.1}}, "a negative overlap"},
            {{{"n_averages", gr::Size_t{0U}}}, "no segment to average"},
            {{{"sample_rate", 0.f}}, "a rate of zero"},
            {{{"sample_rate", -48000.f}}, "a negative rate"},
            {{{"sample_rate", std::numeric_limits<float>::quiet_NaN()}}, "a rate that is not a number"},
        };
        for (const auto& [setting, what] : outside) {
            WelchPsd<CF> block(gr::property_map{});
            startBlock(block);
            expect(!block.set(setting).has_value()) << what << ": set() refuses it at the call";
            expect(eq(refusedByLimits(block, setting).size(), 1UZ)) << what << ": the limits refuse a staged one";
            expect(eq(block.settings.fft_size.value, gr::Size_t{1024U}) && eq(block.settings.overlap.value, 0.5) && eq(block.settings.n_averages.value, gr::Size_t{16U}) && eq(block.settings.sample_rate.value, 1.f)) << what << ": the members keep the accepted values";
        }
        Spectrogram<CF> rows(gr::property_map{});
        startBlock(rows);
        expect(refusedByLimits(rows, {{"sample_rate", std::numeric_limits<float>::quiet_NaN()}}).contains("sample_rate")) << "the spectrogram's limits refuse a rate that is not a number too";
    };

    "halving n_averages doubles the estimator variance, within an envelope"_test = [] {
        // For white noise, the average of n independent periodograms has a per-bin variance of mean^2 / n. The ratio
        // between 32 and 64 averages is 2. The segments do not overlap and are independent. The test prints the
        // measured ratio and bounds it.
        GaussianNoise   noise;
        std::vector<CF> samples(kFft * 64UZ * 4UZ);
        std::ranges::generate(samples, [&noise] { return noise(); });

        const auto measure = [&samples](gr::Size_t averages) {
            const gr::property_map settings{{"fft_size", gr::Size_t{kFft}}, {"n_averages", averages}, {"overlap", 0.0}, {"sample_rate", kSampleRate}};
            const auto             records = collect<WelchPsd<CF>, CF>(settings, samples, 4096UZ);
            double                 total   = 0.;
            std::size_t            counted = 0UZ;
            for (const auto& record : records) {
                if (metaNumber(record, "n_averaged") == static_cast<double>(averages)) { // whole records only, not the flush
                    total += relativeVariance(record);
                    ++counted;
                }
            }
            return counted == 0UZ ? 0. : total / static_cast<double>(counted);
        };

        const double at64  = measure(64U);
        const double at32  = measure(32U);
        const double ratio = at32 / at64;
        std::println("relative estimator variance {:.5f} at 64 averages, {:.5f} at 32, ratio {:.3f} (nominal 1/64, 1/32, 2)", at64, at32, ratio);

        expect(at64 > 0. && at32 > 0.) << "both settings produce whole records";
        expect(ratio > 1.5 && ratio < 2.7) << "the variance envelope is a factor of two, measured " << ratio;
    };

    "max_hold keeps the largest density each bin reached, never the average"_test = [] {
        // Four tone segments and four silent ones, at overlap 0. Every tone segment holds the same samples. The hold
        // keeps one tone segment's density, and the mean halves it.
        std::vector<CF> samples = tone(kFft * 8UZ, 32., kFft);
        std::fill(samples.begin() + static_cast<std::ptrdiff_t>(kFft * 4UZ), samples.end(), CF{});

        const gr::property_map meanSettings{{"fft_size", gr::Size_t{kFft}}, {"n_averages", gr::Size_t{8U}}, {"overlap", 0.0}, {"sample_rate", kSampleRate}, {"mode", std::string("mean")}};
        const gr::property_map holdSettings{{"fft_size", gr::Size_t{kFft}}, {"n_averages", gr::Size_t{8U}}, {"overlap", 0.0}, {"sample_rate", kSampleRate}, {"mode", std::string("max_hold")}};
        const gr::property_map oneSettings{{"fft_size", gr::Size_t{kFft}}, {"n_averages", gr::Size_t{1U}}, {"overlap", 0.0}, {"sample_rate", kSampleRate}};

        const auto meanRecords = collect<WelchPsd<CF>, CF>(meanSettings, samples, 4096UZ);
        const auto holdRecords = collect<WelchPsd<CF>, CF>(holdSettings, samples, 4096UZ);
        const auto oneRecords  = collect<WelchPsd<CF>, CF>(oneSettings, samples, 4096UZ);
        expect(meanRecords.size() == 1UZ && holdRecords.size() == 1UZ && !oneRecords.empty()) << fatal;

        const float meanPeak = *std::ranges::max_element(meanRecords.front().signal_values);
        const float holdPeak = *std::ranges::max_element(holdRecords.front().signal_values);
        const float onePeak  = *std::ranges::max_element(oneRecords.front().signal_values);
        expect(eq(holdPeak, onePeak)) << "the hold's peak is one tone segment's peak";
        expect(std::abs(meanPeak / holdPeak - 0.5f) < 1e-5f) << "and the mean over four tone and four silent segments is half of it, measured " << meanPeak / holdPeak;
        expect(eq(metaString(meanRecords.front(), "mode"), std::string("mean")) && eq(metaString(holdRecords.front(), "mode"), std::string("max_hold")));

        const std::vector<CF> once = samples;
        samples.insert(samples.end(), once.begin(), once.end()); // a second record
        samples[kFft + 10UZ] = CF(std::numeric_limits<float>::quiet_NaN(), 0.f);
        for (const gr::property_map& settings : {meanSettings, holdSettings}) {
            const auto records = collect<WelchPsd<CF>, CF>(settings, samples, 4096UZ);
            expect(fatal(eq(records.size(), 2UZ)));
            expect(std::ranges::all_of(records[0UZ].signal_values, [](float value) { return std::isnan(value); })) << "a NaN sample leaves no bin with a number";
            expect(std::ranges::all_of(records[1UZ].signal_values, [](float value) { return std::isfinite(value); })) << "and the next record is clean";
        }
    };

    "the last record leaves behind a consumer slower than the block"_test = [] {
        // 301 segments fill the record edge before the stream ends, and the last average holds one segment.
        const auto samples = tone(301UZ * kFft, 32., kFft);
        expect(eq(recordsBehindSlowSink<Spectrogram<CF>>({{"fft_size", gr::Size_t{kFft}}, {"overlap", 0.0}, {"sample_rate", kSampleRate}}, samples, 3UZ), 301UZ));
        expect(eq(recordsBehindSlowSink<WelchPsd<CF>>({{"fft_size", gr::Size_t{kFft}}, {"n_averages", gr::Size_t{2U}}, {"overlap", 0.0}, {"sample_rate", kSampleRate}}, samples, 8UZ), 151UZ));
    };
};

int main() { return boost::ut::cfg<boost::ut::override>.run(); }
