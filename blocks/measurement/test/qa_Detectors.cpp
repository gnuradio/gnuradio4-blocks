#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <boost/ut.hpp>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetAxis.hpp>
#include <gnuradio-4.0/measurement/Detectors.hpp>
#include <gnuradio-4.0/measurement/OccupiedBandwidth.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

namespace qa_detect {

using gr::blocks::measurement::CfarDetect;
using gr::blocks::measurement::OccupiedBandwidth;
using gr::blocks::measurement::PeakDetect;

constexpr float       kSampleRate = 48000.f;
constexpr std::size_t kBins       = 1024UZ;

/// Emits fixed records, then ends the stream.
struct RecordSource : gr::Block<RecordSource> {
    gr::PortOut<gr::DataSet<float>, gr::Async> out;

    std::vector<gr::DataSet<float>> records{};
    std::size_t                     at = 0UZ;

    GR_MAKE_REFLECTABLE(RecordSource, out);

    [[nodiscard]] gr::work::Status processBulk(gr::OutputSpanLike auto& outSpan) {
        if (at >= records.size()) {
            outSpan.publish(0UZ);
            this->requestStop();
            return gr::work::Status::DONE;
        }
        const std::size_t take = std::min(records.size() - at, outSpan.size());
        for (std::size_t k = 0UZ; k < take; ++k) {
            outSpan[k] = records[at + k];
        }
        at += take;
        outSpan.publish(take);
        return gr::work::Status::OK;
    }
};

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

/// @brief A density record on a two-sided axis, with the values the caller supplies.
[[nodiscard]] gr::DataSet<float> densityRecord(std::vector<float> values, float sampleRate = kSampleRate) {
    gr::DataSet<float> ds;
    const std::size_t  n = values.size();
    ds.extents           = {static_cast<std::int32_t>(n)};
    ds.layout            = gr::LayoutRight{};
    ds.axis_names        = {"Frequency"};
    ds.axis_units        = {"Hz"};
    ds.axis_values.resize(1UZ);
    ds.axis_values[0UZ].resize(n);
    const float binWidth = sampleRate / static_cast<float>(n);
    const float offset   = static_cast<float>(n / 2UZ) * binWidth;
    for (std::size_t k = 0UZ; k < n; ++k) {
        ds.axis_values[0UZ][k] = gr::dataset::axisCast<gr::dataset::axis_value_t<decltype(ds)>>(static_cast<float>(k) * binWidth - offset);
    }
    ds.signal_names      = {"psd"};
    ds.signal_quantities = {"PowerSpectralDensity"};
    ds.signal_units      = {"1/Hz"};
    ds.signal_values     = std::move(values);
    ds.signal_ranges.resize(1UZ);
    ds.meta_information.resize(1UZ);
    ds.meta_information[0UZ] = gr::property_map{{std::pmr::string("sample_rate"), gr::pmt::Value(sampleRate)}, {std::pmr::string("sample_start"), gr::pmt::Value(std::uint64_t{7ULL})}};
    ds.timing_events.resize(1UZ);
    return ds;
}

/// @brief Runs a record source through `TBlock` into a sink. Returns the records the sink took and, for a detector,
/// its counts of emitted records and empty results after the run.
template<typename TBlock>
[[nodiscard]] std::pair<std::vector<gr::DataSet<float>>, std::pair<std::uint64_t, std::uint64_t>> collectCounted(gr::property_map settings, std::vector<gr::DataSet<float>> records) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<RecordSource>();
    auto&     block  = graph.emplaceBlock<TBlock>(std::move(settings));
    auto&     sink   = graph.emplaceBlock<RecordSink>();
    source.records   = std::move(records);

    if (!graph.connect<"out", "in">(source, block).has_value() || !graph.connect<"out", "in">(block, sink).has_value()) {
        return {};
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value()) {
        return {};
    }
    std::ignore = scheduler.runAndWait(); // the source ends the stream

    std::pair<std::uint64_t, std::uint64_t> counts{};
    if constexpr (requires { block.nEmptyResults(); }) {
        counts = {block.nRecords(), block.nEmptyResults()};
    }
    return {std::move(sink.records), counts};
}

/// @brief Runs a record source through `TBlock` into a sink and returns the records the sink took.
template<typename TBlock>
[[nodiscard]] std::vector<gr::DataSet<float>> collect(gr::property_map settings, std::vector<gr::DataSet<float>> records) {
    return collectCounted<TBlock>(std::move(settings), std::move(records)).first;
}

/// @brief Column `c` of a detection record. The three columns lie end to end.
[[nodiscard]] std::span<const float> column(const gr::DataSet<float>& record, std::size_t c) {
    const std::size_t n = record.signal_values.size() / 3UZ;
    return std::span<const float>(record.signal_values).subspan(c * n, n);
}

/// @brief Seeded, exponentially distributed power of unit mean: the distribution of a noise bin's squared magnitude.
struct ExponentialNoise {
    std::uint64_t state = 0x9e3779b97f4a7c15ULL;

    [[nodiscard]] float operator()() {
        state ^= state << 13U;
        state ^= state >> 7U;
        state ^= state << 17U;
        const double uniform = (static_cast<double>(state >> 11U) + 0.5) / static_cast<double>(1ULL << 53U);
        return static_cast<float>(-std::log(uniform));
    }
};

} // namespace qa_detect

const boost::ut::suite<"Detectors"> detectorTests = [] {
    using namespace boost::ut;
    using namespace qa_detect;

    // Three peaks over a floor of -90 dB: a Gaussian lobe centered between bins 300 and 301, whose larger bins read
    // exp(-1/9), a triangle at bin 500 that reaches half power 1.5 bins from its center, and a single bin of 0.5 at 506.
    // The third of the four signals holds a stronger peak at bin 800, which no arm may report.
    "peaks are reported with their frequency, level and width, as the settings select them"_test = [] {
        constexpr double   kBin = 46.875;
        gr::DataSet<float> four = densityRecord(std::vector<float>(kBins, 1e-9f));
        four.signal_names       = {"Magnitude", "Phase", "Re", "Im"};
        four.signal_values.resize(4UZ * kBins, 1e-9f);
        for (std::size_t k = 290UZ; k <= 311UZ; ++k) {
            const double d = (static_cast<double>(k) - 300.5) / 1.5;
            four.signal_values[k] += static_cast<float>(std::exp(-d * d));
        }
        std::ranges::copy(std::array{0.25f, 0.75f, 1.f, 0.75f, 0.25f}, four.signal_values.begin() + 498);
        four.signal_values[506UZ]               = 0.5f;
        four.signal_values[2UZ * kBins + 800UZ] = 10.f;

        const auto [all, counts] = collectCounted<PeakDetect>({{"threshold_db", 20.0}}, {four});
        expect(fatal(eq(all.size(), 1UZ) && eq(counts.first, std::uint64_t{1ULL})));
        const gr::DataSet<float>& record = all.front();
        expect(record.signal_names == std::vector<std::string>{"frequency", "level", "width"});
        expect(fatal(eq(column(record, 0UZ).size(), 3UZ))) << "the peak of the third signal is not read";
        const std::array<double, 3UZ> bins{300.5, 500., 506.};
        const std::array<double, 3UZ> levels{-10. / 9. * std::log10(std::numbers::e), 0., 10. * std::log10(0.5)};
        for (std::size_t p = 0UZ; p < 3UZ; ++p) {
            expect(approx(static_cast<double>(column(record, 0UZ)[p]), (bins[p] - 512.) * kBin, 0.05)) << std::format("peak {}: frequency", p);
            expect(approx(static_cast<double>(column(record, 1UZ)[p]), levels[p], 1e-3)) << std::format("peak {}: level", p);
        }
        expect(approx(static_cast<double>(column(record, 2UZ)[1UZ]), 3. * kBin, 0.01)) << "the triangle is three bins wide";
        expect(eq(record.meta_information.size(), 3UZ));
        for (const auto& meta : record.meta_information) {
            expect(meta.at(std::pmr::string("detector")).value_or(std::string()) == "peak");
            expect(eq(meta.at(std::pmr::string("sample_start")).value_or(std::uint64_t{0ULL}), std::uint64_t{7ULL}));
            expect(eq(meta.at(std::pmr::string("sample_rate")).value_or(0.f), kSampleRate));
            expect(eq(meta.at(std::pmr::string("n_detections")).value_or(std::uint64_t{0ULL}), std::uint64_t{3ULL}));
        }

        const auto foundBins = [&four](gr::property_map settings) {
            std::vector<double> found;
            for (const auto& out : collect<PeakDetect>(std::move(settings), {four})) {
                std::ranges::transform(column(out, 0UZ), std::back_inserter(found), [](float hz) { return std::round(2. * (static_cast<double>(hz) / kBin + 512.)) / 2.; });
            }
            return found;
        };
        expect(foundBins({{"threshold_db", 20.0}, {"min_distance_hz", 10. * kBin}}) == std::vector{300.5, 500.}) << "506 lies within ten bins of a stronger peak";
        expect(foundBins({{"threshold_db", 20.0}, {"max_peaks", gr::Size_t{1U}}}) == std::vector{500.}) << "the strongest is kept";
        expect(foundBins({{"threshold_db", -2.0}, {"reference", std::string("absolute")}}) == std::vector{300.5, 500.}) << "506 lies below -2 dBFS/Hz";

        const auto [none, noneCounts] = collectCounted<PeakDetect>({{"threshold_db", 1.0}, {"reference", std::string("absolute")}}, {four});
        expect(none.empty() && eq(noneCounts.second, std::uint64_t{1ULL})) << "a record without a peak gives no record";
    };

    "a translated two-bin spectrum keeps its bandwidth and polled edges"_test = [] {
        using Record = gr::DataSet<float>;
        using Axis   = gr::dataset::axis_value_t<Record>;
        using namespace gr::blocks::testing::span;

        OccupiedBandwidth block;
        block.start();
        for (double start : {0., 1.e9}) {
            if (start != 0. && std::same_as<Axis, float>) {
                continue; // A float axis cannot store a 2 Hz separation at 1 GHz.
            }
            Record input         = densityRecord({1.f, 1.f});
            input.axis_values[0] = {gr::dataset::axisCast<Axis>(start), gr::dataset::axisCast<Axis>(start + 2.)};
            Record             output;
            InputSpan<Record>  in{std::span<const Record>(&input, 1UZ)};
            OutputSpan<Record> out{std::span<Record>(&output, 1UZ)};
            expect(block.processBulk(in, out) == gr::work::Status::OK);
            expect(fatal(out.count == 1UZ));
            expect(eq(output.signal_values.at(0UZ), 2.f));
            expect(eq(block.bandwidth(), 2.));
            expect(eq(block.lowerEdge(), start));
            expect(eq(block.upperEdge(), start + 2.));
        }
    };

    // 200 bins of unit density, bins 412 to 611. Each tail of a fraction of 0.99 holds the power of one bin.
    "the occupied band is read off the record's axis, and a NaN bin makes that record's values NaN"_test = [] {
        gr::DataSet<float> band = densityRecord(std::vector<float>(kBins, 0.f));
        std::fill_n(band.signal_values.begin() + 412, 200, 1.f);
        gr::DataSet<float> broken  = band;
        broken.signal_values[10UZ] = std::numeric_limits<float>::quiet_NaN();
        gr::DataSet<float> four    = band;
        four.signal_names          = {"Magnitude", "Phase", "Re", "Im"};
        four.signal_values.resize(4UZ * kBins, 1.f);
        four.meta_information[0UZ].insert_or_assign(std::pmr::string("sample_rate"), gr::pmt::Value(static_cast<double>(kSampleRate)));

        const auto whole = collect<OccupiedBandwidth>({{"fraction", 1.0}}, {band, broken, four});
        expect(fatal(eq(whole.size(), 3UZ)));
        for (const std::size_t r : {0UZ, 2UZ}) {
            expect(whole[r].signal_names == std::vector<std::string>{"occupied_bandwidth", "lower_edge", "upper_edge"});
            expect(eq(whole[r].signal_values[1UZ], gr::dataset::axisCast<float>(band.axis_values[0UZ][412UZ])) && eq(whole[r].signal_values[2UZ], gr::dataset::axisCast<float>(band.axis_values[0UZ][611UZ]))) << std::format("record {}: the edges are the band's outer bins", r);
            expect(eq(whole[r].signal_values[0UZ], whole[r].signal_values[2UZ] - whole[r].signal_values[1UZ]));
            expect(whole[r].meta_information[0UZ].at(std::pmr::string("sample_rate")) == (r == 0UZ ? band : four).meta_information[0UZ].at(std::pmr::string("sample_rate"))) << std::format("record {}: the source's rate, in the source's type", r);
        }
        expect(std::ranges::all_of(whole[1UZ].signal_values, [](float value) { return std::isnan(value); }));
        expect(eq(whole[0UZ].meta_information.size(), 3UZ));
        expect(eq(whole[0UZ].meta_information[0UZ].at(std::pmr::string("sample_start")).value_or(std::uint64_t{0ULL}), std::uint64_t{7ULL}));
        expect(eq(whole[0UZ].meta_information[0UZ].at(std::pmr::string("fraction")).value_or(0.), 1.));

        const auto most = collect<OccupiedBandwidth>({{"fraction", 0.99}}, {band});
        expect(fatal(eq(most.size(), 1UZ)));
        const float share = most[0UZ].signal_values[0UZ] / whole[0UZ].signal_values[0UZ];
        expect(approx(share, 197.f / 199.f, 1e-3f)) << std::format("the band of 99 % is {} of the whole", share);
    };

    "the measured false-alarm rate matches the design, and a tone is reported at its frequency"_test = [] {
        constexpr double      kPfa     = 1e-3;
        constexpr std::size_t kRecords = 1024UZ; // about 10^6 tested cells at the margin below
        ExponentialNoise      noise;

        std::vector<gr::DataSet<float>> records;
        records.reserve(kRecords);
        for (std::size_t r = 0UZ; r < kRecords; ++r) {
            std::vector<float> values(kBins);
            std::ranges::generate(values, [&noise] { return noise(); });
            records.push_back(densityRecord(std::move(values)));
        }

        records.front().signal_values[512UZ] += 1000.f; // a tone at 0 Hz in the first record

        const gr::property_map settings{{"n_train", gr::Size_t{16U}}, {"n_guard", gr::Size_t{2U}}, {"pfa", kPfa}};
        const auto [out, counts] = collectCounted<CfarDetect>(settings, std::move(records));
        expect(eq(counts.first + counts.second, static_cast<std::uint64_t>(kRecords))) << "every input record is counted, as a record out or as an empty result";
        expect(eq(out.size(), static_cast<std::size_t>(counts.first))) << "the sink took every record counted as emitted";

        expect(fatal(!out.empty()));
        expect(std::ranges::any_of(column(out.front(), 0UZ), [](float hz) { return std::abs(hz) < 1.f; })) << "the tone is reported at its frequency";

        std::size_t detections = 0UZ;
        for (const auto& record : out) {
            detections += record.signal_values.size() / 3UZ;
        }
        const std::size_t margin   = 16UZ + 2UZ;
        const std::size_t tested   = kRecords * (kBins - 2UZ * margin);
        const double      measured = static_cast<double>(detections) / static_cast<double>(tested);
        expect(tested > 900000UZ) << "the rate is measured over about a million cells, tested " << tested;
        // About 1012 detections are expected, with a spread near 3 %.
        expect(measured < 1.25 * kPfa && measured > 0.8 * kPfa) << "measured false-alarm rate " << measured << " against a design " << kPfa;
    };
};

int main() { return boost::ut::cfg<boost::ut::override>.run(); }
