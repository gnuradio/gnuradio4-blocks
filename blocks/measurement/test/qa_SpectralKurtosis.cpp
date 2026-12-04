#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <print>
#include <span>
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
#include <gnuradio-4.0/algorithm/measurement/Kurtosis.hpp>
#include <gnuradio-4.0/measurement/SpectralEstimate.hpp>
#include <gnuradio-4.0/measurement/SpectralKurtosis.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

namespace qa_sk {

using gr::blocks::measurement::SpectralKurtosis;
using gr::blocks::measurement::WelchPsd;
namespace shim = gr::blocks::testing::span;

/// @brief Seeded uniform and Gaussian draws from xorshift64.
struct Rng {
    std::uint64_t state;

    explicit Rng(std::uint64_t seed = 0xd1b54a32d192ed03ULL) : state(seed) {}

    [[nodiscard]] double uniform() {
        state ^= state << 13U;
        state ^= state >> 7U;
        state ^= state << 17U;
        return (static_cast<double>(state >> 11U) + 0.5) / static_cast<double>(1ULL << 53U);
    }

    /// @brief One standard-normal draw, Box-Muller.
    [[nodiscard]] double normal() {
        const double radius = std::sqrt(-2. * std::log(uniform()));
        const double angle  = 2. * std::numbers::pi * uniform();
        return radius * std::cos(angle);
    }
};

/// @brief Emits a fixed list of records, then ends the stream.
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

/// @brief A density record of `values.size()` bins with five of the metadata keys `WelchPsd` writes, in its types.
[[nodiscard]] gr::DataSet<float> spectrum(std::vector<float> values, std::uint64_t nAveraged, double overlap, std::uint64_t sampleStart = 0ULL) {
    gr::DataSet<float> ds;
    const std::size_t  n = values.size();
    ds.extents           = {static_cast<std::int32_t>(n)};
    ds.layout            = gr::LayoutRight{};
    ds.axis_names        = {"Frequency"};
    ds.axis_units        = {"Hz"};
    ds.axis_values.resize(1UZ);
    ds.axis_values[0UZ].resize(n);
    for (std::size_t k = 0UZ; k < n; ++k) {
        ds.axis_values[0UZ][k] = gr::dataset::axisCast<gr::dataset::axis_value_t<decltype(ds)>>(static_cast<float>(k) - static_cast<float>(n / 2UZ));
    }
    ds.signal_names      = {"psd"};
    ds.signal_quantities = {"PowerSpectralDensity"};
    ds.signal_units      = {"1/Hz"};
    ds.signal_values     = std::move(values);
    ds.signal_ranges.resize(1UZ);
    ds.meta_information.resize(1UZ);
    ds.meta_information[0UZ] = gr::property_map{
        {std::pmr::string("sample_rate"), gr::pmt::Value(48000.f)},
        {std::pmr::string("sample_start"), gr::pmt::Value(sampleStart)},
        {std::pmr::string("n_averaged"), gr::pmt::Value(nAveraged)},
        {std::pmr::string("overlap"), gr::pmt::Value(overlap)},
        {std::pmr::string("window"), gr::pmt::Value(std::string("hann"))},
    };
    ds.timing_events.resize(1UZ);
    return ds;
}

/// @brief The record with the metadata key @p key removed.
[[nodiscard]] gr::DataSet<float> withoutMeta(gr::DataSet<float> record, std::string_view key) {
    if (!record.meta_information.empty()) {
        record.meta_information[0UZ].erase(std::pmr::string(key));
    }
    return record;
}

/// @brief One run's records and the block's counters.
struct Run {
    std::vector<gr::DataSet<float>> records;

    std::uint64_t nRefusedRecords{};
    std::uint64_t nDegenerateBins{};
    std::uint64_t worstBin{};
    double        worstBinSk{};

    SpectralKurtosis::WorstBinReading worst{};
};

/// @brief Runs `records` through a source, `SpectralKurtosis` and a record sink. Returns the records and the
/// counters.
[[nodiscard]] Run runWith(gr::property_map settings, const std::vector<gr::DataSet<float>>& records) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<RecordSource>();
    auto&     block  = graph.emplaceBlock<SpectralKurtosis>(std::move(settings));
    auto&     sink   = graph.emplaceBlock<RecordSink>();
    source.records   = records;

    if (!graph.connect<"out", "spectra">(source, block).has_value() || !graph.connect<"measurements", "in">(block, sink).has_value()) {
        return {};
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value()) {
        return {};
    }
    std::ignore = scheduler.runAndWait(); // the source ends the stream

    Run result;
    result.records         = std::move(sink.records);
    result.nRefusedRecords = block.nRefusedRecords();
    result.nDegenerateBins = block.nDegenerateBins();
    result.worstBin        = block.worstBin();
    result.worstBinSk      = block.worstBinSk();
    result.worst           = block.worstBinReading();
    return result;
}

/// @brief Applies staged settings and starts the block.
template<typename TBlock>
void startBlock(TBlock& block) {
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    block.start();
}

/// @brief One work call over @p rows. Returns the records it emits.
[[nodiscard]] std::vector<gr::DataSet<float>> feed(SpectralKurtosis& block, std::span<const gr::DataSet<float>> rows) {
    std::vector<gr::DataSet<float>>      out(rows.size() + 1UZ);
    shim::InputSpan<gr::DataSet<float>>  inSpan{rows};
    shim::OutputSpan<gr::DataSet<float>> outSpan{std::span<gr::DataSet<float>>(out)};
    std::ignore = block.processBulk(inSpan, outSpan);
    out.resize(outSpan.count);
    return out;
}

/// @brief The record with the metadata key @p key set to @p value.
template<typename V>
[[nodiscard]] gr::DataSet<float> withMeta(gr::DataSet<float> record, std::string_view key, V value) {
    record.meta_information[0UZ].insert_or_assign(std::pmr::string(key), gr::pmt::Value(value));
    return record;
}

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
    if (const auto* asBool = it->second.template get_if<bool>()) {
        return *asBool ? 1. : 0.;
    }
    if (const auto* asFloat = it->second.template get_if<float>()) {
        return static_cast<double>(*asFloat);
    }
    if (const auto* asDouble = it->second.template get_if<double>()) {
        return *asDouble;
    }
    return fallback;
}

} // namespace qa_sk

const boost::ut::suite<"SpectralKurtosis"> spectralKurtosisTests = [] {
    using namespace boost::ut;
    using namespace qa_sk;

    // WelchPsd at one segment a record feeds the block at n_spectra 32. Each round of 32 records switches the rate
    // between 1000 and 2000 Hz after its 16th record. A density at twice the rate reads half as high, and one
    // accumulation of both rates would read about 1.22 on noise. Each change ends the accumulation in progress and
    // refuses the first record at the new rate. Every reading then covers one rate, states it and reads 1 on noise. Under
    // Blackman-Harris the shape is d/2 at DC and Nyquist and 0.83 d next to them. At shape d these bins would read 1.94
    // and 1.20. The band is five standard errors at the widest spread, 0.14.
    "behind WelchPsd a sample_rate change inside an accumulation ends it, and every reading covers one rate"_test = [] {
        constexpr std::size_t kFft    = 64UZ;
        constexpr std::size_t kBins   = kFft / 2UZ + 1UZ;
        constexpr std::size_t kHalf   = 16UZ;
        constexpr std::size_t kRounds = 200UZ;
        Rng                   rng(0x51ed2701a3b4c5d6ULL);
        WelchPsd<float>       welch({{"fft_size", gr::Size_t{kFft}}, {"n_averages", gr::Size_t{1U}}, {"overlap", 0.0}, {"sample_rate", 1000.f}, {"window", std::string("blackman_harris")}, {"one_record_per_call", false}});
        startBlock(welch);
        SpectralKurtosis sk({{"n_spectra", gr::Size_t{2U * kHalf}}});
        startBlock(sk);

        std::vector<float>        samples(kHalf * kFft);
        std::array<double, kBins> meanSk{};
        std::size_t               oneRate = 0UZ; // readings that cover the records before their change and state their rate
        for (std::size_t round = 0UZ; round < kRounds; ++round) {
            std::vector<gr::DataSet<float>> spectra;
            for (std::size_t half = 0UZ; half < 2UZ; ++half) {
                if (half == 1UZ) {
                    std::ignore = gr::testing::setAndApply(welch, {{"sample_rate", round % 2UZ == 0UZ ? 2000.f : 1000.f}});
                }
                for (float& sample : samples) {
                    sample = static_cast<float>(rng.normal());
                }
                std::vector<gr::DataSet<float>>      made(kHalf + 1UZ);
                shim::InputSpan<float>               inSpan{std::span<const float>(samples)};
                shim::OutputSpan<gr::DataSet<float>> outSpan{std::span<gr::DataSet<float>>(made)};
                std::ignore = welch.processBulk(inSpan, outSpan);
                made.resize(outSpan.count);
                expect(fatal(eq(made.size(), kHalf)));
                spectra.insert(spectra.end(), made.begin(), made.end());
            }
            const auto readings = feed(sk, std::span<const gr::DataSet<float>>(spectra));
            expect(fatal(eq(readings.size(), 1UZ))) << "each rate change ends one accumulation";
            const auto&       reading   = readings.front();
            const std::size_t spectraIn = round == 0UZ ? kHalf : 2UZ * kHalf - 1UZ;
            if (metaNumber(reading, "n_spectra") == static_cast<double>(spectraIn) && metaNumber(reading, "sample_rate") == (round % 2UZ == 0UZ ? 1000. : 2000.)) {
                ++oneRate;
            }
            for (std::size_t k = 0UZ; k < kBins; ++k) {
                meanSk[k] += static_cast<double>(reading.signal_values[k]) / static_cast<double>(kRounds);
            }
        }
        const double band = 5. * gr::measurement::spectralKurtosisSpread(2UZ * kHalf - 1UZ, 0.5) / std::sqrt(static_cast<double>(kRounds));
        std::println("rate changes inside accumulations: bins 0, 1, {} and {} read {:.4f} {:.4f} {:.4f} {:.4f} (band 1 +- {:.4f}), {} of {} readings cover one rate", kBins - 2UZ, kBins - 1UZ, meanSk[0UZ], meanSk[1UZ], meanSk[kBins - 2UZ], meanSk[kBins - 1UZ], band, oneRate, kRounds);
        expect(eq(oneRate, kRounds)) << "every reading covers the records before its change and states their rate";
        for (std::size_t k = 0UZ; k < kBins; ++k) {
            expect(std::abs(meanSk[k] - 1.) < band) << std::format("bin {} reads 1 on noise, measured {:.4f}", k, meanSk[k]);
        }
        expect(eq(sk.nRefusedRecords(), std::uint64_t{kRounds})) << "one refused record per change";
        expect(eq(sk.nRecords(), std::uint64_t{0ULL})) << "no accumulation reaches n_spectra";
    };

    // Shape 2, eight spectra to a reading, two bins: SK = 17/7 (8 S2/S1^2 - 1). In reading A bin 0 is constant and reads 0,
    // and bin 1 holds one pulse and reads 17. In B bin 0 has no power, and bin 1 alternates 1 and 2 and reads 17/63
    // (S1 = 12, S2 = 20). In C no bin has power, and D ends with the stream after two spectra. The second signal of each
    // record is not read.
    "a reading takes usable records only, and the polled worst bin holds the last valid one"_test = [] {
        const auto row = [](float bin0, float bin1) {
            gr::DataSet<float> record = withMeta(spectrum({bin0, bin1}, 2ULL, 0.0), "center_frequency", 1.42e9);
            record.signal_names.emplace_back("other");
            record.signal_quantities.emplace_back("PowerSpectralDensity");
            record.signal_units.emplace_back("1/Hz");
            record.signal_values.insert(record.signal_values.end(), {9.f, 9.f});
            record.signal_ranges.resize(2UZ);
            record.meta_information.push_back(record.meta_information.front());
            record.timing_events.resize(2UZ);
            return record;
        };
        std::vector<gr::DataSet<float>> rows;
        for (std::size_t k = 0UZ; k < 8UZ; ++k) {
            rows.push_back(row(1.f, k == 0UZ ? 1.f : 0.f));
        }
        const gr::DataSet<float>        clean = row(1.f, 1.f);
        std::vector<gr::DataSet<float>> unusable{withoutMeta(clean, "overlap"), withoutMeta(clean, "n_averaged"), withMeta(clean, "n_averaged", 0.), row(1.f, -1.f), row(1.f, std::numeric_limits<float>::infinity()), clean};
        unusable.back().signal_values.push_back(1.f); // one value more than its extents state
        rows.insert(rows.begin() + 4, unusable.begin(), unusable.end());
        for (std::size_t k = 0UZ; k < 8UZ; ++k) {
            rows.push_back(row(0.f, k % 2UZ == 0UZ ? 1.f : 2.f));
        }
        rows.insert(rows.end(), 8UZ, row(0.f, 0.f));
        rows.insert(rows.end(), 2UZ, clean);

        const Run r = runWith({{"n_spectra", gr::Size_t{8U}}}, rows);
        expect(eq(r.nRefusedRecords, std::uint64_t{unusable.size()}));
        expect(fatal(eq(r.records.size(), 4UZ)));
        const std::array<double, 4UZ> valid{1., 1., 0., 0.};
        const std::array<double, 4UZ> spectra{8., 8., 8., 2.};
        for (std::size_t k = 0UZ; k < 4UZ; ++k) {
            expect(eq(r.records[k].signal_values.size(), 2UZ)) << "one value per bin of the first signal, reading " << k;
            expect(eq(metaNumber(r.records[k], "valid"), valid[k]) && eq(metaNumber(r.records[k], "n_spectra"), spectra[k])) << "reading " << k;
        }
        expect(approx(r.records[0UZ].signal_values.at(0UZ), 0.f, 1e-6f) && approx(r.records[0UZ].signal_values.at(1UZ), 17.f, 1e-5f));
        expect(eq(metaNumber(r.records[0UZ], "shape"), 2.)) << "the shape is the record's n_averaged";
        expect(eq(metaNumber(r.records[0UZ], "one_sided"), 0.) && eq(metaNumber(r.records[0UZ], "sk_std_edge"), -1.)) << "a record without one_sided is two-sided";
        expect(eq(r.nDegenerateBins, std::uint64_t{3ULL})) << "one dead bin in B and two in C";
        expect(eq(r.worst.bin, std::uint64_t{1ULL})) << "the dead bin of B lies further from 1 and takes no part";
        expect(approx(r.worst.sk, 17. / 63., 1e-9));
        expect(eq(r.worst.validReadings, std::uint64_t{2ULL}));
        expect(eq(r.worstBin, r.worst.bin) && eq(r.worstBinSk, r.worst.sk));
    };

    "a change of n_spectra applies to the accumulation in progress"_test = [] {
        const std::vector<gr::DataSet<float>>     rows(8UZ, spectrum({1.f, 1.f}, 1ULL, 0.0));
        const std::span<const gr::DataSet<float>> all(rows);
        SpectralKurtosis                          block({{"n_spectra", gr::Size_t{16U}}});
        startBlock(block);
        expect(feed(block, all.first(5UZ)).empty());
        expect(gr::testing::setAndApply(block, {{"n_spectra", gr::Size_t{8U}}}).empty());
        const auto readings = feed(block, all.subspan(5UZ));
        expect(fatal(eq(readings.size(), 1UZ))) << "three more records complete a reading of eight";
        expect(eq(metaNumber(readings.front(), "n_spectra"), 8.));
    };
};

int main() { return boost::ut::cfg<boost::ut::override>.run(); }
