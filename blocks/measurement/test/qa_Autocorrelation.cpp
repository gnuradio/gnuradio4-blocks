#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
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
#include <gnuradio-4.0/algorithm/analysis/Autocorrelation.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetAxis.hpp>
#include <gnuradio-4.0/algorithm/fourier/fft.hpp>
#include <gnuradio-4.0/measurement/Autocorrelation.hpp>
#include <gnuradio-4.0/measurement/Detectors.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

namespace qa_autocorrelation {

using gr::blocks::measurement::Autocorrelation;
using gr::blocks::measurement::PeakDetect;
using CF = std::complex<float>;

constexpr double kPi    = std::numbers::pi;
constexpr double kTwoPi = 2. * std::numbers::pi;

/// The samples of one record of 32 half-overlapped windows of 4096 samples. A scene of this length or a little more
/// gives exactly one record.
constexpr std::size_t kOneRecord = 4096UZ + 31UZ * 2048UZ;

/// Emits a fixed sequence in bursts, then ends the stream.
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
    if (const auto* asBool = it->second.template get_if<bool>()) {
        return *asBool ? 1. : 0.;
    }
    return fallback;
}

[[nodiscard]] std::string metaText(const gr::DataSet<float>& record, std::string_view key) {
    if (record.meta_information.empty()) {
        return {};
    }
    const auto& map = record.meta_information[0UZ];
    const auto  it  = map.find(std::pmr::string(key));
    if (it == map.end()) {
        return {};
    }
    const std::pmr::string* asString = it->second.template get_if<std::pmr::string>();
    return asString == nullptr ? std::string{} : std::string(*asString);
}

[[nodiscard]] bool hasKey(const gr::DataSet<float>& record, std::string_view key) { return !record.meta_information.empty() && record.meta_information[0UZ].contains(std::pmr::string(key)); }

/// @brief The records of the two ports after one run.
struct Run {
    std::vector<gr::DataSet<float>> records{};
    std::vector<gr::DataSet<float>> phase{};
};

/// @brief Runs `samples` through a source, `Autocorrelation<T>` and record sinks. Returns the records, and
/// the phase records when @p withPhase connects that port.
template<typename T>
[[nodiscard]] Run collect(gr::property_map settings, std::vector<T> samples, std::size_t burst = 65536UZ, bool withPhase = false) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<BurstSource<T>>();
    auto&     block  = graph.emplaceBlock<Autocorrelation<T>>(std::move(settings));
    auto&     sink   = graph.emplaceBlock<RecordSink>();
    source.samples   = std::move(samples);
    source.burst     = burst;

    boost::ut::expect(graph.connect<"out", "in">(source, block).has_value());
    boost::ut::expect(graph.connect<"out", "in">(block, sink).has_value());
    RecordSink* phaseSink = nullptr;
    if (withPhase) {
        phaseSink = &graph.emplaceBlock<RecordSink>();
        boost::ut::expect(graph.connect<"phase", "in">(block, *phaseSink).has_value());
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value()) {
        boost::ut::expect(false) << "the scheduler takes the graph";
        return {};
    }
    std::ignore = scheduler.runAndWait(); // the source ends the stream

    Run result;
    result.records = sink.records;
    result.phase   = phaseSink == nullptr ? std::vector<gr::DataSet<float>>{} : phaseSink->records;
    return result;
}

/// @brief Takes @p block through the lifecycle states @p states, as a scheduler does. True when every move succeeds.
[[nodiscard]] bool moveThrough(Autocorrelation<CF>& block, std::initializer_list<gr::lifecycle::State> states) {
    return std::ranges::all_of(states, [&block](gr::lifecycle::State state) { return block.changeStateTo(state).has_value(); });
}

/// @brief A block outside a graph, initialized and started as the scheduler starts one.
[[nodiscard]] std::unique_ptr<Autocorrelation<CF>> startedBlock(gr::property_map settings) {
    auto block = std::make_unique<Autocorrelation<CF>>(std::move(settings));
    if (const auto first = block->check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    boost::ut::expect(moveThrough(*block, {gr::lifecycle::State::INITIALISED, gr::lifecycle::State::RUNNING}));
    return block;
}

/// @brief Stages @p changes on a block and applies them. Returns each key the Autocorrelation block refused or failed, with its reason.
[[nodiscard]] gr::property_map refusedByLimits(Autocorrelation<CF>& block, const gr::property_map& changes) {
    gr::property_map refused;
    for (const gr::settings::Rejection& entry : gr::testing::setAndApplyFedByHand(block, changes)) {
        refused.insert_or_assign(gr::property_map::key_type{entry.key}, entry.reason);
    }
    return refused;
}

/// @brief The largest value over lags `[first, last]`, and where it sits.
[[nodiscard]] std::pair<std::size_t, double> peakOver(const gr::DataSet<float>& record, std::size_t first, std::size_t last) {
    std::size_t at   = first;
    double      best = -1.;
    for (std::size_t lag = first; lag <= last && lag < record.signal_values.size(); ++lag) {
        if (static_cast<double>(record.signal_values[lag]) > best) {
            best = static_cast<double>(record.signal_values[lag]);
            at   = lag;
        }
    }
    return {at, best};
}

struct Rng {
    std::uint64_t state = 0x243f6a8885a308d3ULL;

    [[nodiscard]] std::uint64_t next() {
        state ^= state << 13U;
        state ^= state >> 7U;
        state ^= state << 17U;
        return state;
    }
    [[nodiscard]] double uniform() { return (static_cast<double>(next() >> 11U) + 0.5) / static_cast<double>(1ULL << 53U); }
};

// ---- scenes -------------------------------------------------------------------------------------------------

/// @brief An OFDM stream of random quadrature symbols on every bin, transformed to time. Each symbol is preceded by a
/// copy of its own last `nCp` samples. The prefix puts an exact repeat at the useful symbol's length.
[[nodiscard]] std::vector<CF> ofdmScene(std::size_t nFft, std::size_t nCp, std::size_t symbols, std::uint64_t seed, double offsetPerSample = 0.) {
    Rng                                                                                              rng{seed};
    gr::algorithm::FFT<std::complex<float>, std::complex<float>, gr::algorithm::Direction::Backward> inverse{};
    std::vector<CF>                                                                                  bins(nFft);
    std::vector<CF>                                                                                  time(nFft);
    std::vector<CF>                                                                                  out;
    out.reserve(symbols * (nFft + nCp));

    for (std::size_t symbol = 0UZ; symbol < symbols; ++symbol) {
        for (CF& bin : bins) {
            const std::size_t quadrant = static_cast<std::size_t>(rng.next() % 4ULL);
            const float       re       = (quadrant & 1ULL) != 0UZ ? 1.f : -1.f;
            const float       im       = (quadrant & 2ULL) != 0UZ ? 1.f : -1.f;
            bin                        = CF(re, im);
        }
        inverse.compute(bins, time);
        out.insert(out.end(), time.end() - static_cast<std::ptrdiff_t>(nCp), time.end());
        out.insert(out.end(), time.begin(), time.end());
    }
    if (offsetPerSample != 0.) {
        for (std::size_t k = 0UZ; k < out.size(); ++k) {
            const double phase = kTwoPi * offsetPerSample * static_cast<double>(k);
            out[k] *= CF(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
        }
    }
    return out;
}

/// @brief A raised-cosine transmit pulse, `spanSymbols` symbols long at `sps` samples a symbol.
[[nodiscard]] std::vector<float> raisedCosine(std::size_t sps, double beta, std::size_t spanSymbols) {
    const std::size_t  taps   = spanSymbols * sps + 1UZ;
    const auto         center = static_cast<double>(taps - 1UZ) / 2.;
    std::vector<float> h(taps);
    for (std::size_t k = 0UZ; k < taps; ++k) {
        const double t = (static_cast<double>(k) - center) / static_cast<double>(sps);
        double       value{};
        if (std::abs(t) < 1e-12) {
            value = 1.;
        } else if (beta > 0. && std::abs(std::abs(2. * beta * t) - 1.) < 1e-9) {
            const double u = 1. / (2. * beta);
            value          = (kPi / 4.) * std::sin(kPi * u) / (kPi * u);
        } else {
            const double sinc = std::sin(kPi * t) / (kPi * t);
            value             = sinc * std::cos(kPi * beta * t) / (1. - 4. * beta * beta * t * t);
        }
        h[k] = static_cast<float>(value);
    }
    return h;
}

/// @brief Antipodal symbols at `sps` samples a symbol, shaped by @p pulse.
[[nodiscard]] std::vector<CF> linearModulation(std::size_t symbols, std::size_t sps, std::span<const float> pulse, std::uint64_t seed) {
    Rng                rng{seed};
    std::vector<float> antipodal(symbols);
    for (float& symbol : antipodal) {
        symbol = (rng.next() & 1ULL) != 0ULL ? 1.f : -1.f;
    }
    std::vector<CF> out(symbols * sps, CF{});
    for (std::size_t k = 0UZ; k < symbols; ++k) {
        const std::size_t base = k * sps;
        for (std::size_t t = 0UZ; t < pulse.size(); ++t) {
            const std::size_t at = base + t;
            if (at < out.size()) {
                out[at] += CF(antipodal[k] * pulse[t], 0.f);
            }
        }
    }
    return out;
}

} // namespace qa_autocorrelation

using namespace boost::ut;
using namespace qa_autocorrelation;

const suite<"autocorrelation record and settings"> _acfRecord = [] {
    "each invalid setting is refused, and a lag beyond the window is refused under max_lag"_test = [] {
        const auto refused = [](gr::property_map settings) {
            Autocorrelation<CF> block(std::move(settings));
            if (const auto first = block.check({}); !first.has_value()) {
                throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
            }
        };
        expect(throws([&] { refused({{"max_lag", gr::Size_t(4096)}, {"window_length", gr::Size_t(4096)}}); })) << "a lag of a whole window";
        expect(throws([&] { refused({{"max_lag", gr::Size_t(5000)}, {"window_length", gr::Size_t(4096)}}); })) << "a lag beyond a window";
        expect(throws([&] { refused({{"kind", std::string("envelop")}}); }));
        expect(throws([&] { refused({{"normalization", std::string("none")}}); }));
        expect(throws([&] { refused({{"window", std::string("NotAWindow")}}); }));
        expect(throws([&] { refused({{"sample_rate", 0.f}}); })) << "a stopped block refuses a rate of zero";
        expect(throws([&] { refused({{"sample_rate", std::numeric_limits<float>::quiet_NaN()}}); })) << "and a NaN rate";

        // values outside the declared limits
        const std::array<gr::property_map, 7UZ> outside{{
            {{"max_lag", gr::Size_t(0)}},
            {{"window_length", gr::Size_t(8)}},
            {{"n_averages", gr::Size_t(0)}},
            {{"overlap", 1.0}},
            {{"overlap", -0.1}},
            {{"false_alarm_rate", 0.0}},
            {{"false_alarm_rate", 1.0}},
        }};
        for (std::size_t r = 0UZ; r < outside.size(); ++r) {
            auto block = startedBlock({});
            expect(!block->set(outside[r]).has_value()) << std::format("value {}: set() refuses it at the call", r);
            expect(eq(refusedByLimits(*block, outside[r]).size(), 1UZ)) << std::format("value {}: the limits refuse a staged one", r);
            expect(eq(block->settings.max_lag.value, gr::Size_t(1024)) && eq(block->settings.window_length.value, gr::Size_t(4096)) && eq(block->settings.n_averages.value, gr::Size_t(16)) && eq(block->settings.overlap.value, 0.5) && eq(block->settings.false_alarm_rate.value, 1e-3) && eq(block->settings.sample_rate.value, 1.f)) << std::format("value {}: the members keep the accepted values", r);
        }

        Autocorrelation<CF> beyond({{"max_lag", gr::Size_t(4096)}, {"window_length", gr::Size_t(1024)}});
        const auto          first = beyond.check({});
        expect(fatal(!first.has_value())) << "a lag beyond the window is refused";
        expect(fatal(eq(first.error().size(), 1UZ)));
        expect(eq(first.error().front().key, std::string("max_lag")));
    };
};

const suite<"autocorrelation scenes"> _acfScenes = [] {
    "OFDM puts both kinds' peak at the useful symbol length, at the closed-form height"_test = [] {
        // A guard of a quarter symbol. One record of 200 half-overlapped windows covers the scene.
        constexpr std::size_t nFft    = 256UZ;
        constexpr std::size_t nCp     = nFft / 4UZ;
        constexpr std::size_t window  = 1024UZ;
        constexpr std::size_t lags    = nFft + nFft / 8UZ;
        constexpr std::size_t first   = nFft - nFft / 16UZ;
        constexpr std::size_t last    = nFft + nFft / 16UZ;
        constexpr std::size_t symbols = (window + 199UZ * window / 2UZ) / (nFft + nCp) + 1UZ;
        constexpr double      closed  = static_cast<double>(nCp) / static_cast<double>(nCp + nFft);
        const std::vector<CF> scene   = ofdmScene(nFft, nCp, symbols, 0x5555ULL);

        for (const std::string& kind : {std::string("complex"), std::string("envelope")}) {
            const Run run = collect<CF>({{"window_length", gr::Size_t(window)}, {"max_lag", gr::Size_t(lags)}, {"kind", kind}, {"normalization", std::string("unbiased")}, {"n_averages", gr::Size_t(200)}, {"emit_phase", true}, {"sample_rate", 30.72e6f}}, scene, 65536UZ, true);
            expect(fatal(ge(run.records.size(), 1UZ))) << kind;
            const gr::DataSet<float>& record = run.records[0UZ];
            const auto [at, height]          = peakOver(record, first, last);
            const double scatter             = metaNumber(record, "scatter");
            std::println("OFDM {} kind, maximum over [{}, {}] at lag {} reading {:.5f} against the closed form {:.5f} (scatter {:.5f})", kind, first, last, at, height, closed, scatter);
            expect(eq(at, nFft)) << std::format("{}: the maximum sits at the useful symbol's length", kind);
            expect(std::abs(height - closed) < 3. * scatter) << std::format("{}: {:.5f} against {:.5f} within three scatter units of {:.5f}", kind, height, closed, scatter);
            expect(height > metaNumber(record, "detection_threshold")) << "and the peak clears it";
            expect(metaNumber(record, "zero_lag") > 0.) << "the record keeps R(0)";
            expect(eq(run.phase.size(), kind == "complex" ? run.records.size() : 0UZ)) << "the envelope has no phase record";
            expect(eq(record.axis_units.at(0UZ), std::string("s")) && approx(gr::dataset::axisCast<double>(record.axis_values.at(0UZ).at(1UZ)) * 30.72e6, 1., 1e-6)) << "one lag is one sample";
            expect(eq(metaText(record, "kind"), kind) && eq(metaNumber(record, "sample_start"), 0.));
            expect(eq(metaNumber(record, "hop"), 512.) && eq(metaNumber(record, "n_samples"), 1024. + 199. * 512.));
            for (const std::string_view key : {"sample_rate", "sequence", "normalization", "window", "window_length", "max_lag", "overlap", "n_averaged", "n_pairs", "scatter_lag", "mean_removed", "real_valued", "scatter", "false_alarm_rate", "peak_threshold_db", "transform_length"}) {
                expect(hasKey(record, key)) << std::format("the record carries '{}'", key);
            }
        }

        const Run biased = collect<CF>({{"window_length", gr::Size_t(window)}, {"max_lag", gr::Size_t(lags)}, {"kind", std::string("complex")}, {"normalization", std::string("biased")}, {"n_averages", gr::Size_t(200)}, {"sample_rate", 30.72e6f}}, scene);
        expect(fatal(ge(biased.records.size(), 1UZ)));
        const auto [biasedAt, biasedHeight] = peakOver(biased.records[0UZ], first, last);
        const double biasedClosed           = closed * (1. - static_cast<double>(nFft) / static_cast<double>(window));
        std::println("OFDM: under biased the same peak sits at lag {} reading {:.5f} against {:.5f}", biasedAt, biasedHeight, biasedClosed);
        expect(eq(biasedAt, nFft));
        expect(std::abs(biasedHeight - biasedClosed) < 3. * metaNumber(biased.records[0UZ], "scatter"));

        // A carrier offset leaves the magnitude unchanged and shows in the phase. A complex error of rms `s` on a
        // value of height `h` turns its phase by about `s / h` radians.
        constexpr double      offset      = 0.3 / static_cast<double>(nFft);
        const std::vector<CF> offsetScene = ofdmScene(nFft, nCp, symbols, 0x5555ULL, offset);
        const Run             withOffset  = collect<CF>({{"window_length", gr::Size_t(window)}, {"max_lag", gr::Size_t(lags)}, {"kind", std::string("complex")}, {"emit_phase", true}, {"n_averages", gr::Size_t(200)}, {"sample_rate", 30.72e6f}}, offsetScene, 65536UZ, true);
        expect(fatal(ge(withOffset.records.size(), 1UZ)));
        const auto [offsetAt, offsetHeight] = peakOver(withOffset.records[0UZ], first, last);
        const double offsetScatter          = metaNumber(withOffset.records[0UZ], "scatter");
        expect(eq(offsetAt, nFft));
        expect(std::abs(offsetHeight - closed) < 3. * offsetScatter) << "a carrier offset does not move the magnitude";
        expect(fatal(ge(withOffset.phase.size(), 1UZ)));
        const double measuredPhase = static_cast<double>(withOffset.phase[0UZ].signal_values[nFft]);
        const double expectedPhase = kTwoPi * offset * static_cast<double>(nFft);
        const double phaseBound    = 3. * offsetScatter / offsetHeight;
        std::println("OFDM: with a {:.4f}/T_u offset the phase at lag {} reads {:.5f} rad against {:.5f} (bound {:.5f})", 0.3, nFft, measuredPhase, expectedPhase, phaseBound);
        expect(std::abs(measuredPhase - expectedPhase) < phaseBound) << std::format("phase {:.5f} against {:.5f} within {:.5f}", measuredPhase, expectedPhase, phaseBound);
    };

    "PeakDetect over the record, against the derived threshold and false-alarm rate"_test = [] {
        constexpr std::size_t    sps   = 8UZ;
        constexpr float          rate  = static_cast<float>(sps * 1000UZ);
        constexpr std::size_t    lags  = 256UZ;
        constexpr double         pFa   = 1e-3;
        const std::vector<float> pulse = raisedCosine(sps, 0.35, 8UZ);
        const std::vector<CF>    scene = linearModulation(kOneRecord / sps + 64UZ, sps, std::span<const float>(pulse), 0xAAAAULL);

        const gr::property_map shapedSettings{{"window_length", gr::Size_t(4096)}, {"max_lag", gr::Size_t(lags)}, {"kind", std::string("envelope")}, {"n_averages", gr::Size_t(32)}, {"false_alarm_rate", pFa}, {"sample_rate", rate}};

        /// @brief Runs the estimate into a peak detector at @p thresholdDb over the median. Returns the detections.
        const auto detect = [](gr::property_map settings, std::vector<CF> samples, double thresholdDb) {
            gr::Graph graph;
            auto&     source   = graph.emplaceBlock<BurstSource<CF>>();
            auto&     acf      = graph.emplaceBlock<Autocorrelation<CF>>(std::move(settings));
            auto&     detector = graph.emplaceBlock<PeakDetect>({{"threshold_db", thresholdDb}, {"reference", std::string("above_median")}, {"min_distance_hz", 0.0}});
            auto&     sink     = graph.emplaceBlock<RecordSink>();
            source.samples     = std::move(samples);
            expect(graph.connect<"out", "in">(source, acf).has_value());
            expect(graph.connect<"out", "in">(acf, detector).has_value());
            expect(graph.connect<"out", "in">(detector, sink).has_value());
            gr::scheduler::Simple<> scheduler;
            if (!scheduler.exchange(std::move(graph)).has_value()) {
                expect(false) << "the scheduler takes the graph";
                return std::vector<gr::DataSet<float>>{};
            }
            std::ignore = scheduler.runAndWait(); // the source ends the stream
            return std::move(sink.records);
        };

        /// @brief The distance in seconds from @p wanted to the nearest detection of @p records.
        const auto nearest = [](const std::vector<gr::DataSet<float>>& records, double wanted) {
            double distance = 1.;
            for (std::size_t k = 0UZ; !records.empty() && k < static_cast<std::size_t>(records[0UZ].extents[0UZ]); ++k) {
                distance = std::min(distance, std::abs(static_cast<double>(records[0UZ].signal_values[k]) - wanted));
            }
            return distance;
        };

        // The envelope of the shaped stream correlates in magnitude most strongly below the symbol period of 8 lags. The
        // pulse puts the vertex of the parabola through the decibel levels at lags 6 to 8 at 6.781, and the bound is the
        // move of the vertex when each level is off by three of its standard deviations.
        constexpr double kExpectedLag = 6.781;
        constexpr double kLagBound    = 1.26;
        const Run        plain        = collect<CF>(shapedSettings, scene);
        expect(fatal(ge(plain.records.size(), 1UZ)));
        const std::vector<gr::DataSet<float>> detections = detect(shapedSettings, scene, metaNumber(plain.records[0UZ], "peak_threshold_db"));
        expect(ge(detections.size(), 1UZ)) << "the symbol period is reported as a detection";
        const double offBy = nearest(detections, kExpectedLag / static_cast<double>(rate)) * static_cast<double>(rate);
        expect(offBy <= kLagBound) << std::format("the closest detection is {:.3f} lags from {}", offBy, kExpectedLag);
    };
};

int main() { /* not needed for UT */ }
