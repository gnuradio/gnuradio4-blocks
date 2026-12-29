#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstdint>
#include <format>
#include <numbers>
#include <span>
#include <string>
#include <vector>

#include <gnuradio-4.0/algorithm/SampleRate.hpp>
#include <gnuradio-4.0/filter/StagedDecimator.hpp>

#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

#include "StreamEndSink.hpp"

namespace {

using gr::blocks::filter::StagedDecimator;
using CF              = std::complex<float>;
namespace test        = gr::blocks::testing::span;
namespace filter_test = gr::blocks::filter::testing;

/// A 64-bit stream offset narrowed to an index; a template, so the cast stands where `std::size_t` is 32 bits and is
/// not a useless cast where the two are the same 64-bit type.
template<std::integral To, std::integral From>
[[nodiscard]] constexpr To narrowIndex(From value) noexcept {
    return static_cast<To>(value);
}

template<typename T>
[[nodiscard]] StagedDecimator<T> makeBlock(gr::property_map settings) {
    StagedDecimator<T> block(std::move(settings));
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    block.start();
    return block;
}

/// @brief Drive the block over @p input in calls of @p chunkOutputs outputs, which is what the framework hands it.
template<typename T>
[[nodiscard]] auto run(StagedDecimator<T>& block, const std::vector<T>& input, std::size_t chunkOutputs = 0UZ, std::span<const gr::Tag> tags = {}) {
    const std::size_t d = static_cast<std::size_t>(block.settings.decimation);
    return test::runDecimating<T>(block, std::span<const T>(input), chunkOutputs * d, d, tags).value();
}

[[nodiscard]] std::vector<CF> tone(std::size_t n, double frequency) {
    std::vector<CF> x(n);
    for (std::size_t i = 0UZ; i < n; ++i) {
        const double angle = 2.0 * std::numbers::pi * frequency * static_cast<double>(i);
        x[i]               = CF{static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle))};
    }
    return x;
}

/// @brief The largest magnitude over the settled tail, the transient and the group delay left behind.
[[nodiscard]] double settledPeak(std::span<const CF> y) {
    double peak = 0.0;
    for (std::size_t k = y.size() / 2UZ; k < y.size(); ++k) {
        peak = std::max(peak, static_cast<double>(std::abs(y[k])));
    }
    return peak;
}

/// Where a frequency lands after a decimation by @p d, in cycles per sample of the slower rate.
[[nodiscard]] double foldedBy(double f, std::size_t d) {
    const double scaled = f * static_cast<double>(d);
    return std::abs(scaled - std::round(scaled));
}

/// A key per tag, so a tag that survives is visible even where several of them share an output offset.
[[nodiscard]] gr::property_map tagKey(std::size_t which) {
    gr::property_map map;
    map.insert_or_assign(gr::property_map::key_type{std::format("tag{}", which)}, static_cast<gr::Size_t>(which));
    return map;
}

/**
 * @brief The delay of the running path in input samples, read off the block's ladder.
 *
 * The delay is `((N_i - 1)/2) * p_{i-1}` summed over the stages. The halfband cascade samples each halving's output
 * early, and the delay is less by one sample of each halving stage's input rate.
 */
template<typename T>
[[nodiscard]] std::uint64_t pathDelay(const StagedDecimator<T>& block) {
    std::uint64_t delay  = 0ULL;
    std::uint64_t stride = 1ULL;
    for (std::size_t s = 0UZ; s < block.stages(); ++s) {
        delay += ((block.stageTaps(s).size() - 1ULL) / 2ULL) * stride;
        if (block.stageDecimation(s) == 2UZ) {
            delay -= stride;
        }
        stride *= block.stageDecimation(s);
    }
    return delay;
}

/// @brief The index of the sample of largest magnitude, the first of several equal ones.
template<typename T>
[[nodiscard]] std::size_t peakIndex(std::span<const T> y) {
    std::size_t at = 0UZ;
    for (std::size_t k = 1UZ; k < y.size(); ++k) {
        if (std::abs(y[k]) > std::abs(y[at])) {
            at = k;
        }
    }
    return at;
}

} // namespace

// qa_algorithm_StagedDecimator covers the ladder's design. qa_HalfbandCascade and qa_PolyphaseResampler cover its stages.
const boost::ut::suite<"staged decimator"> stagedDecimatorTests = [] {
    using namespace boost::ut;
    using gr::filter::mapResampledOffset;

    "a frequency that folds into the kept band is stopped, and one inside it is not"_test = [] {
        // three halvings, one halving, and two odd stages
        struct Row {
            gr::Size_t          decimation;
            std::vector<double> passed;
            std::vector<double> stopped; // above the kept band, and folding back inside it
        };
        const Row        rows[] = {{8U, {0.005, 0.02, 0.05, 0.055}, {0.07, 0.13, 0.24, 0.26, 0.38, 0.49}}, {2U, {0.005, 0.05, 0.20}, {0.28, 0.38, 0.45, 0.49}}, {25U, {0.005, 0.017}, {0.0224, 0.04}}};
        constexpr double kWidth = 0.90;
        for (const Row& row : rows) {
            StagedDecimator<CF> block = makeBlock<CF>({{"decimation", row.decimation}, {"passband_width", static_cast<float>(kWidth)}, {"attenuation_db", 100.f}});
            for (const double f : row.passed) {
                const auto y = run(block, tone(1UZ << 14, f), 7UZ);
                expect(eq(y.samples.size(), (1UZ << 14) / row.decimation));
                expect(approx(settledPeak(std::span<const CF>(y.samples)), 1.0, 0.01)) << std::format("D = {}: a tone at {} comes through at unit gain", row.decimation, f);
            }
            for (const double f : row.stopped) {
                expect(foldedBy(f, row.decimation) <= 0.5 * kWidth) << "the probe folds inside the kept band";
                const auto   y  = run(block, tone(1UZ << 14, f), 7UZ);
                const double db = 20.0 * std::log10(std::max(settledPeak(std::span<const CF>(y.samples)), 1e-300));
                expect(db <= -99.0) << std::format("D = {}: a tone at {} folds in at {:.2f} dB", row.decimation, f, db);
            }
        }

        StagedDecimator<CF>        whole = makeBlock<CF>({{"decimation", 1U}});
        const std::vector<CF>      x     = tone(32UZ, 0.02);
        const std::vector<gr::Tag> tags{gr::Tag{7UZ, tagKey(0)}};
        const auto                 y = run(whole, x, 0UZ, std::span<const gr::Tag>(tags));
        expect(that % (y.samples == x)) << "a decimation of one passes every sample";
        expect(that % (y.offsetsOf("tag0") == std::vector<std::size_t>{7UZ})) << "and leaves a tag on its sample";
    };

    "a tag leaves on the output that carries its sample's energy"_test = []<typename T>() {
        // Input i lands on output (i + d) / D, where d is the path's delay. Each input below is the one in the second
        // call's last output group whose delayed position is a whole output. The output it lands on belongs to a later
        // call.
        constexpr std::size_t kChunkOutputs = 4UZ;
        for (const gr::Size_t decimation : {8U, 10U}) {
            const std::size_t   d     = static_cast<std::size_t>(decimation);
            StagedDecimator<T>  block = makeBlock<T>({{"decimation", decimation}});
            const std::uint64_t delay = pathDelay(block);
            expect(eq(block.groupDelaySamples(), delay)) << std::format("D = {}: the block states the delay of its path", d);

            const std::size_t callEnd = 2UZ * kChunkOutputs * d;
            std::size_t       at      = callEnd - d;
            while ((at + delay) % d != 0UZ) {
                ++at;
            }
            const std::size_t want = narrowIndex<std::size_t>((at + delay) / d);

            std::vector<T> x(narrowIndex<std::size_t>(callEnd + delay + 20UZ * d), T{});
            x[at] = T{1.0f};
            const std::vector<gr::Tag> tags{gr::Tag{at, tagKey(0)}};
            const auto                 y = run(block, x, kChunkOutputs, std::span<const gr::Tag>(tags));

            expect(ge(want, 2UZ * kChunkOutputs)) << "the delayed output belongs to a later call than the tag's input";
            expect(that % (y.offsetsOf("tag0") == std::vector<std::size_t>{want})) << std::format("D = {}: input {} leaves on output {} and on no other", d, at, want);
            expect(eq(peakIndex(std::span<const T>(y.samples)), want)) << std::format("D = {}: the impulse at input {} peaks on output {}", d, at, want);
        }
    } | std::tuple<float, CF>{};

    "a decimation change rebuilds the ladder and re-origins the tag map"_test = [] {
        StagedDecimator<CF>   block = makeBlock<CF>({{"decimation", 8U}});
        const std::vector<CF> x     = tone(1600UZ, 0.02);

        const std::vector<gr::Tag> early{gr::Tag{40UZ, tagKey(0)}};
        const auto                 head = run(block, x, 25UZ, std::span<const gr::Tag>(early));
        expect(eq(head.samples.size(), 200UZ));
        expect(that % (head.offsetsOf("tag0") == std::vector<std::size_t>{narrowIndex<std::size_t>(mapResampledOffset(40ULL + pathDelay(block), 1ULL, 8ULL))}));
        expect(eq(block.stages(), 3UZ));
        const std::uint64_t before = block.groupDelaySamples();

        std::ignore = gr::testing::setAndApply(block, {{"decimation", 16U}});
        expect(eq(block.stages(), 4UZ)) << "the ladder is rebuilt, not adjusted";
        expect(block.groupDelaySamples() != before) << "and the delay changes with it";
        expect(!gr::testing::setAndApply(block, {{"attenuation_db", 400.f}}).empty()) << "a stopband no ladder reaches is refused";
        expect(eq(block.stages(), 4UZ)) << "and the ladder stays";

        // The new origin is input 1600 / output 200, so input 1632 is two outputs past it before the delay.
        const std::vector<gr::Tag> late{gr::Tag{1632UZ, tagKey(1)}};
        const auto                 tail = test::runDecimating<CF>(block, std::span<const CF>(x), 16UZ * 25UZ, 16UZ, std::span<const gr::Tag>(late), 1600UZ, 200UZ).value();
        expect(eq(tail.samples.size(), 100UZ)) << "1600 further inputs at D = 16, from the first call after the rebuild";
        expect(that % (tail.offsetsOf("tag1") == std::vector<std::size_t>{200UZ + narrowIndex<std::size_t>(mapResampledOffset(32ULL + pathDelay(block), 1ULL, 16ULL))})) << "mapped from the new origin, not rescaled from zero";
        expect(approx(settledPeak(std::span<const CF>(tail.samples)), 1.0, 0.01)) << "a tone in the new passband keeps its level";
    };

    "a rebuild at the same rate keeps the tag in flight"_test = [] {
        constexpr std::size_t kD    = 10UZ;
        StagedDecimator<CF>   block = makeBlock<CF>({{"decimation", static_cast<gr::Size_t>(kD)}});
        const std::vector<CF> x     = tone(2000UZ, 0.02);

        // input 995 maps past output 99, the last output of the run that carries it
        const std::vector<gr::Tag> tags{gr::Tag{995UZ, tagKey(0)}};
        const auto                 head   = test::runDecimating<CF>(block, std::span<const CF>(x).first(1000UZ), kD, kD, std::span<const gr::Tag>(tags)).value();
        const std::size_t          placed = narrowIndex<std::size_t>(mapResampledOffset(995ULL + pathDelay(block), 1ULL, kD));
        expect(eq(head.samples.size(), 100UZ));
        expect(that % (head.offsetsOf("tag0") == std::vector<std::size_t>{})) << "its output is not produced yet, so it is held";

        const std::size_t stages = block.stages();
        std::ignore              = gr::testing::setAndApply(block, {{"ripple_db", 0.04f}}); // a rebuild key that changes neither the rate nor the tag map's origin
        expect(eq(block.stages(), stages));

        const auto tail = test::runDecimating<CF>(block, std::span<const CF>(x).subspan(1000UZ), kD, kD, {}, 1000UZ, 100UZ).value();
        expect(eq(tail.samples.size(), 100UZ));
        expect(that % (tail.offsetsOf("tag0") == std::vector<std::size_t>{placed})) << "a design change that moves no tag keeps the held one, at the offset it already had";
    };

    "tags cross two decimators in a graph, and those past the last output leave at the end-of-stream index"_test = [] {
        // The last 5 of 8005 inputs form no whole chunk at D = 8. The first ladder delays the tag on input 7998 past its
        // last output. It publishes that tag and those on the last two inputs at its end-of-stream index, 1000. The
        // second ladder at D = 2 passes them to its own, 500.
        const auto first       = makeBlock<float>({{"decimation", 8U}});
        const auto second      = makeBlock<float>({{"decimation", 2U}});
        const auto throughBoth = [&](std::uint64_t at) {
            const std::uint64_t middle = mapResampledOffset(at + pathDelay(first), 1ULL, 8ULL);
            return narrowIndex<std::size_t>(mapResampledOffset(middle + pathDelay(second), 1ULL, 2ULL));
        };

        gr::property_map inside{{gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}, std::string("mid")}};
        inside.insert_or_assign(gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}, 48000.0f);
        const std::vector<gr::Tag> tags{{4000UZ, inside}, {4001UZ, tagKey(0)}, {7998UZ, tagKey(1)}, {8003UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("burst")}}}, {8004UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TX_EOB.key()}, true}}}};
        const auto                 run = filter_test::runChained<StagedDecimator<float>, StagedDecimator<float>>({{"decimation", 8U}}, {{"decimation", 2U}}, 8005U, tags);

        filter_test::expectAtStreamEnd(run, 500UZ, {"tag1", gr::tag::TRIGGER_NAME.key(), gr::tag::TX_EOB.key()}, "D = 8, then D = 2");
        expect(that % (run.sampleOffsetsOf(gr::tag::TRIGGER_META_INFO.key()) == std::vector<std::size_t>{throughBoth(4000ULL)})) << "both delays";
        expect(that % (run.sampleOffsetsOf("tag0") == std::vector<std::size_t>{throughBoth(4001ULL)})) << "a second tag on the same output is kept";
        const auto crossed = std::ranges::find_if(run.tags, [](const gr::Tag& t) { return t.map.contains(gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}); });
        expect(fatal(crossed != run.tags.end()));
        const auto rate = crossed->map.find(gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()});
        expect(fatal(rate != crossed->map.end())) << "the rate leaves with its trigger";
        expect(eq(gr::algorithm::SampleRate::of(rate->second).value_or(gr::algorithm::SampleRate{}).hz, 3000.0)) << "divided by both decimations";
    };
};

int main() { /* tests are automatically registered and run */ }
