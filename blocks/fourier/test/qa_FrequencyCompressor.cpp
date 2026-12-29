#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <format>
#include <limits>
#include <numbers>
#include <span>
#include <string_view>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/fourier/FrequencyCompressor.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

namespace {

using CF = std::complex<float>;

/// Takes at most `_per` samples a call. Output queues inside the block it reads from.
template<typename T>
struct CollectSink : gr::Block<CollectSink<T>> {
    gr::PortIn<T> in;
    GR_MAKE_REFLECTABLE(CollectSink, in);
    std::vector<T>                 _got;
    std::size_t                    _per = std::numeric_limits<std::size_t>::max();
    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& input) {
        const std::size_t n = std::min(_per, input.size());
        _got.insert(_got.end(), input.begin(), input.begin() + static_cast<std::ptrdiff_t>(n));
        std::ignore = input.consume(n);
        return gr::work::Status::OK;
    }
};

[[nodiscard]] std::vector<CF> tone(std::size_t count, double cycles) {
    std::vector<CF> outData(count);
    for (std::size_t n = 0UZ; n < count; ++n) {
        const double phase = 2.0 * std::numbers::pi * cycles * static_cast<double>(n);
        outData[n]         = CF{static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase))};
    }
    return outData;
}

/// The frequency of @p x in cycles per sample, from the mean lag-one product.
[[nodiscard]] double cyclesPerSample(std::span<const CF> x) {
    std::complex<double> lag{};
    for (std::size_t i = 0UZ; i + 1UZ < x.size(); ++i) {
        lag += std::complex<double>(x[i + 1UZ]) * std::conj(std::complex<double>(x[i]));
    }
    return std::arg(lag) / (2.0 * std::numbers::pi);
}

/// The outputs the vocoder completes from @p n input samples: one synthesis hop per whole analysis frame.
[[nodiscard]] std::size_t completedOutputs(std::size_t n, std::size_t frame, std::size_t divisor) {
    const std::size_t hopIn  = frame / 4UZ - (frame / 4UZ) % divisor;
    const std::size_t hopOut = hopIn / divisor;
    return n < frame ? 0UZ : ((n - frame) / hopIn + 1UZ) * hopOut;
}

/// @brief One call into the block. Returns what it published and any tag it placed.
struct Call {
    std::size_t          made{};
    std::size_t          consumed{};
    std::vector<gr::Tag> tags{};
};

/// The settings change is placed exactly between two calls. The scheduler cannot be asked to change a setting at a
/// chosen sample. A test that waited for one would depend on timing.
[[nodiscard]] Call drive(gr::blocks::fourier::FrequencyCompressor& block, std::span<const CF> input, std::span<CF> output) {
    namespace span = gr::blocks::testing::span;
    std::vector<gr::Tag> published;
    span::InputSpan<CF>  inSpan{input};
    span::OutputSpan<CF> outSpan{output, 0UZ, &published};
    std::ignore = block.processBulk(inSpan, outSpan);
    return Call{.made = outSpan.count, .consumed = inSpan.consumed, .tags = published};
}

/// The rates the `gr:sample_rate` tags in @p tags state.
[[nodiscard]] std::vector<float> ratesIn(std::span<const gr::Tag> tags) {
    std::vector<float> rates;
    for (const gr::Tag& tag : tags) {
        for (const auto& [key, value] : tag.map) {
            if (std::string_view(key) == gr::tag::SAMPLE_RATE.key()) {
                rates.push_back(value.value_or(std::numeric_limits<float>::quiet_NaN()));
            }
        }
    }
    return rates;
}

/// Applies the settings the block was constructed with and starts it, outside a graph.
void bringUp(gr::blocks::fourier::FrequencyCompressor& block) {
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    block.start();
}

} // namespace

const boost::ut::suite<"FrequencyCompressor"> frequencyCompressorTests = [] {
    using namespace boost::ut;
    using gr::blocks::fourier::FrequencyCompressor;

    "a finite graph divides the stream and ends on its own"_test = [] {
        constexpr std::size_t kFrame   = 256UZ;
        constexpr std::size_t kDivisor = 8UZ;
        constexpr float       kRate    = 48000.f;
        const std::size_t     n        = 62UZ * kFrame + 100UZ;

        for (const double cycles : {0.2, -0.2}) {
            std::vector<CF> input = tone(n, cycles);
            input[5000]           = CF(std::numeric_limits<float>::quiet_NaN(), 0.f);
            input[5001]           = CF(0.f, std::numeric_limits<float>::infinity());

            gr::Graph flow;
            auto&     src = flow.emplaceBlock<gr::blocks::testing::TagSource<CF>>({{"n_samples_max", static_cast<gr::Size_t>(n)}, {"mark_tag", false}, {"values", gr::Tensor<CF>(gr::data_from, input)}});
            src._tags.emplace_back(0UZ, gr::property_map{{gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}, gr::pmt::Value(kRate)}});
            src._tags.emplace_back(8000UZ, gr::property_map{{gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}, gr::pmt::Value(2.f * kRate)}});
            auto& comp = flow.emplaceBlock<FrequencyCompressor>({{"divisor", gr::Size_t(kDivisor)}, {"frame", gr::Size_t(kFrame)}, {"sample_rate", kRate}});
            auto& sink = flow.emplaceBlock<gr::blocks::testing::TagSink<CF, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({});
            expect(flow.connect<"out", "in">(src, comp).has_value());
            expect(flow.connect<"out", "in">(comp, sink).has_value());

            gr::scheduler::Simple<> scheduler;
            expect(scheduler.exchange(std::move(flow)).has_value());
            expect(scheduler.runAndWait().has_value()) << std::format("tone {}: the graph ends on its own", cycles);
            const std::vector<CF> got(sink._samples.begin(), sink._samples.end());

            expect(eq(got.size(), completedOutputs(n, kFrame, kDivisor))) << std::format("tone {}: every completed hop arrives, and the samples short of a frame do not", cycles);
            expect(std::ranges::all_of(got, [](const CF& y) { return std::isfinite(y.real()) && std::isfinite(y.imag()); })) << std::format("tone {}: samples that are not finite leave the output finite", cycles);

            const std::span<const CF> settled = std::span<const CF>(got).subspan(got.size() / 2UZ);
            double                    power   = 0.0;
            for (const CF& y : settled) {
                power += static_cast<double>(std::norm(y));
            }
            power /= static_cast<double>(settled.size());
            expect(lt(std::abs(10.0 * std::log10(power)), 0.5)) << std::format("tone {}: settled level {} dB against the unit tone", cycles, 10.0 * std::log10(power));
            expect(lt(std::abs(cyclesPerSample(settled) - cycles), 0.01 / static_cast<double>(kFrame))) << std::format("tone {}: the output keeps the cycles per sample, to a hundredth of a bin", cycles);
            expect(that % (ratesIn(sink._tags) == std::vector<float>{kRate / static_cast<float>(kDivisor)})) << std::format("tone {}: one rate leaves, the block's own", cycles);
        }
    };

    // at a divisor of 2 the output is longer than the ring to the sink, and the rest waits in the block
    "output queued at the end of the stream reaches a slow sink"_test = [] {
        constexpr std::size_t kFrame   = 1024UZ;
        constexpr std::size_t kDivisor = 2UZ;
        constexpr std::size_t n        = 300'000UZ;

        gr::Graph flow;
        auto&     src  = flow.emplaceBlock<gr::blocks::testing::TagSource<CF>>({{"n_samples_max", static_cast<gr::Size_t>(n)}, {"mark_tag", false}, {"values", gr::Tensor<CF>(gr::data_from, tone(n, 0.2))}});
        auto&     comp = flow.emplaceBlock<FrequencyCompressor>({{"divisor", gr::Size_t(kDivisor)}, {"frame", gr::Size_t(kFrame)}});
        auto&     sink = flow.emplaceBlock<CollectSink<CF>>();
        sink._per      = 16UZ;
        expect(flow.connect<"out", "in">(src, comp).has_value());
        expect(flow.connect<"out", "in">(comp, sink).has_value());

        gr::scheduler::Simple<> scheduler;
        expect(scheduler.exchange(std::move(flow)).has_value());
        expect(scheduler.runAndWait().has_value()) << "the graph ends on its own";
        expect(eq(sink._got.size(), completedOutputs(n, kFrame, kDivisor))) << "a sink that takes sixteen samples a call still receives every completed hop";
    };

    // The first call has room for sixteen output samples. The rest of its output waits in the block when the divisor
    // changes.
    "a live change of the divisor or the frame starts a new plan, after the output already made"_test = [] {
        constexpr float       kRate  = 48000.f;
        constexpr std::size_t kFrame = 256UZ;
        const std::vector<CF> input  = tone(32UZ * kFrame, 0.05);
        std::vector<CF>       output(input.size());

        FrequencyCompressor unchanged({{"divisor", gr::Size_t(4)}, {"frame", gr::Size_t(kFrame)}, {"sample_rate", kRate}});
        bringUp(unchanged);
        const Call reference = drive(unchanged, input, output);
        expect(fatal(eq(reference.made, completedOutputs(input.size(), kFrame, 4UZ))));
        const std::vector<CF> made(output.begin(), output.begin() + static_cast<std::ptrdiff_t>(reference.made));

        FrequencyCompressor block({{"divisor", gr::Size_t(4)}, {"frame", gr::Size_t(kFrame)}, {"sample_rate", kRate}});
        bringUp(block);
        std::vector<CF> got(made.size());
        const Call      first = drive(block, input, std::span<CF>(got).first(16UZ));
        expect(fatal(eq(first.made, 16UZ)));
        expect(that % (ratesIn(first.tags) == std::vector<float>{kRate / 4.f})) << "the first output states the rate";
        expect(gr::testing::setAndApply(block, {{"divisor", gr::Size_t(8)}}).empty());

        const Call queued = drive(block, input, std::span<CF>(got).subspan(16UZ));
        expect(eq(first.consumed + queued.consumed, input.size())) << "the input is consumed once";
        expect(eq(queued.made, made.size() - 16UZ)) << "every queued sample";
        expect(that % (got == made)) << "the output is what an unchanged block makes";
        expect(queued.tags.empty()) << "the queued samples keep the rate already stated";

        const Call fresh = drive(block, input, output);
        expect(eq(fresh.made, completedOutputs(input.size(), kFrame, 8UZ))) << "the block starts again at the new divisor";
        expect(that % (ratesIn(fresh.tags) == std::vector<float>{kRate / 8.f})) << "the new rate starts with the new plan's output";

        const Call quiet = drive(block, input, output);
        expect(eq(quiet.consumed, input.size()));
        expect(eq(quiet.made, input.size() / 8UZ)) << "one sample leaves for eight taken";
        expect(quiet.tags.empty()) << "a rate that has not moved is not stated again";

        expect(gr::testing::setAndApply(block, {{"frame", gr::Size_t(2UZ * kFrame)}}).empty());
        const Call reframed = drive(block, input, output);
        expect(eq(reframed.made, completedOutputs(input.size(), 2UZ * kFrame, 8UZ))) << "the block starts again at the new frame";
        expect(reframed.tags.empty()) << "a frame change states no rate";
    };
};

int main() { /* not needed for UT */ }
