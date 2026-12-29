#include <boost/ut.hpp>

#include <algorithm>
#include <complex>
#include <cstddef>
#include <format>
#include <limits>
#include <memory>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/algorithm/SampleRate.hpp>
#include <gnuradio-4.0/algorithm/filter/FilterDesign.hpp>
#include <gnuradio-4.0/filter/FftFilter.hpp>

#include <gnuradio-4.0/testing/InitChecks.hpp>

// qa_FrequencyDomainFilter in the algorithm library shows the kernel: real and complex taps, the cut into calls and the
// accuracy. The cases here show the block around it: the stream's end, a taps change, the tags and the refusals.

namespace {

using gr::blocks::filter::FftFilter;
using CF = std::complex<float>;
using CD = std::complex<double>;

/// @brief A running filter between two ports with buffers of a default edge, worked by hand.
struct Rig {
    gr::PortOut<CF>      upstream;
    gr::PortIn<CF>       downstream;
    FftFilter<CF, CF>    filter;
    std::vector<CF>      samples;
    std::vector<gr::Tag> tags;

    explicit Rig(gr::property_map settings) : filter(std::move(settings)) {
        using namespace boost::ut;
        const std::size_t edge = gr::graph::defaultMinBufferSize(true);
        expect(fatal(upstream.resizeBuffer(edge).has_value() && filter.out.resizeBuffer(edge).has_value()));
        expect(fatal(upstream.connect(filter.in).has_value() && filter.out.connect(downstream).has_value()));
        filter.init(std::make_shared<gr::Sequence>());
        expect(fatal(filter.changeStateTo(gr::lifecycle::State::RUNNING).has_value()));
    }

    void feed(std::span<const CF> input) {
        {
            auto room = upstream.reserve<gr::SpanReleasePolicy::ProcessAll>(input.size());
            std::ranges::copy(input, room.begin());
        }
        work();
    }

    void end() {
        upstream.publishEoSTag(gr::property_map{{gr::property_map::key_type{gr::tag::END_OF_STREAM.key()}, true}});
        work();
    }

    [[nodiscard]] std::size_t consumed() { return filter.in.streamReader().position(); }

    [[nodiscard]] std::vector<std::size_t> offsetsOf(std::string_view key) const {
        std::vector<std::size_t> offsets;
        for (const gr::Tag& each : tags) {
            if (each.map.contains(gr::property_map::key_type{key})) {
                offsets.push_back(each.index);
            }
        }
        return offsets;
    }

private:
    void work() {
        while (filter.work(std::numeric_limits<std::size_t>::max()).performed_work > 0UZ) {
        }
        auto received = downstream.streamReader().get(downstream.streamReader().available());
        samples.insert(samples.end(), received.begin(), received.end());
        std::ignore  = received.consume(received.size());
        auto arrived = downstream.tagReader().get();
        tags.insert(tags.end(), arrived.begin(), arrived.end());
        std::ignore = arrived.consume(arrived.size());
    }
};

[[nodiscard]] std::vector<CF> noise(std::size_t n, unsigned seed) {
    std::mt19937    bits(seed);
    const auto      next = [&bits] { return static_cast<float>(static_cast<double>(bits()) / 2147483648.0 - 1.0); };
    std::vector<CF> values(n);
    for (CF& value : values) {
        const float re = next();
        value          = CF{re, next()};
    }
    return values;
}

[[nodiscard]] CD wide(CF value) { return {static_cast<double>(value.real()), static_cast<double>(value.imag())}; }

/// @brief `sum_i taps[i] * x[at - i]` over the inputs from @p oldest on.
[[nodiscard]] CD directSum(std::span<const CF> taps, std::span<const CF> x, std::size_t at, std::size_t oldest = 0UZ) {
    CD sum{};
    for (std::size_t i = 0UZ; i < taps.size() && i + oldest <= at; ++i) {
        sum += wide(taps[i]) * wide(x[at - i]);
    }
    return sum;
}

} // namespace

const boost::ut::suite<"fft filter"> fftFilterTests = [] {
    using namespace boost::ut;

    "the output is the direct sum to the end of a stream that ends inside a chunk"_test = [] {
        const std::vector<CF> taps = noise(127UZ, 1U);
        const std::vector<CF> x    = noise(10003UZ, 2U);
        for (const std::size_t m : {1UZ, 5UZ}) {
            Rig rig({{"taps", taps}, {"decimation", static_cast<gr::Size_t>(m)}});
            rig.feed(x);
            expect(lt(rig.consumed(), x.size() / m * m)) << "the end of the stream leaves a partial chunk";
            rig.end();

            expect(fatal(eq(rig.samples.size(), x.size() / m))) << "M = " << m;
            double worst = 0.0;
            for (std::size_t k = 0UZ; k < rig.samples.size(); ++k) {
                worst = std::max(worst, std::abs(wide(rig.samples[k]) - directSum(taps, x, k * m)));
            }
            expect(lt(worst, 1e-4)) << "M = " << m;
        }
    };

    "a change to a longer tap set continues the stream"_test = [] {
        constexpr std::size_t kM     = 4UZ;
        const std::vector<CF> before = noise(127UZ, 3U);
        const std::vector<CF> after  = noise(1000UZ, 4U);
        const std::vector<CF> x      = noise(20000UZ, 5U);

        Rig rig({{"taps", before}, {"decimation", static_cast<gr::Size_t>(kM)}});
        rig.feed(std::span(x).first(3000UZ));
        const std::size_t seam  = rig.consumed();
        const gr::Size_t  chunk = rig.filter.input_chunk_size;
        expect(gt(seam, 0UZ));

        expect(gr::testing::setAndApplyFedByHand(rig.filter, {{"taps", after}}).empty());
        expect(gt(rig.filter.input_chunk_size.value, chunk)) << "the longer set takes longer chunks";
        rig.feed(std::span(x).subspan(3000UZ));
        rig.end();

        // the block has kept the 126 samples the former set needed, and the longer set reads zeros before them
        expect(fatal(eq(rig.samples.size(), x.size() / kM)));
        double worst = 0.0;
        for (std::size_t k = 0UZ; k < rig.samples.size(); ++k) {
            const std::size_t at   = k * kM;
            const CD          want = at < seam ? directSum(before, x, at) : directSum(after, x, at, seam - (before.size() - 1UZ));
            worst                  = std::max(worst, std::abs(wide(rig.samples[k]) - want));
        }
        expect(lt(worst, 1e-3));
    };

    "tags move by the taps' delay and the decimation"_test = [] {
        // 127 symmetric taps delay by 63. A tag on input i leaves on output round((i + 63) / 8).
        const std::vector<float> lowpass = gr::filter::fir::design::kaiserLowpass(127, 0.05, 60.0);
        Rig                      rig({{"taps", std::vector<CF>(lowpass.begin(), lowpass.end())}, {"decimation", 8U}});

        const std::string rate(gr::tag::SAMPLE_RATE.key());
        const std::string trigger(gr::tag::TRIGGER_NAME.key());
        rig.upstream.publishTag(gr::property_map{{gr::property_map::key_type{rate}, 48000.0f}}, 0UZ);
        rig.upstream.publishTag(gr::property_map{{gr::property_map::key_type{trigger}, std::string("mid")}}, 2001UZ);
        rig.feed(noise(9000UZ, 6U));
        rig.end();

        expect(eq(rig.samples.size(), 1125UZ));
        expect(that % (rig.offsetsOf(rate) == std::vector<std::size_t>{8UZ}));
        expect(that % (rig.offsetsOf(trigger) == std::vector<std::size_t>{258UZ}));
        const auto rated = std::ranges::find_if(rig.tags, [&rate](const gr::Tag& each) { return each.map.contains(gr::property_map::key_type{rate}); });
        expect(rated != rig.tags.end() && gr::algorithm::SampleRate::of(rated->map.at(gr::property_map::key_type{rate})) == gr::algorithm::SampleRate{6000.0}) << "the rate of the output stream";
    };

    "taps and decimations that no chunk serves are refused"_test = [] {
        const auto refusedKeys = [](FftFilter<CF, CF>& filter, const gr::property_map& changes) {
            std::vector<std::string> keys;
            for (const auto& rejection : gr::testing::setAndApply(filter, changes)) {
                keys.push_back(std::string(rejection.key));
            }
            std::ranges::sort(keys);
            return keys;
        };
        FftFilter<CF, CF> filter;
        gr::testing::initialize(filter);

        expect(that % (refusedKeys(filter, {{"taps", std::vector<CF>{}}, {"decimation", 7U}}) == std::vector<std::string>{"decimation", "taps"}));
    };
};

int main() { /* tests are automatically registered and run */ }
