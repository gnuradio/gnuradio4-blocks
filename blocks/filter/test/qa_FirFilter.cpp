#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
#include <numeric>
#include <span>
#include <string>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>

#include <gnuradio-4.0/algorithm/SampleRate.hpp>
#include <gnuradio-4.0/algorithm/filter/FilterDesign.hpp>
#include <gnuradio-4.0/filter/FirFilter.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>

#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

#include "StreamEndSink.hpp"

namespace {

using gr::blocks::filter::FirFilter;
using CF              = std::complex<float>;
using CD              = std::complex<double>;
namespace test        = gr::blocks::testing::span;
namespace filter_test = gr::blocks::filter::testing;

template<typename TSample, typename TTap>
[[nodiscard]] FirFilter<TSample, TTap> makeFir(gr::property_map settings) {
    FirFilter<TSample, TTap> block(std::move(settings));
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    block.start();
    return block;
}

template<typename TSample, typename TTap>
[[nodiscard]] auto run(FirFilter<TSample, TTap>& block, const std::vector<TSample>& input, std::size_t chunkOutputs = 0UZ) {
    const std::size_t m = block.settings.decimation;
    return test::runDecimating<typename FirFilter<TSample, TTap>::TOut>(block, std::span<const TSample>(input), chunkOutputs * m, m).value();
}

[[nodiscard]] constexpr CD wide(float v) noexcept { return {static_cast<double>(v), 0.0}; }
[[nodiscard]] constexpr CD wide(CF v) noexcept { return {static_cast<double>(v.real()), static_cast<double>(v.imag())}; }

/// @brief `y[n] = sum_i taps[i]*x[n-i]`, `out[k] = y[k*m]`, evaluated in double against the definition.
template<typename TSample, typename TTap>
[[nodiscard]] std::vector<CD> definition(std::span<const TSample> x, std::span<const TTap> h, std::size_t m) {
    std::vector<CD> out(x.size() / m);
    for (std::size_t k = 0UZ; k < out.size(); ++k) {
        const std::size_t at = k * m;
        CD                acc{};
        for (std::size_t i = 0UZ; i <= at && i < h.size(); ++i) {
            acc += wide(h[i]) * wide(x[at - i]);
        }
        out[k] = acc;
    }
    return out;
}

/// @brief A deterministic stand-in for randomness: the same numbers on every machine and every run.
struct Noise {
    std::uint64_t state = 0x2545F4914F6CDD1DULL;

    [[nodiscard]] float next() noexcept {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        return static_cast<float>(static_cast<double>(state >> 11) / 9007199254740992.0 * 2.0 - 1.0);
    }
};

template<typename T>
[[nodiscard]] std::vector<T> noise(std::size_t n, std::uint64_t seed) {
    Noise          source{seed};
    std::vector<T> out(n);
    for (T& v : out) {
        if constexpr (std::same_as<T, CF>) {
            v = CF{source.next(), source.next()};
        } else {
            v = source.next();
        }
    }
    return out;
}

/// @brief An asymmetric tap set, so that a stray reversal or conjugation cannot survive the comparison.
template<typename TTap>
[[nodiscard]] std::vector<TTap> asymmetric(std::size_t n) {
    std::vector<TTap> h(n);
    for (std::size_t i = 0UZ; i < n; ++i) {
        if constexpr (std::same_as<TTap, CF>) {
            h[i] = CF{static_cast<float>(i + 1UZ), static_cast<float>(2UZ * i + 1UZ)};
        } else {
            h[i] = static_cast<float>(i + 1UZ);
        }
    }
    return h;
}

template<typename T>
[[nodiscard]] T impulse() {
    if constexpr (std::same_as<T, CF>) {
        return CF{1.0f, 0.0f};
    } else {
        return 1.0f;
    }
}

[[nodiscard]] double worstRelative(std::span<const CF> got, std::span<const CD> want) {
    double peak  = 0.0;
    double worst = 0.0;
    for (const CD& v : want) {
        peak = std::max(peak, std::abs(v));
    }
    for (std::size_t k = 0UZ; k < want.size(); ++k) {
        worst = std::max(worst, std::abs(wide(got[k]) - want[k]));
    }
    return peak > 0.0 ? worst / peak : worst;
}

[[nodiscard]] double worstRelative(std::span<const float> got, std::span<const CD> want) {
    std::vector<CF> lifted(got.size());
    std::ranges::transform(got, lifted.begin(), [](float v) { return CF{v, 0.0f}; });
    return worstRelative(std::span<const CF>(lifted), want);
}

/// A key per tag, so a tag that survives is visible even where several of them share an output offset.
[[nodiscard]] gr::property_map tagKey(std::size_t which) {
    gr::property_map map;
    map.insert_or_assign(gr::property_map::key_type{std::format("tag{}", which)}, static_cast<gr::Size_t>(which));
    return map;
}

[[nodiscard]] std::size_t countOwnKeys(const gr::Tag& tag) {
    return static_cast<std::size_t>(std::ranges::count_if(tag.map, [](const auto& entry) { return std::string_view(entry.first).starts_with("tag"); }));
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

/// @brief The absolute offsets at which @p sink received a tag carrying @p key.
template<typename TSink>
[[nodiscard]] std::vector<std::size_t> sinkOffsetsOf(const TSink& sink, std::string_view key) {
    std::vector<std::size_t> offsets;
    for (const gr::Tag& seenTag : sink._tags) {
        if (seenTag.map.contains(gr::property_map::key_type{key})) {
            offsets.push_back(seenTag.index);
        }
    }
    return offsets;
}

[[nodiscard]] std::string join(const std::vector<std::size_t>& values) {
    std::string out;
    for (const std::size_t v : values) {
        out += std::format("{}{}", out.empty() ? "" : ", ", v);
    }
    return out;
}

} // namespace

const boost::ut::suite<"fir filter"> firFilterTests = [] {
    using namespace boost::ut;
    using namespace gr::blocks::testing;
    using gr::filter::mapResampledOffset;

    "the impulse response is the taps"_test = []<typename TPair>() {
        using TSample = typename TPair::first_type;
        using TTap    = typename TPair::second_type;
        using TOut    = typename FirFilter<TSample, TTap>::TOut;

        const std::vector<TTap> h = asymmetric<TTap>(5UZ);
        for (const std::size_t at : {0UZ, 1UZ, 7UZ, 1000UZ}) {
            FirFilter<TSample, TTap> block = makeFir<TSample, TTap>({{"taps", h}, {"decimation", 1U}});

            std::vector<TSample> x(at + 2UZ * h.size(), TSample{});
            x[at] = impulse<TSample>();

            const auto y = run(block, x);
            expect(eq(y.samples.size(), x.size()));
            for (std::size_t i = 0UZ; i < h.size(); ++i) {
                expect(that % (y.samples[at + i] == static_cast<TOut>(h[i]))) << std::format("impulse at {}: output {} is not taps[{}]", at, at + i, i);
            }
            for (std::size_t k = 0UZ; k < at; ++k) {
                expect(that % (y.samples[k] == TOut{})) << "nothing before the impulse";
            }
        }
    } | std::tuple<std::pair<float, float>, std::pair<CF, float>, std::pair<float, CF>, std::pair<CF, CF>>{};

    "against the definition"_test = []<typename TPair>() {
        using TSample = typename TPair::first_type;
        using TTap    = typename TPair::second_type;

        const std::vector<TTap>    h = noise<TTap>(37UZ, 0x9E3779B97F4A7C15ULL);
        const std::vector<TSample> x = noise<TSample>(2560UZ, 0xBF58476D1CE4E5B9ULL);

        for (const gr::Size_t m : {1U, 2U, 10U, 64U}) {
            FirFilter<TSample, TTap> block = makeFir<TSample, TTap>({{"taps", h}, {"decimation", m}});
            const auto               y     = run(block, x);
            const std::vector<CD>    want  = definition<TSample, TTap>(x, h, m);
            using TOut                     = typename FirFilter<TSample, TTap>::TOut;

            expect(eq(y.samples.size(), want.size())) << "M = " << m;
            expect(lt(worstRelative(std::span<const TOut>(y.samples), std::span<const CD>(want)), 1e-6)) << "M = " << m << ": against a double evaluation of the definition";
        }
    } | std::tuple<std::pair<float, float>, std::pair<CF, float>, std::pair<float, CF>, std::pair<CF, CF>>{};

    // On a target with a fused multiply-add a pass and a lone output can fuse different products, so two chunkings
    // can differ in their last bits. Each is within sqrt(2) gamma_2N sum |h x| of the exact sum,
    // gamma_n = n u / (1 - n u).
    "chunk independence to rounding"_test = []<typename TPair>() {
        using TSample = typename TPair::first_type;
        using TTap    = typename TPair::second_type;

        const std::vector<TTap>    h = noise<TTap>(37UZ, 0x94D049BB133111EBULL);
        const std::vector<TSample> x = noise<TSample>(40960UZ, 0x2545F4914F6CDD1DULL);

        const double u         = static_cast<double>(std::numeric_limits<float>::epsilon()) / 2.0;
        const double n         = 2.0 * static_cast<double>(h.size());
        const double sumTaps   = std::accumulate(h.begin(), h.end(), 0.0, [](double sum, const TTap& v) { return sum + static_cast<double>(std::abs(v)); });
        const double peakInput = static_cast<double>(std::abs(*std::ranges::max_element(x, {}, [](const TSample& v) { return std::abs(v); })));
        const double bound     = 2.0 * std::numbers::sqrt2 * (n * u / (1.0 - n * u)) * sumTaps * peakInput;

        for (const gr::Size_t m : {1U, 10U}) {
            FirFilter<TSample, TTap> whole     = makeFir<TSample, TTap>({{"taps", h}, {"decimation", m}});
            const auto               reference = run(whole, x);

            for (const std::size_t chunk : {1UZ, 3UZ, 17UZ, 4096UZ}) {
                FirFilter<TSample, TTap> block = makeFir<TSample, TTap>({{"taps", h}, {"decimation", m}});
                const auto               got   = run(block, x, chunk);
                expect(gt(got.samples.size(), 0UZ)) << "chunk " << chunk;
                double worst = 0.0;
                for (std::size_t k = 0UZ; k < got.samples.size(); ++k) {
                    worst = std::max(worst, static_cast<double>(std::abs(got.samples[k] - reference.samples[k])));
                }
                expect(le(worst, bound)) << std::format("M = {}, chunk {}: {} against the rounding bound {}", m, chunk, worst, bound);
            }
        }
    } | std::tuple<std::pair<float, float>, std::pair<CF, float>, std::pair<float, CF>, std::pair<CF, CF>>{};

    "the decimation phase"_test = [] {
        // a single unit tap at M = 10 keeps input q if and only if q is a multiple of ten, and keeps it at q/10
        FirFilter<float, float> keep = makeFir<float, float>({{"taps", std::vector<float>{1.0f}}, {"decimation", 10U}});
        std::vector<float>      x(200UZ, 0.0f);
        for (std::size_t q = 0UZ; q < x.size(); ++q) {
            x[q] = static_cast<float>(q) + 1.0f;
        }
        const auto kept = run(keep, x);
        expect(eq(kept.samples.size(), 20UZ));
        for (std::size_t k = 0UZ; k < kept.samples.size(); ++k) {
            expect(that % (kept.samples[k] == x[k * 10UZ])) << "output " << k << " is input " << k * 10UZ;
        }

        // and an impulse at input 0 against an N-tap set appears in output k with weight taps[k*M], which pins the
        // phase and the tap indexing together
        const std::vector<float> h     = asymmetric<float>(35UZ);
        FirFilter<float, float>  block = makeFir<float, float>({{"taps", h}, {"decimation", 10U}});
        std::vector<float>       delta(200UZ, 0.0f);
        delta[0]            = 1.0f;
        const auto response = run(block, delta);
        for (std::size_t k = 0UZ; k < response.samples.size(); ++k) {
            const float want = k * 10UZ < h.size() ? h[k * 10UZ] : 0.0f;
            expect(that % (response.samples[k] == want)) << "output " << k << " carries taps[" << k * 10UZ << "]";
        }
    };

    "tags land where the decimation puts them"_test = [] {
        constexpr std::size_t kTags = 22UZ;
        constexpr std::size_t kM    = 10UZ;
        gr::Graph             graph;

        auto& source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", 4000U}, {"mark_tag", false}});
        for (std::size_t i = 0UZ; i < kTags; ++i) {
            source._tags.emplace_back(i, tagKey(i));
        }
        auto& filter = graph.emplaceBlock<FirFilter<float, float>>({{"taps", std::vector<float>{1.0f}}, {"decimation", static_cast<gr::Size_t>(kM)}});
        auto& sink   = graph.emplaceBlock<TagSink<float, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

        expect(graph.connect<"out", "in">(source, filter).has_value());
        expect(graph.connect<"out", "in">(filter, sink).has_value());

        gr::scheduler::Simple<> scheduler;
        expect(scheduler.exchange(std::move(graph)).has_value());
        expect(scheduler.runAndWait().has_value());

        // the worked tag map at M = 10, written out: 0,0,0,0,0,1,...,1,2,...,2
        constexpr std::size_t    kWorked[kTags] = {0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2};
        std::vector<std::size_t> want;
        for (std::size_t i = 0UZ; i < kTags; ++i) {
            expect(eq(mapResampledOffset(i, 1ULL, kM), static_cast<std::uint64_t>(kWorked[i]))) << "input " << i;
            if (want.empty() || want.back() != kWorked[i]) {
                want.push_back(kWorked[i]);
            }
        }

        std::vector<std::size_t> got;
        std::size_t              keysSeen = 0UZ;
        for (const gr::Tag& seenTag : sink._tags) {
            const std::size_t mine = countOwnKeys(seenTag);
            if (mine > 0UZ) {
                got.push_back(seenTag.index);
                keysSeen += mine;
            }
        }
        expect(that % (got == want)) << std::format("output offsets [{}] against [{}]", join(got), join(want));
        expect(eq(keysSeen, kTags)) << "every tag survives, in input order, none merged away";
    };

    "a forwarded sample_rate is divided by the decimation"_test = [] {
        constexpr std::size_t kM       = 10UZ;
        constexpr float       kRateIn  = 480000.f;
        constexpr float       kRateOut = kRateIn / static_cast<float>(kM);
        gr::Graph             graph;

        auto& source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", 4000U}, {"mark_tag", false}});
        source._tags.emplace_back(200UZ, gr::property_map{{gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}, gr::pmt::Value(kRateIn)}});

        auto& filter = graph.emplaceBlock<FirFilter<float, float>>({{"taps", std::vector<float>{1.0f}}, {"decimation", static_cast<gr::Size_t>(kM)}});
        auto& sink   = graph.emplaceBlock<TagSink<float, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

        expect(graph.connect<"out", "in">(source, filter).has_value());
        expect(graph.connect<"out", "in">(filter, sink).has_value());

        gr::scheduler::Simple<> scheduler;
        expect(scheduler.exchange(std::move(graph)).has_value());
        expect(scheduler.runAndWait().has_value());

        std::vector<double> rates;
        for (const gr::Tag& seenTag : sink._tags) {
            if (seenTag.index == 0UZ) {
                continue; // the source announces its own rate at offset 0
            }
            if (const auto found = seenTag.map.find(gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}); found != seenTag.map.end()) {
                rates.push_back(gr::algorithm::SampleRate::of(found->second).value_or(gr::algorithm::SampleRate{}).hz);
            }
        }
        expect(that % (rates == std::vector<double>{static_cast<double>(kRateOut)})) << "downstream reads the rate of the stream it is handed, not the one this block was fed";
    };

    "a tag whose output falls past the call is published later"_test = [] {
        constexpr std::size_t kM = 10UZ;

        FirFilter<float, float>  block = makeFir<float, float>({{"taps", std::vector<float>{1.0f}}, {"decimation", static_cast<gr::Size_t>(kM)}});
        const std::vector<float> x(100UZ, 0.25f);

        // input 15 maps to output 2, and arrives in the call that publishes output 1 — so it has to be held
        const std::vector<gr::Tag> tags{gr::Tag{15UZ, tagKey(0)}, gr::Tag{16UZ, tagKey(1)}};
        const auto                 got = test::runDecimating<float>(block, std::span<const float>(x), kM, kM, std::span<const gr::Tag>(tags)).value();

        expect(eq(got.samples.size(), 10UZ));
        expect(eq(got.tags.size(), 2UZ)) << "held, not dropped";
        for (const gr::Tag& seenTag : got.tags) {
            expect(eq(seenTag.index, 2UZ)) << "both land on output 2, in input order";
        }
        expect(that % got.tags[0].map.contains(gr::property_map::key_type{"tag0"}));
        expect(that % got.tags[1].map.contains(gr::property_map::key_type{"tag1"}));
    };

    "the offset map is exact past 2^24 and 2^53"_test = [] {
        expect(eq(mapResampledOffset((1ULL << 24) + 1ULL, 1ULL, 1ULL), (1ULL << 24) + 1ULL));
        expect(eq(mapResampledOffset((1ULL << 53) + 1ULL, 1ULL, 1ULL), (1ULL << 53) + 1ULL));
        expect(eq(mapResampledOffset((1ULL << 53) + 1ULL, 1ULL, 2ULL), (1ULL << 52) + 1ULL));
    };

    "a taps change preserves the alignment"_test = [] {
        struct Row {
            std::size_t before, after;
        };
        constexpr Row kRows[] = {{8UZ, 13UZ}, {13UZ, 5UZ}, {8UZ, 8UZ}};
        for (const Row& row : kRows) {
            const std::vector<float> before = asymmetric<float>(row.before);
            const std::vector<float> after  = asymmetric<float>(row.after);
            const std::vector<float> x      = noise<float>(400UZ, 0xD6E8FEB86659FD93ULL);
            constexpr std::size_t    kSeam  = 200UZ;

            FirFilter<float, float> block = makeFir<float, float>({{"taps", before}, {"decimation", 1U}});
            const auto              head  = test::runDecimating<float>(block, std::span<const float>(x).first(kSeam), 0UZ, 1UZ).value();
            expect(eq(head.samples.size(), kSeam));

            std::ignore = gr::testing::setAndApply(block, {{"taps", after}});

            const auto tail = test::runDecimating<float>(block, std::span<const float>(x).subspan(kSeam), 0UZ, 1UZ).value();
            expect(eq(tail.samples.size(), x.size() - kSeam)) << "the output count is unchanged by the tap change, and the first call after it produces";

            // past the point where the retained history covers the new window, the output is exactly the definition over the
            // actual input: nothing skipped, nothing repeated.
            const std::size_t settled = row.after > row.before ? row.after - row.before : 0UZ;
            for (std::size_t k = kSeam + settled; k < x.size(); ++k) {
                double want = 0.0;
                for (std::size_t i = 0UZ; i < after.size() && i <= k; ++i) {
                    want += static_cast<double>(after[i]) * static_cast<double>(x[k - i]);
                }
                expect(lt(std::abs(static_cast<double>(tail.samples[k - kSeam]) - want), 2e-4)) << std::format("{} -> {} taps: output {}", row.before, row.after, k);
            }

            // and inside the transient the deficit is the zero fill, not a shift: the same sum with the
            // unavailable history taken as zero
            for (std::size_t k = kSeam; k < kSeam + settled; ++k) {
                double want = 0.0;
                for (std::size_t i = 0UZ; i < after.size() && i <= k; ++i) {
                    if (k - i + row.before >= kSeam + 1UZ) {
                        want += static_cast<double>(after[i]) * static_cast<double>(x[k - i]);
                    }
                }
                expect(lt(std::abs(static_cast<double>(tail.samples[k - kSeam]) - want), 2e-4)) << std::format("{} -> {} taps: transient output {}", row.before, row.after, k);
            }
        }
    };

    "a decimation change re-origins the tag map"_test = [] {
        FirFilter<float, float>  block = makeFir<float, float>({{"taps", std::vector<float>{1.0f}}, {"decimation", 10U}});
        const std::vector<float> x(400UZ, 0.5f);

        const std::vector<gr::Tag> early{gr::Tag{5UZ, tagKey(0)}, gr::Tag{15UZ, tagKey(1)}};
        const auto                 head = test::runDecimating<float>(block, std::span<const float>(x).first(200UZ), 100UZ, 10UZ, std::span<const gr::Tag>(early)).value();
        expect(eq(head.samples.size(), 20UZ));
        expect(that % (head.offsetsOf("tag0") == std::vector<std::size_t>{1UZ}));
        expect(that % (head.offsetsOf("tag1") == std::vector<std::size_t>{2UZ}));

        std::ignore = gr::testing::setAndApply(block, {{"decimation", 4U}});

        // the new origin is input 200 / output 20, so input 208 is two outputs past it
        const std::vector<gr::Tag> late{gr::Tag{208UZ, tagKey(2)}};
        const auto                 tail = test::runDecimating<float>(block, std::span<const float>(x).subspan(200UZ), 100UZ, 4UZ, std::span<const gr::Tag>(late), 200UZ, 20UZ).value();
        expect(eq(tail.samples.size(), 50UZ)) << "200 further inputs at M = 4";
        expect(that % (tail.offsetsOf("tag2") == std::vector<std::size_t>{22UZ})) << "mapped from the new origin, not rescaled from zero";
    };

    "a tag moves whole by the delay, its rate with its trigger, and a retune arrives on the delayed sample"_test = [] {
        // 31 symmetric taps delay by 15. The opening tag leaves with all its keys on the output that carries input
        // 0's energy. A retune at input 100 leaves on the output of input 115.
        const std::vector<float> h      = gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0);
        constexpr std::size_t    kDelay = 15UZ;
        for (const std::size_t m : {1UZ, 4UZ}) {
            FirFilter<float, float> block = makeFir<float, float>({{"taps", h}, {"decimation", static_cast<gr::Size_t>(m)}});
            gr::property_map        opening; // a source's opening tag, with the stream's rate and the trigger of its first sample
            opening.insert_or_assign(gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}, 48000.0f);
            opening.insert_or_assign(gr::property_map::key_type{gr::tag::TRIGGER_TIME.key()}, std::uint64_t{1000});
            gr::property_map retune; // a mid-stream retune
            retune.insert_or_assign(gr::property_map::key_type{gr::tag::FREQUENCY.key()}, 1.0e8);
            const std::vector<gr::Tag> tags{gr::Tag{0UZ, opening}, gr::Tag{100UZ, retune}};
            const std::vector<float>   x(256UZ, 0.0f);
            const auto                 got = test::runDecimating<float>(block, std::span<const float>(x), 64UZ, m, std::span<const gr::Tag>(tags)).value();

            const std::size_t first  = (2UZ * kDelay + m) / (2UZ * m);
            const bool        oneTag = std::ranges::any_of(got.tags, [](const gr::Tag& t) { return t.map.contains(gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}) && t.map.contains(gr::property_map::key_type{gr::tag::TRIGGER_TIME.key()}); });
            expect(that % (got.offsetsOf(gr::tag::SAMPLE_RATE.key()) == std::vector<std::size_t>{first})) << std::format("M = {}: the rate moves by the delay", m);
            expect(that % (got.offsetsOf(gr::tag::TRIGGER_TIME.key()) == std::vector<std::size_t>{first})) << std::format("M = {}: the trigger moves by the delay", m);
            expect(oneTag) << std::format("M = {}: the rate and the trigger leave as one tag", m);
            expect(that % (got.offsetsOf(gr::tag::FREQUENCY.key()) == std::vector<std::size_t>{(2UZ * (100UZ + kDelay) + m) / (2UZ * m)})) << std::format("M = {}: the retune arrives on the delayed sample", m);
        }
    };

    "a tag leaves on the output that carries its sample's energy"_test = [] {
        // A symmetric set of 31 taps delays by 15 input samples, so input i lands on output (i + 15) / M. The delayed
        // position of each input below is a whole output. A call takes 64 inputs.
        const std::vector<float> h      = gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0);
        constexpr std::size_t    kDelay = 15UZ;
        constexpr std::size_t    kChunk = 64UZ;

        struct Row {
            std::size_t m, at;
        };
        constexpr Row kRows[] = {{1UZ, 5UZ}, {1UZ, 62UZ}, {1UZ, 63UZ}, {4UZ, 5UZ}, {4UZ, 61UZ}};
        for (const auto& [m, at] : kRows) {
            FirFilter<float, float> block = makeFir<float, float>({{"taps", h}, {"decimation", static_cast<gr::Size_t>(m)}});
            expect(eq(block.groupDelaySamples(), static_cast<double>(kDelay)));

            std::vector<float> x(256UZ, 0.0f);
            x[at] = 1.0f;
            const std::vector<gr::Tag> tags{gr::Tag{at, tagKey(0)}};
            const auto                 got  = test::runDecimating<float>(block, std::span<const float>(x), kChunk, m, std::span<const gr::Tag>(tags)).value();
            const std::size_t          want = (at + kDelay) / m;

            expect(that % (got.offsetsOf("tag0") == std::vector<std::size_t>{want})) << std::format("M = {}: input {} leaves on output {} and on no other", m, at, want);
            expect(eq(peakIndex(std::span<const float>(got.samples)), want)) << std::format("M = {}: the impulse at input {} peaks on output {}", m, at, want);
            if (at + m >= kChunk) { // the tag is in the first call's last output group
                expect(ge(want, kChunk / m)) << "the delayed output belongs to a later call than the tag's input";
            }
        }
    };

    "an even-length set delays by a half sample, and the half rounds up"_test = [] {
        // {1, 2, 2, 1} delays by 1.5. The impulse at 63 comes out 1, 2, 2, 1 on outputs 63 to 66. The tag goes to
        // output 65, the later of the two equal peaks, in the call after the one that carried it.
        FirFilter<float, float> block = makeFir<float, float>({{"taps", std::vector<float>{1.0f, 2.0f, 2.0f, 1.0f}}, {"decimation", 1U}});
        expect(eq(block.groupDelaySamples(), 1.5));

        std::vector<float> x(128UZ, 0.0f);
        x[63] = 1.0f;
        const std::vector<gr::Tag> tags{gr::Tag{63UZ, tagKey(0)}};
        const auto                 got = test::runDecimating<float>(block, std::span<const float>(x), 64UZ, 1UZ, std::span<const gr::Tag>(tags)).value();

        expect(eq(got.samples[64], got.samples[65])) << "the energy is split evenly between outputs 64 and 65";
        expect(that % (got.offsetsOf("tag0") == std::vector<std::size_t>{65UZ}));
    };

    "an asymmetric set moves its tags by the centroid of its energy"_test = [] {
        struct Row {
            std::vector<float> taps;
            std::size_t        delay; // where the impulse comes out largest
        };
        // A lone tap at 5 of 9 is a pure delay of 5, where the length alone gives 4. {4, 2, 1} has its centroid at 2/7
        // and delays by 0.
        const Row rows[] = {{{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f}, 5UZ}, {{4.0f, 2.0f, 1.0f}, 0UZ}};
        for (const Row& row : rows) {
            FirFilter<float, float> block = makeFir<float, float>({{"taps", row.taps}, {"decimation", 1U}});
            expect(eq(block.groupDelaySamples(), static_cast<double>(row.delay)));

            std::vector<float> x(128UZ, 0.0f);
            x[62] = 1.0f;
            const std::vector<gr::Tag> tags{gr::Tag{62UZ, tagKey(0)}};
            const auto                 got = test::runDecimating<float>(block, std::span<const float>(x), 64UZ, 1UZ, std::span<const gr::Tag>(tags)).value();

            expect(eq(peakIndex(std::span<const float>(got.samples)), 62UZ + row.delay));
            expect(that % (got.offsetsOf("tag0") == std::vector<std::size_t>{62UZ + row.delay})) << row.taps.size() << " taps";
        }
    };

    "a tag whose delayed output lies past the end of the stream leaves at the end-of-stream index"_test = [] {
        // 31 taps delay by 15. Input 900 leaves on output 915 / M. A trigger at input 990 and a burst end at input 999
        // lie past the last output. Both leave at the end-of-stream index, one past that output.
        constexpr gr::Size_t kSamples = 1000U;
        for (const gr::Size_t m : {1U, 4U}) {
            gr::Graph graph;
            auto&     source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", kSamples}, {"mark_tag", false}});
            source._tags.emplace_back(900UZ, tagKey(0));
            source._tags.emplace_back(990UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("burst")}});
            source._tags.emplace_back(999UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TX_EOB.key()}, true}});
            auto& filter = graph.emplaceBlock<FirFilter<float, float>>({{"taps", gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0)}, {"decimation", m}});
            auto  sinks  = filter_test::connectEndSinks<float>(graph, filter);

            expect(graph.connect<"out", "in">(source, filter).has_value());
            expect(fatal(sinks.has_value()));

            gr::scheduler::Simple<> scheduler;
            expect(scheduler.exchange(std::move(graph)).has_value());
            expect(scheduler.runAndWait().has_value());

            const std::size_t outputs = kSamples / m;
            filter_test::expectAtStreamEnd(*sinks, outputs, {gr::tag::TRIGGER_NAME.key(), gr::tag::TX_EOB.key()}, std::format("M = {}", m));
            expect(that % (sinks->end.offsetsOf("tag0") == std::vector<std::size_t>{(2UZ * 915UZ + m) / (2UZ * m)})) << std::format("M = {}: a delayed tag inside the stream", m);
            expect(that % (sinkOffsetsOf(sinks->samples, "tag0") == sinks->end.offsetsOf("tag0"))) << std::format("M = {}: a sample-by-sample consumer sees it on its sample", m);
        }
    };

    "a tag on the partial last chunk leaves at the end-of-stream index"_test = [] {
        // At M = 4 the last 3 of 1003 inputs form no whole chunk and make no output, as on a stream without tags. A
        // trigger and a burst end on them leave one past the last output of the 250 whole chunks.
        constexpr gr::Size_t  kSamples = 1003U;
        constexpr std::size_t kOutputs = 250UZ;
        gr::Graph             graph;
        auto&                 source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", kSamples}, {"mark_tag", false}});
        source._tags.emplace_back(kSamples - 2UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("burst")}});
        source._tags.emplace_back(kSamples - 1UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TX_EOB.key()}, true}});
        auto& filter = graph.emplaceBlock<FirFilter<float, float>>({{"taps", gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0)}, {"decimation", 4U}});
        auto  sinks  = filter_test::connectEndSinks<float>(graph, filter);

        expect(graph.connect<"out", "in">(source, filter).has_value());
        expect(fatal(sinks.has_value()));
        gr::scheduler::Simple<> scheduler;
        expect(scheduler.exchange(std::move(graph)).has_value());
        expect(scheduler.runAndWait().has_value());

        filter_test::expectAtStreamEnd(*sinks, kOutputs, {gr::tag::TRIGGER_NAME.key(), gr::tag::TX_EOB.key()}, "M = 4, 1003 inputs");
    };

    "tags an upstream block leaves at its end-of-stream index pass to this block's end-of-stream index"_test = [] {
        // The first filter holds the trigger and the burst end on the last inputs past its 250 outputs. It publishes
        // them at index 250, where no sample is. The second filter at M = 2 passes them to its own end-of-stream
        // index, 125.
        const std::vector<gr::Tag> tags{{400UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}, std::string("mid")}}}, {990UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("burst")}}}, {999UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TX_EOB.key()}, true}}}};
        const std::vector<float>   taps = gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0);
        const auto                 run  = filter_test::runChained<FirFilter<float, float>, FirFilter<float, float>>({{"taps", taps}, {"decimation", 4U}}, {{"taps", taps}, {"decimation", 2U}}, 1000U, tags);
        filter_test::expectAtStreamEnd(run, 125UZ, {gr::tag::TRIGGER_NAME.key(), gr::tag::TX_EOB.key()}, "M = 4, then M = 2");
        expect(eq(run.sampleOffsetsOf(gr::tag::TRIGGER_META_INFO.key()).size(), 1UZ)) << "a tag inside the stream reaches a sample";
    };

    "under a stop request the epilogue publishes nothing, and a call publishes its outputs' tags"_test = [] {
        // 31 taps delay by 15. At M = 4 the trigger on input 39 maps to output 14. That output lies past the 10 outputs
        // of its call and among the 10 outputs of the next 40 inputs.
        const std::vector<float>   input(80UZ, 1.0f);
        const std::vector<gr::Tag> tags{{39UZ, tagKey(0)}};
        filter_test::expectStopCost([] { return makeFir<float, float>({{"taps", gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0)}, {"decimation", 4U}}); }, std::span<const float>(input).first(40UZ), std::span<const float>(input).subspan(40UZ), tags, 4UZ, 1UZ, "tag0");
    };

    "a taps change moves no held tag, and a later tag never lands ahead of it"_test = [] {
        const std::vector<float> longer  = gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0); // delays by 15
        const std::vector<float> shorter = gr::filter::fir::design::kaiserLowpass(5, 0.1, 60.0);  // delays by 2
        const std::vector<float> x       = noise<float>(400UZ, 0xD1B54A32D192ED03ULL);

        FirFilter<float, float>    block = makeFir<float, float>({{"taps", longer}, {"decimation", 1U}});
        const std::vector<gr::Tag> early{gr::Tag{195UZ, tagKey(0)}};
        const auto                 head = test::runDecimating<float>(block, std::span<const float>(x).first(200UZ), 50UZ, 1UZ, std::span<const gr::Tag>(early)).value();
        expect(that % head.offsetsOf("tag0").empty()) << "input 195 leaves on output 210, which the first 200 inputs do not produce";

        std::ignore = gr::testing::setAndApply(block, {{"taps", shorter}});
        expect(eq(block.groupDelaySamples(), 2.0));

        // Under the new delay input 201 maps to 203, ahead of the held tag. Input 250 maps to 252.
        const std::vector<gr::Tag> late{gr::Tag{201UZ, tagKey(1)}, gr::Tag{250UZ, tagKey(2)}};
        const auto                 tail = test::runDecimating<float>(block, std::span<const float>(x).subspan(200UZ), 50UZ, 1UZ, std::span<const gr::Tag>(late), 200UZ, 200UZ).value();
        expect(that % (tail.offsetsOf("tag0") == std::vector<std::size_t>{210UZ})) << "held across the change, at the output it crossed with";
        expect(that % (tail.offsetsOf("tag1") == std::vector<std::size_t>{210UZ})) << "placed with the held tag, never ahead of it";
        expect(that % (tail.offsetsOf("tag2") == std::vector<std::size_t>{252UZ})) << "and past it, by the new delay";

        std::vector<std::size_t> order;
        for (const gr::Tag& published : tail.tags) {
            order.push_back(published.index);
        }
        expect(std::ranges::is_sorted(order)) << std::format("published in index order: [{}]", join(order));
        expect(!tail.tags.empty() && tail.tags.front().map.contains(gr::property_map::key_type{"tag0"})) << "the tag that crossed first leaves first";
    };

    "an epilogue short of output room publishes the tags past its outputs at the end-of-stream index"_test = [] {
        // Twelve trailing inputs make three outputs at M = 4, and the epilogue's span holds one. The tag for output 1
        // and the tag held for output 3 both lie past the one output made. Both leave at index 1, in order.
        FirFilter<float, float>              block = makeFir<float, float>({{"taps", std::vector<float>{1.0f}}, {"decimation", 4U}});
        const std::vector<float>             input(12UZ, 1.0f);
        const std::vector<gr::Tag>           tags{{4UZ, tagKey(0)}, {11UZ, tagKey(1)}};
        std::vector<float>                   room(1UZ);
        test::Capture<float>                 got;
        test::InputSpan<float>               inSpan(std::span<const float>(input), 0UZ, std::span<const gr::Tag>(tags));
        filter_test::StagedOutputSpan<float> outSpan(std::span<float>(room), 0UZ);

        auto inputs  = std::tie(inSpan);
        auto outputs = std::tie(outSpan);
        block.forwardTags(inputs, outputs, input.size());
        std::ignore = block.processEpilogue(inSpan, outSpan);
        got.tags    = outSpan.released();

        expect(eq(outSpan.count, 1UZ)) << "the epilogue makes the output its span holds";
        expect(that % (got.offsetsOf("tag0") == std::vector<std::size_t>{1UZ})) << "the tag for output 1 one past the one output made";
        expect(that % (got.offsetsOf("tag1") == std::vector<std::size_t>{1UZ})) << "the held tag at the same index";
        expect(got.tags.size() == 2UZ && got.tags.front().map.contains(gr::property_map::key_type{"tag0"})) << "each its own tag, in the order they crossed";
    };

    "the frequency-translating identity"_test = [] {
        constexpr int            kTaps = 143;
        constexpr gr::Size_t     kD    = 10U;
        const double             w0    = 2.0 * std::numbers::pi * 0.2375;
        const double             phi   = w0 * 0.5 * static_cast<double>(kTaps - 1);
        const std::vector<float> h     = gr::filter::fir::design::kaiserLowpass(kTaps, 0.02, 60.0);

        std::vector<CF> composite(h.size());
        for (std::size_t i = 0UZ; i < h.size(); ++i) {
            composite[i] = CF{static_cast<float>(static_cast<double>(h[i]) * std::cos(w0 * static_cast<double>(i))), static_cast<float>(static_cast<double>(h[i]) * std::sin(w0 * static_cast<double>(i)))};
        }

        const std::vector<float> x = noise<float>(20000UZ, 0xA24BAED4963EE407ULL);

        FirFilter<float, CF> folded = makeFir<float, CF>({{"taps", composite}, {"decimation", kD}});
        auto                 y      = run(folded, x);
        for (std::size_t k = 0UZ; k < y.samples.size(); ++k) { // derotate at the output rate, from the same initial phase
            const double angle = -(phi + w0 * static_cast<double>(kD) * static_cast<double>(k));
            y.samples[k] *= CF{static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle))};
        }

        std::vector<CF> rotated(x.size()); // the same constant folded into the input rotator's initial phase
        for (std::size_t n = 0UZ; n < x.size(); ++n) {
            const double angle = -(phi + w0 * static_cast<double>(n));
            rotated[n]         = CF{static_cast<float>(static_cast<double>(x[n]) * std::cos(angle)), static_cast<float>(static_cast<double>(x[n]) * std::sin(angle))};
        }
        FirFilter<CF, float> composed = makeFir<CF, float>({{"taps", h}, {"decimation", kD}});
        const auto           v        = run(composed, rotated);

        expect(eq(y.samples.size(), v.samples.size()));
        double rms   = 0.0;
        double worst = 0.0;
        for (std::size_t k = 0UZ; k < v.samples.size(); ++k) {
            rms += static_cast<double>(std::norm(v.samples[k]));
            worst = std::max(worst, static_cast<double>(std::abs(y.samples[k] - v.samples[k])));
        }
        rms = std::sqrt(rms / static_cast<double>(v.samples.size()));
        expect(lt(worst, 1e-5 * rms)) << std::format("the fold and the composition are the same filter: residual {:g} against rms {:g}", worst, rms);
    };

    "degenerate settings"_test = [] {
        expect(throws([] { std::ignore = makeFir<float, float>({{"taps", std::vector<float>{1.0f}}, {"decimation", 0U}}); }));
        expect(throws([] { std::ignore = makeFir<float, float>({{"taps", std::vector<float>{}}, {"decimation", 1U}}); }));

        FirFilter<float, float> live = makeFir<float, float>({{"taps", std::vector<float>{1.0f}}, {"decimation", 1U}});
        expect(!gr::testing::setAndApply(live, {{"decimation", 0U}}).empty()) << "and on a live change";

        // a unit tap at M = 1 is a bit-exact pass-through, tags included
        FirFilter<CF, float>       through = makeFir<CF, float>({{"taps", std::vector<float>{1.0f}}, {"decimation", 1U}});
        const std::vector<CF>      x       = noise<CF>(500UZ, 0x3C79AC492BA7B653ULL);
        const std::vector<gr::Tag> tags{gr::Tag{7UZ, tagKey(0)}, gr::Tag{300UZ, tagKey(1)}};
        const auto                 got = test::runDecimating<CF>(through, std::span<const CF>(x), 100UZ, 1UZ, std::span<const gr::Tag>(tags)).value();
        expect(that % (got.samples == x)) << "bit for bit";
        expect(that % (got.offsetsOf("tag0") == std::vector<std::size_t>{7UZ}));
        expect(that % (got.offsetsOf("tag1") == std::vector<std::size_t>{300UZ}));
    };

    "a decimator consumes every chunk it is given, a tag held past the call among them"_test = [] {
        // 31 taps delay by 15. At M = 4 the trigger on the last of 40 inputs maps to output 14, past the 10 outputs its
        // call makes. The call still makes all 10 outputs and consumes all 40 inputs.
        constexpr gr::Size_t  kDecimation = 4U;
        constexpr std::size_t kChunks     = 10UZ;
        constexpr std::size_t kInputs     = kChunks * kDecimation;

        gr::PortOut<float>      upstream;
        gr::PortIn<float>       downstream;
        FirFilter<float, float> block({{"taps", gr::filter::fir::design::kaiserLowpass(31, 0.1, 60.0)}, {"decimation", kDecimation}});
        expect(fatal(upstream.connect(block.in).has_value()));
        expect(fatal(block.out.connect(downstream).has_value()));
        block.init(std::make_shared<gr::Sequence>());
        expect(fatal(block.changeStateTo(gr::lifecycle::State::RUNNING).has_value()));

        for (std::size_t burst = 0UZ; burst < 2UZ; ++burst) {
            upstream.publishTag(gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("last")}}, kInputs - 1UZ);
            {
                auto input = upstream.reserve<gr::SpanReleasePolicy::ProcessAll>(kInputs);
                std::ranges::fill(input, 1.0f);
            }
            for (std::size_t call = 0UZ; call < kInputs && block.in.streamReader().available() > 0UZ; ++call) {
                std::ignore = block.work(std::numeric_limits<std::size_t>::max());
            }
            expect(eq(block.in.streamReader().available(), 0UZ)) << std::format("burst {}: every input consumed", burst);
            expect(eq(downstream.streamReader().available(), (burst + 1UZ) * kChunks)) << std::format("burst {}: every chunk's output made", burst);
        }
    };
};

int main() { /* tests are automatically registered and run */ }
