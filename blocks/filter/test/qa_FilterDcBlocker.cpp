#include <boost/ut.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/Tag.hpp>
#include <gnuradio-4.0/YamlPmt.hpp>
#include <gnuradio-4.0/filter/DcBlocker.hpp>
#include <gnuradio-4.0/meta/UnitTestHelper.hpp>
#include <gnuradio-4.0/testing/BackgroundRun.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/NullSources.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>

#include "StreamEndSink.hpp"

namespace {

using gr::blocks::filter::DcBlocker;

using CF = std::complex<float>;

constexpr gr::Size_t kLength = 32U;
constexpr gr::Size_t kReseed = 4096U;

template<typename T>
[[nodiscard]] DcBlocker<T> makeBlock(gr::property_map settings) {
    DcBlocker<T> block(std::move(settings));
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    return block;
}

template<typename T>
[[nodiscard]] std::vector<T> run(DcBlocker<T>& block, std::span<const T> input, std::size_t chunkSize = 0UZ) {
    std::vector<T>    output(input.size());
    const std::size_t stride = chunkSize == 0UZ ? std::max(input.size(), 1UZ) : chunkSize;
    for (std::size_t base = 0UZ; base < input.size(); base += stride) {
        const std::size_t count = std::min(stride, input.size() - base);
        std::ignore             = block.processBulk(input.subspan(base, count), std::span<T>(output).subspan(base, count));
    }
    return output;
}

/// @brief |H(f)| measured, by running a complex exponential through and reading the settled magnitude.
[[nodiscard]] double response(bool longForm, double normalizedFrequency) {
    DcBlocker<CF>   block = makeBlock<CF>({{"length", kLength}, {"long_form", longForm}});
    std::vector<CF> input(8192UZ);
    for (std::size_t i = 0UZ; i < input.size(); ++i) {
        const double phase = 2.0 * std::numbers::pi * normalizedFrequency * static_cast<double>(i);
        input[i]           = CF{static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase))};
    }
    const std::vector<CF> output = run<CF>(block, std::span<const CF>(input));
    return static_cast<double>(std::abs(output.back()));
}

/// @brief The frequency at which the measured response crosses -3 dB, by bisection.
[[nodiscard]] double corner(bool longForm) {
    double low = 1e-4, high = 0.04;
    for (int step = 0; step < 24; ++step) {
        const double middle = 0.5 * (low + high);
        if (response(longForm, middle) < std::numbers::sqrt2 / 2.0) {
            low = middle;
        } else {
            high = middle;
        }
    }
    return 0.5 * (low + high);
}

/// The writable settings, round-tripped through YAML.
template<typename TBlock>
[[nodiscard]] gr::property_map savedSettings(TBlock& block) {
    gr::property_map stored;
    const auto&      writable = block.writableMembers();
    for (const auto& [key, value] : gr::testing::inForce(block)) {
        if (writable.contains(std::string(key))) {
            stored.insert_or_assign(key, value);
        }
    }
    return gr::pmt::yaml::deserialize(gr::pmt::yaml::serialize(stored)).value_or(gr::property_map{});
}

/// Moves @p block through @p states in order, as a scheduler does. True when every move succeeds.
template<typename TBlock>
[[nodiscard]] bool moveThrough(TBlock& block, std::initializer_list<gr::lifecycle::State> states) {
    return std::ranges::all_of(states, [&block](gr::lifecycle::State state) { return block.changeStateTo(state).has_value(); });
}

/// A block built from `settings`, after `init()`.
template<typename TBlock>
[[nodiscard]] std::unique_ptr<TBlock> loaded(const gr::property_map& settings) {
    auto block = std::make_unique<TBlock>(settings);
    block->init(std::make_shared<gr::Sequence>());
    return block;
}

[[nodiscard]] std::vector<float> pseudoRandom(std::size_t nSamples) {
    std::vector<float> input(nSamples);
    std::uint64_t      state = 0xB7E151628AED2A6BULL;
    for (std::size_t i = 0UZ; i < nSamples; ++i) {
        state    = state * 6364136223846793005ULL + 1442695040888963407ULL;
        input[i] = static_cast<float>(static_cast<double>(state >> 11U) / static_cast<double>(1ULL << 53U) - 0.5);
    }
    return input;
}

/// @brief The same pipeline in double, as the drift reference.
[[nodiscard]] std::vector<double> referenceBlocker(std::span<const float> input, std::size_t length, std::size_t stages) {
    const std::size_t   delay = stages / 2UZ * (length - 1UZ);
    std::vector<double> chain(input.begin(), input.end());
    for (std::size_t s = 0UZ; s < stages; ++s) {
        std::vector<double> next(chain.size());
        for (std::size_t n = 0UZ; n < chain.size(); ++n) {
            const std::size_t first = n + 1UZ >= length ? n + 1UZ - length : 0UZ;
            double            sum   = 0.0;
            for (std::size_t at = first; at <= n; ++at) {
                sum += chain[at];
            }
            next[n] = sum / static_cast<double>(length);
        }
        chain = std::move(next);
    }
    std::vector<double> output(input.size());
    for (std::size_t n = 0UZ; n < input.size(); ++n) {
        output[n] = (n >= delay ? static_cast<double>(input[n - delay]) : 0.0) - chain[n];
    }
    return output;
}

/// Runs `nSamples` through a `DcBlocker<float>` made with `settings`, with a tag carrying `gr:trigger_name` and a key
/// in the default domain on each input of `at`.
[[nodiscard]] gr::blocks::filter::testing::EndRun runTagged(gr::property_map settings, gr::Size_t nSamples, std::initializer_list<std::size_t> at) {
    using gr::blocks::testing::ProcessFunction;
    using gr::blocks::testing::TagSource;

    gr::Graph graph;
    auto&     source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", nSamples}, {"mark_tag", false}});
    for (const std::size_t offset : at) {
        source._tags.emplace_back(offset, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("edge")}, {gr::property_map::key_type{"private_key"}, std::string("carried")}});
    }
    auto& block = graph.emplaceBlock<DcBlocker<float>>(std::move(settings));
    auto  sinks = gr::blocks::filter::testing::connectEndSinks<float>(graph, block);

    gr::blocks::filter::testing::EndRun run;
    if (!graph.connect<"out", "in">(source, block).has_value() || !sinks.has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran        = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.samples    = sinks->end._samples.size();
    run.endIndex   = sinks->end.endIndex();
    run.tags       = sinks->end._tags;
    run.sampleTags = sinks->samples._tags;
    run.ran        = run.ran && sinks->samples._samples.size() == run.samples;
    return run;
}

/// The value `get()` returns for `key` as a `gr::Size_t`, or the largest value when it holds none.
[[nodiscard]] gr::Size_t reported(DcBlocker<float>& block, const char* key) { return block.get<gr::Size_t>(key).value_or(std::numeric_limits<gr::Size_t>::max()); }

/// Sets and applies `settings`. True when every key is refused.
[[nodiscard]] bool refused(DcBlocker<float>& block, gr::property_map settings) { return gr::testing::refusesAll(block, std::move(settings)); }

/// What a scheduled run of a `DcBlocker<float>` delivered, and the `reseed_interval` it held at the end.
struct RetunedRun {
    bool               ran = false;
    std::vector<float> samples;
    gr::Size_t         interval         = 0U;
    gr::Size_t         reportedInterval = 0U;
};

/// Runs 8192 counted samples carrying `tags` through a long-form `DcBlocker<float>` of length `kLength`, with
/// `length` and `reseed_interval` coupled to tag keys of their names.
[[nodiscard]] RetunedRun runRetuned(const std::vector<gr::Tag>& tags) {
    using gr::blocks::testing::ProcessFunction;
    using gr::blocks::testing::TagSink;
    using gr::blocks::testing::TagSource;

    gr::Graph graph;
    auto&     source   = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", 8192U}, {"mark_tag", false}});
    source._tags       = tags;
    auto&      block   = graph.emplaceBlock<DcBlocker<float>>({{"length", kLength}, {"long_form", true}});
    const bool coupled = block.setTagCouplings({{"length", std::string("length")}, {"reseed_interval", std::string("reseed_interval")}}).has_value();
    auto&      sink    = graph.emplaceBlock<TagSink<float, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

    RetunedRun run;
    if (!coupled || !graph.connect<"out", "in">(source, block).has_value() || !graph.connect<"out", "in">(block, sink).has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran              = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.samples          = std::vector<float>(sink._samples.begin(), sink._samples.end());
    run.interval         = block.settings.reseed_interval.value;
    run.reportedInterval = reported(block, "reseed_interval");
    return run;
}

namespace reference {

using gr::blocks::filter::detail::RealOf;

/// A length-D moving average by running sum, one sample per step. A step with `reseed` set recomputes the sum from
/// the history, oldest sample first.
template<typename T>
struct Boxcar {
    std::vector<T> _history{};
    std::size_t    _cursor = 0UZ;
    T              _sum{};

    void configure(std::size_t length) {
        _history.assign(length, T{});
        _cursor = 0UZ;
        _sum    = T{};
    }

    [[nodiscard]] T step(T sample, bool reseed) noexcept {
        const T dropped   = _history[_cursor];
        _history[_cursor] = sample;
        _cursor           = _cursor + 1UZ == _history.size() ? 0UZ : _cursor + 1UZ;
        if (reseed) {
            T sum{};
            for (std::size_t k = 0UZ; k < _history.size(); ++k) {
                sum += _history[(_cursor + k) % _history.size()];
            }
            _sum = sum;
        } else {
            _sum += sample - dropped;
        }
        return _sum / static_cast<typename RealOf<T>::type>(_history.size());
    }
};

/// `DcBlocker` sample by sample, a `Boxcar` object per stage and a reseed test on every sample.
template<typename T>
struct DcBlocker : gr::Block<DcBlocker<T>>, gr::blocks::filter::detail::DelayedTagFilter<DcBlocker<T>, T, T> {
    gr::PortIn<T>  in;
    gr::PortOut<T> out;

    struct Settings {
        gr::Annotated<gr::Size_t, gr::Limits<gr::Min<2U>>, gr::StoppedOnly> length          = 32U;
        gr::Annotated<bool, gr::StoppedOnly>                                long_form       = true;
        gr::Annotated<gr::Size_t, gr::Limits<gr::Min<1U>>>                  reseed_interval = 4096U;

        GR_MAKE_REFLECTABLE(Settings, length, long_form, reseed_interval);
    } settings;

    struct Status {
        gr::Annotated<gr::Size_t> group_delay = 62U;

        GR_MAKE_REFLECTABLE(Status, group_delay);
    } status;

    GR_MAKE_REFLECTABLE(DcBlocker, in, out, settings, status);

    std::vector<Boxcar<T>> _stages{};
    std::vector<T>         _delay{};
    std::size_t            _cursor        = 0UZ;
    std::uint64_t          _offset        = 0ULL;
    gr::Size_t             _builtLength   = settings.length.value;
    bool                   _builtLongForm = settings.long_form.value;
    gr::Size_t             _interval      = settings.reseed_interval.value;

    explicit DcBlocker(gr::property_map init = {}) : gr::Block<DcBlocker<T>>(std::move(init)) { build(_builtLength, _builtLongForm); }

    void start() { this->tagsStart(); }

    void applySettings(const Settings& s) {
        _interval = s.reseed_interval;
        if (s.length != _builtLength || s.long_form != _builtLongForm) {
            build(s.length, s.long_form);
        }
        status.group_delay = static_cast<gr::Size_t>(_delay.size());
    }

    void reset() { build(_builtLength, _builtLongForm); }

    [[nodiscard]] std::size_t tagDecimation() const noexcept { return 1UZ; }

    [[nodiscard]] std::optional<std::uint64_t> twiceTagDelay() const noexcept { return 2ULL * static_cast<std::uint64_t>(_delay.size()); }

    void filterSamples(std::span<const T> input, std::span<T> output) noexcept {
        const std::size_t nSamples = std::min(input.size(), output.size());
        const std::size_t interval = _interval;
        for (std::size_t i = 0UZ; i < nSamples; ++i) {
            const bool reseed = _offset % interval == 0ULL;
            T          value  = input[i];
            for (Boxcar<T>& stage : _stages) {
                value = stage.step(value, reseed);
            }
            const T aligned = _delay[_cursor];
            _delay[_cursor] = input[i];
            _cursor         = _cursor + 1UZ == _delay.size() ? 0UZ : _cursor + 1UZ;
            output[i]       = aligned - value;
            ++_offset;
        }
    }

private:
    void build(gr::Size_t newLength, bool newLongForm) {
        _stages.assign(newLongForm ? 4UZ : 2UZ, Boxcar<T>{});
        for (Boxcar<T>& stage : _stages) {
            stage.configure(newLength);
        }
        _delay.assign((newLongForm ? 2UZ : 1UZ) * (static_cast<std::size_t>(newLength) - 1UZ), T{});
        _cursor        = 0UZ;
        _offset        = 0ULL;
        _builtLength   = newLength;
        _builtLongForm = newLongForm;
    }
};

} // namespace reference

/// True when @p a and @p b hold the same bits.
template<typename T>
[[nodiscard]] bool sameBits(std::span<const T> a, std::span<const T> b) {
    return std::ranges::equal(std::as_bytes(a), std::as_bytes(b));
}

/// A random stream with a DC offset that changes every 1000 samples, so a running sum and its recomputation round
/// differently.
template<typename T>
[[nodiscard]] std::vector<T> offsetNoise(std::size_t nSamples) {
    const std::vector<float> noise = pseudoRandom(2UZ * nSamples);
    std::vector<T>           input(nSamples);
    for (std::size_t i = 0UZ; i < nSamples; ++i) {
        const float offset = 300.f * static_cast<float>(i / 1000UZ % 3UZ);
        if constexpr (std::same_as<T, float>) {
            input[i] = offset + noise[i];
        } else {
            input[i] = T(offset + noise[2UZ * i], noise[2UZ * i + 1UZ] - offset);
        }
    }
    return input;
}

/// One step of a scripted run: the settings applied first, then the samples filtered in chunks.
struct Leg {
    gr::property_map settings;
    std::size_t      nSamples = 0UZ;
};

/// The output of `TBlock` over @p input along @p legs, in chunks that cycle through 1, 7, 100, 333, 4096 and 2 samples.
template<typename TBlock, typename T>
[[nodiscard]] std::vector<T> runLegs(std::span<const T> input, std::initializer_list<Leg> legs) {
    TBlock block(gr::property_map{});
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }

    constexpr std::size_t kChunks[] = {1UZ, 7UZ, 100UZ, 333UZ, 4096UZ, 2UZ};
    std::vector<T>        output(input.size());
    std::size_t           at    = 0UZ;
    std::size_t           chunk = 0UZ;
    for (const Leg& leg : legs) {
        std::ignore = gr::testing::setAndApply(block, leg.settings);
        for (const std::size_t end = std::min(at + leg.nSamples, input.size()); at < end; chunk = (chunk + 1UZ) % std::size(kChunks)) {
            const std::size_t count = std::min(kChunks[chunk], end - at);
            std::ignore             = block.processBulk(input.subspan(at, count), std::span<T>(output).subspan(at, count));
            at += count;
        }
    }
    return output;
}

/// What a scheduled run delivered: the samples and every tag at the end sink, the end-of-stream index included.
struct ComparedRun {
    bool                 ran = false;
    std::vector<float>   samples;
    std::vector<gr::Tag> tags;
};

/// Runs @p values through `TBlock`, its `reseed_interval` coupled to a tag key of that name, with @p tags on the input.
template<typename TBlock>
[[nodiscard]] ComparedRun runCompared(const std::vector<float>& values, const std::vector<gr::Tag>& tags) {
    using gr::blocks::testing::ProcessFunction;
    using gr::blocks::testing::TagSource;

    gr::Graph graph;
    auto&     source   = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(values.size())}, {"values", gr::Tensor<float>(values.begin(), values.end())}});
    source._tags       = tags;
    auto&      block   = graph.emplaceBlock<TBlock>({{"length", kLength}, {"long_form", true}, {"reseed_interval", gr::Size_t(100)}});
    const bool coupled = block.setTagCouplings({{"reseed_interval", std::string("reseed_interval")}}).has_value();
    auto       sinks   = gr::blocks::filter::testing::connectEndSinks<float>(graph, block);

    ComparedRun run;
    if (!coupled || !graph.connect<"out", "in">(source, block).has_value() || !sinks.has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran     = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.samples = std::vector<float>(sinks->end._samples.begin(), sinks->end._samples.end());
    run.tags    = sinks->end._tags;
    return run;
}

} // namespace

const boost::ut::suite<"DcBlocker"> dcBlockerTests = [] {
    using namespace boost::ut;

    "a constant is removed exactly"_test = [] {
        for (const bool longForm : {true, false}) {
            // The pipeline fills in stages*(D-1) samples, twice the group delay. The cascade's impulse response is
            // stages*(D-1)+1 long, and the group delay is its center. The step transient is exactly half way at the
            // group delay and ends at the fill.
            const std::size_t        transient = (longForm ? 4UZ : 2UZ) * (kLength - 1UZ);
            DcBlocker<float>         block     = makeBlock<float>({{"length", kLength}, {"long_form", longForm}});
            const std::vector<float> input(2000UZ, 1.f);
            const std::vector<float> output = run<float>(block, std::span<const float>(input));
            for (std::size_t n = transient; n < output.size(); ++n) {
                expect(lt(std::abs(static_cast<double>(output[n])), 1e-6)) << (longForm ? "long" : "short") << " form at " << n;
            }

            DcBlocker<CF>         complexBlock = makeBlock<CF>({{"length", kLength}, {"long_form", longForm}});
            const std::vector<CF> complexInput(2000UZ, CF{1.f, 1.f});
            const std::vector<CF> complexOutput = run<CF>(complexBlock, std::span<const CF>(complexInput));
            for (std::size_t n = transient; n < complexOutput.size(); ++n) {
                expect(lt(static_cast<double>(std::abs(complexOutput[n])), 1e-6)) << "complex " << (longForm ? "long" : "short") << " at " << n;
            }
        }
    };

    "group_delay is stated and is where the step is half way"_test = [] {
        for (const bool longForm : {true, false}) {
            const std::size_t stages = longForm ? 4UZ : 2UZ;
            const std::size_t delay  = stages / 2UZ * (kLength - 1UZ);

            DcBlocker<float> block = makeBlock<float>({{"length", kLength}, {"long_form", longForm}});
            expect(eq(block.status.group_delay.value, static_cast<gr::Size_t>(delay)));

            const std::vector<float> input(2000UZ, 1.f);
            const std::vector<float> output = run<float>(block, std::span<const float>(input));
            expect(lt(std::abs(std::abs(static_cast<double>(output[delay])) - 0.5), 0.05)) << (longForm ? "long" : "short") << " form is half way through its transient at the group delay";
            expect(gt(std::abs(static_cast<double>(output[delay - 1UZ])), 0.1)) << "which is well inside it, not at its end";
        }
    };

    "the passband follows |1 - A(f)^stages|"_test = [] {
        const auto formula = [](bool longForm, double f) {
            const double d = static_cast<double>(kLength);
            const double a = std::sin(std::numbers::pi * d * f) / (d * std::sin(std::numbers::pi * f));
            return std::abs(1.0 - std::pow(a, longForm ? 4.0 : 2.0));
        };
        for (const double f : {0.005, 0.010, 0.015625, 0.200}) {
            for (const bool longForm : {true, false}) {
                const double want = formula(longForm, f);
                expect(lt(std::abs(response(longForm, f) - want) / want, 1e-3)) << (longForm ? "long" : "short") << " form at f/fs = " << f << ", formula " << want;
            }
        }
        expect(gt(response(true, 0.2), response(false, 0.2))) << "the long form is the flatter of the two";
    };

    "the long form has the narrower notch as well"_test = [] {
        const double longCorner  = corner(true);
        const double shortCorner = corner(false);
        expect(lt(std::abs(longCorner - 0.013088) / 0.013088, 0.05)) << "long form corner measured at " << longCorner;
        expect(lt(std::abs(shortCorner - 0.017908) / 0.017908, 0.05)) << "short form corner measured at " << shortCorner;
        expect(lt(longCorner, shortCorner)) << "the long form's corner is the lower of the two";

        expect(lt(std::abs(response(true, 1.0 / static_cast<double>(kLength)) - 1.0), 1e-3)) << "and the response is back at unity on the boxcar's own null";
    };

    "the output is bit-identical whatever the chunking"_test = [] {
        const std::vector<float> input = pseudoRandom(4UZ * kReseed);
        const gr::property_map   settings{{"length", kLength}, {"long_form", true}, {"reseed_interval", kReseed}};

        DcBlocker<float>         reference = makeBlock<float>(settings);
        const std::vector<float> want      = run<float>(reference, std::span<const float>(input));

        for (const std::size_t chunkSize : {1UZ, 7UZ, 32UZ, 4095UZ, 4096UZ, 4097UZ}) {
            DcBlocker<float>         block = makeBlock<float>(settings);
            const std::vector<float> got   = run<float>(block, std::span<const float>(input), chunkSize);
            expect(std::ranges::equal(got, want)) << "chunk size " << chunkSize;
        }
    };

    "the output is the per-sample form's, bit for bit, through reseeds and changes of the interval and the length"_test = [] {
        const auto compare = []<typename T>(const char* type) {
            const std::vector<T>             input = offsetNoise<T>(8250UZ);
            const std::initializer_list<Leg> legs  = {
                {{{"length", kLength}, {"long_form", true}, {"reseed_interval", gr::Size_t(100)}}, 1000UZ}, // ten reseeds
                {{{"reseed_interval", gr::Size_t(37)}}, 500UZ},                                             // the next one 36 samples on
                {{{"reseed_interval", gr::Size_t(1)}}, 50UZ},                                               // one on every sample
                {{{"reseed_interval", gr::Size_t(4096)}}, 5000UZ},
                {{{"length", gr::Size_t(16)}, {"long_form", false}, {"reseed_interval", gr::Size_t(64)}}, 1000UZ},
                {{{"length", gr::Size_t(5)}, {"long_form", true}}, 700UZ},
            };
            const std::vector<T> want = runLegs<reference::DcBlocker<T>, T>(std::span<const T>(input), legs);
            const std::vector<T> got  = runLegs<DcBlocker<T>, T>(std::span<const T>(input), legs);
            expect(sameBits(std::span<const T>(got), std::span<const T>(want))) << type;

            const std::vector<T> shifted = runLegs<reference::DcBlocker<T>, T>(std::span<const T>(input), {{{{"reseed_interval", gr::Size_t(99)}}, 1000UZ}});
            expect(!sameBits(std::span<const T>(shifted).first(1000UZ), std::span<const T>(want).first(1000UZ))) << type << ": the stream tells the reseed positions apart";
        };
        compare.template operator()<float>("float");
        compare.template operator()<CF>("complex<float>");
    };

    "samples and tags leave as the per-sample form's while tags move the reseed interval"_test = [] {
        const std::vector<float>   values = offsetNoise<float>(6000UZ);
        const auto                 marker = [] { return gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("edge")}, {gr::property_map::key_type{"private_key"}, std::string("carried")}}; };
        const std::vector<gr::Tag> tags{{777UZ, marker()}, {1500UZ, {{"reseed_interval", gr::Size_t(37)}}}, {3001UZ, {{"reseed_interval", gr::Size_t(1)}}}, {3050UZ, {{"reseed_interval", gr::Size_t(4096)}}}, {4000UZ, marker()}, {5990UZ, marker()}};
        const ComparedRun          want = runCompared<reference::DcBlocker<float>>(values, tags);
        const ComparedRun          got  = runCompared<DcBlocker<float>>(values, tags);
        expect(want.ran && got.ran);
        expect(eq(got.samples.size(), values.size()));
        expect(sameBits(std::span<const float>(got.samples), std::span<const float>(want.samples)));
        expect(eq(gr::blocks::filter::testing::offsetsOf(want.tags, "private_key").size(), 3UZ)) << "the run carries the marker tags";
        expect(got.tags == want.tags) << "the same tags at the same outputs, in the same order";
    };

    "the reseed keeps the drift bounded"_test = [] {
        const std::vector<float>  input = pseudoRandom(1000000UZ);
        const std::vector<double> want  = referenceBlocker(std::span<const float>(input), kLength, 2UZ);

        const auto drift = [&input, &want](gr::Size_t interval) {
            DcBlocker<float>         block = makeBlock<float>({{"length", kLength}, {"long_form", false}, {"reseed_interval", interval}});
            const std::vector<float> got   = run<float>(block, std::span<const float>(input), 997UZ);
            double                   worst = 0.0;
            for (std::size_t n = 0UZ; n < got.size(); ++n) {
                worst = std::max(worst, std::abs(static_cast<double>(got[n]) - want[n]));
            }
            return worst;
        };

        const double reseeded  = drift(kReseed);
        const double unbounded = drift(1000000000U); // the same run with no reseed inside a million samples
        std::println("DcBlocker short-form drift over 1e6 samples: {:.3e} at R = {}, {:.3e} with no reseed", reseeded, kReseed, unbounded);
        expect(lt(reseeded, 7e-7)) << "the bound is a factor of two above the drift this pipeline shows";
        expect(gt(unbounded, 2.0 * reseeded)) << "and the reseed is what holds it there";
    };

    "a length below two is rejected at construction"_test = [] {
        expect(throws([] { std::ignore = makeBlock<float>({{"length", 1U}}); }));
        expect(throws([] { std::ignore = makeBlock<float>({{"length", 0U}}); }));
    };

    "nanoseconds per sample"_test = [] {
        if (std::getenv("ENABLE_BENCHMARK_TESTS") == nullptr) {
            return; // opt-in, since a throughput figure belongs to a controlled run and not to every ctest invocation
        }
        using Clock = std::chrono::steady_clock;

        const std::vector<float> x = pseudoRandom(1UZ << 16);
        std::vector<float>       y(x.size());

        struct Arm {
            const char*      label;
            gr::property_map settings;
        };
        const Arm     kArms[]  = {{"DcBlocker<float> long D=32", {{"length", kLength}, {"long_form", true}}}, {"DcBlocker<float> short D=32", {{"length", kLength}, {"long_form", false}}}};
        constexpr int kRepeats = 7;

        std::vector<DcBlocker<float>> blocks;
        for (const Arm& arm : kArms) {
            blocks.push_back(makeBlock<float>(arm.settings));
        }

        std::vector<double> best(std::size(kArms), 1e30);
        std::vector<double> worst(std::size(kArms), 0.0);
        for (int repeat = 0; repeat < kRepeats; ++repeat) { // arms interleaved, so a thermal drift moves all of them
            for (std::size_t a = 0UZ; a < std::size(kArms); ++a) {
                const auto start = Clock::now();
                std::ignore      = blocks[a].processBulk(std::span<const float>(x), std::span<float>(y));
                const double ns  = static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count()) / static_cast<double>(x.size());
                best[a]          = std::min(best[a], ns);
                worst[a]         = std::max(worst[a], ns);
            }
        }
        for (std::size_t a = 0UZ; a < std::size(kArms); ++a) {
            std::println("{}: best {:.3f} ns/sample, spread {:.3f} ns", kArms[a].label, best[a], worst[a] - best[a]);
        }
    };

    "every tag moves by the group delay, and a tag past the end leaves at the end-of-stream index"_test = [] {
        for (const bool longForm : {true, false}) {
            const std::size_t delay = (longForm ? 2UZ : 1UZ) * (kLength - 1UZ);
            const auto        got   = runTagged({{"length", kLength}, {"long_form", longForm}}, 2048U, {7UZ, 300UZ, 2047UZ - delay, 2048UZ - delay, 2047UZ});
            expect(got.ran);
            expect(eq(got.samples, 2048UZ)) << "every output";
            expect(that % (got.endIndex == std::optional<std::size_t>{2048UZ})) << "the stream ends one past the last output";
            for (const std::string_view key : {std::string_view(gr::tag::TRIGGER_NAME.key()), std::string_view("private_key")}) {
                expect(that % (got.offsetsOf(key) == std::vector<std::size_t>{7UZ + delay, 300UZ + delay, 2047UZ, 2048UZ, 2048UZ})) << std::format("{} form: {} on input i leaves on output i + {}, and past the last output at the end-of-stream index", longForm ? "long" : "short", key, delay);
                expect(that % (got.sampleOffsetsOf(key) == std::vector<std::size_t>{7UZ + delay, 300UZ + delay, 2047UZ})) << std::format("{}: a sample-by-sample consumer sees the tags on samples", key);
            }
        }
    };

    "tags that an upstream blocker leaves at its end-of-stream index leave this one at its own"_test = [] {
        constexpr gr::Size_t kInputs = 512U;
        for (const bool longForm : {true, false}) {
            const std::size_t delay = (longForm ? 2UZ : 1UZ) * (kLength - 1UZ);
            const std::size_t both  = 2UZ * delay;
            // 100 lies inside the stream, the next two on the last output and one past it, the last two past both delays
            const std::vector<std::size_t> at{100UZ, kInputs - 1UZ - both, kInputs - both, kInputs - 8UZ, kInputs - 1UZ};
            std::vector<gr::Tag>           tags;
            for (const std::size_t offset : at) {
                tags.emplace_back(offset, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("edge")}, {gr::property_map::key_type{"private_key"}, std::string("carried")}});
            }
            const gr::property_map settings{{"length", kLength}, {"long_form", longForm}};
            const auto             got = gr::blocks::filter::testing::runChained<DcBlocker<float>, DcBlocker<float>>(settings, settings, kInputs, tags);
            expect(got.ran);
            expect(eq(got.samples, std::size_t{kInputs})) << "every output";
            expect(that % (got.endIndex == std::optional<std::size_t>{std::size_t{kInputs}})) << "the stream ends one past the last output";
            for (const std::string_view key : {std::string_view(gr::tag::TRIGGER_NAME.key()), std::string_view("private_key")}) {
                expect(that % (got.offsetsOf(key) == std::vector<std::size_t>{100UZ + both, kInputs - 1UZ, kInputs, kInputs, kInputs})) << std::format("{} form: {} moves by both delays, and a tag the first blocker leaves at its end index leaves the second at the downstream end index", longForm ? "long" : "short", key);
                expect(that % (got.sampleOffsetsOf(key) == std::vector<std::size_t>{100UZ + both, kInputs - 1UZ})) << std::format("{}: a sample-by-sample consumer sees only the tags that lie on samples", key);
            }
        }
    };

    "length and long_form are refused while the block runs and accepted while it is stopped"_test = [] {
        const auto running = [](gr::property_map settings) {
            auto block = std::make_unique<DcBlocker<float>>(std::move(settings));
            if (const auto first = block->check({}); !first.has_value()) {
                throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
            }
            expect(moveThrough(*block, {gr::lifecycle::State::INITIALISED, gr::lifecycle::State::RUNNING}));
            return block;
        };
        const auto live = [](DcBlocker<float>& block, gr::property_map changes) { return gr::testing::setAndApply(block, std::move(changes)); };

        {
            auto block = running({{"length", gr::Size_t(32)}, {"long_form", true}});
            expect(!live(*block, {{"length", gr::Size_t(64)}}).empty()) << "a running block refuses a new length";
        }
        {
            auto block = running({{"length", gr::Size_t(32)}, {"long_form", true}});
            expect(!live(*block, {{"long_form", false}}).empty()) << "and a new form";
        }
        {
            // reseed_interval touches no pipeline state and stays live: a scheduler runs the block, and the set applies
            // at its next work call. The source emits one sample and then nothing, so the run lasts until the test stops it
            gr::Graph graph;
            auto&     source = graph.emplaceBlock<gr::blocks::testing::SlowSource<float>>({{"delay", gr::Size_t{3'600'000U}}});
            auto&     block  = graph.emplaceBlock<DcBlocker<float>>({{"length", gr::Size_t(32)}, {"long_form", true}});
            auto&     sink   = graph.emplaceBlock<gr::blocks::testing::CountingSink<float>>();
            expect(fatal(graph.connect<"out", "in">(source, block).has_value() && graph.connect<"out", "in">(block, sink).has_value()));
            gr::scheduler::Simple<> scheduler;
            expect(fatal(scheduler.exchange(std::move(graph)).has_value()));
            gr::testing::BackgroundRun run(scheduler);
            expect(fatal(gr::testing::awaitRunning(block)));
            // RUNNING comes before the settings take a waiting set: the sample the sink counts is the sign of the first
            // work call
            expect(fatal(gr::testing::awaitCondition([&sink] { return sink.get<std::uint64_t>("count").value_or(0U) >= 1U; })));
            const gr::Size_t before = block.status.group_delay;
            expect(live(block, {{"reseed_interval", gr::Size_t(2048)}}).empty());
            expect(eq(block.settings.reseed_interval.value, gr::Size_t(2048)));
            expect(eq(block.status.group_delay.value, before)) << "and moves nothing the refusals protect";
            run.stop();
            expect(run.result.has_value());
        }
        {
            // a stopped block takes both
            auto             block  = running({{"length", gr::Size_t(32)}, {"long_form", true}});
            const gr::Size_t before = block->status.group_delay;
            expect(moveThrough(*block, {gr::lifecycle::State::REQUESTED_STOP, gr::lifecycle::State::STOPPED}));
            expect(live(*block, {{"length", gr::Size_t(64)}}).empty());
            expect(eq(block->settings.length.value, gr::Size_t(64)));
            expect(block->status.group_delay.value != before) << "and the rebuilt pipeline states its new delay";
        }
    };

    "a NaN or infinite input leaves the output non-finite for fewer than stages * (reseed_interval + length) samples"_test = [] {
        constexpr std::size_t kAt = 100UZ;
        for (const bool longForm : {true, false}) {
            const std::size_t stages = longForm ? 4UZ : 2UZ;
            const std::size_t delay  = stages / 2UZ * (kLength - 1UZ);
            for (const gr::Size_t interval : {kReseed, gr::Size_t(16)}) {
                const std::size_t bound = stages * (static_cast<std::size_t>(interval) + kLength);
                for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
                    const gr::property_map   settings{{"length", kLength}, {"long_form", longForm}, {"reseed_interval", interval}};
                    std::vector<float>       input = pseudoRandom(kAt + bound + 4096UZ);
                    DcBlocker<float>         clean = makeBlock<float>(settings);
                    const std::vector<float> want  = run<float>(clean, std::span<const float>(input));
                    input[kAt]                     = bad;
                    DcBlocker<float>         block = makeBlock<float>(settings);
                    const std::vector<float> got   = run<float>(block, std::span<const float>(input));

                    std::size_t last = 0UZ;
                    for (std::size_t n = 0UZ; n < got.size(); ++n) {
                        last = std::isfinite(got[n]) ? last : n;
                    }
                    const std::string label = std::format("{} form, reseed_interval {}, input {}", longForm ? "long" : "short", interval, bad);
                    expect(ge(last, kAt + delay)) << label << ": the delayed input itself is non-finite";
                    expect(lt(last, kAt + bound)) << label << ": the last non-finite output lies inside the bound";
                    expect(std::ranges::equal(std::span<const float>(got).subspan(kAt + bound), std::span<const float>(want).subspan(kAt + bound))) << label << ": and from there the output is the clean stream's, bit for bit";
                }
            }
        }
    };

    "a refused change leaves the block computing on the pipeline it accepted"_test = [] {
        // The reference sees only the accepted changes. After every refusal both blocks filter the same samples, and the
        // outputs must agree bit for bit.
        const std::vector<float> x       = pseudoRandom(6UZ * 8192UZ);
        const auto               started = [] {
            auto block = std::make_unique<DcBlocker<float>>(gr::property_map{{"length", kLength}, {"long_form", true}});
            if (const auto first = block->check({}); !first.has_value()) {
                throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
            }
            expect(moveThrough(*block, {gr::lifecycle::State::INITIALISED, gr::lifecycle::State::RUNNING}));
            return block;
        };
        const auto  apply     = [](DcBlocker<float>& block, const gr::property_map& changes) { return gr::testing::setAndApplyFedByHand(block, changes); };
        auto        block     = started();
        auto        reference = started();
        std::size_t at        = 0UZ;
        const auto  same      = [&](std::size_t count) {
            const std::span<const float> part = std::span<const float>(x).subspan(at, count);
            at += count;
            return std::ranges::equal(run<float>(*block, part), run<float>(*reference, part));
        };
        expect(same(5000UZ));

        expect(refused(*block, {{"reseed_interval", gr::Size_t(0)}})) << "the limits refuse reseed_interval = 0";
        expect(eq(block->settings.reseed_interval.value, kReseed) && eq(reported(*block, "reseed_interval"), kReseed)) << "the member and get() keep the accepted interval";
        expect(same(8192UZ)) << "the block reseeds at the accepted interval";

        expect(!apply(*block, {{"length", gr::Size_t(64)}}).empty()) << "a running block refuses a new length";
        expect(eq(block->status.group_delay.value, gr::Size_t(62))) << "and keeps the pipeline it runs";
        expect(apply(*block, {{"reseed_interval", gr::Size_t(2048)}}).empty()) << "a later change of another setting is checked on its own";
        std::ignore = apply(*reference, {{"reseed_interval", gr::Size_t(2048)}});
        expect(same(8192UZ)) << "after a refused length";

        expect(!apply(*block, {{"group_delay", gr::Size_t(5)}}).empty()) << "group_delay is read-only: the block derives it from length and long_form";
        expect(eq(reported(*block, "group_delay"), gr::Size_t(62))) << "get() returns the derived group_delay";
        expect(same(4096UZ)) << "after a refused write to group_delay";
        std::ignore = apply(*block, {{"reseed_interval", gr::Size_t(1024)}});
        std::ignore = apply(*reference, {{"reseed_interval", gr::Size_t(1024)}});
        expect(eq(block->status.group_delay.value, gr::Size_t(62))) << "an accepted application leaves group_delay at the pipeline's delay";

        for (auto* restarted : {block.get(), reference.get()}) {
            restarted->reset();
            restarted->start();
        }
        expect(eq(block->status.group_delay.value, gr::Size_t(62))) << "a restart rebuilds the accepted pipeline, not the refused length";
        expect(same(8192UZ)) << "after a restart";
    };

    "a block made from the settings saved from a configured block filters as that block"_test = [] {
        DcBlocker<float>       configured = makeBlock<float>({{"length", gr::Size_t(64)}, {"long_form", false}, {"reseed_interval", gr::Size_t(512)}});
        const gr::property_map stored     = savedSettings(configured);
        expect(!stored.contains(gr::property_map::key_type{"group_delay"})) << "the saved settings hold no read-only key";

        const auto reloaded = loaded<DcBlocker<float>>(stored);
        expect(reloaded->state() == gr::lifecycle::State::INITIALISED) << "the block accepts the delay its pipeline has";
        expect(eq(reloaded->status.group_delay.value, gr::Size_t(63)) && eq(reloaded->settings.reseed_interval.value, gr::Size_t(512)));
        const std::vector<float> x = pseudoRandom(4096UZ);
        expect(std::ranges::equal(run<float>(*reloaded, std::span<const float>(x)), run<float>(configured, std::span<const float>(x)))) << "and filters on the saved pipeline";

        // A map that names the read-only group_delay is refused whole.
        DcBlocker<float> atDefaults = makeBlock<float>({{"reseed_interval", gr::Size_t(512)}});
        gr::property_map edited     = savedSettings(atDefaults);
        edited.insert_or_assign(gr::property_map::key_type{"group_delay"}, gr::Size_t(5));
        expect(throws([&edited] { std::ignore = loaded<DcBlocker<float>>(edited); })) << "a saved group_delay is refused";
    };

    "a block saved after it refused a change of length loads again at the accepted length"_test = [] {
        constexpr gr::Size_t kAccepted = 64U;
        auto                 block     = std::make_unique<DcBlocker<float>>(gr::property_map{{"length", kAccepted}, {"long_form", false}});
        if (const auto first = block->check({}); !first.has_value()) {
            throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
        }
        expect(moveThrough(*block, {gr::lifecycle::State::INITIALISED, gr::lifecycle::State::RUNNING}));
        expect(!gr::testing::setAndApply(*block, {{"length", 2U * kAccepted}}).empty()) << "a running block refuses a new length";
        expect(eq(reported(*block, "length"), kAccepted) && eq(reported(*block, "group_delay"), kAccepted - 1U)) << "the saved settings pair the accepted length with the running pipeline's delay";

        const gr::property_map stored   = savedSettings(*block);
        const auto             reloaded = loaded<DcBlocker<float>>(stored);
        expect(reloaded->state() == gr::lifecycle::State::INITIALISED) << "the saved settings load again";
        expect(eq(reloaded->status.group_delay.value, kAccepted - 1U)) << "group_delay takes the delay D-1 of the pipeline the saved length builds";
        DcBlocker<float>         want = makeBlock<float>({{"length", kAccepted}, {"long_form", false}});
        const std::vector<float> x    = pseudoRandom(4096UZ);
        expect(std::ranges::equal(run<float>(*reloaded, std::span<const float>(x)), run<float>(want, std::span<const float>(x)))) << "and filters at the saved length";

        gr::property_map edited = stored;
        edited.insert_or_assign(gr::property_map::key_type{"group_delay"}, gr::Size_t(5));
        expect(throws([&edited] { std::ignore = loaded<DcBlocker<float>>(edited); })) << "a saved group_delay is refused with length too: the key is read-only";
    };

    "a reset to defaults that moves length back is refused while the block runs, and the block keeps its history"_test = [] {
        // The initialization stores the defaults with length 32. Each block then takes length 64 through set() while it is
        // stopped. The reference is made the same way and sees no reset.
        const std::vector<float> x       = pseudoRandom(2UZ * 8192UZ);
        const auto               retuned = [] {
            auto block = std::make_unique<DcBlocker<float>>(gr::property_map{{"length", kLength}, {"long_form", true}});
            if (const auto first = block->check({}); !first.has_value()) {
                throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
            }
            expect(gr::testing::setAndApply(*block, {{"length", gr::Size_t(64)}}).empty());
            return block;
        };
        {
            auto stopped = retuned();
            expect(eq(stopped->status.group_delay.value, gr::Size_t(126)));
            expect(stopped->resetDefaults().has_value()) << "a stopped block takes the reset";
            expect(eq(stopped->settings.length.value, kLength) && eq(stopped->status.group_delay.value, gr::Size_t(62))) << "and rebuilds at the default length";
        }

        auto block     = retuned();
        auto reference = retuned();
        expect(moveThrough(*block, {gr::lifecycle::State::INITIALISED, gr::lifecycle::State::RUNNING}));
        expect(moveThrough(*reference, {gr::lifecycle::State::INITIALISED, gr::lifecycle::State::RUNNING}));
        std::size_t at   = 0UZ;
        const auto  same = [&](std::size_t count) {
            const std::span<const float> part = std::span<const float>(x).subspan(at, count);
            at += count;
            return std::ranges::equal(run<float>(*block, part), run<float>(*reference, part));
        };
        expect(same(5000UZ));

        expect(!block->resetDefaults(gr::settings::noWait).has_value()) << "a running block refuses the reset that moves length back";
        expect(eq(block->settings.length.value, gr::Size_t(64))) << "the member takes back the length the block runs";
        expect(eq(block->status.group_delay.value, gr::Size_t(126))) << "and the block keeps the pipeline it runs";
        expect(same(8192UZ)) << "with its history, since reset() did not run";
    };

    "a length or reseed_interval outside its limits on a tag mid-run leaves the run going on the accepted pipeline"_test = [] {
        const gr::property_map accepted{{"reseed_interval", gr::Size_t(16)}};
        const RetunedRun       clean = runRetuned({gr::Tag{0UZ, accepted}});
        const RetunedRun       got   = runRetuned({gr::Tag{0UZ, accepted}, gr::Tag{3000UZ, gr::property_map{{"reseed_interval", gr::Size_t(0)}}}, gr::Tag{5000UZ, gr::property_map{{"length", gr::Size_t(1)}}}});
        expect(clean.ran && eq(clean.samples.size(), 8192UZ)) << "the reference run";
        expect(got.ran) << "the refusals go out as plain messages, and the run completes";
        expect(eq(got.samples.size(), 8192UZ));
        expect(std::ranges::equal(got.samples, clean.samples)) << "the block reseeds at the accepted interval from the refused tags on";
        expect(eq(got.interval, gr::Size_t(16)) && eq(got.reportedInterval, gr::Size_t(16))) << "the member and get() keep the accepted interval";
    };
};

int main() { /* tests are automatically registered and run */ }
