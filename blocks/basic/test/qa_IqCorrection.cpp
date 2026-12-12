#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/Tag.hpp>
#include <gnuradio-4.0/YamlPmt.hpp>
#include <gnuradio-4.0/algorithm/channel/IqImbalanceCorrector.hpp>
#include <gnuradio-4.0/algorithm/filter/SinglePoleAverage.hpp>

#include <gnuradio-4.0/basic/IqCorrection.hpp>
#include <gnuradio-4.0/sync/Pll.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>

namespace gr::blocks::basic::reference {

/// `DcOffsetCorrect` one sample per call, the estimate in the block's members.
template<typename T>
struct DcOffsetCorrect : Block<DcOffsetCorrect<T>> {
    PortIn<T>  in;
    PortOut<T> out;

    Annotated<bool, "enabled">                                                                                   enabled     = false;
    Annotated<float, "sample_rate", Limits<0.f, std::numeric_limits<float>::max(), detail::kSampleRatePositive>> sample_rate = 96000.f;
    Annotated<double, "tau", Limits<0.0, std::numeric_limits<double>::max(), detail::kTauPositive>>              tau         = 1.0;
    Annotated<double, "alpha">                                                                                   alpha       = 0.0;
    Annotated<double, "corner_hz">                                                                               corner_hz   = 0.0;

    GR_MAKE_REFLECTABLE(DcOffsetCorrect, in, out, enabled, sample_rate, tau, alpha, corner_hz);

    bool   _enabled       = enabled.value;
    float  _sampleRate    = sample_rate.value;
    double _tau           = tau.value;
    double _alpha         = 0.0;
    double _oneMinusAlpha = 1.0;
    double _real          = 0.0;
    double _imag          = 0.0;

    explicit DcOffsetCorrect(property_map init = {}) : Block<DcOffsetCorrect<T>>(std::move(init)) { accept(_enabled, _sampleRate, _tau, 1.0 / (1.0 + _tau * static_cast<double>(_sampleRate))); }

    void settingsChanged(const property_map& /*oldSettings*/, const property_map& newSettings) {
        const float  rate      = newSettings.contains("sample_rate") ? sample_rate.value : _sampleRate;
        const double seconds   = newSettings.contains("tau") ? tau.value : _tau;
        const double nextAlpha = 1.0 / (1.0 + seconds * static_cast<double>(rate));
        if (!(nextAlpha > 0.0) || nextAlpha > 1.0) {
            throw gr::exception("alpha must lie in (0, 1]");
        }
        const double nextCorner = nextAlpha * static_cast<double>(rate) / (2.0 * std::numbers::pi);
        if ((newSettings.contains("alpha") && alpha.value != nextAlpha) || (newSettings.contains("corner_hz") && corner_hz.value != nextCorner)) {
            throw gr::exception("alpha and corner_hz follow from tau and sample_rate");
        }
        accept(newSettings.contains("enabled") ? enabled.value : _enabled, rate, seconds, nextAlpha);
    }

    void reset() {
        _real = 0.0;
        _imag = 0.0;
    }

    [[nodiscard]] std::complex<double> dcEstimate() const noexcept { return {_real, _imag}; }

    [[nodiscard]] constexpr T processOne(T sample) noexcept {
        if (!_enabled) {
            return sample;
        }
        if constexpr (meta::complex_like<T>) {
            using Real            = typename T::value_type;
            const double real     = static_cast<double>(sample.real());
            const double imag     = static_cast<double>(sample.imag());
            const double nextReal = _alpha * real + _oneMinusAlpha * _real;
            const double nextImag = _alpha * imag + _oneMinusAlpha * _imag;
            if (std::isfinite(nextReal) && std::isfinite(nextImag)) {
                _real = flushed(nextReal);
                _imag = flushed(nextImag);
            }
            return T(static_cast<Real>(real - _real), static_cast<Real>(imag - _imag));
        } else {
            const double real     = static_cast<double>(sample);
            const double nextReal = _alpha * real + _oneMinusAlpha * _real;
            if (std::isfinite(nextReal)) {
                _real = flushed(nextReal);
            }
            return static_cast<T>(real - _real);
        }
    }

private:
    [[nodiscard]] static constexpr double flushed(double value) noexcept { return std::abs(value) < std::numeric_limits<double>::min() ? 0.0 : value; }

    void accept(bool on, float rate, double seconds, double nextAlpha) {
        _enabled       = on;
        _sampleRate    = rate;
        _tau           = seconds;
        _alpha         = nextAlpha;
        _oneMinusAlpha = 1.0 - nextAlpha;
        alpha          = nextAlpha;
        corner_hz      = nextAlpha * static_cast<double>(rate) / (2.0 * std::numbers::pi);
    }
};

} // namespace gr::blocks::basic::reference

namespace {

using gr::blocks::basic::FrontEndCorrection;
using gr::blocks::basic::IqSwap;
using gr::blocks::sync::PllCarrierTracking;
using gr::blocks::testing::ProcessFunction;
using gr::blocks::testing::TagSink;
using gr::blocks::testing::TagSource;

using CF = std::complex<float>;

constexpr double kPi = std::numbers::pi;

template<typename TBlock>
[[nodiscard]] TBlock make(gr::property_map settings = {}) {
    TBlock block(std::move(settings));
    block.settings().init();
    std::ignore = block.settings().applyStagedParameters();
    return block;
}

template<typename TBlock>
void apply(TBlock& block, gr::property_map settings) {
    std::ignore = block.settings().setStaged(std::move(settings));
    std::ignore = block.settings().applyStagedParameters();
}

/// Stages and applies `settings`. True when every key is refused.
template<typename TBlock>
[[nodiscard]] bool refused(TBlock& block, gr::property_map settings) {
    const std::size_t keys = settings.size();
    std::ignore            = block.settings().setStaged(std::move(settings));
    return block.settings().applyStagedParameters().failedParameters.size() == keys;
}

/// Drives a processBulk block over `input` in one call, or a processOne block one sample at a time.
template<typename TBlock, typename T>
[[nodiscard]] std::vector<T> drive(TBlock& block, std::span<const T> input) {
    std::vector<T> output(input.size());
    if constexpr (gr::HasProcessBulkFunction<TBlock>) {
        std::ignore = block.processBulk(input, std::span<T>(output));
    } else {
        for (std::size_t i = 0UZ; i < input.size(); ++i) {
            output[i] = block.processOne(input[i]);
        }
    }
    return output;
}

template<typename TBlock>
[[nodiscard]] std::vector<CF> drive(TBlock& block, const std::vector<CF>& input) {
    return drive(block, std::span<const CF>(input));
}

/// One processBulk call of `block` over the single sample `sample`.
template<typename TBlock, typename T>
[[nodiscard]] T one(TBlock& block, T sample) {
    const std::vector<T> input{sample};
    std::vector<T>       output(1UZ);
    std::ignore = block.processBulk(std::span<const T>(input), std::span<T>(output));
    return output[0];
}

/// The value `settings().get()` returns for `key`, or NaN when it holds none as a `double`.
template<typename TBlock>
[[nodiscard]] double reported(TBlock& block, const char* key) {
    const gr::property_map active = block.settings().get();
    const auto             found  = active.find(gr::property_map::key_type{key});
    if (found == active.end() || found->second.template get_if<double>() == nullptr) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return *found->second.template get_if<double>();
}

/// The writable settings, round-tripped through YAML.
template<typename TBlock>
[[nodiscard]] gr::property_map savedSettings(TBlock& block) {
    gr::property_map stored;
    const auto&      writable = block.settings().writableMembers();
    for (const auto& [key, value] : block.settings().get()) {
        if (writable.contains(std::string(key))) {
            stored.insert_or_assign(key, value);
        }
    }
    return gr::pmt::yaml::deserialize(gr::pmt::yaml::serialize(stored)).value_or(gr::property_map{});
}

/// A block built from `settings`, after `init()`.
template<typename TBlock>
[[nodiscard]] std::unique_ptr<TBlock> loaded(const gr::property_map& settings) {
    auto block = std::make_unique<TBlock>(settings);
    block->init(std::make_shared<gr::Sequence>());
    return block;
}

[[nodiscard]] std::vector<CF> flat(std::size_t count, CF value) { return std::vector<CF>(count, value); }

[[nodiscard]] std::vector<CF> tone(std::size_t count, double amplitude, double normalizedFrequency) {
    std::vector<CF> samples(count);
    for (std::size_t i = 0UZ; i < count; ++i) {
        const double phase = 2.0 * kPi * normalizedFrequency * static_cast<double>(i);
        samples[i]         = CF(static_cast<float>(amplitude * std::cos(phase)), static_cast<float>(amplitude * std::sin(phase)));
    }
    return samples;
}

struct Random {
    std::uint64_t state = 0x243f6a8885a308d3ULL;

    [[nodiscard]] double gaussian() noexcept { // Box-Muller over a splitmix stream, deterministic on every machine
        const double u1 = uniform();
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1 + 1e-300)) * std::cos(2.0 * kPi * u2);
    }

    [[nodiscard]] double uniform() noexcept {
        state += 0x9e3779b97f4a7c15ULL;
        std::uint64_t z = state;
        z               = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z               = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        z ^= z >> 31;
        return static_cast<double>(z >> 11) * 0x1.0p-53;
    }
};

[[nodiscard]] std::vector<CF> noise(std::size_t count, std::uint64_t seed, double offset = 0.0) {
    Random          rng{seed};
    std::vector<CF> samples(count);
    for (CF& sample : samples) { // unit rms per component pair, each component with variance 1/2
        sample = CF(static_cast<float>(rng.gaussian() * std::numbers::sqrt2 / 2.0 + offset), static_cast<float>(rng.gaussian() * std::numbers::sqrt2 / 2.0 + offset));
    }
    return samples;
}

/// `tau` that yields exactly the wanted `alpha` through `alpha = 1/(1 + tau*fs)`.
[[nodiscard]] constexpr double tauFor(double alpha, double sampleRate) { return (1.0 / alpha - 1.0) / sampleRate; }

[[nodiscard]] double meanMagnitude(std::span<const CF> samples) {
    double total = 0.0;
    for (const CF& sample : samples) {
        total += std::hypot(static_cast<double>(sample.real()), static_cast<double>(sample.imag()));
    }
    return total / static_cast<double>(samples.size());
}

struct Marker {
    const char*    key;
    std::size_t    at;
    gr::pmt::Value value;
};

/// Seven keys at six offsets: six `gr:` keys and `t0`, a key in the default domain. Both blocks forward all seven.
/// Built per call, because the suite runs at process exit, when namespace-scope objects are already destroyed.
[[nodiscard]] std::array<Marker, 7UZ> markers() {
    return {{
        {gr::tag::TRIGGER_NAME.key(), 0UZ, gr::pmt::Value(std::string("alpha"))},
        {gr::tag::TRIGGER_TIME.key(), 1UZ, gr::pmt::Value(std::uint64_t{111})},
        {gr::tag::TRIGGER_OFFSET.key(), 1UZ, gr::pmt::Value(0.5f)},
        {gr::tag::NUM_CHANNELS.key(), 37UZ, gr::pmt::Value(gr::Size_t{3})},
        {gr::tag::RX_OVERFLOW.key(), 512UZ, gr::pmt::Value(true)},
        {gr::tag::SIGNAL_NAME.key(), 900UZ, gr::pmt::Value(std::string("iq"))},
        {"t0", 1200UZ, gr::pmt::Value(std::string("private"))},
    }};
}

constexpr std::size_t kAbsent = std::numeric_limits<std::size_t>::max();

/// What a scheduled run of `FrontEndCorrection<CF>` delivered, and the `tau` it held at the end.
struct TaggedRun {
    bool            ran = false;
    std::vector<CF> samples;
    double          tau         = 0.0;
    double          reportedTau = 0.0;
};

/// Runs a counted stream carrying `tags` through an enabled `FrontEndCorrection<CF>` into a sink.
[[nodiscard]] TaggedRun runTagged(const std::vector<gr::Tag>& tags) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<TagSource<CF, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", 4000U}, {"mark_tag", false}});
    source._tags     = tags;
    auto& dc         = graph.emplaceBlock<FrontEndCorrection<CF>>({{"enable_dc", true}});
    dc.settings().setTagCouplings({{"tau", std::string("tau")}});
    auto& sink = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

    TaggedRun run;
    if (!graph.connect<"out", "in">(source, dc).has_value() || !graph.connect<"out", "in">(dc, sink).has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran         = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.samples     = std::vector<CF>(sink._samples.begin(), sink._samples.end());
    run.tau         = dc.tau.value;
    run.reportedTau = reported(dc, "tau");
    return run;
}

/// A unit carrier of `frequency` radians per sample from sample `start` on, with phase `phase + frequency*n` at sample
/// `n`. The samples before `start` are zero.
[[nodiscard]] std::vector<CF> burst(std::size_t count, std::size_t start, double frequency, double phase) {
    std::vector<CF> samples(count);
    for (std::size_t i = start; i < count; ++i) {
        samples[i] = std::polar(1.f, static_cast<float>(std::remainder(phase + frequency * static_cast<double>(i), 2.0 * kPi)));
    }
    return samples;
}

/// The value of `key` in `map` as a `double`, or NaN when it holds no `float` or `double`.
[[nodiscard]] double estimate(const gr::property_map& map, const char* key) {
    const auto found = map.find(gr::property_map::key_type{key});
    if (found == map.end()) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    if (const double* value = found->second.get_if<double>(); value != nullptr) {
        return *value;
    }
    if (const float* value = found->second.get_if<float>(); value != nullptr) {
        return static_cast<double>(*value);
    }
    return std::numeric_limits<double>::quiet_NaN();
}

/// What a carrier-tracking loop behind an enabled `IqSwap<CF>` put out: its derotated samples, its phase on each sample
/// before the update, its frequency after it, and the tags on its derotated output.
struct LoopRun {
    bool                 ran = false;
    std::vector<CF>      derotated;
    std::vector<float>   phase;
    std::vector<float>   frequency;
    std::vector<gr::Tag> tags;
};

/// Runs `samples`, with `tag` on them, through an enabled `IqSwap<CF>` into a `PllCarrierTracking`.
[[nodiscard]] LoopRun runSwapIntoLoop(const std::vector<CF>& samples, const gr::Tag& tag) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<TagSource<CF, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(samples.size())}, {"values", gr::Tensor<CF>(samples.begin(), samples.end())}});
    source._tags     = {tag};
    auto& swap       = graph.emplaceBlock<IqSwap<CF>>({{"enabled", true}});
    auto& loop       = graph.emplaceBlock<PllCarrierTracking>();
    auto& derotated  = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_ONE>>({{"name", "derotated"}});
    auto& phase      = graph.emplaceBlock<TagSink<float, ProcessFunction::USE_PROCESS_ONE>>({{"name", "phase"}});
    auto& frequency  = graph.emplaceBlock<TagSink<float, ProcessFunction::USE_PROCESS_ONE>>({{"name", "frequency"}});

    LoopRun run;
    if (!graph.connect<"out", "in">(source, swap).has_value() || !graph.connect<"out", "in">(swap, loop).has_value() || !graph.connect<"out", "in">(loop, derotated).has_value() || !graph.connect<"phase", "in">(loop, phase).has_value() || !graph.connect<"freq", "in">(loop, frequency).has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran       = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.derotated = std::vector<CF>(derotated._samples.begin(), derotated._samples.end());
    run.phase     = std::vector<float>(phase._samples.begin(), phase._samples.end());
    run.frequency = std::vector<float>(frequency._samples.begin(), frequency._samples.end());
    run.tags      = derotated._tags;
    return run;
}

/// The tags a sink receives at the index of `tag` when 1000 samples carrying it pass through an `IqSwap<CF>`.
[[nodiscard]] std::vector<gr::Tag> swapTags(bool enabled, const gr::Tag& tag) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<TagSource<CF, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", 1000U}, {"mark_tag", false}});
    source._tags     = {tag};
    auto& swap       = graph.emplaceBlock<IqSwap<CF>>({{"enabled", enabled}});
    auto& sink       = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

    std::vector<gr::Tag> received;
    if (!graph.connect<"out", "in">(source, swap).has_value() || !graph.connect<"out", "in">(swap, sink).has_value()) {
        return received;
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value() || !scheduler.runAndWait().has_value()) {
        return received;
    }
    std::ranges::copy_if(sink._tags, std::back_inserter(received), [&tag](const gr::Tag& t) { return t.index == tag.index; });
    return received;
}

/// The samples and tags a sink gets behind an `IqSwap<CF>` that takes `kSwapCount` samples of CF(1, 2).
struct SwapRun {
    bool                 ran = false;
    std::vector<CF>      samples;
    std::vector<gr::Tag> tags;
};

constexpr std::size_t kSwapCount = 1000UZ;

/// Runs `kSwapCount` samples of CF(1, 2), with `tags` on them, through an `IqSwap<CF>` built with `settings` and
/// coupled to tag keys by `couplings`.
[[nodiscard]] SwapRun swapRun(const gr::property_map& settings, std::vector<gr::Tag> tags, const gr::property_map& couplings = {}) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<TagSource<CF, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(kSwapCount)}, {"values", gr::Tensor<CF>{CF(1.f, 2.f)}}});
    source._tags     = std::move(tags);
    auto& swap       = graph.emplaceBlock<IqSwap<CF>>(settings);
    swap.settings().setTagCouplings(couplings);
    auto& sink = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

    SwapRun run;
    if (!graph.connect<"out", "in">(source, swap).has_value() || !graph.connect<"out", "in">(swap, sink).has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran     = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.samples = std::vector<CF>(sink._samples.begin(), sink._samples.end());
    run.tags    = sink._tags;
    return run;
}

/// Runs `kSwapCount` samples of CF(1, 2), with `tag` on them, through an `IqSwap<CF>` that starts as `enabled`.
[[nodiscard]] SwapRun swapRun(bool enabled, const gr::Tag& tag) { return swapRun(gr::property_map{{"enabled", enabled}}, {tag}); }

constexpr std::size_t kHeldCount = 64UZ;
constexpr std::size_t kHeldChunk = 16UZ;

/// Runs `kHeldCount` samples, with `tags` on them, through an enabled `IqSwap<CF>` whose input takes chunks of exactly
/// `kHeldChunk` samples. The sink records each tag on its own, two on one sample included.
[[nodiscard]] SwapRun heldSwapRun(std::vector<gr::Tag> tags) {
    gr::Graph graph;
    auto&     source    = graph.emplaceBlock<TagSource<CF, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(kHeldCount)}, {"mark_tag", false}});
    source._tags        = std::move(tags);
    auto& swap          = graph.emplaceBlock<IqSwap<CF>>({{"enabled", true}});
    swap.in.min_samples = kHeldChunk;
    swap.in.max_samples = kHeldChunk;
    auto& sink          = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_BULK>>({{"name", "TagSink"}});

    SwapRun run;
    if (!graph.connect<"out", "in">(source, swap).has_value() || !graph.connect<"out", "in">(swap, sink).has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran     = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.samples = std::vector<CF>(sink._samples.begin(), sink._samples.end());
    run.tags    = sink._tags;
    return run;
}

/// A carrier estimate and the sample it sits on.
struct EstimateAt {
    std::size_t index;
    double      phase;
    double      frequency;
};

/// Checks that each of `sent` leaves `run` once, on its own sample, with its phase and frequency mapped.
void expectEachEstimateOnItsSample(const SwapRun& run, const std::vector<EstimateAt>& sent) {
    using namespace boost::ut;
    expect(fatal(run.ran && run.samples.size() == kHeldCount)) << "every sample leaves";
    std::vector<gr::Tag> received;
    std::ranges::copy_if(run.tags, std::back_inserter(received), [](const gr::Tag& t) { return t.map.contains(gr::property_map::key_type{"phase_est"}); });
    expect(fatal(eq(received.size(), sent.size()))) << "each estimate leaves once";
    std::string misplaced;
    for (std::size_t i = 0UZ; i < sent.size(); ++i) {
        const bool mapped = estimate(received[i].map, "phase_est") == kPi / 2.0 - sent[i].phase && estimate(received[i].map, "freq_est") == -sent[i].frequency;
        if (received[i].index != sent[i].index || !mapped) {
            misplaced += std::format(" the estimate from sample {} leaves on sample {}{};", sent[i].index, received[i].index, mapped ? "" : " unmapped");
        }
    }
    expect(misplaced.empty()) << "each estimate leaves mapped on its own sample:" << misplaced;
}

/// The tags that carry `sent`.
[[nodiscard]] std::vector<gr::Tag> estimateTags(const std::vector<EstimateAt>& sent) {
    std::vector<gr::Tag> tags;
    for (const EstimateAt& at : sent) {
        tags.push_back(gr::Tag{at.index, gr::property_map{{"phase_est", at.phase}, {"freq_est", at.frequency}}});
    }
    return tags;
}

/// A change of settings, or a reset when `settings` is empty, before the first call that starts at or past input `at`.
/// The DC switch is named `enable_dc`.
struct Change {
    std::size_t      at = 0UZ;
    gr::property_map settings;
};

/// A block that names its DC switch `enabled`, as the reference block does.
template<typename TBlock>
concept NamesEnabled = requires(TBlock block) { block.enabled; };

/// @p settings for @p TBlock: the reference block names its DC switch `enabled`.
template<typename TBlock>
[[nodiscard]] gr::property_map settingsFor(gr::property_map settings) {
    if constexpr (NamesEnabled<TBlock>) {
        if (auto node = settings.extract("enable_dc"); !node.empty()) {
            settings.insert_or_assign("enabled", std::move(node.mapped()));
        }
    }
    return settings;
}

/// The output of `TBlock` over @p input along @p changes, with the estimate it ends on. A processBulk block takes calls
/// of the lengths @p windows in turn, a processOne block one sample per call.
template<typename TBlock, typename T>
[[nodiscard]] std::pair<std::vector<T>, std::complex<double>> runChanges(std::span<const T> input, std::span<const Change> changes, std::span<const std::size_t> windows) {
    TBlock         block = make<TBlock>(settingsFor<TBlock>({{"enable_dc", true}, {"sample_rate", 96000.f}, {"tau", 0.001}}));
    std::vector<T> output(input.size());
    std::size_t    next = 0UZ;
    for (std::size_t at = 0UZ, call = 0UZ; at < input.size(); ++call) {
        const std::size_t count = std::min(windows[call % windows.size()], input.size() - at);
        for (; next < changes.size() && changes[next].at <= at; ++next) {
            if (changes[next].settings.empty()) {
                block.reset();
            } else {
                apply(block, settingsFor<TBlock>(changes[next].settings));
            }
        }
        if constexpr (gr::HasProcessBulkFunction<TBlock>) {
            std::ignore = block.processBulk(input.subspan(at, count), std::span<T>(output).subspan(at, count));
        } else {
            for (std::size_t i = at; i < at + count; ++i) {
                output[i] = block.processOne(input[i]);
            }
        }
        at += count;
    }
    return {std::move(output), block.dcEstimate()};
}

/// What a scheduled run delivered at its sink.
struct SinkRun {
    bool                 ran = false;
    std::vector<CF>      samples;
    std::vector<gr::Tag> tags;
};

/// Runs a counted stream carrying `tags` through `TBlock`, with its DC switch coupled to the tag key `enabled` and `tau`
/// to the tag key `tau`.
template<typename TBlock>
[[nodiscard]] SinkRun runCoupled(const std::vector<gr::Tag>& tags) {
    gr::Graph graph;
    auto&     source  = graph.emplaceBlock<TagSource<CF, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", 20000U}, {"mark_tag", false}});
    source._tags      = tags;
    auto&       dc    = graph.emplaceBlock<TBlock>(settingsFor<TBlock>({{"enable_dc", true}, {"tau", 0.001}}));
    const char* dcKey = NamesEnabled<TBlock> ? "enabled" : "enable_dc";
    dc.settings().setTagCouplings({{dcKey, std::string("enabled")}, {"tau", std::string("tau")}});
    auto& sink = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_BULK>>({{"name", "TagSink"}});

    SinkRun run;
    if (!graph.connect<"out", "in">(source, dc).has_value() || !graph.connect<"out", "in">(dc, sink).has_value()) {
        return run;
    }
    gr::scheduler::Simple<> scheduler;
    run.ran     = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    run.samples = std::vector<CF>(sink._samples.begin(), sink._samples.end());
    run.tags    = std::vector<gr::Tag>(sink._tags.begin(), sink._tags.end());
    return run;
}

/// True when @p got is @p want, or the `float` next to it, or both are NaN, or the two differ by at most 1e-12 of the
/// signal's size @p scale: the estimate it subtracts drifts from the recursion's by that bound, and where the output is a
/// small difference of two near values that drift is more than a float step of it.
[[nodiscard]] bool withinOneRounding(float got, float want, double scale) { return got == want || (std::isnan(got) && std::isnan(want)) || got == std::nextafter(want, std::numeric_limits<float>::infinity()) || got == std::nextafter(want, -std::numeric_limits<float>::infinity()) || std::abs(static_cast<double>(got) - static_cast<double>(want)) <= 1e-12 * scale; }

[[nodiscard]] bool withinOneRounding(CF got, CF want, double scale) { return withinOneRounding(got.real(), want.real(), scale) && withinOneRounding(got.imag(), want.imag(), scale); }

/// The number of samples of @p got that lie farther from @p want than one rounding, for a signal of size @p scale.
template<typename T>
[[nodiscard]] std::size_t outsideOneRounding(std::span<const T> got, std::span<const T> want, double scale = 1.0) {
    std::size_t outside = 0UZ;
    for (std::size_t i = 0UZ; i < got.size(); ++i) {
        outside += withinOneRounding(got[i], want[i], scale) ? 0UZ : 1UZ;
    }
    return outside;
}

} // namespace

/// Publishes `kSwapCount` samples of CF(1, 2) and ends the stream. `endTag` sits on the position after the last sample.
struct SourceTaggingItsEnd : gr::Block<SourceTaggingItsEnd> {
    gr::PortOut<CF> out;

    GR_MAKE_REFLECTABLE(SourceTaggingItsEnd, out);

    gr::property_map endTag;
    std::size_t      _sent = 0UZ;

    gr::work::Status processBulk(gr::OutputSpanLike auto& output) {
        const std::size_t n = std::min(output.size(), kSwapCount - _sent);
        std::ranges::fill(std::span(output.data(), n), CF(1.f, 2.f));
        _sent += n;
        if (_sent == kSwapCount) {
            output.publishTag(endTag, n);
        }
        output.publish(n);
        return _sent == kSwapCount ? gr::work::Status::DONE : gr::work::Status::OK;
    }
};

/// Passes its samples on and records the tags it is handed on the call that ends the stream, which no sample carries.
struct EndTagRecorder : gr::Block<EndTagRecorder> {
    gr::PortIn<CF>  in;
    gr::PortOut<CF> out;

    GR_MAKE_REFLECTABLE(EndTagRecorder, in, out);

    std::vector<gr::Tag> _endTags;

    [[nodiscard]] constexpr CF processOne(CF sample) const noexcept { return sample; }

    template<typename TInputSpans, typename TOutputSpans>
    void forwardTags(TInputSpans& inputSpans, TOutputSpans& /*outputSpans*/, std::size_t processedIn) {
        if (processedIn != 0UZ) {
            return;
        }
        gr::for_each_reader_span(
            [this](auto& inSpan) {
                for (const gr::Tag& tag : inSpan.rawTags) {
                    if (tag.index >= inSpan.streamIndex) {
                        _endTags.push_back(tag);
                    }
                }
            },
            inputSpans);
    }
};

namespace {

/// The tags `EndTagRecorder` is handed on the final call when `endTag` sits on the position after the last sample of a
/// stream through an enabled `IqSwap<CF>`.
[[nodiscard]] std::vector<gr::Tag> swapEndTags(const gr::property_map& endTag, bool& ran) {
    gr::Graph graph;
    auto&     source = graph.emplaceBlock<SourceTaggingItsEnd>();
    source.endTag    = endTag;
    auto& swap       = graph.emplaceBlock<IqSwap<CF>>({{"enabled", true}});
    auto& recorder   = graph.emplaceBlock<EndTagRecorder>();
    auto& sink       = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

    if (!graph.connect<"out", "in">(source, swap).has_value() || !graph.connect<"out", "in">(swap, recorder).has_value() || !graph.connect<"out", "in">(recorder, sink).has_value()) {
        return {};
    }
    gr::scheduler::Simple<> scheduler;
    ran = scheduler.exchange(std::move(graph)).has_value() && scheduler.runAndWait().has_value();
    return recorder._endTags;
}

/// Puts the imbalance of a receiver on `samples`: `I = I0` and `Q = g * (Q0 * cos(phi) - I0 * sin(phi))`.
void imbalance(std::vector<CF>& samples, double gainDb, double phaseDeg) {
    const double g     = std::pow(10.0, gainDb / 20.0);
    const double phase = phaseDeg * kPi / 180.0;
    for (CF& sample : samples) {
        const double i = static_cast<double>(sample.real());
        const double q = static_cast<double>(sample.imag());
        sample         = CF(sample.real(), static_cast<float>(g * (q * std::cos(phase) - i * std::sin(phase))));
    }
}

/// The image that imbalance gives a tone, in dBc: `|B/A|^2 = (1 - 2 g cos(phi) + g^2) / (1 + 2 g cos(phi) + g^2)`.
[[nodiscard]] double imageDbOf(double gainDb, double phaseDeg) {
    const double g      = std::pow(10.0, gainDb / 20.0);
    const double cosine = std::cos(phaseDeg * kPi / 180.0);
    return 10.0 * std::log10((1.0 - 2.0 * g * cosine + g * g) / (1.0 + 2.0 * g * cosine + g * g));
}

/// The image of a tone on bin `k` of `window`, in dBc: the DFT at bin `-k` against the DFT at bin `k`.
[[nodiscard]] double imageDbAt(std::span<const CF> window, std::size_t k) {
    std::complex<double> tone{};
    std::complex<double> image{};
    const double         step = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(window.size());
    for (std::size_t n = 0UZ; n < window.size(); ++n) {
        const std::complex<double> turn = std::polar(1.0, step * static_cast<double>(n));
        tone += std::complex<double>(window[n]) * std::conj(turn);
        image += std::complex<double>(window[n]) * turn;
    }
    return 20.0 * std::log10(std::abs(image) / std::abs(tone));
}

/// Adds `amplitude` times a complex tone on bin `k` of a window of `size` samples.
void addTone(std::vector<CF>& samples, double amplitude, std::size_t k, std::size_t size) {
    const double step = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(size);
    for (std::size_t n = 0UZ; n < samples.size(); ++n) {
        const double phase = step * static_cast<double>(n % size);
        samples[n] += CF(static_cast<float>(amplitude * std::cos(phase)), static_cast<float>(amplitude * std::sin(phase)));
    }
}

/// Runs `block` over `input` in calls of `call` samples.
template<typename TBlock>
[[nodiscard]] std::vector<CF> driveInCalls(TBlock& block, std::span<const CF> input, std::size_t call) {
    std::vector<CF> output(input.size());
    for (std::size_t at = 0UZ; at < input.size(); at += call) {
        const std::size_t count = std::min(call, input.size() - at);
        std::ignore             = block.processBulk(input.subspan(at, count), std::span<CF>(output).subspan(at, count));
    }
    return output;
}

} // namespace

static_assert(IqSwap<CF>::hasForwardTagsOverride(), "IqSwap forwards its tags itself, mapping the carrier estimates");
static_assert(FrontEndCorrection<CF>::keepsTagOffsets() && FrontEndCorrection<float>::keepsTagOffsets(), "FrontEndCorrection leaves each tag at its own offset");

const boost::ut::suite<"IqCorrection"> iqCorrectionTests = [] {
    using namespace boost::ut;

    static_assert(requires(const IqSwap<CF>& block, std::span<const CF> input, std::span<CF> output) { block.processBulk(input, output); }, "IqSwap writes no state");
    static_assert(!gr::HasConstProcessOneFunction<FrontEndCorrection<CF>>, "FrontEndCorrection updates its estimate");
    static_assert(!gr::HasConstProcessOneFunction<FrontEndCorrection<float>>, "the real form carries the same estimate");

    "the swap exchanges the components, bit for bit"_test = [] {
        IqSwap<CF>            block = make<IqSwap<CF>>({{"enabled", true}});
        const std::vector<CF> x{CF(1.f, 2.f), CF(-3.f, 5.f), CF(0.f, -7.f), CF(1e-30f, 1e30f)};
        const std::vector<CF> want{CF(2.f, 1.f), CF(5.f, -3.f), CF(-7.f, 0.f), CF(1e30f, 1e-30f)};
        expect(that % (drive(block, std::span<const CF>(x)) == want)) << "asymmetric components: a conjugation, a negation and a no-op each fail here";
    };

    "the swap is j*conj to zero ULP"_test = [] {
        IqSwap<CF>            block = make<IqSwap<CF>>({{"enabled", true}});
        const std::vector<CF> x{CF(1.f, 2.f), CF(-3.f, 5.f), CF(0.f, -7.f), CF(1e-30f, 1e30f)};
        const std::vector<CF> got = drive(block, std::span<const CF>(x));
        for (std::size_t i = 0UZ; i < x.size(); ++i) {
            const CF rotated = CF(0.f, 1.f) * std::conj(x[i]);
            expect(eq(got[i].real(), rotated.real()) && eq(got[i].imag(), rotated.imag())) << std::format("sample {}: the two spectral mirrors differ only by the fixed 90 degrees", i);
        }
    };

    "the swap disabled is identity and enabled twice is identity"_test = [] {
        const std::vector<CF> x = noise(1000000UZ, 0x13198a2e03707344ULL);

        IqSwap<CF> off = make<IqSwap<CF>>();
        expect(that % (drive(off, std::span<const CF>(x)) == x)) << "disabled is a bit-exact pass-through";

        IqSwap<CF>            first  = make<IqSwap<CF>>({{"enabled", true}});
        IqSwap<CF>            second = make<IqSwap<CF>>({{"enabled", true}});
        const std::vector<CF> once   = drive(first, std::span<const CF>(x));
        expect(that % (drive(second, std::span<const CF>(once)) == x)) << "the swap is an involution";
    };

    "the null at DC is structural, at every alpha"_test = [] {
        constexpr float kRate = 96000.f;
        for (const double wanted : {0.5, 0.1, 1e-5}) {
            FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", tauFor(wanted, static_cast<double>(kRate))}});
            expect(approx(block.alpha.value, wanted, wanted * 1e-9)) << "alpha comes from tau and the rate";

            const std::size_t     count = static_cast<std::size_t>(1.5 * std::log(1e-6 / std::numbers::sqrt2) / std::log1p(-wanted)) + 64UZ;
            const std::vector<CF> y     = drive(block, std::span<const CF>(flat(count, CF(1.f, 1.f))));
            expect(lt(meanMagnitude(std::span<const CF>(y).last(64UZ)), 1e-6)) << std::format("alpha {}: H(1) = 0 exactly, so a constant is nulled", wanted);
        }

        // alpha = 1e-8 needs 1.4e9 samples to reach 1e-6 by simulation. H(1) = 0 gives the closed form below, and
        // the test asserts it. The decay is exactly (1-alpha)^(n+1), and its limit is zero.
        constexpr double       kAlpha = 1e-8;
        FrontEndCorrection<CF> slow   = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", tauFor(kAlpha, static_cast<double>(kRate))}});
        const std::vector<CF>  y      = drive(slow, std::span<const CF>(flat(1000000UZ, CF(1.f, 1.f))));
        for (const std::size_t at : {0UZ, 1UZ, 1000UZ, 999999UZ}) {
            const double want = std::pow(1.0 - kAlpha, static_cast<double>(at + 1UZ));
            expect(approx(static_cast<double>(y[at].real()), want, 1e-6)) << std::format("alpha 1e-8, sample {}", at);
        }
    };

    "the corner is where the time constant says and the passband gain is not one"_test = [] {
        constexpr float kRate = 96000.f;
        for (const double seconds : {0.01, 0.1}) {
            FrontEndCorrection<CF> block  = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", seconds}});
            const double           alpha  = block.alpha;
            const std::size_t      settle = static_cast<std::size_t>(30.0 / alpha);

            const gr::property_map settings{{"enable_dc", true}, {"sample_rate", kRate}, {"tau", seconds}};
            FrontEndCorrection<CF> atCorner  = make<FrontEndCorrection<CF>>(settings);
            FrontEndCorrection<CF> atMidband = make<FrontEndCorrection<CF>>(settings);
            const std::vector<CF>  corner    = drive(atCorner, std::span<const CF>(tone(settle + 4096UZ, 1.0, alpha / (2.0 * kPi))));
            const std::vector<CF>  midband   = drive(atMidband, std::span<const CF>(tone(settle + 4096UZ, 1.0, 0.25)));

            const double ratio = meanMagnitude(std::span<const CF>(corner).last(4096UZ)) / meanMagnitude(std::span<const CF>(midband).last(4096UZ));
            expect(approx(ratio, 1.0 / std::numbers::sqrt2, 0.02 / std::numbers::sqrt2)) << std::format("tau {} s: the -3 dB point sits at alpha*fs/(2*pi) = {:.4f} Hz", seconds, block.corner_hz.value);

            FrontEndCorrection<CF> atNyquist = make<FrontEndCorrection<CF>>(settings);
            std::vector<CF>        alternating(settle + 4096UZ);
            for (std::size_t i = 0UZ; i < alternating.size(); ++i) {
                alternating[i] = CF(i % 2UZ == 0UZ ? 1.f : -1.f, 0.f);
            }
            const std::vector<CF> nyquist = drive(atNyquist, std::span<const CF>(alternating));
            expect(approx(meanMagnitude(std::span<const CF>(nyquist).last(4096UZ)), 2.0 * (1.0 - alpha) / (2.0 - alpha), 1e-6)) << "the closed form, which a passband-gain normalization would break";
        }
    };

    "the estimate settles on the closed form"_test = [] {
        constexpr float  kRate   = 96000.f;
        constexpr double kOffset = 0.05;
        for (const double product : {1e3, 1e5}) {
            const double           alpha = 1.0 / (1.0 + product);
            FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", product / static_cast<double>(kRate)}});

            // The closed form, on a noise-free offset. Unit-rms noise cannot resolve this to 2 %. The tracker's own
            // output noise is sqrt(alpha/2) per component, which at fs*tau = 1e3 is 0.022 against an offset of 0.05.
            const std::size_t count = static_cast<std::size_t>(6.0 * product);
            std::ignore             = drive(block, std::span<const CF>(flat(count, CF(static_cast<float>(kOffset), 0.f))));

            FrontEndCorrection<CF> stepping   = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", product / static_cast<double>(kRate)}});
            std::size_t            reached    = 0UZ;
            std::size_t            ninetyNine = 0UZ;
            for (std::size_t n = 1UZ; n <= count; ++n) {
                std::ignore           = one(stepping, CF(static_cast<float>(kOffset), 0.f));
                const double fraction = stepping.dcEstimate().real() / kOffset;
                if (reached == 0UZ && fraction >= 1.0 - 1.0 / std::numbers::e) {
                    reached = n;
                }
                if (ninetyNine == 0UZ && fraction >= 0.99) {
                    ninetyNine = n;
                }
            }
            const double wantNinetyNine = std::log(0.01) / std::log1p(-alpha);
            expect(approx(static_cast<double>(reached), product, 0.02 * product)) << std::format("fs*tau {}: 1 - 1/e after one time constant", product);
            expect(approx(static_cast<double>(ninetyNine), wantNinetyNine, 0.02 * wantNinetyNine)) << "and 99 % where 1 - (1-alpha)^n predicts";
            expect(lt(std::abs(block.dcEstimate().real() - kOffset), kOffset * 1e-2)) << "converged";

            FrontEndCorrection<CF> noisy = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", product / static_cast<double>(kRate)}});
            std::ignore                  = drive(noisy, std::span<const CF>(noise(count, 0x2ff29ULL + static_cast<std::uint64_t>(product), kOffset)));
            const double sigma           = std::sqrt(alpha / 2.0);
            expect(lt(std::abs(noisy.dcEstimate().real() - kOffset), 4.0 * sigma)) << "and on unit-rms noise it lands inside four of its own standard deviations";
        }
    };

    "the float32 trap, pinned"_test = [] {
        constexpr double kProduct   = 33554432.0; // 2^25
        const float      complement = 1.f - 1.f / (1.f + static_cast<float>(kProduct));
        expect(eq(complement, 1.f)) << "in float32 the pole lands on the unit circle here and the recursion integrates";

        constexpr float        kRate = 96000.f;
        FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", kProduct / static_cast<double>(kRate)}});
        expect(neq(1.0 - block.alpha.value, 1.0)) << "in double it does not";

        const std::size_t     count = static_cast<std::size_t>(4.0 * kProduct);
        const std::vector<CF> dc    = flat(1UZ << 20, CF(0.05f, 0.f));
        for (std::size_t i = 0UZ; i < count; i += dc.size()) {
            std::ignore = drive(block, std::span<const CF>(dc));
        }
        const double want = 0.05 * (1.0 - std::exp(-4.0));
        expect(approx(block.dcEstimate().real(), want, 0.1 * want)) << std::format("four time constants: {:.7f} against the float32 direct form's 0.2172", block.dcEstimate().real());
    };

    "the estimate survives a toggle and a tau change"_test = [] {
        constexpr float        kRate    = 96000.f;
        constexpr double       kProduct = 1000.0;
        FrontEndCorrection<CF> block    = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", kProduct / static_cast<double>(kRate)}});

        std::ignore            = drive(block, std::span<const CF>(flat(static_cast<std::size_t>(10.0 * kProduct), CF(0.05f, 0.f))));
        const double converged = block.dcEstimate().real();
        expect(approx(converged, 0.05, 1e-4));

        apply(block, {{"enable_dc", false}});
        std::ignore = drive(block, std::span<const CF>(flat(static_cast<std::size_t>(10.0 * kProduct), CF(0.9f, 0.f))));
        expect(eq(block.dcEstimate().real(), converged)) << "a disabled block does not track";

        apply(block, {{"enable_dc", true}});
        const CF first = one(block, CF(0.05f, 0.f));
        expect(lt(std::abs(static_cast<double>(first.real())), 1e-4)) << "so re-enabling nulls the spike at once rather than over tau";

        apply(block, {{"tau", 10.0 * kProduct / static_cast<double>(kRate)}});
        expect(approx(block.dcEstimate().real(), converged, 1e-4)) << "a tau change keeps the converged estimate";
        expect(approx(block.alpha.value, 1.0 / (1.0 + 10.0 * kProduct), 1e-12)) << "only how fast it chases";
    };

    "the estimate and every output follow the per-sample form within one rounding, in any split into calls"_test = [] {
        const auto compare = []<typename T>(const char* type) {
            std::vector<T>        input(20000UZ);
            const std::vector<CF> x = noise(input.size(), 0x082efa98ec4e6c89ULL, 0.05);
            for (std::size_t i = 0UZ; i < input.size(); ++i) {
                if constexpr (std::same_as<T, float>) {
                    input[i] = x[i].real();
                } else {
                    input[i] = x[i];
                }
            }
            input[4321UZ]                     = std::numeric_limits<float>::quiet_NaN();
            input[9876UZ]                     = std::numeric_limits<float>::infinity();
            const std::vector<Change> changes = {{3000UZ, {{"enable_dc", false}}}, {5000UZ, {{"enable_dc", true}}}, {8000UZ, {{"tau", 0.01}}}, {12000UZ, {}}, {15000UZ, {{"sample_rate", 1e6f}}}};

            // A change takes effect at the first call that starts at or past it, so the reference runs the same calls.
            const std::array<std::size_t, 6UZ> mixed{1UZ, 9UZ, 64UZ, 1000UZ, 4096UZ, 3UZ};
            const std::array<std::size_t, 1UZ> aligned{1000UZ};
            const std::array<std::size_t, 1UZ> single{1UZ};
            for (const auto& [name, windows] : {std::pair<const char*, std::span<const std::size_t>>{"mixed calls", mixed}, {"calls of 1000", aligned}, {"one sample a call", single}}) {
                const auto [want, wantEstimate] = runChanges<gr::blocks::basic::reference::DcOffsetCorrect<T>, T>(input, changes, windows);
                const auto [got, gotEstimate]   = runChanges<FrontEndCorrection<T>, T>(input, changes, windows);
                expect(neq(wantEstimate.real(), 0.0)) << type << ", " << name << ": the run ends with an estimate";
                expect(eq(outsideOneRounding(std::span<const T>(got), std::span<const T>(want)), 0UZ)) << type << ", " << name << ": every output lies within one rounding of the per-sample form's";
                expect(lt(std::abs(gotEstimate - wantEstimate), 1e-12)) << type << ", " << name << ": the estimate ends within 1e-12 of the per-sample form's";
                if (windows.size() == 1UZ && windows[0] == 1UZ) {
                    // A call of one sample is the recursion itself.
                    expect(std::ranges::equal(got, want, [](T a, T b) { return a == b || (std::isnan(std::real(a)) && std::isnan(std::real(b))); }) && gotEstimate == wantEstimate) << type << ": a call of one sample is the per-sample form's, value for value";
                }
            }
        };
        compare.template operator()<float>("float");
        compare.template operator()<CF>("complex<float>");
    };

    "samples leave within one rounding of the per-sample form's and tags as its tags, while tags toggle the block and move tau"_test = [] {
        std::vector<gr::Tag> tags{{100UZ, {{"probe", gr::Size_t(1)}}}, {2500UZ, {{"enabled", false}}}, {2501UZ, {{"probe", gr::Size_t(2)}}}, {6000UZ, {{"enabled", true}}}, {9000UZ, {{"tau", 0.01}, {"probe", gr::Size_t(3)}}}, {19999UZ, {{"probe", gr::Size_t(4)}}}};
        const SinkRun        want = runCoupled<gr::blocks::basic::reference::DcOffsetCorrect<CF>>(tags);
        const SinkRun        got  = runCoupled<FrontEndCorrection<CF>>(tags);
        expect(want.ran && got.ran);
        expect(eq(got.samples.size(), 20000UZ));
        expect(eq(outsideOneRounding(std::span<const CF>(got.samples), std::span<const CF>(want.samples)), 0UZ));
        expect(ge(want.tags.size(), 6UZ)) << "the sink sees the tags";
        expect(got.tags == want.tags) << "the same tags on the same samples, in the same order";
    };

    "the real form is the complex real lane, bit for bit"_test = [] {
        constexpr float       kRate     = 96000.f;
        const std::vector<CF> complexIn = noise(200000UZ, 0x452821e638d01377ULL, 0.05);

        for (const bool on : {false, true}) {
            const gr::property_map    settings{{"enable_dc", on}, {"sample_rate", kRate}, {"tau", 0.01}};
            FrontEndCorrection<CF>    complexBlock = make<FrontEndCorrection<CF>>(settings);
            FrontEndCorrection<float> realBlock    = make<FrontEndCorrection<float>>(settings);
            // The imaginary component is zeroed, and the complex block's real lane sees the same arithmetic. Both
            // estimates then update from the same values.
            std::vector<CF>    realLane(complexIn.size());
            std::vector<float> reals(complexIn.size());
            for (std::size_t i = 0UZ; i < complexIn.size(); ++i) {
                realLane[i] = CF(complexIn[i].real(), 0.f);
                reals[i]    = complexIn[i].real();
            }
            const std::vector<CF>    fromComplex = drive(complexBlock, std::span<const CF>(realLane));
            const std::vector<float> fromReal    = drive(realBlock, std::span<const float>(reals));
            for (std::size_t i = 0UZ; i < complexIn.size(); ++i) {
                expect(eq(fromComplex[i].real(), fromReal[i])) << std::format("enabled={} sample {}", on, i);
                if (fromComplex[i].real() != fromReal[i]) {
                    return;
                }
            }
            expect(eq(complexBlock.dcEstimate().real(), realBlock.dcEstimate().real())) << "one estimator, two spellings";
            expect(eq(realBlock.dcEstimate().imag(), 0.0)) << "a real stream reports no imaginary estimate";
        }
    };

    "the real form nulls a constant"_test = [] {
        FrontEndCorrection<float> block = make<FrontEndCorrection<float>>({{"enable_dc", true}, {"sample_rate", 96000.f}, {"tau", tauFor(0.1, 96000.0)}});
        float                     last  = 1.f;
        for (std::size_t i = 0UZ; i < 4096UZ; ++i) {
            last = one(block, 1.f);
        }
        expect(lt(std::abs(static_cast<double>(last)), 1e-6)) << "H(1) = 0, so a constant envelope level is nulled";
    };

    "every key rides through both blocks, the private one included"_test = [] {
        const std::array<Marker, 7UZ> kMarkers = markers();
        gr::Graph                     graph;
        auto&                         source = graph.emplaceBlock<TagSource<CF, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", 4000U}, {"mark_tag", false}});
        for (const Marker& marker : kMarkers) {
            source._tags.emplace_back(marker.at, gr::property_map{{gr::property_map::key_type{marker.key}, marker.value}});
        }
        source._tags.emplace_back(200UZ, gr::property_map{{gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}, gr::pmt::Value(192000.f)}});
        std::ranges::sort(source._tags, std::ranges::less{}, &gr::Tag::index);

        auto& swap = graph.emplaceBlock<IqSwap<CF>>({{"enabled", true}});
        auto& dc   = graph.emplaceBlock<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", 48000.f}, {"tau", 1.0}});
        auto& sink = graph.emplaceBlock<TagSink<CF, ProcessFunction::USE_PROCESS_ONE>>({{"name", "TagSink"}});

        expect(graph.connect<"out", "in">(source, swap).has_value());
        expect(graph.connect<"out", "in">(swap, dc).has_value());
        expect(graph.connect<"out", "in">(dc, sink).has_value());

        gr::scheduler::Simple<> scheduler;
        expect(scheduler.exchange(std::move(graph)).has_value());
        expect(scheduler.runAndWait().has_value());

        std::vector<std::size_t> offsets(kMarkers.size(), kAbsent);
        float                    declaredRate = 0.f;
        for (const gr::Tag& receivedTag : sink._tags) {
            for (std::size_t which = 0UZ; which < kMarkers.size(); ++which) {
                const auto found = receivedTag.map.find(gr::property_map::key_type{kMarkers[which].key});
                if (found != receivedTag.map.end() && found->second == kMarkers[which].value) {
                    offsets[which] = receivedTag.index;
                }
            }
            if (receivedTag.index == 200UZ) {
                if (const auto found = receivedTag.map.find(gr::property_map::key_type{gr::tag::SAMPLE_RATE.key()}); found != receivedTag.map.end()) {
                    declaredRate = found->second.get_if<float>() != nullptr ? *found->second.get_if<float>() : 0.f;
                }
            }
        }

        for (std::size_t which = 0UZ; which < kMarkers.size(); ++which) {
            expect(eq(offsets[which], kMarkers[which].at)) << std::format("{} rides through two 1:1 blocks unmoved", kMarkers[which].key);
        }
        expect(eq(declaredRate, 192000.f)) << "the rate tag leaves with the value it arrived with";
    };

    "an enabled swap hands a carrier loop the estimates of the swapped carrier"_test = [] {
        constexpr std::size_t kStart     = 400UZ;
        constexpr std::size_t kCount     = 2400UZ;
        constexpr double      kFrequency = 0.1;
        constexpr double      kPhase     = 0.2;
        const double          tagged     = std::remainder(kPhase + kFrequency * static_cast<double>(kStart), 2.0 * kPi); // the carrier's phase on the tagged sample
        const double          swapped    = kPi / 2.0 - tagged;                                                           // the phase of j*conj(x) there
        const std::vector<CF> carrier    = burst(kCount, kStart, kFrequency, kPhase);

        const gr::property_map estimates{{"phase_est", tagged}, {"freq_est", kFrequency}};
        const gr::property_map trigger{{gr::tag::TRIGGER_NAME.key(), std::string("burst")}, {gr::tag::TRIGGER_META_INFO.key(), estimates}};
        const LoopRun          top    = runSwapIntoLoop(carrier, gr::Tag{kStart, estimates});
        const LoopRun          nested = runSwapIntoLoop(carrier, gr::Tag{kStart, trigger});
        for (const auto& [where, ran] : {std::pair{"at the top level", &top}, std::pair{"inside trigger_meta_info", &nested}}) {
            const LoopRun& run = *ran;
            expect(fatal(run.ran && run.derotated.size() == kCount && run.phase.size() == kCount && run.frequency.size() == kCount)) << where;

            expect(lt(std::abs(std::remainder(static_cast<double>(run.phase[kStart]) - swapped, 2.0 * kPi)), 1e-5)) << std::format("{}: the loop takes the swapped phase pi/2 - p on the tagged sample", where);
            expect(lt(std::abs(static_cast<double>(run.frequency[kStart]) + kFrequency), 1e-4)) << std::format("{}: the loop takes the negated frequency on the tagged sample", where);
            float worst = 0.f;
            for (std::size_t i = kStart; i < kCount; ++i) {
                worst = std::max(worst, std::abs(std::arg(run.derotated[i])));
            }
            expect(lt(worst, 1e-3f)) << std::format("{}: the loop holds the swapped carrier from the tagged sample on, worst residual {} rad", where, worst);
        }

        const auto meta = std::ranges::find_if(nested.tags, [](const gr::Tag& t) { return t.map.contains(gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}); });
        expect(fatal(meta != nested.tags.end())) << "the loop forwards the trigger's map";
        const gr::property_map* forwarded = meta->map.at(gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}).get_if<gr::property_map>();
        expect(fatal(forwarded != nullptr));
        expect(eq(estimate(*forwarded, "phase_est"), swapped)) << "the trigger's phase leaves for the swapped carrier";
        expect(eq(estimate(*forwarded, "freq_est"), -kFrequency)) << "the trigger's frequency leaves negated";
    };

    "a disabled swap forwards carrier estimates unchanged"_test = [] {
        constexpr double       kPhase     = 0.5;
        constexpr float        kFrequency = 0.25f;
        const gr::property_map estimates{{"phase_est", kPhase}, {"freq_est", kFrequency}, {"amp_est", 2.f}};
        gr::property_map       tagged = estimates;
        tagged.insert_or_assign(gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}, estimates);

        const std::vector<gr::Tag> passed  = swapTags(false, gr::Tag{100UZ, tagged});
        const std::vector<gr::Tag> swapped = swapTags(true, gr::Tag{100UZ, tagged});
        expect(fatal(eq(passed.size(), 1UZ) && eq(swapped.size(), 1UZ)));
        expect(eq(passed[0].index, 100UZ) && eq(swapped[0].index, 100UZ)) << "the tag stays on its sample";
        expect(passed[0].map == tagged) << "disabled, every key leaves as it arrived";

        gr::property_map swappedEstimates{{"phase_est", kPi / 2.0 - kPhase}, {"freq_est", -kFrequency}, {"amp_est", 2.f}};
        gr::property_map want = swappedEstimates;
        want.insert_or_assign(gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}, swappedEstimates);
        expect(swapped[0].map == want) << "enabled, both copies of the phase and frequency change, of the same type, and the amplitude stays";
        expect(passed[0].map != swapped[0].map) << "the two arms differ";
    };

    "a key named after a setting leaves with the value it arrived with through a disabled and an enabled swap"_test = [] {
        const gr::property_map tagged{{"enabled", std::string("not a bool")}, {"phase_est", 0.5}};
        for (const bool on : {false, true}) {
            const SwapRun run   = swapRun(on, gr::Tag{100UZ, tagged});
            const auto    found = std::ranges::find_if(run.tags, [](const gr::Tag& t) { return t.index == 100UZ && t.map.contains(gr::property_map::key_type{"enabled"}); });
            expect(fatal(run.ran && found != run.tags.end())) << on;
            const std::pmr::string* kept = found->map.at(gr::property_map::key_type{"enabled"}).get_if<std::pmr::string>();
            expect(fatal(kept != nullptr)) << on << ": the key keeps its type";
            expect(eq(std::string_view(*kept), std::string_view("not a bool"))) << on << ": and its value";
            expect(eq(estimate(found->map, "phase_est"), on ? kPi / 2.0 - 0.5 : 0.5)) << on << ": the estimate follows the block's state";
        }
    };

    "a mapped phase is reduced to [-pi, pi]"_test = [] {
        for (const double phase : {-3.0, 3.0, -2.0 * kPi + 0.25, 7.0}) {
            gr::property_map tagged{{"phase_est", phase}, {gr::tag::TRIGGER_META_INFO.key(), gr::property_map{{"phase_est", phase}}}};
            const SwapRun    run   = swapRun(true, gr::Tag{100UZ, tagged});
            const auto       found = std::ranges::find_if(run.tags, [](const gr::Tag& t) { return t.index == 100UZ && t.map.contains(gr::property_map::key_type{"phase_est"}); });
            expect(fatal(run.ran && found != run.tags.end())) << phase;
            const double mapped = estimate(found->map, "phase_est");
            expect(le(std::abs(mapped), kPi)) << std::format("{} leaves as {} inside [-pi, pi]", phase, mapped);
            expect(lt(std::abs(std::remainder(mapped - (kPi / 2.0 - phase), 2.0 * kPi)), 1e-12)) << std::format("{} leaves as pi/2 - p modulo a turn", phase);
            const gr::property_map* meta = found->map.at(gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}).get_if<gr::property_map>();
            expect(fatal(meta != nullptr));
            expect(eq(estimate(*meta, "phase_est"), mapped)) << "the nested copy is reduced alike";
        }
        const SwapRun single = swapRun(true, gr::Tag{100UZ, gr::property_map{{"phase_est", -3.f}}});
        const auto    found  = std::ranges::find_if(single.tags, [](const gr::Tag& t) { return t.index == 100UZ && t.map.contains(gr::property_map::key_type{"phase_est"}); });
        expect(fatal(single.ran && found != single.tags.end()));
        expect(le(std::abs(estimate(found->map, "phase_est")), kPi)) << "a float phase is reduced as well";
    };

    "an estimate on the position after the last sample is mapped once on the call that ends the stream"_test = [] {
        const gr::property_map tagged{{"phase_est", 0.5}, {"freq_est", 0.25}, {gr::tag::END_OF_STREAM.key(), true}};
        bool                   ran  = false;
        const auto             tags = swapEndTags(tagged, ran);
        expect(fatal(ran)) << "the graph ran";
        const auto hasEstimate = [](const gr::Tag& t) { return t.map.contains(gr::property_map::key_type{"phase_est"}); };
        expect(fatal(eq(std::ranges::count_if(tags, hasEstimate), std::ptrdiff_t{1}))) << "the estimate reaches the next block once";
        const auto found = std::ranges::find_if(tags, hasEstimate);
        expect(eq(found->index, kSwapCount)) << "on the position after the last sample";
        expect(eq(estimate(found->map, "phase_est"), kPi / 2.0 - 0.5)) << "mapped";
        expect(eq(estimate(found->map, "freq_est"), -0.25)) << "mapped";
    };

    "a tag that turns the swap on or off maps the estimate it carries to match its sample"_test = [] {
        const SwapRun run = swapRun(gr::property_map{}, {gr::Tag{100UZ, gr::property_map{{"enabled", true}, {"phase_est", 0.5}, {"freq_est", 0.25}}}, gr::Tag{200UZ, gr::property_map{{"enabled", false}, {"phase_est", 0.5}, {"freq_est", 0.25}}}}, gr::property_map{{"enabled", std::string("enabled")}});
        expect(fatal(run.ran && run.samples.size() == kSwapCount));
        expect(run.samples[99] == CF(1.f, 2.f)) << "the sample before the first tag passes as it arrived";
        expect(run.samples[100] == CF(2.f, 1.f)) << "the tag at 100 turns the exchange on at its own sample";
        expect(run.samples[200] == CF(1.f, 2.f)) << "the tag at 200 turns it off at its own sample";
        for (const auto& [index, on] : {std::pair{100UZ, true}, std::pair{200UZ, false}}) {
            const auto found = std::ranges::find_if(run.tags, [index](const gr::Tag& t) { return t.index == index && t.map.contains(gr::property_map::key_type{"phase_est"}); });
            expect(fatal(found != run.tags.end())) << index;
            expect(eq(estimate(found->map, "phase_est"), on ? kPi / 2.0 - 0.5 : 0.5)) << index << ": the estimate is mapped when its sample is exchanged";
            expect(eq(estimate(found->map, "freq_est"), on ? -0.25 : 0.25)) << index;
            const bool* kept = found->map.at(gr::property_map::key_type{"enabled"}).get_if<bool>();
            expect(fatal(kept != nullptr) && eq(*kept, on)) << index << ": the key leaves with the state its sample ran with";
        }
    };

    // An input minimum keeps the scheduler from ending a chunk at a tag. These tags arrive inside a chunk.
    "a carrier estimate inside a held chunk leaves mapped on its own sample"_test = [] {
        constexpr std::size_t kInside = 10UZ;
        static_assert(0UZ < kInside && kInside < kHeldChunk && kHeldChunk < kHeldCount);
        const std::vector<EstimateAt> sent{{kInside, 0.5, 0.25}};
        expectEachEstimateOnItsSample(heldSwapRun(estimateTags(sent)), sent);
    };

    // The first two tags are still in the input when the next chunk starts, behind its first sample.
    "two estimates of one held chunk and one on the next chunk's first sample each leave once on their own samples"_test = [] {
        constexpr std::size_t kFirst  = 3UZ;
        constexpr std::size_t kSecond = 12UZ;
        static_assert(0UZ < kFirst && kFirst < kSecond && kSecond < kHeldChunk && 2UZ * kHeldChunk <= kHeldCount);
        const std::vector<EstimateAt> sent{{kFirst, 0.5, 0.25}, {kSecond, -1.0, 0.125}, {kHeldChunk, 2.0, -0.0625}};
        expectEachEstimateOnItsSample(heldSwapRun(estimateTags(sent)), sent);
    };

    "degenerate settings"_test = [] {
        expect(throws([] { std::ignore = make<FrontEndCorrection<CF>>({{"tau", 0.0}}); }));
        expect(throws([] { std::ignore = make<FrontEndCorrection<CF>>({{"tau", -1.0}}); }));
        expect(throws([] { std::ignore = make<FrontEndCorrection<CF>>({{"sample_rate", 0.f}}); }));
        expect(throws([] { std::ignore = make<FrontEndCorrection<CF>>({{"sample_rate", -96000.f}}); }));
        expect(throws([] { std::ignore = make<FrontEndCorrection<CF>>({{"sample_rate", std::numeric_limits<float>::quiet_NaN()}}); }));
        expect(throws([] { std::ignore = make<FrontEndCorrection<CF>>({{"sample_rate", std::numeric_limits<float>::infinity()}}); }));

        FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"sample_rate", 96000.f}, {"tau", 1.0}});
        expect(refused(block, {{"tau", 0.0}})) << "and on a live change, not only at construction";
        expect(refused(block, {{"sample_rate", -1.f}}));
        expect(eq(block.tau.value, 1.0) && eq(block.sample_rate.value, 96000.f)) << "the members keep the accepted values";

        for (const double seconds : {1e-9, 1e-3, 1.0, 1e6}) {
            for (const float rate : {1.f, 96000.f, 25e6f}) {
                FrontEndCorrection<CF> valid = make<FrontEndCorrection<CF>>({{"sample_rate", rate}, {"tau", seconds}});
                expect(gt(valid.alpha.value, 0.0) && le(valid.alpha.value, 1.0)) << std::format("alpha stays in (0, 1] at tau {} and fs {}", seconds, rate);
            }
        }
    };

    "a refused change leaves the block computing on the settings it accepted"_test = [] {
        // The reference sees only the accepted changes. After every refusal both blocks run the same samples, and the
        // outputs must agree bit for bit.
        const std::vector<CF>  x = noise(30000UZ, 0x3f84d5b5b5470917ULL, 0.05);
        const gr::property_map initial{{"enable_dc", true}, {"sample_rate", 96000.f}, {"tau", 0.01}};
        FrontEndCorrection<CF> block     = make<FrontEndCorrection<CF>>(initial);
        FrontEndCorrection<CF> reference = make<FrontEndCorrection<CF>>(initial);
        const auto             same      = [&](std::size_t from, std::size_t count) {
            const std::span<const CF> part = std::span<const CF>(x).subspan(from, count);
            return std::ranges::equal(drive(block, part), drive(reference, part));
        };
        expect(same(0UZ, 5000UZ));

        expect(refused(block, {{"tau", 0.0}})) << "the limits refuse tau = 0";
        expect(eq(block.tau.value, 0.01) && eq(reported(block, "tau"), 0.01)) << "the member and settings().get() keep the accepted tau";
        expect(nothrow([&block] { apply(block, {{"sample_rate", 48000.f}}); })) << "a valid rate is accepted";
        apply(reference, {{"sample_rate", 48000.f}});
        expect(eq(block.alpha.value, 1.0 / (1.0 + 0.01 * 48000.0))) << "alpha follows the accepted tau and the new rate";
        expect(same(5000UZ, 5000UZ)) << "after a refused tau";

        expect(throws([&block] { apply(block, {{"tau", 1e304}}); })) << "a tau whose product with the rate overflows is refused";
        expect(eq(block.tau.value, 0.01) && eq(reported(block, "tau"), 0.01)) << "the member and settings().get() take back the accepted tau";
        expect(throws([&block] { apply(block, {{"tau", 1e304}}); })) << "the same value sent again is refused again";
        expect(same(10000UZ, 5000UZ)) << "after a refused product, the estimate keeps tracking at the accepted alpha";

        std::ignore      = block.settings().setStaged({{"enable_dc", false}, {"tau", 0.0}});
        const auto mixed = block.settings().applyStagedParameters();
        expect(eq(mixed.failedParameters.size(), 1UZ) && mixed.failedParameters.contains(gr::property_map::key_type{"tau"})) << "the limits refuse tau alone";
        expect(!block._dcEnabled) << "and the toggle in the same application is accepted";
        apply(reference, {{"enable_dc", false}});
        expect(same(15000UZ, 2000UZ)) << "disabled";
        apply(block, {{"enable_dc", true}});
        apply(reference, {{"enable_dc", true}});

        expect(throws([&block] { apply(block, {{"alpha", 0.5}}); })) << "alpha follows from tau and sample_rate and takes no write";
        expect(throws([&block] { apply(block, {{"corner_hz", 1.0}}); })) << "nor does corner_hz";
        expect(eq(reported(block, "alpha"), reference.alpha.value)) << "settings().get() returns the derived alpha";
        expect(same(17000UZ, 5000UZ)) << "the block computes on the derived alpha";
        apply(block, {{"tau", 0.02}});
        apply(reference, {{"tau", 0.02}});
        expect(eq(block.alpha.value, reference.alpha.value) && eq(block.corner_hz.value, reference.corner_hz.value)) << "an accepted application writes both derived values again";

        expect(refused(block, {{"tau", -1.0}}));
        expect(refused(block, {{"tau", -1.0}})) << "the same value sent again is refused again, since the member kept the accepted tau";
        expect(refused(block, {{"sample_rate", std::numeric_limits<float>::quiet_NaN()}}));
        expect(eq(block.sample_rate.value, 48000.f)) << "a refused NaN never reaches the member";
        expect(same(22000UZ, 8000UZ)) << "after the repeated refusals";
    };

    "a block made from the settings saved from a configured block computes as that block"_test = [] {
        FrontEndCorrection<CF> configured = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", 2.4e6f}, {"tau", 0.01}});
        const gr::property_map stored     = savedSettings(configured);
        expect(stored.contains(gr::property_map::key_type{"alpha"}) && stored.contains(gr::property_map::key_type{"corner_hz"})) << "the saved settings carry the derived values";

        const auto reloaded = loaded<FrontEndCorrection<CF>>(stored);
        expect(reloaded->state() == gr::lifecycle::State::INITIALISED) << "the block accepts the derived values it computes itself";
        expect(eq(reloaded->alpha.value, configured.alpha.value) && eq(reloaded->corner_hz.value, configured.corner_hz.value));
        const std::vector<CF> x = noise(4000UZ, 0x5be0cd19137e2179ULL, 0.05);
        expect(std::ranges::equal(drive(*reloaded, x), drive(configured, x))) << "and computes on the saved settings";

        gr::property_map edited = stored;
        edited.insert_or_assign(gr::property_map::key_type{"alpha"}, 0.5);
        expect(loaded<FrontEndCorrection<CF>>(edited)->state() == gr::lifecycle::State::ERROR) << "a saved alpha other than the derived one is refused";
    };

    "a tau outside its limits on a tag mid-run leaves the run going on the accepted tau"_test = [] {
        const gr::property_map accepted{{"tau", 0.01}};
        const TaggedRun        clean = runTagged({gr::Tag{0UZ, accepted}});
        const TaggedRun        got   = runTagged({gr::Tag{0UZ, accepted}, gr::Tag{2000UZ, gr::property_map{{"tau", -1.0}}}, gr::Tag{3000UZ, gr::property_map{{"tau", std::numeric_limits<double>::quiet_NaN()}}}});
        expect(clean.ran && eq(clean.samples.size(), 4000UZ)) << "the reference run";
        expect(got.ran) << "the refusals go out as plain messages, and the run completes";
        expect(eq(got.samples.size(), 4000UZ));
        expect(std::ranges::equal(got.samples, clean.samples)) << "the block computes on the accepted tau from the refused tags on";
        expect(eq(got.tau, 0.01) && eq(got.reportedTau, 0.01)) << "the member and settings().get() keep the accepted tau";
    };

    "a sample with a NaN or infinite component leaves the estimate where it was"_test = [] {
        constexpr float        kNan = std::numeric_limits<float>::quiet_NaN();
        constexpr float        kInf = std::numeric_limits<float>::infinity();
        constexpr std::size_t  kAt  = 10000UZ; // a multiple of eight, so both blocks solve the same samples together
        const std::vector<CF>  x    = noise(20000UZ, 0x7c9e3f2a1b5d4c86ULL, 0.05);
        const gr::property_map settings{{"enable_dc", true}, {"sample_rate", 96000.f}, {"tau", 0.001}};
        const auto             sameFloat = [](float got, float want) { return (std::isnan(got) && std::isnan(want)) || got == want; };

        for (const CF bad : {CF(kNan, 0.1f), CF(0.1f, kInf), CF(-kInf, kNan)}) {
            FrontEndCorrection<CF> block        = make<FrontEndCorrection<CF>>(settings);
            FrontEndCorrection<CF> reference    = make<FrontEndCorrection<CF>>(settings);
            std::ignore                         = drive(block, std::span<const CF>(x).first(kAt));
            const std::complex<double> estimate = block.dcEstimate();
            const CF                   atBad    = one(block, bad);
            expect(block.dcEstimate() == estimate) << std::format("({}, {}) leaves the estimate where it was", bad.real(), bad.imag());
            expect(sameFloat(atBad.real(), static_cast<float>(static_cast<double>(bad.real()) - estimate.real())) && sameFloat(atBad.imag(), static_cast<float>(static_cast<double>(bad.imag()) - estimate.imag()))) << "the sample itself leaves less the held estimate";

            const std::vector<CF> after = drive(block, std::span<const CF>(x).subspan(kAt));
            const std::vector<CF> want  = drive(reference, std::span<const CF>(x));
            expect(std::ranges::equal(after, std::span<const CF>(want).subspan(kAt))) << "every later output is the one the stream without that sample gives";

            FrontEndCorrection<CF> inBlock = make<FrontEndCorrection<CF>>(settings);
            FrontEndCorrection<CF> skipped = make<FrontEndCorrection<CF>>(settings);
            std::vector<CF>        withBad = std::ranges::to<std::vector>(std::span<const CF>(x).first(kAt + 8UZ));
            withBad[kAt + 3UZ]             = bad;
            const std::vector<CF> got      = drive(inBlock, std::span<const CF>(withBad));
            std::ignore                    = drive(skipped, std::span<const CF>(x).first(kAt));
            bool held                      = true;
            for (std::size_t i = kAt; i < kAt + 8UZ; ++i) {
                if (i != kAt + 3UZ) {
                    held = held && got[i] == one(skipped, x[i]);
                }
            }
            expect(held && inBlock.dcEstimate() == skipped.dcEstimate()) << "a non-finite sample inside a block of eight holds the estimate the same way";
        }

        FrontEndCorrection<float> block     = make<FrontEndCorrection<float>>(settings);
        FrontEndCorrection<float> reference = make<FrontEndCorrection<float>>(settings);
        bool                      same      = true;
        for (std::size_t i = 0UZ; i < x.size(); ++i) {
            if (i == kAt) {
                std::ignore = one(block, kNan);
            }
            same = same && one(block, x[i].real()) == one(reference, x[i].real());
        }
        expect(same) << "the real form holds its estimate the same way";
    };

    "a run of exact zeros leaves the estimate at zero, not at a subnormal"_test = [] {
        // The estimate is a double, and the pole at a device rate is very close to one. At 10 MS/s with tau = 1 s,
        // alpha = 1e-7. An estimate of 0.05 then needs 7 054 006 510 zeros, 705 s of stream, to reach the smallest
        // normal. Only the pole sets the count. The case runs at tau*fs = 9, where alpha = 0.1. The count is 6 696
        // for a real component at 0.05 and 6 691 for an imaginary one at 0.03.
        constexpr float       kRate  = 96000.f;
        constexpr std::size_t kZeros = 8000UZ;

        FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", tauFor(0.1, static_cast<double>(kRate))}});
        std::ignore                  = drive(block, std::span<const CF>(flat(500UZ, CF(0.05f, 0.03f))));
        expect(approx(block.dcEstimate().real(), 0.05, 1e-6) && approx(block.dcEstimate().imag(), 0.03, 1e-6)) << "both components are tracking before the silence starts";

        const std::vector<CF> got = drive(block, std::span<const CF>(flat(kZeros, CF{})));

        expect(eq(std::fpclassify(block.dcEstimate().real()), FP_ZERO)) << "the real estimate is exactly zero, not the smallest subnormal";
        expect(eq(std::fpclassify(block.dcEstimate().imag()), FP_ZERO)) << "and so is the imaginary one, the two being flushed separately";

        // The port is float. The output underflows to exactly zero once the estimate passes 7e-46, some 160 samples
        // into the decay. The double state reaches its own smallest normal much later. The float subnormals near
        // 1e-40 come from the estimate passing through that range. The tail must not hold a subnormal left by a state
        // that stopped decaying.
        const std::span<const CF> tail      = std::span<const CF>(got).last(kZeros / 2UZ);
        const auto                subnormal = [](CF sample) { return std::fpclassify(sample.real()) == FP_SUBNORMAL || std::fpclassify(sample.imag()) == FP_SUBNORMAL; };
        expect(eq(std::ranges::count_if(tail, subnormal), std::ptrdiff_t{0})) << "no output in the tail is subnormal";
        expect(std::ranges::all_of(tail, [](CF sample) { return sample == CF{}; })) << "every one of them is exactly zero";
    };

    "the flush changes nothing above the subnormal range"_test = [] {
        // The recursion without the flush, sample by sample against the block, over a step and the decay after it.
        // The comparison stops once both components are below 1e-300. At alpha = 0.1 that takes some 6 528 zeros.
        // The flush cannot fire before 6 696. The flush acts on no compared sample, and the non-zero final estimate
        // confirms it.
        constexpr float       kRate = 96000.f;
        constexpr std::size_t kStep = 500UZ;

        FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", tauFor(0.1, static_cast<double>(kRate))}});
        const double           alpha = block.alpha.value; // the block's own coefficients, so only the flush can differ
        const double           rest  = 1.0 - block.alpha.value;

        double      real      = 0.0;
        double      imag      = 0.0;
        std::size_t compared  = 0UZ;
        bool        identical = true;
        while (identical && compared < 20000UZ && (compared < kStep || real >= 1e-300 || imag >= 1e-300)) {
            const CF     sample = compared < kStep ? CF(0.05f, 0.03f) : CF{};
            const double x      = static_cast<double>(sample.real());
            const double y      = static_cast<double>(sample.imag());
            real                = alpha * x + rest * real;
            imag                = alpha * y + rest * imag;

            const CF made = one(block, sample);
            identical     = block.dcEstimate().real() == real && block.dcEstimate().imag() == imag && made == CF(static_cast<float>(x - real), static_cast<float>(y - imag));
            ++compared;
        }
        expect(identical) << std::format("the estimate and the output agree bit for bit with the unflushed recursion at every sample, {} of them", compared);
        expect(lt(real, 1e-300) && lt(imag, 1e-300)) << "and the comparison ran until both components were below 1e-300";
        expect(neq(block.dcEstimate().real(), 0.0) && neq(block.dcEstimate().imag(), 0.0)) << "with the flush still not fired, so none of it was flushed arithmetic";
    };

    "a decay through the subnormal range ends in a call with the estimate at the per-sample form's value, an exact zero once flushed"_test = [] {
        // alpha = 0.1 after a step of 500 samples: the per-sample form flushes the real component at zero number 6 696
        // and the imaginary one at 6 691. The block flushes a component when it ends a group of eight samples, and a
        // component below the smallest normal gives an output of zero in float well before. A block without the
        // flush leaves the smallest subnormal in the estimate, which the per-sample form's does not decay below.
        constexpr float       kRate = 96000.f;
        constexpr std::size_t kStep = 500UZ;
        const double          tau   = tauFor(0.1, static_cast<double>(kRate));

        for (const std::size_t zeros : {6600UZ, 7500UZ}) {
            std::vector<CF> x = flat(kStep, CF(0.05f, 0.03f));
            x.resize(kStep + zeros, CF{});
            FrontEndCorrection<CF>                            block     = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", tau}});
            gr::blocks::basic::reference::DcOffsetCorrect<CF> reference = make<gr::blocks::basic::reference::DcOffsetCorrect<CF>>({{"enabled", true}, {"sample_rate", kRate}, {"tau", tau}});

            const std::vector<CF> got = drive(block, std::span<const CF>(x));
            std::vector<CF>       want(x.size());
            for (std::size_t i = 0UZ; i < x.size(); ++i) {
                want[i] = reference.processOne(x[i]);
            }

            expect(eq(outsideOneRounding(std::span<const CF>(got), std::span<const CF>(want), 0.05), 0UZ)) << std::format("{} zeros: every output lies within one rounding of the per-sample form's", zeros);
            if (zeros == 6600UZ) {
                const std::complex<double> delta = block.dcEstimate() - reference.dcEstimate();
                expect(neq(block.dcEstimate().real(), 0.0) && neq(block.dcEstimate().imag(), 0.0)) << "the estimate is still normal, and not zero";
                expect(lt(std::abs(delta.real()), 1e-12 * std::abs(reference.dcEstimate().real())) && lt(std::abs(delta.imag()), 1e-12 * std::abs(reference.dcEstimate().imag()))) << "and follows the per-sample form's to a relative 1e-12";
            } else {
                expect(eq(std::fpclassify(block.dcEstimate().real()), FP_ZERO) && eq(std::fpclassify(block.dcEstimate().imag()), FP_ZERO)) << "the call ended with both components zero";
                expect(block.dcEstimate() == reference.dcEstimate()) << "as the per-sample form's";

                // A group of eight decays a subnormal estimate to zero by its own arithmetic, since its pole to the eighth is below
                // one half of the smallest subnormal. A call of one sample runs the recursion, which stays on the smallest
                // subnormal, so the flush alone takes it to zero there.
                FrontEndCorrection<CF> single = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", tau}});
                for (std::size_t i = 0UZ; i < x.size(); ++i) {
                    std::ignore = drive(single, std::span<const CF>(x).subspan(i, 1UZ));
                }
                expect(eq(std::fpclassify(single.dcEstimate().real()), FP_ZERO) && eq(std::fpclassify(single.dcEstimate().imag()), FP_ZERO)) << "and so does a run of calls of one sample, where only the flush does it";
            }
        }

        std::vector<float> real(kStep + 7500UZ, 0.f);
        std::fill_n(real.begin(), kStep, 0.05f);
        FrontEndCorrection<float>                            block     = make<FrontEndCorrection<float>>({{"enable_dc", true}, {"sample_rate", kRate}, {"tau", tau}});
        gr::blocks::basic::reference::DcOffsetCorrect<float> reference = make<gr::blocks::basic::reference::DcOffsetCorrect<float>>({{"enabled", true}, {"sample_rate", kRate}, {"tau", tau}});
        const std::vector<float>                             got       = drive(block, std::span<const float>(real));
        std::vector<float>                                   want(real.size());
        for (std::size_t i = 0UZ; i < real.size(); ++i) {
            want[i] = reference.processOne(real[i]);
        }
        expect(eq(outsideOneRounding(std::span<const float>(got), std::span<const float>(want), 0.05), 0UZ)) << "the real form's outputs lie within one rounding of the per-sample form's";
        expect(eq(std::fpclassify(block.dcEstimate().real()), FP_ZERO) && block.dcEstimate() == reference.dcEstimate()) << "and it ends with the estimate at zero";
    };

    "the IQ part removes the image a receiver's gain and phase imbalance puts on every tone"_test = [] {
        // Five tones of 0.2 on bins of the 2^16-sample window, positive only, each image on an empty bin, with
        // noise of 0.01 rms a component and a DC offset, through 1 dB and 3 degrees: an image of -24 dBc. The estimate
        // averages over iq_tau * sample_rate = 5e4 samples, and its scatter with these tones lies near -78 dBc. The
        // noise in one bin lies near -71 dBc of a tone. A bound of -50 dBc leaves both far below it.
        constexpr std::size_t                  kWindow = 1UZ << 16;
        constexpr std::array<std::size_t, 5UZ> kBins{2621UZ, 7864UZ, 15073UZ, 20316UZ, 28836UZ};
        std::vector<CF>                        x = noise(8UZ * kWindow, 0x6a09e667f3bcc908ULL);
        for (CF& sample : x) {
            sample *= 0.01f * std::numbers::sqrt2_v<float>;
        }
        for (const std::size_t k : kBins) {
            addTone(x, 0.2, k, kWindow);
        }
        imbalance(x, 1.0, 3.0);
        for (CF& sample : x) {
            sample += CF(0.05f, -0.03f);
        }
        FrontEndCorrection<CF>    block  = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"enable_iq", true}, {"sample_rate", 1e6f}, {"tau", 0.01}, {"iq_tau", 0.05}});
        const std::vector<CF>     y      = driveInCalls(block, std::span<const CF>(x), 1000UZ);
        const std::span<const CF> before = std::span<const CF>(x).last(kWindow);
        const std::span<const CF> after  = std::span<const CF>(y).last(kWindow);
        double                    worst  = -std::numeric_limits<double>::infinity();
        for (const std::size_t k : kBins) {
            expect(approx(imageDbAt(before, k), imageDbOf(1.0, 3.0), 0.5)) << std::format("bin {}: the input's image is the imbalance's, {:.1f} dBc", k, imageDbOf(1.0, 3.0));
            worst = std::max(worst, imageDbAt(after, k));
        }
        expect(lt(worst, -50.0)) << std::format("every tone's image after the block lies below -50 dBc, the worst at {:.1f}", worst);
        expect(approx(block.iq_gain_db.value, 1.0, 0.05) && approx(block.iq_phase_deg.value, 3.0, 0.5)) << std::format("the block reads {} dB and {} deg", block.iq_gain_db.value, block.iq_phase_deg.value);
    };

    "an AM station tuned to the center leaves no image of its own"_test = [] {
        // A carrier of 0.3 at 0 Hz, 30 % modulated at 1 kHz, real-valued along 30 degrees, beside a probe tone of 0.1
        // on bin 6554 of 2^16 and noise of 0.01 rms a component, through 1 dB and 3 degrees, at 1 MS/s. The difference
        // weighs the sidebands by 4 sin^2(pi * 1e-3): they put 1.6e-7 into it, against 3.8e-3 from the probe and 4e-4
        // from the noise, a bias near -94 dBc. The noise in one bin lies near -65 dBc of the probe. A bound of
        // -50 dBc on the probe's image holds the correction to its own scatter.
        constexpr std::size_t kWindow = 1UZ << 16;
        constexpr std::size_t kProbe  = 6554UZ;
        std::vector<CF>       x       = noise(8UZ * kWindow, 0xbb67ae8584caa73bULL);
        const double          along   = 30.0 * kPi / 180.0;
        for (std::size_t n = 0UZ; n < x.size(); ++n) {
            const double am = 0.3 * (1.0 + 0.3 * std::cos(2.0 * kPi * 1e-3 * static_cast<double>(n)));
            x[n]            = x[n] * (0.01f * std::numbers::sqrt2_v<float>)+CF(static_cast<float>(am * std::cos(along)), static_cast<float>(am * std::sin(along)));
        }
        addTone(x, 0.1, kProbe, kWindow);
        imbalance(x, 1.0, 3.0);
        FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"enable_iq", true}, {"sample_rate", 1e6f}, {"tau", 0.01}, {"iq_tau", 0.05}});
        const std::vector<CF>  y     = driveInCalls(block, std::span<const CF>(x), 1000UZ);
        const double           was   = imageDbAt(std::span<const CF>(x).last(kWindow), kProbe);
        const double           is    = imageDbAt(std::span<const CF>(y).last(kWindow), kProbe);
        expect(approx(was, imageDbOf(1.0, 3.0), 0.5)) << std::format("the probe's image before the block is the imbalance's, {:.1f} dBc", was);
        expect(lt(is, -50.0)) << std::format("and after it {:.1f} dBc", is);
    };

    "each part runs, holds or passes in all four states and across every change between them"_test = [] {
        // The states in bit order, DC then IQ, visiting all twelve changes. The reference runs the same two algorithms
        // the way each state asks: the DC average alone, the correction alone, the correction of the DC-removed stream,
        // or nothing. Stretches and calls end inside runs of the imbalance estimate.
        constexpr std::array<std::size_t, 13UZ> kStates{3UZ, 1UZ, 3UZ, 2UZ, 3UZ, 0UZ, 1UZ, 2UZ, 1UZ, 0UZ, 2UZ, 0UZ, 3UZ};
        constexpr std::size_t                   kStretch = 2100UZ;
        constexpr std::size_t                   kCall    = 700UZ;
        std::vector<CF>                         x        = noise(kStates.size() * kStretch, 0x3c6ef372fe94f82bULL, 0.05);
        imbalance(x, 1.0, 3.0);

        FrontEndCorrection<CF>              block = make<FrontEndCorrection<CF>>({{"sample_rate", 1e6f}, {"tau", 0.002}, {"iq_tau", 0.004}});
        gr::filter::SinglePoleAverage<CF>   dc;
        gr::channel::IqImbalanceCorrector<> iq;
        expect(fatal(dc.setAlpha(block.alpha.value) && iq.setTimeConstant(block.iq_tau.value * static_cast<double>(block.sample_rate.value))));

        std::size_t mismatched = 0UZ;
        std::size_t dcMovedOff = 0UZ;
        std::size_t iqMovedOff = 0UZ;
        std::size_t dcMovedOn  = 0UZ;
        std::size_t iqMovedOn  = 0UZ;
        std::size_t stale      = 0UZ;
        for (std::size_t stretch = 0UZ; stretch < kStates.size(); ++stretch) {
            const bool dcOn = (kStates[stretch] & 1UZ) != 0UZ;
            const bool iqOn = (kStates[stretch] & 2UZ) != 0UZ;
            apply(block, {{"enable_dc", dcOn}, {"enable_iq", iqOn}});
            if (!iqOn) {
                iq.markDiscontinuity();
            }
            for (std::size_t at = stretch * kStretch; at < (stretch + 1UZ) * kStretch; at += kCall) {
                const std::complex<double> dcBefore    = block.dcEstimate();
                const double               gainBefore  = block.iq_gain_db.value;
                const double               phaseBefore = block.iq_phase_deg.value;
                const std::span<const CF>  in          = std::span<const CF>(x).subspan(at, kCall);
                const std::vector<CF>      got         = drive(block, in);
                std::vector<CF>            want(kCall);
                if (dcOn && iqOn) {
                    std::ignore = iq.process(in, std::span<CF>(want), [&dc](std::span<const CF> raw, std::span<CF> base) { dc.subtract(raw, base); });
                } else if (iqOn) {
                    std::ignore = iq.process(in, std::span<CF>(want));
                } else if (dcOn) {
                    dc.subtract(in, std::span<CF>(want));
                } else {
                    std::ranges::copy(in, want.begin());
                }
                mismatched += got == want ? 0UZ : 1UZ;
                const bool dcMoved = block.dcEstimate() != dcBefore;
                const bool iqMoved = block.iq_gain_db.value != gainBefore || block.iq_phase_deg.value != phaseBefore;
                (dcOn ? dcMovedOn : dcMovedOff) += dcMoved ? 1UZ : 0UZ;
                (iqOn ? iqMovedOn : iqMovedOff) += iqMoved ? 1UZ : 0UZ;
                const bool reportedOld = reported(block, "iq_gain_db") != block.iq_gain_db.value || reported(block, "iq_phase_deg") != block.iq_phase_deg.value;
                stale += reportedOld ? 1UZ : 0UZ;
            }
        }
        expect(eq(mismatched, 0UZ)) << "every call's output is what its state's parts give, bit for bit";
        expect(eq(dcMovedOff, 0UZ) && eq(iqMovedOff, 0UZ)) << "an estimate holds while its part is off";
        expect(gt(dcMovedOn, 0UZ) && gt(iqMovedOn, 0UZ)) << "and moves while it is on";
        expect(eq(stale, 0UZ)) << "settings().get() returns the imbalance estimate the members hold after every call";
        expect(neq(iq.scale(), 1.f)) << "the correction the states compare is not the identity";
    };

    "the exchange runs in all eight states and gives what exchanging, then removing DC, then correcting gives"_test = [] {
        // Bit order swap, IQ, DC. A call of 700 samples ends inside the runs of the imbalance estimate and inside a
        // group of the DC solver. The block must equal the same block without the exchange on the exchanged stream
        // bit for bit. It must also equal the three steps run apart, within a few float roundings: the apart DC step
        // groups its samples differently. The DC offset and the imbalance are asymmetric, so an exchange left out
        // moves the output far beyond that bound.
        constexpr std::size_t kCall  = 700UZ;
        constexpr std::size_t kCalls = 8UZ;
        std::vector<CF>       x      = noise(kCalls * kCall, 0x510e527fade682d1ULL, 0.05);
        imbalance(x, 1.0, 3.0);
        for (CF& sample : x) {
            sample += CF(0.2f, -0.1f);
        }
        std::vector<CF> exchanged(x.size());
        std::ranges::transform(x, exchanged.begin(), [](CF v) { return CF(v.imag(), v.real()); });

        const gr::property_map           base{{"sample_rate", 1e6f}, {"tau", 0.002}, {"iq_tau", 0.004}};
        std::array<std::vector<CF>, 8UZ> straight; // the output of each state without the exchange, on x
        for (std::size_t state = 0UZ; state < 8UZ; ++state) {
            const bool       swapOn   = (state & 4UZ) != 0UZ;
            const bool       iqOn     = (state & 2UZ) != 0UZ;
            const bool       dcOn     = (state & 1UZ) != 0UZ;
            gr::property_map settings = base;
            settings.insert_or_assign("enable_dc", dcOn);
            settings.insert_or_assign("enable_iq", iqOn);
            FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>(settings);
            settings.insert_or_assign("swap_iq", swapOn);
            FrontEndCorrection<CF> withSwap = make<FrontEndCorrection<CF>>(settings);
            expect(eq(withSwap.swap_iq.value, swapOn));

            gr::filter::SinglePoleAverage<CF>   dc;
            gr::channel::IqImbalanceCorrector<> iq;
            expect(fatal(dc.setAlpha(block.alpha.value) && iq.setTimeConstant(block.iq_tau.value * static_cast<double>(block.sample_rate.value))));

            const std::span<const CF> fed       = swapOn ? std::span<const CF>(exchanged) : std::span<const CF>(x);
            std::size_t               differing = 0UZ;
            double                    worst     = 0.0;
            std::vector<CF>           got(x.size());
            for (std::size_t at = 0UZ; at < x.size(); at += kCall) {
                const std::span<const CF> in   = std::span<const CF>(x).subspan(at, kCall);
                const std::vector<CF>     made = drive(withSwap, in);
                const std::vector<CF>     same = drive(block, fed.subspan(at, kCall));
                differing += made == same ? 0UZ : 1UZ;
                std::ranges::copy(made, got.begin() + static_cast<std::ptrdiff_t>(at));

                std::vector<CF> step(fed.subspan(at, kCall).begin(), fed.subspan(at, kCall).end());
                if (dcOn) {
                    dc.subtract(std::span<const CF>(step), std::span<CF>(step));
                }
                std::vector<CF> want(kCall);
                if (iqOn) {
                    std::ignore = iq.process(std::span<const CF>(step), std::span<CF>(want));
                } else {
                    want = step;
                }
                for (std::size_t i = 0UZ; i < kCall; ++i) {
                    worst = std::max({worst, static_cast<double>(std::abs(made[i].real() - want[i].real())), static_cast<double>(std::abs(made[i].imag() - want[i].imag()))});
                }
            }
            expect(eq(differing, 0UZ)) << std::format("state {}: the fold of the exchange into the load equals running the block on the exchanged stream", state);
            expect(lt(worst, 2e-5)) << std::format("state {}: and the three steps apart, to {:.2g}", state, worst);
            if (dcOn) {
                expect(lt(std::abs(withSwap.dcEstimate() - dc.estimate()), 1e-6)) << std::format("state {}: the DC estimate is the exchanged stream's", state);
            }
            straight[state] = state < 4UZ ? got : std::vector<CF>{};
            if (swapOn) {
                double                 apart       = 0.0;
                const std::vector<CF>& unexchanged = straight[state & 3UZ];
                for (std::size_t i = 0UZ; i < got.size(); ++i) {
                    apart = std::max(apart, static_cast<double>(std::abs(got[i] - unexchanged[i])));
                }
                expect(gt(apart, 0.1)) << std::format("state {}: the exchange changes the output, by {:.2g}", state, apart);
            }
        }
    };

    "a change of swap_iq mid-stream moves the estimates to the stream the block now outputs"_test = [] {
        // The toggle falls at sample 2100, 52 samples into a run of the imbalance estimate, on a call boundary. A
        // block that has run exchanged from its first sample holds, at that point, the estimates that this block's
        // exchange gives it: each component of the DC estimate and each arm of the imbalance estimate follows the
        // exchanged stream by the same arithmetic. Every output from the toggle on must match that block bit for bit.
        constexpr std::size_t kCall   = 700UZ;
        constexpr std::size_t kToggle = 3UZ * kCall;
        constexpr std::size_t kTotal  = 9UZ * kCall;
        std::vector<CF>       x       = noise(kTotal, 0x1f83d9abfb41bd6bULL, 0.05);
        imbalance(x, 1.0, 3.0);
        for (CF& sample : x) {
            sample += CF(0.2f, -0.1f);
        }
        for (const bool toOn : {true, false}) {
            const gr::property_map settings{{"enable_dc", true}, {"enable_iq", true}, {"sample_rate", 1e6f}, {"tau", 0.002}, {"iq_tau", 0.004}};
            gr::property_map       steady = settings;
            steady.insert_or_assign("swap_iq", toOn);
            gr::property_map first = settings;
            first.insert_or_assign("swap_iq", !toOn);
            FrontEndCorrection<CF> toggled   = make<FrontEndCorrection<CF>>(first);
            FrontEndCorrection<CF> reference = make<FrontEndCorrection<CF>>(steady);

            std::size_t mismatched = 0UZ;
            std::size_t compared   = 0UZ;
            for (std::size_t at = 0UZ; at < kTotal; at += kCall) {
                if (at == kToggle) {
                    const std::complex<double> dcBefore = toggled.dcEstimate();
                    const double               gain     = toggled.iq_gain_db.value;
                    const double               phase    = toggled.iq_phase_deg.value;
                    apply(toggled, {{"swap_iq", toOn}});
                    expect(toggled.dcEstimate() == std::complex<double>(dcBefore.imag(), dcBefore.real())) << "the DC estimate exchanges its components";
                    expect(approx(toggled.iq_gain_db.value, -gain, 1e-12) && approx(toggled.iq_phase_deg.value, phase, 1e-12)) << "the gain of Q against I inverts and the quadrature error stays";
                    expect(eq(reported(toggled, "iq_gain_db"), toggled.iq_gain_db.value)) << "and the settings carry it";
                    expect(neq(gain, 0.0)) << "from an estimate that had moved";
                }
                const std::span<const CF> in   = std::span<const CF>(x).subspan(at, kCall);
                const std::vector<CF>     got  = drive(toggled, in);
                const std::vector<CF>     want = drive(reference, in);
                if (at >= kToggle) {
                    mismatched += got == want ? 0UZ : 1UZ;
                    ++compared;
                }
            }
            expect(eq(mismatched, 0UZ) && gt(compared, 0UZ)) << std::format("toggling {}: every call from the toggle on equals the block that ran so from the start", toOn ? "on" : "off");
            expect(toggled.dcEstimate() == reference.dcEstimate()) << "and the DC estimates are the same";
        }
    };

    "a change of swap_iq while a part is off exchanges that part's held estimate for when it comes on"_test = [] {
        // Calls of 700 samples. The part runs for three calls and builds an estimate, goes off for the fourth, has
        // swap_iq changed before the fifth, and comes on again before the seventh. A block that ran with the final
        // swap_iq from its start, through the same switching, holds the estimate of the exchanged stream. Every
        // output from the change on must match it bit for bit, in the calls with the part off and in those after.
        constexpr std::size_t kCall  = 700UZ;
        constexpr std::size_t kCalls = 10UZ;
        std::vector<CF>       x      = noise(kCalls * kCall, 0x6c62272e07bb0142ULL, 0.05);
        imbalance(x, 1.0, 3.0);
        for (CF& sample : x) {
            sample += CF(0.2f, -0.1f);
        }
        for (const bool dcPart : {true, false}) {
            for (const bool toOn : {true, false}) {
                const gr::property_map settings{{"enable_dc", true}, {"enable_iq", true}, {"sample_rate", 1e6f}, {"tau", 0.002}, {"iq_tau", 0.004}};
                gr::property_map       steady = settings;
                steady.insert_or_assign("swap_iq", toOn);
                gr::property_map first = settings;
                first.insert_or_assign("swap_iq", !toOn);
                FrontEndCorrection<CF> toggled   = make<FrontEndCorrection<CF>>(first);
                FrontEndCorrection<CF> reference = make<FrontEndCorrection<CF>>(steady);
                const char*            part      = dcPart ? "enable_dc" : "enable_iq";

                std::size_t mismatched = 0UZ;
                std::size_t compared   = 0UZ;
                for (std::size_t call = 0UZ; call < kCalls; ++call) {
                    if (call == 3UZ || call == 6UZ) {
                        apply(toggled, {{part, call == 6UZ}});
                        apply(reference, {{part, call == 6UZ}});
                    }
                    if (call == 4UZ) {
                        apply(toggled, {{"swap_iq", toOn}});
                    }
                    const std::span<const CF> in   = std::span<const CF>(x).subspan(call * kCall, kCall);
                    const std::vector<CF>     got  = drive(toggled, in);
                    const std::vector<CF>     want = drive(reference, in);
                    if (call >= 4UZ) {
                        mismatched += got == want ? 0UZ : 1UZ;
                        ++compared;
                    }
                }
                expect(eq(mismatched, 0UZ) && gt(compared, 0UZ)) << std::format("{} off while swap_iq goes {}: every call from the change on equals the block swapped from the start", part, toOn ? "on" : "off");
                expect(toggled.dcEstimate() == reference.dcEstimate() && toggled.iq_gain_db.value == reference.iq_gain_db.value) << "and the estimates are the same";
            }
        }
    };

    "a real stream refuses swap_iq set to true and takes it set to false"_test = [] {
        FrontEndCorrection<float> real = make<FrontEndCorrection<float>>({});
        expect(throws([&real] { apply(real, {{"swap_iq", true}}); })) << "there is no Q to exchange";
        expect(!real.swap_iq.value);
        expect(!refused(real, {{"swap_iq", false}}));
        expect(throws([] { std::ignore = make<FrontEndCorrection<float>>({{"swap_iq", true}}); }));
        FrontEndCorrection<CF> complexBlock = make<FrontEndCorrection<CF>>({});
        expect(!refused(complexBlock, {{"swap_iq", true}}));
        expect(complexBlock.swap_iq.value);
        const gr::property_map active = complexBlock.settings().get();
        const auto             found  = active.find(gr::property_map::key_type{"swap_iq"});
        expect(found != active.end() && found->second.get_if<bool>() != nullptr && *found->second.get_if<bool>()) << "and the setting reads back";
    };

    "a NaN or infinite sample leaves its run out of the imbalance estimate and every later output finite"_test = [] {
        constexpr std::size_t kRun = gr::channel::IqImbalanceCorrector<>::kRun;
        for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
            std::vector<CF> x = noise(32UZ * kRun, 0xa54ff53a5f1d36f1ULL, 0.05);
            imbalance(x, 1.0, 3.0);
            FrontEndCorrection<CF> block = make<FrontEndCorrection<CF>>({{"enable_dc", true}, {"enable_iq", true}, {"sample_rate", 1e6f}, {"tau", 0.002}, {"iq_tau", 0.004}});
            std::ignore                  = drive(block, std::span<const CF>(x).first(16UZ * kRun));
            const double gain            = block.iq_gain_db.value;
            const double phase           = block.iq_phase_deg.value;

            x[16UZ * kRun + 300UZ] = CF(0.1f, bad);
            std::ignore            = drive(block, std::span<const CF>(x).subspan(16UZ * kRun, kRun));
            expect(block.iq_gain_db.value == gain && block.iq_phase_deg.value == phase) << "the run holding the sample leaves the imbalance estimate as it was";
            expect(std::isfinite(block.dcEstimate().real()) && std::isfinite(block.dcEstimate().imag())) << "and the DC estimate finite";

            const std::vector<CF> later = drive(block, std::span<const CF>(x).subspan(17UZ * kRun));
            expect(std::ranges::all_of(later, [](CF v) { return std::isfinite(v.real()) && std::isfinite(v.imag()); })) << "every later output is finite";
            expect(neq(block.iq_gain_db.value, gain)) << "and the estimate moves again";
        }
    };
};

int main() { /* not needed for UT */ }
