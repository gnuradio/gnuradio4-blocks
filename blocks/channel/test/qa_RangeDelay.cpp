#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <ranges>
#include <span>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>

#include <gnuradio-4.0/algorithm/filter/FractionalDelay.hpp>
#include <gnuradio-4.0/algorithm/timing/FrequencySchedule.hpp>
#include <gnuradio-4.0/channel/DopplerShift.hpp>
#include <gnuradio-4.0/channel/RangeDelay.hpp>
#include <gnuradio-4.0/testing/GraphTestBlocks.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>

namespace {

using gr::blocks::channel::DopplerShift;
using gr::blocks::channel::RangeDelay;
using gr::blocks::channel::SchedulePosition;

using C                 = std::complex<float>;
constexpr double kTwoPi = 2. * std::numbers::pi_v<double>;
constexpr double kC     = 299'792'458.;
constexpr double kRoll  = 0.2;
constexpr double kPi    = std::numbers::pi_v<double>;

/// The blocks carry a measurement slot and atomic counters, so they are pinned where they are built.
template<typename TBlock>
[[nodiscard]] std::unique_ptr<TBlock> configured(gr::property_map settings) {
    auto block = std::make_unique<TBlock>(std::move(settings));
    boost::ut::expect(block->check({}).has_value());
    block->start();
    return block;
}

/// @brief The key the initialization refuses @p settings against, or empty where it accepts them.
template<typename TBlock>
[[nodiscard]] std::string refusedKeyOf(gr::property_map settings) {
    TBlock     block(std::move(settings));
    const auto initialized = block.check({});
    return initialized.has_value() || initialized.error().empty() ? std::string{} : initialized.error().front().key;
}

//! One straight call over the whole input, the raw-span overload the anchor-free cases exercise.
template<typename TBlock, typename T>
[[nodiscard]] std::vector<T> runWhole(TBlock& block, std::span<const T> input) {
    std::vector<T> out(input.size());
    std::ignore = block.processBulk(input, std::span<T>(out));
    return out;
}

//! The same input in chunks, so a boundary that lands anywhere gives the same stream.
template<typename TBlock, typename T>
[[nodiscard]] std::vector<T> runChunked(TBlock& block, std::span<const T> input, std::size_t chunk) {
    std::vector<T> out(input.size());
    for (std::size_t i = 0UZ; i < input.size(); i += chunk) {
        const std::size_t n = std::min(chunk, input.size() - i);
        std::ignore         = block.processBulk(input.subspan(i, n), std::span<T>(out.data() + i, n));
    }
    return out;
}

// A ReaderSpanLike/OutputSpanLike pair. It drives the tag-aware overload at an exact chunk size, with tags at exact
// indices, without a graph. A graph chooses its own chunking.
struct TagReader : std::span<const gr::Tag> {
    using value_type = gr::Tag;

    explicit TagReader(std::span<const gr::Tag> tags = {}) : std::span<const gr::Tag>(tags) {}

    constexpr bool consume(std::size_t) noexcept { return true; }
};

struct TagWriter : std::span<gr::Tag> {
    using value_type = gr::Tag;

    constexpr void publish(std::size_t) noexcept {}
};

/// The pair `tags()` yields. It holds a signed offset against the span's base and a reference to the map.
struct ToRelIndexMapRef {
    std::size_t base = 0UZ;

    [[nodiscard]] std::pair<std::ptrdiff_t, std::reference_wrapper<const gr::property_map>> operator()(const gr::Tag& tag) const noexcept { //
        return {static_cast<std::ptrdiff_t>(tag.index) - static_cast<std::ptrdiff_t>(base), std::cref(tag.map)};
    }
};

template<typename T>
struct InSpan : std::span<const T> {
    using value_type = T;

    TagReader   rawTags{};
    std::size_t streamIndex = 0UZ;
    bool        isConnected = true;
    bool        isSync      = true;

    InSpan(std::span<const T> samples, std::size_t at, std::span<const gr::Tag> tags) : std::span<const T>(samples), rawTags(tags), streamIndex(at) {}

    constexpr bool consume(std::size_t) noexcept { return true; }
    constexpr void consumeTags(std::size_t) noexcept {}

    [[nodiscard]] auto tags() const { return rawTags | std::views::transform(ToRelIndexMapRef{streamIndex}); }
    [[nodiscard]] auto tags(std::size_t) const { return rawTags | std::views::transform(ToRelIndexMapRef{streamIndex}); }
};

template<typename T>
struct OutSpan : std::span<T> {
    using value_type = T;

    TagWriter   tags{};
    std::size_t streamIndex = 0UZ;
    bool        isConnected = true;
    bool        isSync      = true;

    OutSpan(std::span<T> samples, std::size_t at) : std::span<T>(samples), streamIndex(at) {}

    constexpr void publish(std::size_t) noexcept {}

    void publishTag(const gr::property_map&, std::size_t = 0UZ) {}
};

/// @brief Feed @p block through its tag-aware overload in chunks of @p chunk, with @p tags at their own indices.
template<typename T, typename TBlock>
[[nodiscard]] std::vector<T> drive(TBlock& block, std::span<const T> input, std::span<const gr::Tag> tags, std::size_t chunk) {
    std::vector<T> samples(input.size());
    for (std::size_t base = 0UZ; base < input.size(); base += chunk) {
        const std::size_t count = std::min(chunk, input.size() - base);
        const auto        first = std::ranges::lower_bound(tags, base, std::ranges::less{}, &gr::Tag::index);
        const auto        last  = std::ranges::lower_bound(tags, base + count, std::ranges::less{}, &gr::Tag::index);

        InSpan<T>  inSpan(input.subspan(base, count), base, std::span<const gr::Tag>(first, last));
        OutSpan<T> outSpan(std::span<T>(samples.data() + base, count), base);
        std::ignore = block.processBulk(inSpan, outSpan);
    }
    return samples;
}

[[nodiscard]] gr::Tag triggerTag(std::size_t index, std::uint64_t timeNs) { //
    return gr::Tag{index, gr::property_map{{gr::property_map::key_type(gr::tag::TRIGGER_TIME.key()), timeNs}}};
}

[[nodiscard]] gr::Tag triggerTag(std::size_t index, std::uint64_t timeNs, float offsetSeconds) {
    return gr::Tag{index, gr::property_map{{gr::property_map::key_type(gr::tag::TRIGGER_TIME.key()), timeNs}, //
                              {gr::property_map::key_type(gr::tag::TRIGGER_OFFSET.key()), offsetSeconds}}};
}

/// The prototype's delivered passband ripple and stopband as linear amplitudes. They are the two floors under the
/// interpolation bound. Together they give the envelope a realized bank is held to.
[[nodiscard]] double rippleFloor(double rippleDb) { return std::pow(10., rippleDb / 20.) - 1.; }
[[nodiscard]] double stopbandFloor(double stopbandDb) { return std::pow(10., stopbandDb / 20.); }

/// @brief The slope of a least-squares line through @p y against its own index, closed form.
[[nodiscard]] double slopeOf(std::span<const double> y) {
    const double n     = static_cast<double>(y.size());
    const double meanX = 0.5 * (n - 1.);
    double       meanY = 0.;
    for (const double value : y) {
        meanY += value;
    }
    meanY /= n;

    double covariance = 0.;
    double variance   = 0.;
    for (std::size_t k = 0UZ; k < y.size(); ++k) {
        const double dx = static_cast<double>(k) - meanX;
        covariance += dx * (y[k] - meanY);
        variance += dx * dx;
    }
    return covariance / variance;
}

/// @brief The unwrapped phase of @p x against a reference tone at @p f0 cycles per sample, from @p skip on.
[[nodiscard]] std::vector<double> residualPhase(std::span<const C> x, double f0, std::size_t skip) {
    std::vector<double> residual(x.size() - skip);
    double              turns = 0.;
    double              last  = 0.;
    for (std::size_t k = skip; k < x.size(); ++k) {
        const double         phase = kTwoPi * f0 * static_cast<double>(k);
        std::complex<double> reference{std::cos(phase), std::sin(phase)};
        const double         wrapped = std::arg(std::complex<double>(static_cast<double>(x[k].real()), static_cast<double>(x[k].imag())) * std::conj(reference));
        if (k > skip) {
            const double step = wrapped - last;
            turns += (step > kPi) ? -kTwoPi : ((step < -kPi) ? kTwoPi : 0.);
        }
        last               = wrapped;
        residual[k - skip] = wrapped + turns;
    }
    return residual;
}

[[nodiscard]] std::vector<C> tone(double f0, std::size_t n) {
    std::vector<C> out(n);
    for (std::size_t k = 0UZ; k < n; ++k) {
        const double phase = kTwoPi * f0 * static_cast<double>(k);
        out[k]             = C(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    return out;
}

/// A smooth two-tone signal, band-limited far inside the interpolator's design band.
[[nodiscard]] std::vector<C> bandLimited(std::size_t n) {
    std::vector<C> signal(n);
    for (std::size_t k = 0UZ; k < n; ++k) {
        const double x = static_cast<double>(k);
        signal[k]      = C(static_cast<float>(0.6 * std::sin(0.031 * x) + 0.3 * std::cos(0.011 * x)), //
                 static_cast<float>(0.5 * std::cos(0.023 * x) - 0.2 * std::sin(0.007 * x)));
    }
    return signal;
}

/// The id of this process. The CRT names the call with a leading underscore and deprecates the POSIX name.
[[nodiscard]] int processId() {
#ifdef _WIN32
    return ::_getpid();
#else
    return ::getpid();
#endif
}

/// @brief Stages @p change on a running block and applies it. True when the block or the limits refused it.
template<typename TBlock>
[[nodiscard]] bool refusedLive(TBlock& block, gr::property_map change) {
    return !gr::testing::setAndApply(block, std::move(change)).empty();
}

} // namespace

int main() {
    using namespace boost::ut;

    // The interpolation error stays inside the envelope the bank was cut for
    "a swept-frequency probe stays inside the interpolation envelope of both interpolations"_test = [] {
        struct Arm {
            std::size_t bank;
            int         order;
        };
        constexpr Arm         arms[]   = {{8UZ, 1}, {32UZ, 3}};
        constexpr std::size_t kSamples = 2048UZ;

        for (const Arm& arm : arms) {
            const auto designed = gr::filter::designFractionalDelay(arm.bank, kRoll);
            expect(designed.has_value() >> fatal);
            const gr::filter::ResamplerDesign& design = *designed;
            const double                       interp = gr::filter::arbitraryInterpolationError(arm.bank, kRoll, arm.order);
            const double                       bound  = interp + rippleFloor(design.rippleDb) + stopbandFloor(design.stopbandDb);

            double worstAll = 0.;
            for (const double step : {0., 4., 9., 33., 59.}) { // 4 lies midway between two of 8 arms, the odd steps between two of 32
                const double      delay   = 4. + step / 64.;
                auto              block   = configured<RangeDelay<C>>({{"schedule_times_ns", std::vector<std::int64_t>{0LL, 1'000'000'000LL}}, {"schedule_delays_s", std::vector<double>{delay, delay}}, {"sample_rate", 1.f}, {"interpolation", std::string(arm.order == 3 ? "cubic" : "linear")}, {"bank_size", gr::Size_t{static_cast<std::uint32_t>(arm.bank)}}});
                const double      latency = block->latencySamples();
                const std::size_t nSkip   = block->historySamples() + 64UZ;

                for (const double f0 : {0.02, 0.10, 0.20, 0.30, 0.39}) { // across the passband, whose edge is (1 - rolloff)/2
                    block->start();
                    const auto in  = tone(f0, kSamples);
                    const auto out = runWhole<RangeDelay<C>, C>(*block, std::span<const C>(in));
                    for (std::size_t k = nSkip; k < kSamples; ++k) {
                        const double phase = kTwoPi * f0 * (static_cast<double>(k) - latency - delay);
                        const C      ideal{static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase))};
                        worstAll = std::max(worstAll, static_cast<double>(std::abs(out[k] - ideal)));
                    }
                }
            }
            expect(that % (worstAll < bound)) << std::format("L = {}, q = {} misses its own envelope: {:.6e} against {:.6e}", arm.bank, arm.order, worstAll, bound);
        }
    };

    // The consistency identity, on the measured pair
    "range delay and Doppler shift are two factors of one physics"_test = [] {
        constexpr double      fs       = 48'000.;
        constexpr double      fb       = 12'000.;
        constexpr double      fc       = 437e6;
        constexpr double      v        = -7'000.; // closing
        constexpr double      seconds  = 2.;
        constexpr std::size_t n        = static_cast<std::size_t>(fs * seconds);
        constexpr double      d0       = 0.05; // seconds, comfortably inside the reach and non-negative across the pass
        const double          slope    = v / kC;
        const double          expected = -fb * v / kC;                 // +0.2801938 Hz
        const double          carrier  = gr::timing::offsetFor(v, fc); // +10203.7257 Hz
        const double          ratio    = fb / fc;                      // 2.745995e-5

        // The envelope's half. A linear range ramp of rate v is a delay ramp of rate v/c. A tone through it emerges
        // at f_b*(1 - v/c) exactly. The derivation is closed form, not first order.
        auto       delayBlock = configured<RangeDelay<C>>({{"schedule_times_ns", std::vector<std::int64_t>{0LL, static_cast<std::int64_t>(seconds * 1e9)}}, {"schedule_delays_s", std::vector<double>{d0, d0 + slope * seconds}}, {"sample_rate", static_cast<float>(fs)}, {"interpolation", std::string("cubic")}, {"bank_size", gr::Size_t{128U}}});
        const auto delayed    = runWhole<RangeDelay<C>, C>(*delayBlock, std::span<const C>(tone(fb / fs, n)));

        const std::size_t nSkip       = delayBlock->historySamples() + 1024UZ;
        const auto        residual    = residualPhase(std::span<const C>(delayed), fb / fs, nSkip);
        const double      measuredEnv = slopeOf(std::span<const double>(residual)) / kTwoPi * fs;

        // The carrier's half. The same range rate goes through `offsetFor`, and the shift is measured off the block.
        const std::vector<C> unmodulated(n, C(1.f, 0.f));
        auto                 shiftBlock      = configured<DopplerShift<C>>({{"schedule_times_ns", std::vector<std::int64_t>{0LL, static_cast<std::int64_t>(seconds * 1e9)}}, {"schedule_offsets_hz", std::vector<double>{carrier, carrier}}, {"sample_rate", static_cast<float>(fs)}});
        const auto           shifted         = runWhole<DopplerShift<C>, C>(*shiftBlock, std::span<const C>(unmodulated));
        const auto           carrierRes      = residualPhase(std::span<const C>(shifted), 0., 1024UZ);
        const double         measuredCarrier = slopeOf(std::span<const double>(carrierRes)) / kTwoPi * fs;

        const double measuredRatio = measuredEnv / measuredCarrier;

        expect(that % (measuredEnv > 0.)) << "a closing pass shifts the envelope's tone up";
        expect(that % (measuredCarrier > 0.)) << "and reads high on the carrier, which is the same sign convention";
        expect(that % (std::abs(measuredEnv - expected) < 0.01 * expected)) << std::format("the delay's derivative shifts the tone by -f_b v/c: {:.7f} against {:.7f}", measuredEnv, expected);
        expect(that % (std::abs(measuredCarrier - carrier) < 0.01 * carrier)) << std::format("the schedule shifts the carrier by offsetFor(v, f_c): {:.4f} against {:.4f}", measuredCarrier, carrier);
        expect(that % (std::abs(measuredRatio - ratio) < 0.01 * ratio)) << std::format("the two shifts stand in the ratio of the two frequencies: {:.6e} against {:.6e}", measuredRatio, ratio);
    };

    // The check admits a combination the design can still miss. On a running block the miss is refused after the design
    // and the accepted bank stays in force. 32 arms at 60 dB and a rolloff of 0.00352 need 65.9k taps and the estimate
    // reads 65.2k.
    "a design that misses its target on a running block leaves the accepted bank and the samples as they were"_test = [] {
        const gr::property_map settings{{"schedule_times_ns", std::vector<std::int64_t>{0LL, 100'000'000'000LL}}, {"schedule_delays_s", std::vector<double>{0.01, 0.01}}, {"sample_rate", 1'000.f}, {"interpolation", std::string("linear")}, {"bank_size", gr::Size_t{32U}}};
        std::vector<float>     impulses(512UZ, 0.f);
        impulses[100UZ] = 1.f;
        impulses[356UZ] = 1.f;
        expect(that % gr::filter::fractionalDelayReachable(32UZ, 0.00352, 60.0)) << "the check admits the combination, so only the design can refuse it";

        auto                     unchanged = configured<RangeDelay<float>>(settings);
        const std::vector<float> reference = runChunked<RangeDelay<float>, float>(*unchanged, std::span<const float>(impulses), 256UZ);

        auto               block = configured<RangeDelay<float>>(settings);
        std::vector<float> out(impulses.size());
        std::ignore                          = block->processBulk(std::span<const float>(impulses).first(256UZ), std::span<float>(out).first(256UZ));
        const gr::settings::Rejected refused = gr::testing::setAndApply(*block, {{"rolloff", 0.00352}});
        std::ignore                          = block->processBulk(std::span<const float>(impulses).subspan(256UZ), std::span<float>(out).subspan(256UZ));
        expect(eq(refused.size(), 1UZ) >> fatal) << "the one key the call changed fails";
        expect(eq(refused.front().key, std::string("rolloff"))) << "the failure is reported under the key the call changed";
        expect(std::ranges::equal(out, reference)) << "the samples are those of the unchanged block";
        expect(that % (block->nBankRebuilds() == 0ULL && block->currentDelaySamples() == unchanged->currentDelaySamples())) << "no bank was rebuilt and the delay is the accepted one";
    };

    // A range-only file drives the delay. The shift refuses it, as it has no frequency column.
    "a range-only trajectory file feeds RangeDelay and is refused by DopplerShift"_test = [] {
        const std::filesystem::path path = std::filesystem::temp_directory_path() / std::format("qa_RangeDelay_{}.gr4traj", processId());
        {
            std::ofstream file(path);
            file << "#!gr4-trajectory 1\ncolumns time range_m\ntime_scale unix_ns\n";
            file << "0 300000\n1000000000 307000\n2000000000 314000\n";
        }

        auto block = configured<RangeDelay<float>>({{"schedule_file", path.string()}, {"sample_rate", 1.e6f}});
        expect(that % (std::abs(block->currentDelaySeconds() - 300000. / kC) < 1e-15)) << "the range column arrives as range/c, knot for knot";
        expect(block->schedulePosition() == SchedulePosition::Inside);

        expect(eq(refusedKeyOf<DopplerShift<C>>({{"schedule_file", path.string()}, {"sample_rate", 1.e6f}}), std::string("schedule_file"))) << "the shift needs a frequency column";

        std::filesystem::remove(path);
    };

    // A trigger anchor and a hand-set anchor at the same place are the same anchor
    "an armed trigger anchor and the setting that names the same place agree"_test = [] {
        constexpr double        fs  = 1'000.;
        constexpr std::size_t   n   = 6'000UZ;
        constexpr std::size_t   at  = 500UZ;
        constexpr std::uint64_t tNs = 250'000'000ULL;

        const auto             input = bandLimited(n);
        const gr::property_map table{{"schedule_times_ns", std::vector<std::int64_t>{0LL, 1'000'000'000LL, 4'000'000'000LL}}, {"schedule_delays_s", std::vector<double>{0.01, 0.02, 0.005}}, //
            {"sample_rate", static_cast<float>(fs)}, {"interpolation", std::string("cubic")}, {"bank_size", gr::Size_t{32U}}};

        auto fromTrigger = configured<RangeDelay<C>>([&] {
            auto s             = table;
            s["anchor_source"] = std::string("first_trigger");
            return s;
        }());
        auto fromSetting = configured<RangeDelay<C>>([&] {
            auto s            = table;
            s["anchor_index"] = std::uint64_t{at};
            s["anchor_ns"]    = static_cast<std::int64_t>(tNs);
            return s;
        }());

        expect(!fromTrigger->anchorArmed() && fromTrigger->schedulePosition() == SchedulePosition::Unarmed && fromTrigger->currentDelaySeconds() == 0.) << "no time and no delay before the trigger";

        const std::vector<gr::Tag> tags{triggerTag(at, tNs)};
        const auto                 triggered = drive<C>(*fromTrigger, std::span<const C>(input), std::span<const gr::Tag>(tags), 512UZ);
        const auto                 hand      = drive<C>(*fromSetting, std::span<const C>(input), std::span<const gr::Tag>(tags), 512UZ);

        expect(std::ranges::equal(std::span<const C>(triggered).first(at), std::span<const C>(input).first(at))) << "before its trigger the block passes its input through";

        // Before the tag, the trigger-anchored block has no time and passes through. Its line has been fed nothing.
        // The two streams meet only after that line has filled. The transient is the history the line holds.
        const std::size_t settled = at + fromTrigger->historySamples();
        std::size_t       first   = 0UZ;
        for (std::size_t k = settled; k < n; ++k) {
            if (triggered[k] != hand[k]) {
                first = k;
                break;
            }
        }
        expect(that % (first == 0UZ)) << "past the arming transient the two anchors give the same stream, to the bit";
        expect(that % (fromTrigger->anchorIndex() == static_cast<std::uint64_t>(at))) << "the tag's own stream index becomes the anchor index";
        expect(that % (fromTrigger->anchorNs() == static_cast<std::int64_t>(tNs))) << "and the tag's value becomes the anchor time";

        // At 4 kHz the second stretch runs from 1.625 s to 3.125 s, inside the table.
        const gr::property_map next{{"schedule_delays_s", std::vector<double>{0.012, 0.018, 0.006}}, {"sample_rate", 4'000.f}};
        expect(!refusedLive(*fromTrigger, next) && !refusedLive(*fromSetting, next));
        const auto later = drive<C>(*fromTrigger, std::span<const C>(input), std::span<const gr::Tag>(), 512UZ);
        const auto same  = drive<C>(*fromSetting, std::span<const C>(input), std::span<const gr::Tag>(), 512UZ);
        expect(fromTrigger->anchorArmed());
        expect(std::ranges::equal(later, same)) << "a new table and a new rate keep the trigger's anchor";

        // gr:trigger_offset, whose float spacing at 1 ms is 0.116 ns
        auto                       milli = configured<RangeDelay<C>>([&] {
            auto s             = table;
            s["anchor_source"] = std::string("first_trigger");
            return s;
        }());
        const std::vector<gr::Tag> milliTags{triggerTag(at, tNs, 1e-3f)};
        std::ignore = drive<C>(*milli, std::span<const C>(input).first(2048UZ), std::span<const gr::Tag>(milliTags), 512UZ);
        expect(that % (milli->anchorNs() == static_cast<std::int64_t>(tNs) + 1'000'000LL)) << "a millisecond of trigger_offset is exactly a million nanoseconds";

        auto ignoring = configured<RangeDelay<C>>([&] {
            auto s                    = table;
            s["anchor_source"]        = std::string("first_trigger");
            s["honor_trigger_offset"] = false;
            return s;
        }());
        std::ignore   = drive<C>(*ignoring, std::span<const C>(input).first(2048UZ), std::span<const gr::Tag>(milliTags), 512UZ);
        expect(that % (ignoring->anchorNs() == static_cast<std::int64_t>(tNs))) << "and it is not read at all where honor_trigger_offset is off";
    };

    // A second tag moves no anchor, and the counters record it
    "a second trigger is ignored under first_trigger and re-anchors under every_trigger"_test = [] {
        constexpr double        fs   = 1'000.;
        constexpr std::size_t   n    = 4'000UZ;
        constexpr std::size_t   at   = 500UZ;
        constexpr std::size_t   at2  = 2'000UZ;
        constexpr std::uint64_t tNs  = 250'000'000ULL;
        constexpr std::uint64_t tNs2 = 900'000'000ULL;

        const std::vector<C> input(n, C(1.f, 0.f));
        // 1.5 Hz over the 1500 samples between the two tags is 2.25 turns. The continuous run's phase at the second
        // tag is a quarter turn from zero. A restart at that sample therefore shows in the output.
        const gr::property_map table{{"schedule_times_ns", std::vector<std::int64_t>{0LL, 1'000'000'000LL, 4'000'000'000LL}}, {"schedule_offsets_hz", std::vector<double>{1.5, 1.5, 1.5}}, {"sample_rate", static_cast<float>(fs)}};

        const std::vector<gr::Tag> one{triggerTag(at, tNs)};
        const std::vector<gr::Tag> two{triggerTag(at, tNs), triggerTag(at2, tNs2)};

        auto       once   = configured<DopplerShift<C>>([&] {
            auto s             = table;
            s["anchor_source"] = std::string("first_trigger");
            return s;
        }());
        auto       twice  = configured<DopplerShift<C>>([&] {
            auto s             = table;
            s["anchor_source"] = std::string("first_trigger");
            return s;
        }());
        const auto single = drive<C>(*once, std::span<const C>(input), std::span<const gr::Tag>(one), 512UZ);
        const auto second = drive<C>(*twice, std::span<const C>(input), std::span<const gr::Tag>(two), 512UZ);
        expect(std::ranges::equal(single, second)) << "a second trigger under first_trigger leaves the stream where it was";
        expect(that % (twice->nIgnoredAnchors() == 1ULL)) << "and is counted rather than silently dropped";
        expect(that % (twice->anchorNs() == static_cast<std::int64_t>(tNs))) << "the anchor stays on the first tag";

        // every_trigger takes the second one, and says so by restarting the phase at that sample
        auto       every = configured<DopplerShift<C>>([&] {
            auto s             = table;
            s["anchor_source"] = std::string("every_trigger");
            return s;
        }());
        const auto burst = drive<C>(*every, std::span<const C>(input), std::span<const gr::Tag>(two), 512UZ);
        expect(that % (every->nReanchors() == 1ULL)) << "the second tag is a re-anchoring, counted";
        expect(that % (every->anchorNs() == static_cast<std::int64_t>(tNs2))) << "and the anchor moved to it";
        expect(!std::ranges::equal(burst, single)) << "the two modes must actually differ for the comparison to mean anything";
        expect(that % (std::abs(std::arg(std::complex<double>(static_cast<double>(burst[at2].real()), static_cast<double>(burst[at2].imag())))) < 0.02)) << "the phasor restarts at zero phase on the tag";
        expect(that % (std::abs(std::arg(std::complex<double>(static_cast<double>(single[at2].real()), static_cast<double>(single[at2].imag())))) > 0.5)) << "where the continuous run has accumulated a phase by then";

        // The tag and the settings name one place. The two streams differ by one constant rotation from the tag on.
        gr::property_map ramp       = table;
        ramp["schedule_offsets_hz"] = std::vector<double>{20., 40., -10.};
        gr::property_map byTag      = ramp;
        byTag["anchor_source"]      = std::string("first_trigger");
        gr::property_map bySetting  = ramp;
        bySetting["anchor_index"]   = std::uint64_t{at};
        bySetting["anchor_ns"]      = static_cast<std::int64_t>(tNs);
        auto       tagged           = configured<DopplerShift<C>>(byTag);
        auto       placed           = configured<DopplerShift<C>>(bySetting);
        const auto a                = drive<C>(*tagged, std::span<const C>(input), std::span<const gr::Tag>(one), 512UZ);
        const auto b                = drive<C>(*placed, std::span<const C>(input), std::span<const gr::Tag>(one), 512UZ);
        const auto turn             = [&a, &b](std::size_t k) { return std::complex<double>(a[k]) * std::conj(std::complex<double>(b[k])); };
        double     drift            = 0.;
        for (std::size_t k = at; k < n; ++k) {
            drift = std::max(drift, std::abs(turn(k) - turn(at)));
        }
        expect(that % (drift < 1e-5)) << std::format("the rotation is constant: {:.3e}", drift);
        expect(that % (tagged->anchorNs() == placed->anchorNs()));
        expect(that % (tagged->currentOffsetHz() == placed->currentOffsetHz())) << "the tag and the setting read the schedule at one place";

        const gr::property_map next{{"schedule_offsets_hz", std::vector<double>{30., 10., 25.}}, {"sample_rate", 4'000.f}};
        expect(!refusedLive(*tagged, next) && !refusedLive(*placed, next));
        expect(tagged->anchorArmed());
        expect(that % (tagged->currentOffsetHz() == placed->currentOffsetHz())) << "a new table and a new rate keep the trigger's anchor";
        // sample 4000 is at 0.25 s + 3500 / 4 kHz = 1.125 s, where the new table reads 10.625 Hz
        const auto later = drive<C>(*tagged, std::span<const C>(input).first(2UZ), std::span<const gr::Tag>(), 512UZ);
        expect(that % (std::abs(std::arg(std::complex<double>(later[1UZ]) * std::conj(std::complex<double>(later[0UZ]))) - kTwoPi * 10.625 / 4'000.) < 1e-5)) << "the new table and rate reach the samples";
    };

    // In a graph the framework reads the tags too, and the end of the stream releases the tags still waiting.
    "a tag leaves with its sample, a reserved key in place, and a tag still waiting at the end-of-stream index"_test = [] {
        using gr::blocks::testing::ExpectSink;
        using gr::blocks::testing::ProcessFunction;
        using gr::blocks::testing::TagSource;

        constexpr gr::Size_t   kSamples = 256U;
        constexpr float        kRate    = 1'000.f;
        constexpr double       kDelay   = 0.01; // ten samples, so a tag on input 250 has no output sample in the stream
        const gr::property_map delay{{"schedule_times_ns", std::vector<std::int64_t>{0LL, 1'000'000'000LL}}, {"schedule_delays_s", std::vector<double>{kDelay, kDelay}}, {"sample_rate", kRate}, {"interpolation", std::string("linear")}, {"bank_size", gr::Size_t{32U}}};
        const double           latency = configured<RangeDelay<float>>(delay)->latencySamples();
        const std::size_t      moved   = 120UZ + static_cast<std::size_t>(std::ceil(kDelay * static_cast<double>(kRate) + latency)); // the first output that carries input 120

        gr::Graph graph;
        auto&     source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", kSamples}, {"values", std::vector<float>{0.f}}, {"sample_rate", kRate}});
        source._tags     = {gr::Tag{50UZ, {{gr::property_map::key_type(gr::tag::N_DROPPED_SAMPLES.key()), gr::Size_t{17U}}}}, //
                gr::Tag{100UZ, {{gr::property_map::key_type(gr::tag::SAMPLE_RATE.key()), 2.f * kRate}}},                      //
                gr::Tag{120UZ, {{"early", std::int64_t{1}}}},                                                                 //
                gr::Tag{150UZ, {{gr::property_map::key_type(gr::tag::SAMPLE_RATE.key()), kRate}}},                            //
                gr::Tag{250UZ, {{"marker", std::int64_t{7}}}}};
        const gr::property_map expectedTags{{"50", gr::property_map{{gr::property_map::key_type(gr::tag::N_DROPPED_SAMPLES.key()), gr::Size_t{17U}}}}, // a reserved key stays on its sample
            {gr::property_map::key_type(std::to_string(moved)), gr::property_map{{"early", std::int64_t{1}}}}};
        auto&                  block = graph.emplaceBlock<RangeDelay<float>>(delay);
        auto&                  sink  = graph.emplaceBlock<ExpectSink<float>>({{"expected", std::vector<float>(kSamples, 0.f)}, {"tag_key", std::string("marker")}, {"tag_indices", std::vector<gr::Size_t>{kSamples}}, {"expected_tags", expectedTags}});
        expect(graph.connect<"out", "in">(source, block).has_value());
        expect(graph.connect<"out", "in">(block, sink).has_value());

        gr::scheduler::Simple<> scheduler;
        expect(scheduler.exchange(std::move(graph)).has_value());
        const auto result = scheduler.runAndWait();
        expect(result.has_value()) << (result.has_value() ? std::string() : std::string(result.error().message));

        expect(that % (block.nDiscontinuities() == 1ULL)) << "the dropped-samples tag is counted";
        expect(that % (block.nRateDisagreements() == 1ULL)) << "the tagged rate that differs from the setting is counted";
        expect(that % (std::abs(block.currentDelaySamples() - kDelay * static_cast<double>(kRate)) < 1e-9)) << std::format("and the configured rate converts the delay: {} samples", block.currentDelaySamples());
    };

    // A new table keeps the history
    "restaging a table keeps the line's history, and a deeper one lengthens it"_test = [] {
        constexpr std::size_t  n = 4'000UZ;
        const gr::property_map settings{{"schedule_times_ns", std::vector<std::int64_t>{0LL, 1'000'000'000LL}}, {"schedule_delays_s", std::vector<double>{0.01, 0.02}}, //
            {"sample_rate", 1.e3f}, {"interpolation", std::string("cubic")}, {"bank_size", gr::Size_t{32U}}};

        const auto           input     = bandLimited(n);
        auto                 straight  = configured<RangeDelay<C>>(settings);
        const std::vector<C> reference = runChunked<RangeDelay<C>, C>(*straight, std::span<const C>(input), n);

        auto           reset = configured<RangeDelay<C>>(settings);
        std::vector<C> out(n);
        std::ignore = reset->processBulk(std::span<const C>(input).first(2000UZ), std::span<C>(out.data(), 2000UZ));
        expect(reset->schedulePosition() == SchedulePosition::After) << "two seconds in, the first table holds its last value";
        // A third knot at ten seconds holds the last value. The new table commands the same delay at every sample of
        // the run. It differs from the held table, and core passes it to applySettings().
        expect(!refusedLive(*reset, {{"schedule_times_ns", std::vector<std::int64_t>{0LL, 1'000'000'000LL, 10'000'000'000LL}}, {"schedule_delays_s", std::vector<double>{0.01, 0.02, 0.02}}}));
        expect(reset->schedulePosition() == SchedulePosition::Inside) << "the new table is in force";
        std::ignore = reset->processBulk(std::span<const C>(input).subspan(2000UZ), std::span<C>(out.data() + 2000UZ, n - 2000UZ));

        expect(std::ranges::equal(out, reference)) << "a table that commands the same delays is the same stream: the history and the read cursor are kept";

        // a deeper table grows the history
        auto              deeper = configured<RangeDelay<C>>(settings);
        const std::size_t held   = deeper->historySamples();
        expect(gr::testing::setAndApply(*deeper, {{"schedule_delays_s", std::vector<double>{0.01, 0.5}}}).empty());
        expect(that % (deeper->historySamples() > held)) << "the line reaches as far back as the new table asks";
    };

    "a value the block cannot work on is refused, naming the setting"_test = [] {
        const auto delay = [](gr::property_map extra) {
            gr::property_map settings{{"sample_rate", 1.e6f}, {"schedule_times_ns", std::vector<std::int64_t>{0LL, 1'000'000'000LL}}, {"schedule_delays_s", std::vector<double>{1e-3, 1e-3}}};
            for (auto& [key, value] : extra) {
                settings.insert_or_assign(key, value);
            }
            return settings;
        };
        expect(eq(refusedKeyOf<RangeDelay<C>>({{"sample_rate", 1.e30f}}), std::string("sample_rate")));
        expect(eq(refusedKeyOf<RangeDelay<C>>({{"schedule_file", std::string("/nonexistent.gr4traj")}}), std::string("schedule_file")));
        expect(eq(refusedKeyOf<RangeDelay<C>>(delay({{"bias_s", std::numeric_limits<double>::quiet_NaN()}})), std::string("bias_s")));
        expect(eq(refusedKeyOf<RangeDelay<C>>(delay({{"bank_size", gr::Size_t{48U}}})), std::string("bank_size")));

        // these refusals name no setting, so each call is refused under its one key, before anything is applied
        auto       block        = configured<RangeDelay<C>>(delay({}));
        const auto refusedAlone = [&block](const char* key, gr::pmt::Value value) {
            const auto refused = block->set({{key, std::move(value)}});
            expect(!refused.has_value() >> fatal) << key;
            expect(eq(refused.error().size(), 1UZ) >> fatal) << key;
            expect(eq(refused.error().front().key, std::string(key)));
        };
        refusedAlone("schedule_delays_s", gr::pmt::Value(std::vector<double>{-1e-6, -1e-6})); // a negative delay
        refusedAlone("schedule_delays_s", gr::pmt::Value(std::vector<double>{0.001, 2.001})); // a slope above one
        refusedAlone("schedule_delays_s", gr::pmt::Value(std::vector<double>{2200., 2200.})); // past the line's reach
        refusedAlone("schedule_file", gr::pmt::Value(std::string("/nonexistent.gr4traj")));   // beside the lists
        refusedAlone("bank_size", gr::pmt::Value(gr::Size_t{2048U}));                         // a filter above the tap limit

        auto bare = configured<RangeDelay<C>>({{"sample_rate", 1.e6f}});
        expect(!bare->set({{"bias_s", -1e-6}}).has_value() && !bare->set({{"bias_s", 2200.}}).has_value()) << "without a table, a bias below zero or past the line's reach";
    };

    return 0;
}
