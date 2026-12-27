#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <limits>
#include <map>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <boost/ut.hpp>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/Tag.hpp>
#include <gnuradio-4.0/measurement/PhaseUnwrap.hpp>

namespace qa_unwrap {

using gr::blocks::measurement::PhaseUnwrap;
using CF = std::complex<float>;

/// @brief A unit tone at a stated rate in cycles per sample and a stated starting phase, in bursts of a stated size.
/// It can publish one `gr:n_dropped_samples` tag and one tag of settings at stated stream indices.
struct ToneSource : gr::Block<ToneSource> {
    gr::PortOut<CF> out;

    double           cyclesPerSample = 0.1;
    double           phaseOffset     = 0.;
    std::size_t      total           = 10000UZ;
    std::size_t      burst           = 4096UZ;
    bool             tagDrop         = false;
    std::size_t      dropAt          = 0UZ;
    gr::property_map settingsTag{}; ///< published at settingsAt when not empty
    std::size_t      settingsAt = 0UZ;
    std::size_t      at         = 0UZ;
    std::size_t      nanAt      = std::numeric_limits<std::size_t>::max(); ///< the sample that is a NaN

    GR_MAKE_REFLECTABLE(ToneSource, out);

    [[nodiscard]] gr::work::Status processBulk(gr::OutputSpanLike auto& outSpan) {
        if (at >= total) {
            outSpan.publish(0UZ);
            this->requestStop();
            return gr::work::Status::DONE;
        }
        const std::size_t take = std::min({burst, total - at, outSpan.size()});
        for (std::size_t k = 0UZ; k < take; ++k) {
            const double phase = phaseOffset + 2. * std::numbers::pi * cyclesPerSample * static_cast<double>(at + k);
            outSpan[k]         = at + k == nanAt ? CF(std::numeric_limits<float>::quiet_NaN(), 0.f) : CF(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
        }
        if (tagDrop && dropAt >= at && dropAt < at + take) {
            outSpan.publishTag(gr::property_map{{std::pmr::string(gr::tag::N_DROPPED_SAMPLES.key()), gr::pmt::Value(gr::Size_t{100U})}}, dropAt - at);
        }
        if (!settingsTag.empty() && settingsAt >= at && settingsAt < at + take) {
            outSpan.publishTag(settingsTag, settingsAt - at);
        }
        at += take;
        outSpan.publish(take);
        return gr::work::Status::OK;
    }
};

template<typename T>
struct Collector : gr::Block<Collector<T>> {
    gr::PortIn<T> in;

    std::vector<T>                            items{};
    std::map<std::uint64_t, gr::property_map> tags{};

    GR_MAKE_REFLECTABLE(Collector, in);

    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& inSpan) {
        for (const gr::Tag& tag : inSpan.rawTags) {
            tags.insert({static_cast<std::uint64_t>(tag.index), tag.map});
        }
        items.insert(items.end(), inSpan.begin(), inSpan.end());
        std::ignore = inSpan.consume(inSpan.size());
        return gr::work::Status::OK;
    }
};

/// @brief The two output streams, their tags and the block's counters after one run.
struct Run {
    std::vector<std::int64_t> cycles;
    std::vector<float>        phase;

    std::map<std::uint64_t, gr::property_map> cycleTags;
    std::map<std::uint64_t, gr::property_map> phaseTags;

    std::uint64_t nSuspectSteps{};
    std::uint64_t nResets{};
    std::int64_t  lastSuspectIndex{-1};
    std::uint64_t nNonFiniteSamples{};
    bool          completed{}; ///< `runAndWait()` returned no error
};

struct Scene {
    double           cyclesPerSample = 0.1;
    double           phaseOffset     = 0.;
    std::size_t      total           = 10000UZ;
    std::size_t      burst           = 4096UZ;
    bool             tagDrop         = false;
    std::size_t      dropAt          = 0UZ;
    gr::property_map settingsTag{};
    std::size_t      settingsAt = 0UZ;
    std::size_t      nanAt      = std::numeric_limits<std::size_t>::max(); ///< the sample that is a NaN
};

/// @brief Runs a tone through `PhaseUnwrap` into two collectors. Each setting the scene's tag names follows the tag key
/// of that name. The counters are read while the scheduler holds the graph.
[[nodiscard]] Run runScene(gr::property_map settings, const Scene& scene) {
    gr::Graph        graph;
    auto&            source = graph.emplaceBlock<ToneSource>();
    auto&            block  = graph.emplaceBlock<PhaseUnwrap>(std::move(settings));
    gr::property_map couplings;
    for (const auto& entry : scene.settingsTag) {
        couplings.insert_or_assign(entry.first, gr::pmt::Value(std::string(entry.first)));
    }
    boost::ut::expect(block.setTagCouplings(couplings).has_value());
    auto& cyclesSink = graph.emplaceBlock<Collector<std::int64_t>>();
    auto& phaseSink  = graph.emplaceBlock<Collector<float>>();

    source.cyclesPerSample = scene.cyclesPerSample;
    source.phaseOffset     = scene.phaseOffset;
    source.total           = scene.total;
    source.burst           = scene.burst;
    source.tagDrop         = scene.tagDrop;
    source.dropAt          = scene.dropAt;
    source.settingsTag     = scene.settingsTag;
    source.settingsAt      = scene.settingsAt;
    source.nanAt           = scene.nanAt;

    if (!graph.connect<"out", "in">(source, block).has_value() || !graph.connect<"cycles", "in">(block, cyclesSink).has_value() || !graph.connect<"phase", "in">(block, phaseSink).has_value()) {
        return {};
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value()) {
        return {};
    }
    const bool completed = scheduler.runAndWait().has_value(); // the source ends the stream

    Run result;
    result.completed         = completed;
    result.cycles            = std::move(cyclesSink.items);
    result.phase             = std::move(phaseSink.items);
    result.cycleTags         = std::move(cyclesSink.tags);
    result.phaseTags         = std::move(phaseSink.tags);
    result.nSuspectSteps     = block.nSuspectSteps();
    result.nResets           = block.nResets();
    result.lastSuspectIndex  = block.lastSuspectIndex().has_value() ? static_cast<std::int64_t>(*block.lastSuspectIndex()) : -1LL;
    result.nNonFiniteSamples = block.nNonFiniteSamples();
    return result;
}

[[nodiscard]] std::string tagString(const std::map<std::uint64_t, gr::property_map>& tags, std::uint64_t index, std::string_view key) {
    const auto at = tags.find(index);
    if (at == tags.end()) {
        return "<no tag>";
    }
    const auto it = at->second.find(std::pmr::string(key));
    if (it == at->second.end()) {
        return "<no key>";
    }
    if (const auto* asString = it->second.get_if<std::pmr::string>()) {
        return std::string(std::string_view(*asString));
    }
    return "<not a string>";
}

} // namespace qa_unwrap

const boost::ut::suite<"PhaseUnwrap"> phaseUnwrapTests = [] {
    using namespace boost::ut;
    using namespace qa_unwrap;

    // 0.1 turns a sample from a phase of 0.9 rad. With origin 'zero' the count and the residual add up to 0.1 turns
    // for each sample since the origin, and the dropped-sample tag moves the origin to sample 4000.
    "the count and the residual follow the phase from the last origin, across a NaN and a reported gap"_test = [] {
        const Run result = runScene({{"origin", std::string("zero")}}, Scene{.cyclesPerSample = 0.1, .phaseOffset = 0.9, .total = 10000UZ, .burst = 1000UZ, .tagDrop = true, .dropAt = 4000UZ, .nanAt = 2002UZ});
        expect(fatal(result.completed && eq(result.cycles.size(), 10000UZ) && eq(result.phase.size(), 10000UZ)));
        double worst = 0.;
        for (std::size_t k = 0UZ; k < 10000UZ; ++k) {
            const std::size_t finite   = k == 2002UZ ? 2001UZ : k; // a NaN sample repeats the values before it
            const double      expected = 0.1 * static_cast<double>(finite - (finite >= 4000UZ ? 4000UZ : 0UZ));
            worst                      = std::max(worst, std::abs(static_cast<double>(result.cycles[k]) + static_cast<double>(result.phase[k]) / (2. * std::numbers::pi) - expected));
        }
        expect(worst < 1e-5) << std::format("the largest error is {:.2e} turns", worst);
        expect(eq(result.cycles[3999UZ], std::int64_t{400}) && eq(result.cycles[4000UZ], std::int64_t{0})) << "the gap starts the count again";
        expect(eq(result.nResets, std::uint64_t{1ULL}));
        expect(eq(result.nSuspectSteps, std::uint64_t{1ULL}) && eq(result.lastSuspectIndex, std::int64_t{2003})) << "the step across the NaN is suspect";
        expect(eq(result.nNonFiniteSamples, std::uint64_t{1ULL}));
        expect(tagString(result.cycleTags, 0ULL, gr::tag::SIGNAL_UNIT.key()).empty());
        expect(tagString(result.phaseTags, 0ULL, gr::tag::SIGNAL_UNIT.key()) == "rad");
    };

    // 0.42 turns a sample is a step of 0.84 pi, above the stated threshold of 0.8 pi and below the default of 0.9 pi. The
    // gap is not followed, and the tag at 1000 changes the origin, after which the first sample has no step.
    "large steps are counted, a gap is ignored on request, and a new origin starts the count again"_test = [] {
        const Run result = runScene({{"origin", std::string("first_sample")}, {"reset_on_discontinuity", false}, {"max_step_fraction", 0.8}}, Scene{.cyclesPerSample = 0.42, .phaseOffset = 0.9, .total = 2000UZ, .tagDrop = true, .dropAt = 500UZ, .settingsTag = {{"origin", std::string("zero")}}, .settingsAt = 1000UZ});
        expect(fatal(result.completed && eq(result.cycles.size(), 2000UZ)));
        expect(approx(result.phase[0UZ], 0.9f, 1e-5f)) << "'first_sample' keeps the first phase";
        expect(eq(result.cycles[999UZ], std::int64_t{420})) << "the count runs on through the gap";
        expect(eq(result.cycles[1000UZ], std::int64_t{0}) && approx(result.phase[1000UZ], 0.f, 1e-5f)) << "'zero' starts from the tagged sample";
        expect(eq(result.nResets, std::uint64_t{1ULL}));
        expect(eq(result.nSuspectSteps, std::uint64_t{1998ULL}));
    };
};

int main() { return boost::ut::cfg<boost::ut::override>.run(); }
