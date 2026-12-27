#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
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
#include <gnuradio-4.0/measurement/PolarizationCombiner.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

namespace qa_polcomb {

using gr::blocks::measurement::PolarizationCombiner;
using CF = std::complex<float>;

/// @brief Emits a fixed sample sequence in bursts, then ends the stream.
template<typename T>
struct SampleSource : gr::Block<SampleSource<T>> {
    gr::PortOut<T> out;

    std::vector<T> samples{};
    std::size_t    burst = 4096UZ;
    std::size_t    at    = 0UZ;

    GR_MAKE_REFLECTABLE(SampleSource, out);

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

template<typename T>
struct Collector : gr::Block<Collector<T>> {
    gr::PortIn<T> in;

    std::vector<T> items{};

    GR_MAKE_REFLECTABLE(Collector, in);

    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& inSpan) {
        items.insert(items.end(), inSpan.begin(), inSpan.end());
        std::ignore = inSpan.consume(inSpan.size());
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

/// @brief Seeded circular complex Gaussian samples from xorshift and Box-Muller, `E|z|^2 = 1`.
struct Rng {
    std::uint64_t state;
    explicit Rng(std::uint64_t seed = 0xbf58476d1ce4e5b9ULL) : state(seed) {}
    [[nodiscard]] double uniform() {
        state ^= state << 13U;
        state ^= state >> 7U;
        state ^= state << 17U;
        return (static_cast<double>(state >> 11U) + 0.5) / static_cast<double>(1ULL << 53U);
    }
    [[nodiscard]] CF complexSample() {
        const double radius = std::sqrt(-std::log(uniform()));
        const double angle  = 2. * std::numbers::pi * uniform();
        return CF(static_cast<float>(radius * std::cos(angle)), static_cast<float>(radius * std::sin(angle)));
    }
};

struct Branches {
    std::vector<CF> r0;
    std::vector<CF> r1;
    std::vector<CF> s; ///< the transmitted signal
};

/// @brief `r_i = h_i * s + n_i`, with `s` and both noises independent circular complex Gaussian. `noisePower` is the
/// equal noise power per branch. `signalPower` scales `s` before the channel.
[[nodiscard]] Branches twoBranch(Rng& rng, std::size_t n, CF h0, CF h1, double signalPower, double noisePower) {
    Branches b;
    b.r0.resize(n);
    b.r1.resize(n);
    b.s.resize(n);
    const float sigS = static_cast<float>(std::sqrt(signalPower));
    const float sigN = static_cast<float>(std::sqrt(noisePower));
    for (std::size_t k = 0UZ; k < n; ++k) {
        const CF s  = sigS * rng.complexSample();
        const CF n0 = sigN * rng.complexSample();
        const CF n1 = sigN * rng.complexSample();
        b.s[k]      = s;
        b.r0[k]     = h0 * s + n0;
        b.r1[k]     = h1 * s + n1;
    }
    return b;
}

/// @brief The outputs, the readers and the counters after one run, read while the scheduler holds the graph.
struct Run {
    std::vector<CF> out;
    std::vector<CF> ortho;

    double combiningGainDb{};
    int    selectedBranch{};

    std::uint64_t nBranchSwitches{};
};

/// @brief Runs two branches through `PolarizationCombiner` into collectors and a record sink. Without
/// @p connectOrtho, the graph holds no `ortho` collector.
[[nodiscard]] Run run(gr::property_map settings, const std::vector<CF>& r0, const std::vector<CF>& r1, std::size_t burst, bool connectOrtho = true) {
    gr::Graph      graph;
    auto&          src0   = graph.emplaceBlock<SampleSource<CF>>();
    auto&          src1   = graph.emplaceBlock<SampleSource<CF>>();
    auto&          block  = graph.emplaceBlock<PolarizationCombiner>(std::move(settings));
    auto&          outS   = graph.emplaceBlock<Collector<CF>>();
    auto&          recS   = graph.emplaceBlock<RecordSink>();
    Collector<CF>* orthoS = connectOrtho ? &graph.emplaceBlock<Collector<CF>>() : nullptr;

    src0.samples = r0;
    src0.burst   = burst;
    src1.samples = r1;
    src1.burst   = burst;

    bool connected = graph.connect<"out", "in0">(src0, block).has_value() && graph.connect<"out", "in1">(src1, block).has_value() && graph.connect<"out", "in">(block, outS).has_value() && graph.connect<"measurements", "in">(block, recS).has_value();
    if (orthoS != nullptr) {
        connected = connected && graph.connect<"ortho", "in">(block, *orthoS).has_value();
    }
    if (!connected) {
        return {};
    }
    gr::scheduler::Simple<> scheduler;
    if (!scheduler.exchange(std::move(graph)).has_value()) {
        return {};
    }
    std::ignore = scheduler.runAndWait(); // the sources end the stream

    Run result;
    result.out             = std::move(outS.items);
    result.ortho           = orthoS != nullptr ? std::move(orthoS->items) : std::vector<CF>{};
    result.combiningGainDb = block.combiningGainDb();
    result.selectedBranch  = block.selectedBranch();
    result.nBranchSwitches = block.nBranchSwitches();
    return result;
}

[[nodiscard]] double metaNumber(const gr::DataSet<float>& record, std::string_view key, double fallback = -1.) {
    if (record.meta_information.empty()) {
        return fallback;
    }
    const auto it = record.meta_information[0UZ].find(std::pmr::string(key));
    if (it == record.meta_information[0UZ].end()) {
        return fallback;
    }
    if (const auto* asI32 = it->second.template get_if<std::int32_t>()) {
        return static_cast<double>(*asI32);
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
    return fallback;
}

/// @brief Starts @p block on the settings it was built with.
void startBlock(PolarizationCombiner& block) {
    if (const auto first = block.check({}); !first.has_value()) {
        throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
    }
    block.start();
}

/// @brief Returns whether the block or its limits refuse @p settings, staged on a running block.
[[nodiscard]] bool refuses(PolarizationCombiner& block, gr::property_map settings) { return !gr::testing::setAndApply(block, std::move(settings)).empty(); }

/// @brief Stages @p settings on the running block and returns the settings the limits refused.
[[nodiscard]] gr::property_map refusedByLimits(PolarizationCombiner& block, gr::property_map settings) {
    gr::property_map refused;
    for (const gr::settings::Rejection& entry : gr::testing::setAndApply(block, std::move(settings))) {
        refused.insert_or_assign(gr::property_map::key_type{entry.key}, entry.reason);
    }
    return refused;
}

/// @brief The outputs and records of a block driven on test spans, and the next stream index to offer.
struct Driven {
    std::vector<CF>                 out;
    std::vector<CF>                 ortho;
    std::vector<gr::DataSet<float>> records;
    std::size_t                     at{0UZ};
};

/// @brief Calls processBulk on test spans over `[driven.at, to)`, @p chunk samples per call. Stops at a call that takes
/// nothing.
void drive(PolarizationCombiner& block, const std::vector<CF>& r0, const std::vector<CF>& r1, std::size_t to, std::size_t chunk, Driven& driven) {
    namespace shim = gr::blocks::testing::span;
    driven.out.resize(r0.size());
    driven.ortho.resize(r0.size());
    std::vector<gr::DataSet<float>> slots(64UZ);
    while (driven.at < to) {
        const std::size_t                    n = std::min(chunk, to - driven.at);
        shim::InputSpan<CF>                  in0(std::span<const CF>(r0).subspan(driven.at, n), driven.at);
        shim::InputSpan<CF>                  in1(std::span<const CF>(r1).subspan(driven.at, n), driven.at);
        shim::OutputSpan<CF>                 outSpan(std::span<CF>(driven.out).subspan(driven.at, n), driven.at);
        shim::OutputSpan<CF>                 orthoSpan(std::span<CF>(driven.ortho).subspan(driven.at, n), driven.at);
        shim::OutputSpan<gr::DataSet<float>> recordSpan{std::span<gr::DataSet<float>>(slots)};
        std::ignore = block.processBulk(in0, in1, outSpan, orthoSpan, recordSpan);
        driven.records.insert(driven.records.end(), slots.begin(), slots.begin() + static_cast<std::ptrdiff_t>(recordSpan.count));
        if (in0.consumed == 0UZ) {
            return;
        }
        driven.at += in0.consumed;
    }
}

/// @brief Calls processEpilogue with no trailing sample, the end of the stream.
void finish(PolarizationCombiner& block, Driven& driven) {
    namespace shim = gr::blocks::testing::span;
    std::vector<gr::DataSet<float>>      slots(64UZ);
    shim::InputSpan<CF>                  in0(std::span<const CF>{}, driven.at);
    shim::InputSpan<CF>                  in1(std::span<const CF>{}, driven.at);
    shim::OutputSpan<CF>                 outSpan(std::span<CF>{}, driven.at);
    shim::OutputSpan<CF>                 orthoSpan(std::span<CF>{}, driven.at);
    shim::OutputSpan<gr::DataSet<float>> recordSpan{std::span<gr::DataSet<float>>(slots)};
    std::ignore = block.processEpilogue(in0, in1, outSpan, orthoSpan, recordSpan);
    driven.records.insert(driven.records.end(), slots.begin(), slots.begin() + static_cast<std::ptrdiff_t>(recordSpan.count));
}

/// @brief The least-squares gain of a known reference in a measured stream and the residual power, over one range.
struct Projection {
    std::complex<double> gain{};          ///< the least-squares complex gain of @p reference in @p measured
    double               signalPower{};   ///< the power of the reference times the gain
    double               residualPower{}; ///< the power of the remainder
};

[[nodiscard]] Projection project(std::span<const CF> measured, std::span<const CF> reference, std::size_t from, std::size_t to) {
    std::complex<double> cross{};
    double               referencePower = 0.;
    for (std::size_t k = from; k < to; ++k) {
        const std::complex<double> r = static_cast<std::complex<double>>(reference[k]);
        cross += std::conj(r) * static_cast<std::complex<double>>(measured[k]);
        referencePower += std::norm(r);
    }
    Projection out;
    out.gain = referencePower > 0. ? cross / referencePower : std::complex<double>{};

    double residual = 0.;
    for (std::size_t k = from; k < to; ++k) {
        residual += std::norm(static_cast<std::complex<double>>(measured[k]) - out.gain * static_cast<std::complex<double>>(reference[k]));
    }
    const double n    = static_cast<double>(to - from);
    out.signalPower   = n > 0. ? std::norm(out.gain) * referencePower / n : 0.;
    out.residualPower = n > 0. ? residual / n : 0.;
    return out;
}

/// @brief The signal-to-noise ratio of @p measured against the known transmitted @p reference, in dB.
[[nodiscard]] double measuredSnrDb(std::span<const CF> measured, std::span<const CF> reference, std::size_t from, std::size_t to) {
    const Projection p = project(measured, reference, from, to);
    return (p.residualPower > 0.) ? 10. * std::log10(p.signalPower / p.residualPower) : std::numeric_limits<double>::infinity();
}

} // namespace qa_polcomb

const boost::ut::suite<"PolarizationCombiner"> polarizationCombinerTests = [] {
    using namespace boost::ut;
    using namespace qa_polcomb;

    // The gain over the better branch is 3.0103 dB at equal branches and 0.9691 dB with branch 1 at -6 dB. The
    // envelope is 0.05 dB. It covers the loss from estimating the weights, under 0.011 dB at M >= 512, and the spread
    // of the ratio measurement, 4.343/sqrt(N) dB, 0.018 dB over the 57 344 samples after the first window.
    "maximal-ratio gain over the better branch within 0.05 dB"_test = [] {
        constexpr std::size_t kN      = 65536UZ;
        constexpr gr::Size_t  kWindow = 8192U; // shorter than the stream, and the windows after the first are combined
        constexpr std::size_t kFrom   = static_cast<std::size_t>(kWindow);
        Rng                   rng(0x243f6a8885a308d3ULL);

        // The ratios are measured on the streams against the transmitted signal, over the windows after the first.
        // Window 0 passes branch 0 through.
        const auto arm = [kWindow](const Branches& b, double nominalGainDb, std::string_view what) {
            const Run r = run({{"window", kWindow}}, b.r0, b.r1, 8192UZ);
            expect(eq(r.out.size(), b.s.size())) << what;
            if (r.out.size() != b.s.size()) {
                return;
            }
            expect(fatal(eq(r.ortho.size(), b.r1.size()))) << what;
            expect(std::equal(r.out.begin(), r.out.begin() + static_cast<std::ptrdiff_t>(kFrom), b.r0.begin())) << std::format("{}: window 0 passes branch 0 through", what);
            expect(std::equal(r.ortho.begin(), r.ortho.begin() + static_cast<std::ptrdiff_t>(kFrom), b.r1.begin())) << std::format("{}: and branch 1 to ortho", what);
            const double snrOut     = measuredSnrDb(r.out, b.s, kFrom, b.s.size());
            const double snrBranch0 = measuredSnrDb(b.r0, b.s, kFrom, b.s.size());
            const double snrBranch1 = measuredSnrDb(b.r1, b.s, kFrom, b.s.size());
            const double best       = std::max(snrBranch0, snrBranch1);
            const double gain       = snrOut - best;

            std::println("MRC gain ({}): measured out {:.4f} dB, branches {:.4f} / {:.4f} dB, gain {:.4f} dB (nominal {:.4f}); block reports {:.4f} dB", what, snrOut, snrBranch0, snrBranch1, gain, nominalGainDb, r.combiningGainDb);
            expect(std::isfinite(snrOut) && std::isfinite(best)) << std::format("{}: the measured ratios are finite", what);
            expect(std::abs(gain - nominalGainDb) < 0.05) << std::format("{}: the measured gain is outside its 0.05 dB envelope", what);
            expect(std::abs(r.combiningGainDb - nominalGainDb) < 0.05) << std::format("{}: the reported gain is outside its 0.05 dB envelope", what);
        };

        arm(twoBranch(rng, kN, CF{1.f, 0.f}, CF(static_cast<float>(std::cos(0.7)), static_cast<float>(std::sin(0.7))), 1., 0.1), 3.0103, "equal branches");
        arm(twoBranch(rng, kN, CF{1.f, 0.f}, 0.5f * CF(static_cast<float>(std::cos(2.)), static_cast<float>(std::sin(2.))), 1., 0.1), 0.9691, "-6 dB relative branch");

        // Unit signal power on each branch at a branch gain of 2. 'unit_signal' brings the signal at the output to a
        // power of 1. The estimate behind the weights and the power measured each spread by 0.018 dB over 57,344
        // samples. The bound is five times the root of the sum of their squares, 0.13 dB.
        const Branches loud   = twoBranch(rng, kN, CF{2.f, 0.f}, CF{0.f, 2.f}, 1., 0.1);
        const Run      scaled = run({{"window", kWindow}, {"normalize", std::string("unit_signal")}}, loud.r0, loud.r1, 8192UZ);
        expect(fatal(eq(scaled.out.size(), loud.s.size())));
        const double powerDb = 10. * std::log10(project(scaled.out, loud.s, kFrom, loud.s.size()).signalPower);
        expect(std::abs(powerDb) < 0.13) << std::format("the signal leaves at {:.4f} dB", powerDb);
    };

    "values outside the limits and unknown settings are refused, and the window floor is accepted"_test = [] {
        const std::array<gr::property_map, 6UZ> outside{{
            {{"window", gr::Size_t{63U}}},
            {{"window", gr::Size_t{(1U << 24U) + 1U}}},
            {{"weight_smoothing", 1.0}},
            {{"weight_smoothing", -0.1}},
            {{"sample_rate", 0.f}},
            {{"sample_rate", std::numeric_limits<float>::quiet_NaN()}},
        }};
        for (std::size_t r = 0UZ; r < outside.size(); ++r) {
            PolarizationCombiner block;
            startBlock(block);
            expect(!block.set(outside[r]).has_value()) << std::format("value {}: set() refuses it at the call", r);
            expect(eq(refusedByLimits(block, outside[r]).size(), 1UZ)) << std::format("value {}: the limits refuse a staged one", r);
            expect(eq(block.settings.window.value, gr::Size_t{4096U}) && eq(block.settings.weight_smoothing.value, 0.0) && eq(block.settings.sample_rate.value, 96000.f)) << std::format("value {}: the members keep the accepted values", r);
        }
        PolarizationCombiner floor;
        startBlock(floor);
        expect(refusedByLimits(floor, {{"window", gr::Size_t{64U}}}).empty()) << "the floor of 64 is accepted";

        const auto staged = [](gr::property_map settings) {
            PolarizationCombiner block(std::move(settings));
            if (const auto first = block.check({}); !first.has_value()) {
                throw gr::exception(std::format("the block refused its initialization: {}", gr::settings::describeRejected(first.error())));
            }
        };
        expect(throws([&] { staged({{"mode", std::string("diversity")}}); })) << "mode takes 'mrc' or 'selection'";
        expect(throws([&] { staged({{"normalize", std::string("unit_power")}}); })) << "normalize takes 'unit_noise' or 'unit_signal'";
        expect(throws([&] { staged({{"noise_powers", std::vector<double>{1.}}}); })) << "two branches take two noise powers";
        expect(throws([&] { staged({{"noise_powers", std::vector<double>{1., 0.}}}); })) << "a zero noise power is refused";
        expect(nothrow([&] { staged({{"noise_powers", std::vector<double>{0.1, 0.5}}}); }));
    };

    // The blend runs on the whitened weights, and the orthogonal weights rebuilt from it null the signal under unequal
    // branch noise.
    "weight_smoothing under unequal branch noise keeps the orthogonal null"_test = [] {
        constexpr std::size_t kWindow  = 4096UZ;
        constexpr std::size_t kWindows = 5UZ;
        constexpr double      kNoise0  = 0.02;
        constexpr double      kNoise1  = 0.20; // a ten-to-one noise imbalance

        Rng             rng(0x2545f4914f6cdd1dULL);
        const CF        h0 = CF{1.f, 0.f};
        const CF        h1 = 0.5f * CF(static_cast<float>(std::cos(2.)), static_cast<float>(std::sin(2.)));
        std::vector<CF> r0(kWindow * kWindows);
        std::vector<CF> r1(kWindow * kWindows);
        std::vector<CF> s(kWindow * kWindows);
        for (std::size_t k = 0UZ; k < s.size(); ++k) {
            const CF sample = rng.complexSample();
            s[k]            = sample;
            r0[k]           = h0 * sample + static_cast<float>(std::sqrt(kNoise0)) * rng.complexSample();
            r1[k]           = h1 * sample + static_cast<float>(std::sqrt(kNoise1)) * rng.complexSample();
        }

        const Run r = run({{"window", gr::Size_t{kWindow}}, {"noise_powers", std::vector<double>{kNoise0, kNoise1}}, {"weight_smoothing", 0.5}}, r0, r1, 4096UZ);
        expect(eq(r.out.size(), s.size()));
        if (r.out.size() != s.size()) {
            return;
        }

        // Measured over the windows whose weights come from the blend, window 2 onward.
        const double throughOut   = std::abs(project(r.out, s, 2UZ * kWindow, s.size()).gain);
        const double throughOrtho = std::abs(project(r.ortho, s, 2UZ * kWindow, s.size()).gain);
        const double nullDb       = 20. * std::log10(throughOrtho / throughOut);
        std::println("weight_smoothing: out gain {:.5f}, ortho gain {:.3e}, null {:.2f} dB", throughOut, throughOrtho, nullDb);
        expect(throughOut > 0.5) << "the combined output carries the signal";
        expect(nullDb < -30.) << "the smoothed orthogonal output nulls the signal by at least 30 dB";

        // The whitened combination reaches |h_0|^2/N_0 + |h_1|^2/N_1 = 1/0.02 + 0.25/0.2 = 51.25, 17.10 dB.
        const double snrOut = measuredSnrDb(r.out, s, 2UZ * kWindow, s.size());
        std::println("weight_smoothing: measured output SNR {:.3f} dB (optimum 10*log10(1/0.02 + 0.25/0.2) = {:.3f} dB)", snrOut, 10. * std::log10(1. / kNoise0 + 0.25 / kNoise1));
        expect(std::abs(snrOut - 10. * std::log10(1. / kNoise0 + 0.25 / kNoise1)) < 0.3) << "the whitened combination reaches the unequal-noise optimum within 0.3 dB";
    };

    // The branches carry the signal at 0.4 and -2.5 rad. Branch 1 is the stronger one from window 4 on, counted from 0.
    "under selection the weights switch at once, and the signal keeps its power and phase across a switch"_test = [] {
        constexpr std::size_t kWindow  = 2048UZ;
        constexpr std::size_t kWindows = 12UZ;
        Rng                   rng(0x5555ULL);
        std::vector<CF>       r0(kWindow * kWindows);
        std::vector<CF>       r1(r0.size());
        std::vector<CF>       s(r0.size());
        for (std::size_t w = 0UZ; w < kWindows; ++w) {
            const CF h0 = (w < 4UZ ? 1.f : 0.9f) * CF(std::cos(0.4f), std::sin(0.4f));
            const CF h1 = (w < 4UZ ? 0.9f : 1.f) * CF(std::cos(-2.5f), std::sin(-2.5f));
            for (std::size_t k = 0UZ; k < kWindow; ++k) {
                const CF x          = rng.complexSample();
                s[w * kWindow + k]  = x;
                r0[w * kWindow + k] = h0 * x + 0.1f * rng.complexSample();
                r1[w * kWindow + k] = h1 * x + 0.1f * rng.complexSample();
            }
        }

        const Run r = run({{"window", gr::Size_t{kWindow}}, {"mode", std::string("selection")}, {"weight_smoothing", 0.5}}, r0, r1, 4096UZ, false);
        expect(eq(r.selectedBranch, 1));
        expect(eq(r.nBranchSwitches, std::uint64_t{1ULL})) << "the branches cross once";
        expect(eq(r.out.size(), s.size()));
        if (r.out.size() != s.size()) {
            return;
        }
        double weakestDb = 0.;
        double worstTurn = 0.;
        double previous  = std::arg(project(r.out, s, kWindow, 2UZ * kWindow).gain);
        for (std::size_t w = 1UZ; w < kWindows; ++w) {
            const Projection window = project(r.out, s, w * kWindow, (w + 1UZ) * kWindow);
            weakestDb               = std::min(weakestDb, 10. * std::log10(window.signalPower));
            const double phase      = std::arg(window.gain);
            worstTurn               = std::max(worstTurn, std::abs(std::remainder(phase - previous, 2. * std::numbers::pi)));
            previous                = phase;
        }
        std::println("selection with weight_smoothing 0.5: weakest window signal power {:.2f} dB", weakestDb);
        expect(worstTurn < 0.05) << std::format("the output phase turns by {:.4f} rad between windows", worstTurn);
        expect(weakestDb > -3.) << "no window loses half the signal power across the switch";
    };

    // Each reset key staged after 1500 samples, in the middle of window 1. The window starts again at sample 1500.
    "a change of window, noise_powers, mode or normalize discards the partial window and counts the discard"_test = [] {
        constexpr std::size_t kWindow = 1024UZ;
        Rng                   rng(0xccccULL);
        const Branches        b = twoBranch(rng, 6UZ * kWindow, CF{1.f, 0.f}, CF{0.5f, 0.f}, 1., 0.1);

        struct Arm {
            gr::property_map change;
            std::string_view what;
            std::uint64_t    resets;
            double           nextStart;
            double           nextSamples;
        };
        const std::vector<Arm> arms{
            {{{"window", gr::Size_t{2048U}}}, "window", 1ULL, 1500., 2048.},
            {{{"noise_powers", std::vector<double>{0.1, 0.1}}}, "noise_powers", 1ULL, 1500., 1024.},
            {{{"mode", std::string("selection")}}, "mode", 1ULL, 1500., 1024.},
            {{{"normalize", std::string("unit_signal")}}, "normalize", 1ULL, 1500., 1024.},
            {{{"weight_smoothing", 0.3}}, "weight_smoothing, not a reset key", 0ULL, 1024., 1024.},
        };
        for (const Arm& arm : arms) {
            PolarizationCombiner block({{"window", gr::Size_t{kWindow}}});
            startBlock(block);
            Driven driven;
            drive(block, b.r0, b.r1, 1500UZ, 500UZ, driven);
            expect(!refuses(block, arm.change)) << arm.what << "is accepted";
            expect(eq(block.nWindowResets(), arm.resets)) << arm.what;
            drive(block, b.r0, b.r1, b.r0.size(), 500UZ, driven);
            finish(block, driven);

            expect(ge(driven.records.size(), 2UZ)) << arm.what;
            if (driven.records.size() < 2UZ) {
                continue;
            }
            std::println("{}: nWindowResets {}, record 1 starts at {} with {} samples", arm.what, block.nWindowResets(), metaNumber(driven.records[1UZ], "sample_start"), metaNumber(driven.records[1UZ], "n_samples"));
            expect(eq(metaNumber(driven.records[0UZ], "sample_start"), 0.) && eq(metaNumber(driven.records[0UZ], "n_samples"), 1024.)) << arm.what << "window 0 closes before the change";
            expect(eq(metaNumber(driven.records[1UZ], "sample_start"), arm.nextStart)) << arm.what << "sets where the next window starts";
            expect(eq(metaNumber(driven.records[1UZ], "n_samples"), arm.nextSamples)) << arm.what;
        }
    };
};

int main() { return boost::ut::cfg<boost::ut::override>.run(); }
