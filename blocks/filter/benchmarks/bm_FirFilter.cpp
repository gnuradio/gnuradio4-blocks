#include <gnuradio-4.0/testing/BenchInterleaved.hpp>

#include <algorithm>
#include <array>
#include <complex>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
#include <print>
#include <span>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/filter/FftFilter.hpp>
#include <gnuradio-4.0/filter/FirFilter.hpp>

namespace {

using gr::blocks::filter::FftFilter;
using gr::blocks::filter::FirFilter;
using CF = std::complex<float>;

/// Five representative receiver shapes, in all four `(sample, tap)` combinations: the multiply
/// counts are `4 : 2 : 2 : 1`, and the table checks that the measured ratios match.
struct Shape {
    const char* label;
    std::size_t taps;
    std::size_t decimation;
};

constexpr Shape kShapes[] = {{"RDS-shaped", 143UZ, 10UZ}, {"downconverter", 137UZ, 25UZ}, {"channel filter", 233UZ, 1UZ}, {"CW filter", 11001UZ, 1UZ}, {"deep decimation", 143UZ, 64UZ}};

constexpr std::size_t kRepeats     = 5UZ;
constexpr std::size_t kWorkRepeats = 25UZ;
constexpr double      kMacsGoal    = 5e7; /// a pass is about this many multiply-accumulates, matching the sizing of the kernel's own table
constexpr std::size_t kMaxPass     = 1UZ << 18;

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

[[nodiscard]] std::size_t passLength(const Shape& shape) {
    const std::size_t wanted = static_cast<std::size_t>(kMacsGoal * static_cast<double>(shape.decimation) / static_cast<double>(shape.taps));
    const std::size_t capped = std::min(kMaxPass, std::max(4096UZ, wanted));
    return (capped / shape.decimation) * shape.decimation; // whole chunks, which is what the framework hands the block
}

/// @brief One arm: a block of this shape and type pair, its input, its output, and the call that drives it.
template<typename TSample, typename TTap>
struct Bed {
    FirFilter<TSample, TTap>                             block;
    std::vector<TSample>                                 input;
    std::vector<typename FirFilter<TSample, TTap>::TOut> output;

    Bed(const Shape& shape) : block({{"taps", noise<TTap>(shape.taps, 0x9E3779B97F4A7C15ULL)}, {"decimation", static_cast<gr::Size_t>(shape.decimation)}}), input(noise<TSample>(passLength(shape), 0xBF58476D1CE4E5B9ULL)), output(passLength(shape) / shape.decimation) {
        std::ignore = block.check({});
        block.start();
    }

    [[nodiscard]] double run() {
        std::ignore = block.processBulk(std::span<const TSample>(input), std::span<typename FirFilter<TSample, TTap>::TOut>(output));
        return static_cast<double>(std::abs(output[output.size() / 2UZ]));
    }
};

/// @brief One arm through `work()`: a running block between two ports with buffers of a default edge.
///
/// A pass is the whole chunks that fit the input buffer, whose noise is written once and read again by every pass. The
/// time is that of the block's calls.
template<typename TBlock>
struct WorkBed {
    gr::PortOut<CF> upstream;
    gr::PortIn<CF>  downstream;
    TBlock          block;
    std::size_t     pass = 0UZ;

    explicit WorkBed(gr::property_map settings) : block(std::move(settings)) {
        const std::size_t edge = gr::graph::defaultMinBufferSize(true);
        if (!upstream.resizeBuffer(edge) || !block.out.resizeBuffer(edge) || !upstream.connect(block.in) || !block.out.connect(downstream)) {
            throw gr::exception("the ports do not connect");
        }
        block.init(std::make_shared<gr::Sequence>());
        if (!block.changeStateTo(gr::lifecycle::State::RUNNING)) {
            throw gr::exception("the block does not start");
        }
        const std::vector<CF> samples = noise<CF>(edge, 0xBF58476D1CE4E5B9ULL);
        {
            auto room = upstream.template reserve<gr::SpanReleasePolicy::ProcessAll>(edge);
            std::ranges::copy(samples, room.begin());
        }
        std::ignore = drain();
        pass        = edge / block.input_chunk_size * block.input_chunk_size;
    }

    [[nodiscard]] double drain() {
        while (block.work(std::numeric_limits<std::size_t>::max()).performed_work > 0UZ) {
        }
        auto         made = downstream.streamReader().get(downstream.streamReader().available());
        const double seen = made.empty() ? 0.0 : static_cast<double>(std::abs(made[made.size() / 2UZ]));
        std::ignore       = made.consume(made.size());
        return seen;
    }

    [[nodiscard]] double run() {
        { auto written = upstream.template reserve<gr::SpanReleasePolicy::ProcessAll>(pass); }
        return drain();
    }
};

} // namespace

int main() {
    std::vector<gr::blocks::testing::bench::Arm> arms;

    const auto add = [&arms]<typename TSample, typename TTap>(const Shape& shape, const char* combination, std::unique_ptr<Bed<TSample, TTap>>& bed) {
        bed = std::make_unique<Bed<TSample, TTap>>(shape);
        arms.emplace_back(std::format("{} {} N={} M={}", combination, shape.label, shape.taps, shape.decimation), passLength(shape), static_cast<double>(shape.taps) / static_cast<double>(shape.decimation), [raw = bed.get()] { return raw->run(); });
    };

    std::vector<std::unique_ptr<Bed<float, float>>> ff(std::size(kShapes));
    std::vector<std::unique_ptr<Bed<CF, float>>>    cf(std::size(kShapes));
    std::vector<std::unique_ptr<Bed<float, CF>>>    fc(std::size(kShapes));
    std::vector<std::unique_ptr<Bed<CF, CF>>>       cc(std::size(kShapes));

    for (std::size_t s = 0UZ; s < std::size(kShapes); ++s) {
        add.template operator()<float, float>(kShapes[s], "ff", ff[s]);
        add.template operator()<CF, float>(kShapes[s], "cf", cf[s]);
        add.template operator()<float, CF>(kShapes[s], "fc", fc[s]);
        add.template operator()<CF, CF>(kShapes[s], "cc", cc[s]);
    }

    gr::blocks::testing::bench::report(std::span<gr::blocks::testing::bench::Arm>(arms), kRepeats);

    std::println("\nthrough work(), FirFilter beside FftFilter");
    std::vector<gr::blocks::testing::bench::Arm> workArms;

    const auto addWork = [&workArms]<typename TBlock>(std::string label, const gr::property_map& settings, std::type_identity<TBlock>) {
        auto bed = std::make_shared<WorkBed<TBlock>>(settings);
        workArms.emplace_back(std::move(label), bed->pass, [bed] { return bed->run(); });
    };
    const auto addPair = [&addWork]<typename TTap>(const char* combination, std::size_t nTaps, std::size_t decimation, std::type_identity<TTap>) {
        const gr::property_map settings{{"taps", noise<TTap>(nTaps, 0x9E3779B97F4A7C15ULL)}, {"decimation", static_cast<gr::Size_t>(decimation)}};
        addWork(std::format("{} FirFilter N={} M={}", combination, nTaps, decimation), settings, std::type_identity<FirFilter<CF, TTap>>{});
        addWork(std::format("{} FftFilter N={} M={}", combination, nTaps, decimation), settings, std::type_identity<FftFilter<CF, TTap>>{});
    };
    constexpr std::pair<std::size_t, std::size_t> kPairs[] = {{17UZ, 1UZ}, {127UZ, 1UZ}, {255UZ, 1UZ}, {511UZ, 1UZ}, {127UZ, 8UZ}, {255UZ, 8UZ}, {511UZ, 8UZ}, {767UZ, 25UZ}, {1535UZ, 25UZ}};
    for (const auto& [nTaps, decimation] : kPairs) {
        addPair("cf", nTaps, decimation, std::type_identity<float>{});
        addPair("cc", nTaps, decimation, std::type_identity<CF>{});
    }
    gr::blocks::testing::bench::report(std::span<gr::blocks::testing::bench::Arm>(workArms), kWorkRepeats);
}
