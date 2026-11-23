#include <boost/ut.hpp>

#include <format>
#include <string>
#include <vector>

#include <gnuradio-4.0/math/ExpressionBlocks.hpp>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/basic/NullSources.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>

#include <gnuradio-4.0/Message.hpp>
#include <gnuradio-4.0/meta/formatter.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

namespace gr::blocks::math {
static_assert(std::is_constructible_v<ExpressionSISO<float>, property_map>, "Block type ExpressionSISO must be constructible from property_map");
static_assert(std::is_constructible_v<ExpressionDISO<float>, property_map>, "Block type ExpressionDISO must be constructible from property_map");
} // namespace gr::blocks::math

const boost::ut::suite<"basic expression block tests"> basicMath = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::math;
    using gr::blocks::testing::ProcessFunction::USE_PROCESS_ONE;

    "ExpressionSISO"_test = []<typename T>(const T&) {
        expect(!gr::testing::initRefused<ExpressionSISO<T>>({{"param_b", T(3)}, {"param_c", T(4)}})) << "parameters b and c are taken";
        Graph graph;

        auto& source    = graph.emplaceBlock<gr::blocks::basic::ConstantSource<T>>({{"n_samples_max", 10U}, {"default_value", T(21)}});
        auto& exprBlock = graph.emplaceBlock<ExpressionSISO<T>>({{"expr_string", "a*x"}, {"param_a", T(2)}});
        auto& tagSink   = graph.emplaceBlock<gr::blocks::testing::TagSink<T, USE_PROCESS_ONE>>({{"log_tags", true}, {"log_samples", true}});
        expect(graph.connect<"out", "in">(source, exprBlock).has_value());
        expect(graph.connect<"out", "in">(exprBlock, tagSink).has_value());

        gr::scheduler::Simple<> sched;
        if (auto ret = sched.exchange(std::move(graph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());

        expect(approx(source.settings.default_value, T(21), T(1e-3f)));
        expect(approx(exprBlock.settings.param_a.value, T(2), T(1e-3f)));
        expect(eq(tagSink._samples.size(), source.settings.n_samples_max));
        expect(approx(tagSink._samples[0], T(42), T(1e-3f)));
    } | std::tuple<float, double>{};

    "ExpressionDISO"_test = []<typename T>(const T&) {
        expect(!gr::testing::initRefused<ExpressionDISO<T>>({{"param_b", T(3)}, {"param_c", T(4)}})) << "parameters b and c are taken";
        Graph graph;

        auto& source1   = graph.emplaceBlock<gr::blocks::basic::ConstantSource<T>>({{"n_samples_max", 10U}, {"default_value", T(7)}});
        auto& source2   = graph.emplaceBlock<gr::blocks::basic::ConstantSource<T>>({{"n_samples_max", 10U}, {"default_value", T(5)}});
        auto& exprBlock = graph.emplaceBlock<ExpressionDISO<T>>({{"expr_string", "z := a * (x + y + 2)"}, {"param_a", T(3)}});
        auto& tagSink   = graph.emplaceBlock<gr::blocks::testing::TagSink<T, USE_PROCESS_ONE>>({{"log_tags", true}, {"log_samples", true}});
        expect(graph.connect<"out", "in0">(source1, exprBlock).has_value());
        expect(graph.connect<"out", "in1">(source2, exprBlock).has_value());
        expect(graph.connect<"out", "in">(exprBlock, tagSink).has_value());

        gr::scheduler::Simple<> sched;
        if (auto ret = sched.exchange(std::move(graph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());

        expect(approx(source1.settings.default_value, T(7), T(1e-3f)));
        expect(approx(source2.settings.default_value, T(5), T(1e-3f)));
        expect(approx(exprBlock.settings.param_a.value, T(3), T(1e-3f)));
        expect(eq(tagSink._samples.size(), source1.settings.n_samples_max));
        expect(eq(tagSink._samples.size(), source2.settings.n_samples_max));
        expect(approx(tagSink._samples[0], T(42), T(1e-3f)));
    } | std::tuple<float, double>{};
};

int main() { /* not needed for UT */ }
