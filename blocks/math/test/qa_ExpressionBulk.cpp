#include <boost/ut.hpp>

#include <gnuradio-4.0/math/ExpressionBlocks.hpp>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/testing/NullSources.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

#include <gnuradio-4.0/Message.hpp>
#include <gnuradio-4.0/meta/formatter.hpp>

namespace gr::blocks::math {
static_assert(std::is_constructible_v<ExpressionBulk<float>, property_map>, "Block type ExpressionBulk must be constructible from property_map");
} // namespace gr::blocks::math

const boost::ut::suite<"bulk expression block tests"> bulkExpression = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::math;
    using gr::blocks::testing::ProcessFunction::USE_PROCESS_ONE;

    "ExpressionBulk"_test = []<typename T>(const T&) {
        Graph graph;

        auto& source    = graph.emplaceBlock<gr::blocks::testing::CountingSource<T>>({{"n_samples_max", 10U}});
        auto& exprBlock = graph.emplaceBlock<ExpressionBulk<T>>({{"expr_string", "vecOut := a * vecIn"}, {"param_a", T(2)}});
        auto& tagSink   = graph.emplaceBlock<gr::blocks::testing::TagSink<T, USE_PROCESS_ONE>>({{"log_samples", true}});

        expect(graph.connect<"out", "in">(source, exprBlock).has_value());
        expect(graph.connect<"out", "in">(exprBlock, tagSink).has_value());

        gr::scheduler::Simple<> sched;
        if (auto ret = sched.exchange(std::move(graph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());

        expect(eq(tagSink._samples.size(), source.settings.n_samples_max));
        expect(approx(exprBlock.settings.param_a.value, T(2), T(1e-3f)));
        for (std::size_t i = 0; i < tagSink._samples.size(); ++i) {
            T expected = T(1 + i) * T(2);
            expect(approx(tagSink._samples[i], expected, T(1e-6))) << std::format("should be: output[{}] ({}) == {} * input[{}] ({}) ", i, tagSink._samples[i], exprBlock.settings.param_a, i, expected);
        }
    } | std::tuple<float, double>{};

    "ExpressionBulk - exceptions"_test = [](const bool enableERuntimeChecks) {
        Graph graph;

        auto&             source    = graph.emplaceBlock<gr::blocks::testing::CountingSource<float>>({{"n_samples_max", 10U}});
        const std::string exprStr   = R""(for (var i := 0; i < 100; i += 1) {
   vecOut[i] := vecIn[i+1];
}
)"";
        auto&             exprBlock = graph.emplaceBlock<ExpressionBulk<float>>({{"expr_string", exprStr}, {"runtime_checks", enableERuntimeChecks}});
        auto&             tagSink   = graph.emplaceBlock<gr::blocks::testing::TagSink<float, USE_PROCESS_ONE>>({{"log_samples", true}});

        expect(graph.connect<"out", "in">(source, exprBlock).has_value());
        expect(graph.connect<"out", "in">(exprBlock, tagSink).has_value());

        gr::scheduler::Simple<> sched;
        if (auto ret = sched.exchange(std::move(graph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }

        // The expression aborts the run. The scheduler reports that failure through
        // runAndWait()'s return value, and an abort escaping as an exception is the same
        // refusal, so either form satisfies the test.
        bool reportedFailure = false;
        try {
            if (const auto result = sched.runAndWait(); !result.has_value()) {
                reportedFailure = true;
                std::println("failed correctly with:\n{}\n", result.error().message);
            }
        } catch (const gr::exception& ex) {
            reportedFailure = true;
            std::println("failed correctly with:\n{}\n", ex);
        } catch (...) {
            expect(false) << std::format("caught unknown/unexpected exception");
        }
        expect(reportedFailure) << std::format("a run the expression aborted must be reported as failed");
    } | std::vector{true /*, false -- disabled on purpose as this would correctly trigger the ASAN checks*/};

    "ExpressionBulk ends its work with ERROR on an access outside a vector, and consumes nothing"_test = [] {
        using gr::lifecycle::State;
        ExpressionBulk<float> exprBlock({{"expr_string", "for (var i := 0; i < 100; i += 1) { vecOut[i] := vecIn[i + 1]; }"}});
        expect(fatal(exprBlock.check({}).has_value()));
        expect(fatal(exprBlock.changeStateTo(State::INITIALISED).has_value() && exprBlock.changeStateTo(State::RUNNING).has_value()));

        const std::vector<float>                     input(8UZ, 1.f);
        std::vector<float>                           output(8UZ, 0.f);
        gr::blocks::testing::span::InputSpan<float>  inSpan{std::span<const float>(input)};
        gr::blocks::testing::span::OutputSpan<float> outSpan{std::span<float>(output)};
        work::Status                                 status = work::Status::OK;
        expect(nothrow([&] { status = exprBlock.processBulk(inSpan, outSpan); }));
        expect(status == work::Status::ERROR);
        expect(!inSpan.consumeRequested || inSpan.consumed == 0UZ) << "the refused samples stay in the input";
        expect(eq(outSpan.count, 0UZ));
    };
};

int main() { /* not needed for UT */ }
