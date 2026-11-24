#include <boost/ut.hpp>
#include <gnuradio-4.0/meta/UnitTestHelper.hpp>

#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/algorithm/ImGraph.hpp>

#include <atomic>
#include <cstddef>
#include <memory>
#include <string>

const boost::ut::suite<"ImCanvas"> _1 = [] { using namespace boost::ut; };

namespace std {
template<typename CharT>
struct formatter<std::byte, CharT> {
    constexpr auto parse(basic_format_parse_context<CharT>& ctx) { return ctx.begin(); }

    template<typename FormatContext>
    constexpr auto format(std::byte b, FormatContext& ctx) const {
        return std::format_to(ctx.out(), "0b{}", std::bitset<8>{std::to_integer<unsigned>(b)}.to_string());
    }
};
} // namespace std

//------------------------------------------------------
// five demos
//------------------------------------------------------

/**
 * use this block to mock different input-output scenarios
 */
template<typename T, std::size_t nInSync, std::size_t nInAsync, std::size_t nMsgIn, std::size_t nOutSync, std::size_t nOutAsync, std::size_t nMsgOut>
requires(std::is_arithmetic_v<T>)
struct GenericBlock : gr::Block<GenericBlock<T, nInSync, nInAsync, nMsgIn, nOutSync, nOutAsync, nMsgOut>> {
    std::array<gr::PortIn<T>, nInSync>             in1{};
    std::array<gr::PortIn<T, gr::Async>, nInAsync> in2{};
    std::array<gr::MsgPortIn, nMsgIn>              msgIns{};

    std::array<gr::PortOut<T>, nOutSync>             out1{};
    std::array<gr::PortOut<T, gr::Async>, nOutAsync> out2{};
    std::array<gr::MsgPortOut, nMsgOut>              msgOuts{};

    GR_MAKE_REFLECTABLE(GenericBlock, in1, in2, msgIns, out1, out2, msgOuts);

    gr::work::Status processBulk(auto /*ins1*/, auto /*ins2*/, auto /*outs1*/, auto /*outs2*/) { return gr::work::Status::OK; }
};

inline static gr::Graph example_base1() {
    using namespace boost::ut;

    gr::Graph graph;

    // Create blocks using emplaceBlock (similar to qa_Scheduler examples)
    auto& src1 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#1"}});
    auto& src2 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#2"}});
    auto& add  = graph.emplaceBlock<GenericBlock<float, 2, 0, 0, 1, 0, 0>>({{"name", "add"}});
    auto& snk1 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#1"}});

    // Connect using the actual gr::Graph API
    expect(graph.connect<"out1#0", "in1#0">(src1, add).has_value());
    expect(graph.connect<"out1#0", "in1#1">(src2, add).has_value());
    expect(graph.connect<"out1#0", "in1#0">(add, snk1).has_value());

    return graph;
}

inline static gr::Graph example_base2() {
    using namespace boost::ut;

    gr::Graph graph;

    auto& src1  = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 0, 1, 0>>({{"name", "src#1"}});
    auto& split = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 0, 2, 0>>({{"name", "split"}});
    auto& snk1  = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 0, 0, 0>>({{"name", "snk#1"}});
    auto& snk2  = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 0, 0, 0>>({{"name", "snk#2"}});

    expect(graph.connect<"out2#0", "in2#0">(src1, split).has_value());
    expect(graph.connect<"out2#0", "in2#0">(split, snk1).has_value());
    expect(graph.connect<"out2#1", "in2#0">(split, snk2).has_value());

    return graph;
}

inline static gr::Graph example_cyclic_A() {
    using namespace boost::ut;

    gr::Graph graph;

    auto& src1 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#1"}});
    auto& sum  = graph.emplaceBlock<GenericBlock<float, 1, 1, 0, 0, 1, 0>>({{"name", "Σ"}});
    auto& ds   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "D(s)"}});
    auto& gs   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "G(s)"}});
    auto& ms   = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 1, 0, 0>>({{"name", "M(s)"}});
    auto& snk1 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#1"}});

    expect(graph.connect<"out1#0", "in1#0">(src1, sum).has_value());
    expect(graph.connect<"out2#0", "in1#0">(sum, ds).has_value());
    expect(graph.connect<"out1#0", "in1#0">(ds, gs).has_value());
    expect(graph.connect<"out1#0", "in1#0">(gs, snk1).has_value());
    expect(graph.connect<"out1#0", "in2#0">(gs, ms).has_value());
    expect(graph.connect<"out1#0", "in2#0">(ms, sum).has_value()); // feedback

    return graph;
}

inline static gr::Graph example_cyclic_B() {
    using namespace boost::ut;

    gr::Graph graph;

    auto&            src1 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#1"}});
    gr::property_map prop{{"layout_pref", "vertical"}};
    auto&            sum = graph.emplaceBlock<GenericBlock<float, 1, 1, 0, 0, 1, 0>>({{"name", "Σ"}, {"ui_constraints", prop}});
    // setLayoutPref(gr::graph::findBlock(graph, sum.unique_name).value(), LayoutPref::VERTICAL);

    auto& ds   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "D(s)"}});
    auto& gs   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "G(s)"}});
    auto& ms   = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 1, 0, 0>>({{"name", "M(s)"}});
    auto& snk1 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#1"}});

    expect(graph.connect<"out1#0", "in1#0">(src1, sum).has_value());
    expect(graph.connect<"out2#0", "in1#0">(sum, ds).has_value());
    expect(graph.connect<"out1#0", "in1#0">(ds, gs).has_value());
    expect(graph.connect<"out1#0", "in1#0">(gs, snk1).has_value());
    expect(graph.connect<"out1#0", "in2#0">(gs, ms).has_value());
    expect(graph.connect<"out1#0", "in2#0">(ms, sum).has_value()); // feedback

    return graph;
}

inline static gr::Graph example_auto() {
    using namespace boost::ut;

    gr::Graph graph;

    gr::property_map prop{{"layout_pref", "auto"}};
    auto&            src1 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#1"}, {"ui_constraints", prop}});
    auto&            sum  = graph.emplaceBlock<GenericBlock<float, 2, 0, 0, 0, 1, 0>>({{"name", "Σ"}, {"ui_constraints", prop}});
    auto&            ds   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "D(s)"}, {"ui_constraints", prop}});
    auto&            gs   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "G(s)"}, {"ui_constraints", prop}});
    auto&            snk1 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#1"}, {"ui_constraints", prop}});

    auto& ms = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 1, 0, 0>>({{"name", "M(s)"}});
    // setLayoutPref(std::shared_ptr<gr::BlockModel>(graph.findBlock(ms.unique_name).value()), LayoutPref::HORIZONTAL);

    expect(graph.connect<"out1#0", "in1#0">(src1, sum).has_value());
    expect(graph.connect<"out2#0", "in1#0">(sum, ds).has_value());
    expect(graph.connect<"out1#0", "in1#0">(ds, gs).has_value());
    expect(graph.connect<"out1#0", "in1#0">(gs, snk1).has_value());
    expect(graph.connect<"out1#0", "in2#0">(gs, ms).has_value());
    expect(graph.connect<"out1#0", "in1#1">(ms, sum).has_value()); // feedback

    return graph;
}

inline static gr::Graph example_large() {
    using namespace boost::ut;

    gr::Graph        graph;
    gr::property_map prop_auto{{"layout_pref", "auto"}};
    gr::property_map prop_ver{{"layout_pref", "vertical"}};
    gr::property_map prop_hor{{"layout_pref", "horizontal"}};

    // Create all blocks
    auto& src1 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#1"}});

    auto& sum = graph.emplaceBlock<GenericBlock<float, 1, 1, 0, 0, 1, 0>>({{"name", "Σ"}, {"ui_constraints", prop_auto}});
    // Set bottom side for second input port
    // auto sumBlock = graph.findBlock(sum.unique_name).value();
    // in(sumBlock, 1).preferredSide(Side::Bottom);

    auto& ds   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "D(s)"}});
    auto& gs   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "G(s)"}});
    auto& snk1 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#1"}});

    auto& ms  = graph.emplaceBlock<GenericBlock<float, 0, 2, 0, 1, 1, 0>>({{"name", "M(s)"}});
    auto& m2s = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "M2(s)"}, {"ui_constraints", prop_hor}});

    auto& src2 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#2"}});
    auto& snk2 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#2"}});
    auto& snk3 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#3"}});
    auto& m3s  = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 1, 0, 0>>({{"name", "M3(s)"}, {"ui_constraints", prop_auto}});

    // Main connections
    expect(graph.connect<"out1#0", "in1#0">(src1, sum).has_value());
    expect(graph.connect<"out2#0", "in1#0">(sum, ds).has_value());
    expect(graph.connect<"out1#0", "in1#0">(ds, gs).has_value());
    expect(graph.connect<"out1#0", "in1#0">(gs, snk1).has_value());
    expect(graph.connect<"out1#0", "in2#0">(gs, ms).has_value());
    expect(graph.connect<"out1#0", "in2#0">(ms, sum).has_value()); // feedback

    // Micro feedback loop
    expect(graph.connect<"out2#0", "in1#0">(ms, m2s).has_value());
    expect(graph.connect<"out1#0", "in2#1">(m2s, ms).has_value());

    // Second sub-graph
    expect(graph.connect<"out1#0", "in2#0">(src2, m3s, gr::EdgeParameters{.minBufferSize = gr::undefined_size, .weight = gr::graph::defaultWeight, .name = "special edge"}).has_value()); // a noteworthy edge
    expect(graph.connect<"out1#0", "in1#0">(m3s, snk2).has_value());

    // Additional connection
    expect(graph.connect<"out1#0", "in1#0">(ms, snk3).has_value());

    // test custom block, edge, port colouring
    gr::graph::colour(gr::graph::findBlock(graph, sum.unique_name).value(), gr::utf8::color::palette::Default::BrightGreen);
    gr::graph::colour(gr::graph::findBlock(graph, src2.unique_name).value(), gr::utf8::color::palette::Default::BrightGreen);

    for (auto& loop : gr::graph::detectFeedbackLoops(graph)) {
        gr::graph::colour(loop.edges.back(), gr::utf8::color::palette::Default::Cyan); // colour feedback edges
    }
    constexpr gr::utf8::Style edgeStyle{.fg = gr::utf8::color::palette::Default::BrightYellow, .fgSet = true, .bold = true};
    gr::graph::style(gr::graph::findEdge(graph, "special edge").value(), edgeStyle); // colour arbitrary edge

    gr::utf8::Style portStyle{.fg = gr::utf8::color::palette::Default::Red, .fgSet = true, .bold = true, .blinkSlow = true};
    gr::graph::style<gr::PortDirection::OUTPUT>(gr::graph::findBlock(graph, m3s.unique_name).value(), {0UZ, 0UZ}, portStyle);

    portStyle.blinkSlow = false;
    gr::graph::style<gr::PortDirection::INPUT>(gr::graph::findBlock(graph, snk2.unique_name).value(), {0UZ, 0UZ}, portStyle);

    return graph;
}

struct EndlessSource : gr::Block<EndlessSource> {
    gr::PortOut<float> out;

    GR_MAKE_REFLECTABLE(EndlessSource, out);

    [[nodiscard]] constexpr float processOne() const noexcept { return 0.f; }
};

/// a sink that counts its work calls
struct CountingSink : gr::Block<CountingSink> {
    gr::PortIn<float> in;

    GR_MAKE_REFLECTABLE(CountingSink, in);

    std::atomic<std::size_t> nWorkCalls{0UZ};

    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& /*input*/) {
        nWorkCalls.fetch_add(1UZ, std::memory_order_release);
        nWorkCalls.notify_all();
        return gr::work::Status::OK;
    }

    /// returns once `n` more work calls than at the call have entered processBulk()
    void awaitWorkCalls(std::size_t n) const {
        const std::size_t target = nWorkCalls.load(std::memory_order_acquire) + n;
        for (std::size_t seen = nWorkCalls.load(std::memory_order_acquire); seen < target; seen = nWorkCalls.load(std::memory_order_acquire)) {
            nWorkCalls.wait(seen, std::memory_order_acquire);
        }
    }
};

/// a source feeding a counting sink on a running multi-threaded scheduler, the sink past its first work call
struct RunningGraph {
    gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded> scheduler;
    CountingSink*                                                         sink = nullptr;
    std::shared_ptr<gr::BlockModel>                                       model;

    RunningGraph() {
        using namespace boost::ut;
        gr::Graph graph;
        auto&     source = graph.emplaceBlock<EndlessSource>();
        sink             = &graph.emplaceBlock<CountingSink>();
        expect(fatal(graph.connect<"out", "in">(source, *sink).has_value()));
        model = gr::graph::findBlock(graph, sink->unique_name).value();
        expect(fatal(scheduler.exchange(std::move(graph)).has_value()));
        expect(fatal(scheduler.changeStateTo(gr::lifecycle::State::INITIALISED).has_value()));
        expect(fatal(scheduler.changeStateTo(gr::lifecycle::State::RUNNING).has_value()));
        sink->awaitWorkCalls(1UZ);
    }

    ~RunningGraph() { std::ignore = scheduler.changeStateTo(gr::lifecycle::State::REQUESTED_STOP); }
};

// called from main(): a suite runs at exit, when the settings tables of the graphs main() made are already destroyed
void testRunningGraph() {
    using namespace boost::ut;

    "a position written while the graph runs returns without waiting and reaches the block at its next work call"_test = [] {
        RunningGraph running;
        auto&        model = running.model;

        const auto written = gr::graph::editUiConstraints(model, [](gr::property_map& ui) {
            ui["pos_x"] = 12.0;
            ui["pos_y"] = 34.0;
        });
        expect(fatal(written.has_value()));
        const gr::settings::Value& entry = written->at("ui_constraints");
        expect(entry.isPending()) << "the write did not wait for the work call";

        running.sink->awaitWorkCalls(2UZ); // the second starts after the set, and a work call applies a pending map first
        expect(gr::graph::getPosition<double>(model) == gr::utf8::Point<double>{12.0, 34.0}) << "the block put the position in force";
    };
}

int main() {
    testRunningGraph();
    std::println("=== Base example 1 ===\n{}", gr::graph::draw(example_base1()));
    std::println("=== Base example 2 ===\n{}", gr::graph::draw(example_base2()));
    std::println("=== Cyclic example A ===\n{}", gr::graph::draw(example_cyclic_A()));
    std::println("=== Cyclic example B (vertical) ===\n{}", gr::graph::draw(example_cyclic_B()));
    std::println("=== AUTO layout example ===\n{}", gr::graph::draw(example_auto()));
    std::println("=== Larger example ===\n{}", gr::graph::draw(example_large()));
    return 0;
}
