#include <boost/ut.hpp>
#include <gnuradio-4.0/meta/UnitTestHelper.hpp>

#include <gnuradio-4.0/Graph_yaml_importer.hpp>
#include <gnuradio-4.0/algorithm/ImGraph.hpp>

#include <bitset>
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

inline static gr::Graph example_auto() {
    using namespace boost::ut;

    gr::Graph graph;

    auto& src1 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#1"}});
    auto& sum  = graph.emplaceBlock<GenericBlock<float, 2, 0, 0, 0, 1, 0>>({{"name", "Σ"}});
    auto& ds   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "D(s)"}});
    auto& gs   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "G(s)"}});
    auto& snk1 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#1"}});

    auto& ms = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 1, 0, 0>>({{"name", "M(s)"}});

    expect(graph.connect<"out1#0", "in1#0">(src1, sum).has_value());
    expect(graph.connect<"out2#0", "in1#0">(sum, ds).has_value());
    expect(graph.connect<"out1#0", "in1#0">(ds, gs).has_value());
    expect(graph.connect<"out1#0", "in1#0">(gs, snk1).has_value());
    expect(graph.connect<"out1#0", "in2#0">(gs, ms).has_value());
    expect(graph.connect<"out1#0", "in1#1">(ms, sum).has_value()); // feedback

    return graph;
}

inline static gr::Graph example_large(gr::graph::Renderer& renderer) {
    using namespace boost::ut;

    gr::Graph graph;

    // Create all blocks
    auto& src1 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#1"}});

    auto& sum = graph.emplaceBlock<GenericBlock<float, 1, 1, 0, 0, 1, 0>>({{"name", "Σ"}});
    // Set bottom side for second input port
    // auto sumBlock = graph.findBlock(sum.unique_name).value();
    // in(sumBlock, 1).preferredSide(Side::Bottom);

    auto& ds   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "D(s)"}});
    auto& gs   = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "G(s)"}});
    auto& snk1 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#1"}});

    auto& ms  = graph.emplaceBlock<GenericBlock<float, 0, 2, 0, 1, 1, 0>>({{"name", "M(s)"}});
    auto& m2s = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 1, 0, 0>>({{"name", "M2(s)"}});

    auto& src2 = graph.emplaceBlock<GenericBlock<float, 0, 0, 0, 1, 0, 0>>({{"name", "src#2"}});
    auto& snk2 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#2"}});
    auto& snk3 = graph.emplaceBlock<GenericBlock<float, 1, 0, 0, 0, 0, 0>>({{"name", "snk#3"}});
    auto& m3s  = graph.emplaceBlock<GenericBlock<float, 0, 1, 0, 1, 0, 0>>({{"name", "M3(s)"}});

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
    renderer.colour(gr::graph::findBlock(graph, sum.unique_name).value(), gr::utf8::color::palette::Default::BrightGreen);
    renderer.colour(gr::graph::findBlock(graph, src2.unique_name).value(), gr::utf8::color::palette::Default::BrightGreen);

    for (auto& loop : gr::graph::detectFeedbackLoops(graph)) {
        renderer.colour(loop.edges.back(), gr::utf8::color::palette::Default::Cyan); // colour feedback edges
    }
    constexpr gr::utf8::Style edgeStyle{.fg = gr::utf8::color::palette::Default::BrightYellow, .fgSet = true, .bold = true};
    renderer.style(gr::graph::findEdge(graph, "special edge").value(), edgeStyle); // colour arbitrary edge

    gr::utf8::Style portStyle{.fg = gr::utf8::color::palette::Default::Red, .fgSet = true, .bold = true, .blinkSlow = true};
    renderer.style<gr::PortDirection::OUTPUT>(gr::graph::findBlock(graph, m3s.unique_name).value(), {0UZ, 0UZ}, portStyle);

    portStyle.blinkSlow = false;
    renderer.style<gr::PortDirection::INPUT>(gr::graph::findBlock(graph, snk2.unique_name).value(), {0UZ, 0UZ}, portStyle);

    return graph;
}

int main() {
    using namespace boost::ut;
    gr::graph::Renderer renderer;
    auto                graph  = example_large(renderer);
    const auto          before = gr::saveGrc(gr::globalPluginLoader(), graph);
    const auto&         first  = graph.blocks().front();
    renderer.setLayoutPref(first, gr::graph::LayoutPref::VERTICAL);
    expect(gr::graph::Renderer{}.getLayoutPref(first) == gr::graph::LayoutPref::UNDEFINED);
    renderer.showLabels(first, true);
    const auto drawing = renderer.draw(graph);
    expect(!drawing.empty());
    expect(gr::saveGrc(gr::globalPluginLoader(), graph) == before);
    std::println("=== Base example 1 ===\n{}", gr::graph::draw(example_base1()));
    std::println("=== Base example 2 ===\n{}", gr::graph::draw(example_base2()));
    std::println("=== Cyclic example A ===\n{}", gr::graph::draw(example_cyclic_A()));
    std::println("=== Cyclic example B (vertical) ===\n{}", gr::graph::draw(example_cyclic_B(), {.layout = gr::graph::LayoutPref::VERTICAL}));
    std::println("=== AUTO layout example ===\n{}", gr::graph::draw(example_auto(), {.layout = gr::graph::LayoutPref::AUTO}));
    std::println("=== Larger example ===\n{}", drawing);
    return 0;
}
