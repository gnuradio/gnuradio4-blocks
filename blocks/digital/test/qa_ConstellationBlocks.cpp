#include <boost/ut.hpp>

#include <complex>
#include <cstddef>
#include <format>
#include <string>
#include <tuple>
#include <vector>

#include <gnuradio-4.0/algorithm/digital/Constellation.hpp>
#include <gnuradio-4.0/digital/ConstellationBlocks.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

// qa_Constellation shows the points, the decisions and the soft values of the library. The graph constellation-chain.yaml
// shows the blocks in a stream.

using gr::blocks::digital::ConstellationDecoder;
using gr::blocks::digital::ConstellationEncoder;
using gr::blocks::digital::ConstellationSoftDecoder;
using gr::blocks::digital::SymbolMap;
using gr::digital::Constellation;

static_assert(ConstellationDecoder<float>::keepsTagOffsets(), "keeps tag offsets: no Resampling<> or Stride<>, no asynchronous port, no tag policy and no forwardTags() override");
static_assert(ConstellationEncoder<float>::keepsTagOffsets());
static_assert(SymbolMap::keepsTagOffsets());

const boost::ut::suite<"constellation blocks"> constellationBlockTests = [] {
    using namespace boost::ut;

    "changing the constellation changes the soft decoder's rate mid-stream"_test = [] {
        ConstellationSoftDecoder<float> block({{"constellation", std::string("qpsk")}});
        gr::testing::initialize(block);

        // each point of a constellation, sent without noise, gives soft values whose signs are the bits of its label
        const auto expectLabels = [&block](const Constellation<float>& kernel) {
            const std::size_t bits = kernel.bitsPerSymbol();
            expect(eq(static_cast<std::size_t>(block.output_chunk_size.value), bits)) << "the ratio follows the constellation";

            std::vector<float> soft(kernel.size() * bits);
            std::ignore             = block.processBulk(kernel.points(), soft);
            std::size_t wrongLabels = 0UZ;
            for (std::size_t symbol = 0UZ; symbol < kernel.size(); ++symbol) {
                std::size_t label = 0UZ;
                for (std::size_t k = 0UZ; k < bits; ++k) {
                    label = 2UZ * label + (soft[symbol * bits + k] > 0.0f ? 1UZ : 0UZ);
                }
                wrongLabels += label != symbol ? 1UZ : 0UZ;
            }
            expect(eq(wrongLabels, 0UZ)) << std::format("of {} points", kernel.size());
        };

        expectLabels(Constellation<float>::qpsk());
        gr::testing::applyOrThrow(block, {{"constellation", std::string("psk8")}, {"arity", 8U}});
        expectLabels(Constellation<float>::psk8());
        gr::testing::applyOrThrow(block, {{"constellation", std::string("qam")}, {"arity", 64U}});
        expectLabels(Constellation<float>::qam(64UZ).value());
    };
};

int main() { /* not needed for UT */ }
