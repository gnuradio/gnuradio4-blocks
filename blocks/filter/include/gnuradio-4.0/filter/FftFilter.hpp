#ifndef GNURADIO_FFT_FILTER_HPP
#define GNURADIO_FFT_FILTER_HPP

#include <algorithm>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <numeric>
#include <optional>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/Port.hpp>
#include <gnuradio-4.0/annotated.hpp>

#include <gnuradio-4.0/algorithm/filter/FrequencyDomainFilter.hpp>

#include <gnuradio-4.0/filter/TagDelay.hpp>

namespace gr::blocks::filter {

GR_REGISTER_BLOCK(gr::blocks::filter::FftFilter, ([T], [U]), [std::complex<float>], [ float, std::complex<float> ])

template<typename TSample, typename TTap = float>
requires(std::same_as<TSample, std::complex<float>> && (std::same_as<TTap, float> || std::same_as<TTap, std::complex<float>>))
struct FftFilter : Block<FftFilter<TSample, TTap>, Resampling<1UZ, 1UZ, false>>, detail::DelayedTagFilter<FftFilter<TSample, TTap>, TSample, TSample> {
    using TParent     = Block<FftFilter<TSample, TTap>, Resampling<1UZ, 1UZ, false>>;
    using Description = Doc<R""(
@brief A FIR filter with arbitrary taps over complex samples, computed by overlapped Fourier transforms.

`out[k] = sum_i taps[i] * x[k*decimation - i]`, the output `FirFilter` gives for the same taps, to rounding. The cost per
sample grows slowly with the tap count. The cost of `FirFilter` grows in proportion to it.

**When to use it.** Without decimation this block is the faster one from 10 to 60 taps on, depending on the compiler and
the processor. The other figures are for GCC at `x86-64-v3`. `FirFilter` is faster at a decimation of 8 up to about 255
real or 127 complex taps, and at a decimation of 25 up to about 1400 real or 800 complex taps. This block takes complex
samples only, and `FirFilter` also takes real ones. `StagedDecimator` is the better choice for a large decimation where a
passband width describes the filter and no given tap set does.

**Chunks.** The block takes its input in chunks of `input_chunk_size` samples and puts out each chunk's outputs in one
burst. The first output of a chunk waits for the chunk's last input. The chunk follows from the tap count and the
decimation. Without decimation it is 896 samples for 127 taps, 1536 for 511 and 7168 for 1025, which is 0.15 s at 48 kS/s.
It is never more than 30720. `FirFilter` waits for `decimation` inputs only.

**What can stall.** An edge of the default size holds two of the longest chunks. A smaller edge needs room for one chunk
and for what the block before it writes at once. With less room the stream stalls without a message. A feedback loop is
delayed by at least one chunk. A change of `taps` that lengthens the chunk stalls a running loop.

A setting takes effect at the start of a chunk. A tag that sets one inside a chunk changes the chunk after it. A change of
`taps` keeps the alignment of output and input. A longer set reads zeros before the samples the former set needed. A
change of `decimation` moves the phase origin to the start of that chunk. The end of a stream comes out in full, up to the
last whole group of `decimation` inputs.

Each tag moves with all its keys by the filter's delay `d`, as in `FirFilter`. For `N` symmetric or antisymmetric taps `d`
is `(N-1)/2`, and for any other set it is the centroid of the taps' energy. A tag on input `i` leaves on output
`round((i + d) / decimation)`, and a tag past the stream's last output leaves at the end-of-stream index. A forwarded
`sample_rate` is divided by the decimation.

An input that is not finite spoils the outputs of its whole chunk and can spoil those of the next.

`taps[0]` multiplies the newest sample. The longest set is 16385 taps without decimation, and some decimations take fewer.
`decimation` is at most 2048, and its prime factors are 2, 3 and 5.
)"">;

    PortIn<TSample>  in;
    PortOut<TSample> out;

    struct Settings {
        Annotated<std::vector<TTap>, Doc<"taps">>                          taps{std::vector<TTap>{TTap{1}}};
        Annotated<gr::Size_t, Doc<"decimation">, Visible, Limits<Min<1U>>> decimation = 1U;

        GR_MAKE_REFLECTABLE(Settings, taps, decimation);
    } settings;

    GR_MAKE_REFLECTABLE(FftFilter, in, out, settings);

    /// The longest transform. It is half an edge of the default size, so such an edge holds two chunks.
    static constexpr std::size_t kMaxBlockSize = 1UZ << 15UZ;

    std::optional<gr::filter::FrequencyDomainFilter<float>> _kernel;
    std::vector<TSample>                                    _history;  ///< the newest `N-1` input samples, oldest first
    std::vector<TSample>                                    _chunkIn;  ///< room for one chunk of input
    std::vector<TSample>                                    _chunkOut; ///< room for one chunk of output
    std::size_t                                             _decimation = 1UZ;
    std::uint64_t                                           _twiceDelay = 0ULL; ///< the taps' delay in half input samples

    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        gr::Refused refused;
        const auto  shortest     = plan(1UZ, s.decimation);
        const auto  addMagnitude = [](double sum, const TTap& tap) { return sum + static_cast<double>(std::abs(tap)); };
        if (!shortest) {
            refused.add(s.decimation, shortest.error().message);
        }
        if (s.taps.value.empty()) {
            refused.add(s.taps, "required");
        } else if (shortest) {
            if (const auto blocks = plan(s.taps.value.size(), s.decimation); !blocks) {
                refused.add(s.taps, blocks.error().message);
            } else if (!(std::accumulate(s.taps.value.begin(), s.taps.value.end(), 0.0, addMagnitude) < 0.5 * static_cast<double>(std::numeric_limits<float>::max()))) {
                refused.add(s.taps, "the sum of the magnitudes is too large or not finite"); // no gain of the response exceeds the sum
            }
        }
        return refused.entries.empty() ? std::nullopt : std::optional(std::move(refused));
    }

    void applySettings(const Settings& s) {
        if (!s.taps.changed() && !s.decimation.changed()) {
            return;
        }
        const bool live = _kernel.has_value();
        rebuild(s);
        if (live && s.decimation.changed()) {
            this->tagsMarkReorigin();
        }
    }

    void start() {
        _history.clear();
        rebuild(settings);
        this->tagsStart();
    }

    /// @brief The delay every forwarded tag moves by, in input samples. It is `(N-1)/2` for a symmetric or
    /// antisymmetric set and the energy centroid otherwise.
    [[nodiscard]] double groupDelaySamples() const noexcept { return 0.5 * static_cast<double>(_twiceDelay); }

    [[nodiscard]] std::size_t                  tagDecimation() const noexcept { return _decimation; }
    [[nodiscard]] std::optional<std::uint64_t> twiceTagDelay() const noexcept { return _twiceDelay; }

    /// @brief Filter the whole groups of `decimation` inputs that both spans hold, and leave the rest of the input. The
    /// two spans disagree when a new decimation arrived after the call was sized.
    template<InputSpanLike TInput, OutputSpanLike TOutput>
    [[nodiscard]] work::Status processBulk(TInput& input, TOutput& output) {
        const std::size_t outputs = std::min(input.size() / _decimation, output.size());
        filterSamples(std::span<const TSample>(input.data(), outputs * _decimation), std::span<TSample>(output.data(), outputs));
        std::ignore = input.consume(outputs * _decimation);
        output.publish(outputs);
        return work::Status::OK;
    }

    /**
     * @brief Filter @p input, whole groups of `decimation` samples, into one output per group.
     *
     * Input past the last whole chunk is completed with zeros, which reach none of the outputs it yields. The kernel then
     * starts again from the history, at the sample after @p input. Such input ends a stream, or belongs to a call sized
     * before new taps changed the chunk.
     */
    void filterSamples(std::span<const TSample> input, std::span<TSample> output) {
        const std::size_t whole = input.size() / _chunkIn.size() * _chunkIn.size();
        const std::size_t made  = whole / _decimation;
        if (whole > 0UZ) {
            _kernel->process(input.first(whole), output.first(made));
        }
        keepHistory(input);
        if (whole == input.size()) {
            return;
        }
        std::fill(std::ranges::copy(input.subspan(whole), _chunkIn.begin()).out, _chunkIn.end(), TSample{});
        _kernel->process(_chunkIn, _chunkOut);
        std::copy_n(_chunkOut.begin(), output.size() - made, output.begin() + static_cast<std::ptrdiff_t>(made));
        replayHistory();
    }

    [[nodiscard]] static std::expected<gr::filter::BlockPlan, gr::Error> plan(std::size_t nTaps, gr::Size_t decimation) { return gr::filter::planBlocks({.minOverlap = nTaps - 1UZ, .decimation = decimation, .maxBlockSize = kMaxBlockSize}); }

    /// @brief Make the kernel for @p s and give it the input held from the one before.
    void rebuild(const Settings& s) {
        const gr::filter::BlockPlan blocks = plan(s.taps.value.size(), s.decimation).value(); // `checkSettings` refused a set without one
        const std::size_t           hop    = blocks.hop();
        _decimation                        = s.decimation;
        _twiceDelay                        = detail::twiceTapDelay(std::span<const TTap>(s.taps.value));
        _kernel.emplace(blocks, s.taps.value, _decimation);
        _chunkIn.resize(hop);
        _chunkOut.resize(hop / _decimation);
        this->input_chunk_size  = static_cast<gr::Size_t>(hop);
        this->output_chunk_size = static_cast<gr::Size_t>(hop / _decimation);

        const std::vector<TSample> carried = std::exchange(_history, std::vector<TSample>(s.taps.value.size() - 1UZ));
        keepHistory(carried);
        replayHistory();
    }

    void keepHistory(std::span<const TSample> input) {
        const std::size_t fresh = std::min(input.size(), _history.size());
        std::shift_left(_history.begin(), _history.end(), static_cast<std::ptrdiff_t>(fresh));
        std::ranges::copy(input.last(fresh), _history.end() - static_cast<std::ptrdiff_t>(fresh));
    }

    /// @brief Start the kernel on the history. A plan's overlap is at most its hop, so one chunk holds the history, and
    /// a whole chunk leaves the next output on the next input sample.
    void replayHistory() {
        _kernel->reset();
        std::ranges::fill(_chunkIn, TSample{});
        std::ranges::copy(_history, _chunkIn.end() - static_cast<std::ptrdiff_t>(_history.size()));
        _kernel->process(_chunkIn, _chunkOut);
    }
};

} // namespace gr::blocks::filter

#endif // GNURADIO_FFT_FILTER_HPP
