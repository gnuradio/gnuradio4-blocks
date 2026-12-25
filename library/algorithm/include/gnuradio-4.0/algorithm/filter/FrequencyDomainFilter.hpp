#ifndef GNURADIO_ALGORITHM_FREQUENCY_DOMAIN_FILTER_HPP
#define GNURADIO_ALGORITHM_FREQUENCY_DOMAIN_FILTER_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <expected>
#include <format>
#include <numeric>
#include <ranges>
#include <source_location>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include <gnuradio-4.0/MemoryAllocators.hpp>
#include <gnuradio-4.0/Message.hpp>
#include <gnuradio-4.0/algorithm/fourier/fft.hpp>
#include <gnuradio-4.0/meta/utils.hpp>

namespace gr::filter {

/// @brief The blocks a stream is cut into: `blockSize` input samples each, `overlap` of them shared with the block before.
struct BlockPlan {
    std::size_t blockSize = 0UZ; ///< N, the length of the forward transform
    std::size_t overlap   = 0UZ; ///< V, the longest filter memory a block holds, in input samples

    /// @brief `H = N - V`, the input samples each block adds.
    [[nodiscard]] constexpr std::size_t hop() const noexcept { return blockSize - overlap; }
};

/// @brief What a filter needs from its blocks.
struct BlockRequirements {
    std::size_t minOverlap   = 0UZ;         ///< the tap count less one
    std::size_t decimation   = 1UZ;         ///< the input rate over the output rate
    std::size_t maxBlockSize = 1UZ << 16UZ; ///< bounds the delay and the memory of a block
};

namespace detail {

// GCC at -O2 vectorizes a loop of a fixed length over local arrays, and not one that needs a run-time check for overlap.
inline constexpr std::size_t kSpectrumTile = 32UZ;

/// @brief `out[i] = a[i] * b[i]`, or that added to `out[i]`, over @p n complex values.
template<bool kAdd, typename F>
void multiplyComplex(const std::complex<F>* a, const std::complex<F>* b, std::complex<F>* out, std::size_t n) noexcept {
    const auto tile = [&]<std::size_t kCount>(std::size_t i, std::integral_constant<std::size_t, kCount>) {
        std::array<F, kCount> aRe, aIm, bRe, bIm, re, im;
        for (std::size_t k = 0UZ; k < kCount; ++k) {
            aRe[k] = a[i + k].real();
            aIm[k] = a[i + k].imag();
        }
        for (std::size_t k = 0UZ; k < kCount; ++k) {
            bRe[k] = b[i + k].real();
            bIm[k] = b[i + k].imag();
        }
        for (std::size_t k = 0UZ; k < kCount; ++k) {
            re[k] = aRe[k] * bRe[k] - aIm[k] * bIm[k];
            im[k] = aRe[k] * bIm[k] + aIm[k] * bRe[k];
        }
        for (std::size_t k = 0UZ; k < kCount; ++k) {
            if constexpr (kAdd) {
                out[i + k] += std::complex<F>(re[k], im[k]);
            } else {
                out[i + k] = std::complex<F>(re[k], im[k]);
            }
        }
    };
    std::size_t i = 0UZ;
    for (; n - i >= kSpectrumTile; i += kSpectrumTile) {
        tile(i, std::integral_constant<std::size_t, kSpectrumTile>{});
    }
    for (; i < n; ++i) {
        tile(i, std::integral_constant<std::size_t, 1UZ>{});
    }
}

} // namespace detail

/**
 * @brief The block size and the overlap that meet @p need, or an error where none under `maxBlockSize` does.
 *
 * The overlap is `minOverlap`, rounded up to a multiple of 8 samples and of two outputs. The block is the shortest
 * transform of at least eight overlaps that `SimdFFT` runs at both the input and the output size, a multiple of 64 points
 * preferred up to twice that length.
 *
 * For an overlap from 384 to 512 samples it starts at four overlaps, and an output waits for three overlaps instead of
 * seven. At 383 and 511 taps that measured from 21 percent faster to 4 percent slower at `x86-64-v3`, and 10 to 14
 * percent slower at `x86-64`.
 *
 * Under a tight `maxBlockSize` the block is the longest one that fits, down to two overlaps, and the cost per sample
 * rises. A decimation with a prime factor above five is refused.
 */
[[nodiscard]] inline std::expected<BlockPlan, gr::Error> planBlocks(const BlockRequirements& need, std::source_location location = std::source_location::current()) {
    using Engine                 = gr::algorithm::SimdFFT<float, gr::algorithm::Transform::Complex>;
    constexpr auto kMinBlock     = Engine::minSize();
    constexpr auto kWideMultiple = 64UZ; // sizes SimdFFT runs on eight lanes where the target has them, up to 1.7 times faster

    if (need.decimation == 0UZ || need.decimation > need.maxBlockSize / kMinBlock) {
        return std::unexpected(gr::Error(std::format("planBlocks: a decimation of {} in blocks of at most {}; it must lie between 1 and a {}th of the block", need.decimation, need.maxBlockSize, kMinBlock), location));
    }

    std::size_t otherFactors = need.decimation;
    for (const std::size_t factor : {2UZ, 3UZ, 5UZ}) {
        while (otherFactors % factor == 0UZ) {
            otherFactors /= factor;
        }
    }
    if (otherFactors != 1UZ) {
        return std::unexpected(gr::Error(std::format("planBlocks: a decimation of {} has a prime factor above five", need.decimation), location));
    }

    const std::size_t largest  = need.maxBlockSize / 2UZ;              // the longest overlap considered
    const std::size_t multiple = std::lcm(2UZ * need.decimation, 8UZ); // 8 keeps an aligned stream aligned from block to block
    if (need.minOverlap <= largest) {
        const std::size_t overlap = (std::max(need.minOverlap, 1UZ) + multiple - 1UZ) / multiple * multiple;

        const auto fits    = [&](std::size_t outputBlock) { return Engine::canProcessSize(outputBlock) && Engine::canProcessSize(outputBlock * need.decimation); };
        const auto planned = [&](std::size_t outputBlock) { return BlockPlan{.blockSize = outputBlock * need.decimation, .overlap = overlap}; };

        const std::size_t longest  = need.maxBlockSize / need.decimation;
        const std::size_t overlaps = overlap >= 384UZ && overlap <= 512UZ ? 4UZ : 8UZ;
        const std::size_t wanted   = std::max(overlaps * overlap / need.decimation, kMinBlock); // whole, as the overlap is
        for (std::size_t nb = (wanted + kWideMultiple - 1UZ) / kWideMultiple * kWideMultiple; nb <= std::min(longest, 2UZ * wanted); nb += kWideMultiple) {
            if (fits(nb)) {
                return planned(nb);
            }
        }
        for (std::size_t nb = (wanted + kMinBlock - 1UZ) / kMinBlock * kMinBlock; nb <= longest; nb += kMinBlock) {
            if (fits(nb)) {
                return planned(nb);
            }
        }
        for (std::size_t nb = std::min(longest, wanted) / kMinBlock * kMinBlock; nb >= kMinBlock && nb * need.decimation >= 2UZ * overlap; nb -= kMinBlock) {
            if (fits(nb)) {
                return planned(nb);
            }
        }
    }
    return std::unexpected(gr::Error(std::format("planBlocks: no transform of at most {} points holds two overlaps for {} samples of filter memory, decimating by {}", need.maxBlockSize, need.minOverlap, need.decimation), location));
}

/**
 * @brief Filters a complex stream with real or complex taps by overlapped transforms, and decimates by a whole number.
 *
 * Each block of N samples is transformed, multiplied by the response of the taps and transformed back at the output size
 * `N / decimation`. The last V samples of a block are read again at the start of the next, and the outputs they spoil are
 * dropped.
 *
 * ```
 * const BlockPlan plan = planBlocks({.minOverlap = taps.size() - 1, .decimation = 8}).value();
 * FrequencyDomainFilter<float> filter(plan, taps, 8);
 * std::vector<std::complex<float>> out(filter.outputsFor(in.size()));
 * filter.process(in, out);
 * ```
 *
 * **Alignment.** The stream starts on silence. Output `j` is the direct convolution at input `j * decimation`, to rounding:
 * the output `PolyphaseResampler` gives for the same taps.
 *
 * **Latency.** Outputs come a block at a time, up to `N - V` input samples after the input they belong to. The end of a
 * stream comes out when `N - V` zeros follow it.
 *
 * **Cost.** It grows slowly with the tap count, and `PolyphaseResampler`'s in proportion to it. The table gives the
 * longest tap set at which the polyphase kernel is still the faster one. It was measured on one core over
 * `std::complex<float>` samples at 33, 65, 127, 255, 383, 511 and 1025 taps. Three figures stand for GCC at `x86-64-v3`,
 * GCC at `x86-64` and Clang at `x86-64-v3`.
 *
 * ```
 *   decimation   real taps                       complex taps
 *   1            none, 33, none                  none
 *   8            255, 383, 511                   65, 127, 255
 *   25           1025 or more                    511
 * ```
 *
 * At 255 taps and no decimation the block filter is about 3 to 5 times faster on real taps.
 *
 * A block that starts on a `kSimdFftAlignment` boundary is transformed where it lies; any other is copied first, at 10 to
 * 20 percent of the cost. An instance serves one thread at a time. Real-valued samples belong in `PolyphaseResampler`.
 */
template<typename F>
requires(std::same_as<F, float> || std::same_as<F, double>)
class FrequencyDomainFilter {
    using C = std::complex<F>;
    template<typename T>
    using AlignedVector = std::vector<T, gr::allocator::Aligned<T, gr::algorithm::kSimdFftAlignment>>;

public:
    /**
     * @brief The filter @p taps over the blocks of @p plan, with one output for every @p decimation inputs.
     *
     * Throws unless `plan.overlap` lies between 1 and the block size less one and is at least the tap count less one,
     * @p decimation divides the block size and the overlap, and the response of the taps is finite.
     */
    template<std::ranges::sized_range TTaps>
    requires(std::floating_point<std::ranges::range_value_t<TTaps>> || gr::meta::complex_like<std::ranges::range_value_t<TTaps>>)
    FrequencyDomainFilter(const BlockPlan& plan, const TTaps& taps, std::size_t decimation = 1UZ) : _plan(plan) {
        if (plan.overlap == 0UZ || plan.overlap >= plan.blockSize) {
            throw std::invalid_argument(std::format("FrequencyDomainFilter: an overlap of {} samples in blocks of {}; it must lie between 1 and the block size less one", plan.overlap, plan.blockSize));
        }
        if (decimation == 0UZ || plan.blockSize % decimation != 0UZ || plan.overlap % decimation != 0UZ) {
            throw std::invalid_argument(std::format("FrequencyDomainFilter: a decimation of {} does not divide blocks of {} and an overlap of {}", decimation, plan.blockSize, plan.overlap));
        }
        const std::size_t nTaps = std::ranges::size(taps);
        if (nTaps == 0UZ || nTaps > plan.overlap + 1UZ) {
            throw std::invalid_argument(std::format("FrequencyDomainFilter: {} taps with an overlap of {}; it holds one to {}", nTaps, plan.overlap, plan.overlap + 1UZ));
        }

        using Wide = std::complex<double>;
        std::vector<Wide> padded(plan.blockSize);
        std::ranges::transform(taps, padded.begin(), [](const auto& tap) { return Wide(static_cast<double>(std::real(tap)), static_cast<double>(std::imag(tap))); });
        const std::vector<Wide> spectrum = gr::algorithm::FFT<Wide>{}.compute(padded, std::vector<Wide>(plan.blockSize));

        const F scale = F(1) / static_cast<F>(plan.blockSize); // the two transforms are unnormalized
        _response.reserve(plan.blockSize);
        for (const Wide& bin : spectrum) {
            const C gain(static_cast<F>(bin.real()), static_cast<F>(bin.imag()));
            if (!std::isfinite(gain.real()) || !std::isfinite(gain.imag())) {
                throw std::invalid_argument("FrequencyDomainFilter: the response of the taps is not finite");
            }
            _response.push_back(gain * scale);
        }

        _outputsPerBlock = plan.hop() / decimation;
        _spectrum.resize(plan.blockSize);
        _product.resize(plan.blockSize / decimation);
        _samples.resize(_product.size());
        _carry.resize(2UZ * plan.blockSize);
        reset();
    }

    /// @brief Drop the input held for the next block and start a new stream on silence.
    void reset() noexcept {
        std::fill_n(_carry.begin(), _plan.overlap, C{});
        _held = _plan.overlap;
    }

    /// @brief How many samples `process` puts out for @p nInput further input samples.
    [[nodiscard]] std::size_t outputsFor(std::size_t nInput) const noexcept { return blocksFor(nInput) * _outputsPerBlock; }

    /**
     * @brief Take all of @p in and write `outputsFor(in.size())` samples to @p out. Returns that count.
     *
     * The cut of a stream into calls does not change the output. An output span that is too short throws before any
     * input is taken. The output may not overlap the input.
     */
    std::size_t process(std::span<const C> in, std::span<C> out) {
        const std::size_t blocks = blocksFor(in.size());
        const std::size_t made   = blocks * _outputsPerBlock;
        if (out.size() < made) {
            throw std::invalid_argument("FrequencyDomainFilter: the output span is shorter than outputsFor() reports");
        }

        if (blocks == 0UZ) {
            std::ranges::copy(in, _carry.begin() + static_cast<std::ptrdiff_t>(_held));
            _held += in.size();
            return 0UZ;
        }

        // `_carry` holds the `_held` samples before `in`. Blocks that begin among them are completed there, and the others
        // are read from `in` where they lie.
        const std::size_t hop       = _plan.hop();
        const std::size_t fromCarry = std::min(blocks, (_held + hop - 1UZ) / hop);
        const std::size_t head      = (fromCarry - 1UZ) * hop + _plan.blockSize - _held;
        std::ranges::copy(in.first(head), _carry.begin() + static_cast<std::ptrdiff_t>(_held));
        for (std::size_t b = 0UZ; b < blocks; ++b) {
            runBlock(b < fromCarry ? _carry.data() + b * hop : in.data() + (b * hop - _held), out.data() + b * _outputsPerBlock);
        }

        const std::size_t next = blocks * hop; // where the next block begins, from the front of `_carry`
        if (next < _held + head) {
            const auto carried = _carry.begin() + static_cast<std::ptrdiff_t>(next);
            const auto rest    = std::copy(carried, _carry.begin() + static_cast<std::ptrdiff_t>(_held + head), _carry.begin());
            std::ranges::copy(in.subspan(head), rest);
        } else {
            std::ranges::copy(in.subspan(next - _held), _carry.begin());
        }
        _held = _held + in.size() - next;
        return made;
    }

private:
    [[nodiscard]] std::size_t blocksFor(std::size_t nInput) const noexcept {
        const std::size_t missing = _plan.blockSize - _held; // from the end of the held samples to the end of a block
        return nInput < missing ? 0UZ : (nInput - missing) / _plan.hop() + 1UZ;
    }

    void runBlock(const C* x, C* out) {
        _forward.compute(std::span<const C>(x, _plan.blockSize), _spectrum);

        // Decimation adds the bins that lie an output block apart.
        const std::size_t outputBlock = _product.size();
        detail::multiplyComplex<false>(_spectrum.data(), _response.data(), _product.data(), outputBlock);
        for (std::size_t alias = outputBlock; alias < _response.size(); alias += outputBlock) {
            detail::multiplyComplex<true>(_spectrum.data() + alias, _response.data() + alias, _product.data(), outputBlock);
        }

        _inverse.compute(_product, _samples);
        std::copy_n(_samples.data() + (outputBlock - _outputsPerBlock), _outputsPerBlock, out);
    }

    BlockPlan                                                    _plan;
    std::size_t                                                  _outputsPerBlock = 0UZ;
    std::vector<C>                                               _response{}; // of all N bins, over N
    gr::algorithm::FFT<C>                                        _forward{};
    gr::algorithm::FFT<C, C, gr::algorithm::Direction::Backward> _inverse{};
    AlignedVector<C>                                             _spectrum{};
    AlignedVector<C>                                             _product{};
    AlignedVector<C>                                             _samples{};
    AlignedVector<C>                                             _carry{}; // the samples from the start of the next block on, then room to complete it
    std::size_t                                                  _held = 0UZ;
};

} // namespace gr::filter

#endif // GNURADIO_ALGORITHM_FREQUENCY_DOMAIN_FILTER_HPP
