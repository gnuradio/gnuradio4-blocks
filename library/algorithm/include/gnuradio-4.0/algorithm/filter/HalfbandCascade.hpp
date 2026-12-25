#ifndef GNURADIO_HALFBAND_CASCADE_HPP
#define GNURADIO_HALFBAND_CASCADE_HPP

#include <algorithm>
#include <array>
#include <complex>
#include <concepts>
#include <cstddef>
#include <span>
#include <vector>

#include <gnuradio-4.0/algorithm/kernel/Dot.hpp>

// MSVC does not recognize [[gnu::noinline]] (C5030) and spells it as a declspec
#if defined(_MSC_VER) && !defined(__clang__)
#define GR_HALFBAND_NOINLINE __declspec(noinline)
#else
#define GR_HALFBAND_NOINLINE [[gnu::noinline]]
#endif

/**
 * @brief A cascade of halving FIR stages, shaped by two measured findings.
 *
 * Header-only. push() takes its input in pieces of `kInput` samples and runs every stage on one piece before
 * it takes the next, which keeps the samples in the first-level cache. Measured on x86-64 with calls of 65536
 * samples, pieces of 8 KiB run 1.1 to 1.5 times as fast as the whole call, and at 32 KiB most of the gain is
 * gone. Within a piece a stage computes its outputs in blocks of `kBlock`, each block's dot products one
 * `dotStrided` call over the phase its surviving taps read.
 *
 * The samples are `float` or `std::complex<float>`, the taps `float`; both types take the same path.
 *
 * A dot product per output is bounded by the per-output overhead rather than by the multiplies.
 * Measured across decimations from 2 to 512, the time per input sample held flat while the designed
 * multiplies per input sample fell by a third. Taking outputs together in the vector lanes removes
 * the horizontal sum at the end of each dot product: a tap becomes a scalar broadcast over
 * consecutive sample values, the outputs side by side, and every lane carries its own running total.
 * That alone was worth about 3.5x.
 *
 * A stage whose two edges stand symmetrically about a quarter of its own rate is a halfband, its
 * impulse response `sin(pi t/2)/(pi t)`, and every tap at an even offset from the center is zero.
 * Measured at -328 dB under the peak, which is `sin` of a rounded multiple of pi, so they are
 * skipped by index and never by testing against zero. Keeping the two phases of the input apart
 * makes the surviving taps a contiguous run; skipping the zeros turns the other phase into a
 * single scalar multiply. Given the block, that is worth another 3.2x to 5.6x; the saving is the
 * block's to give.
 *
 * A stage writes its output already split for the stage below, so the input is taken apart once
 * at the top of the cascade.
 *
 * The shape holds for a halving cascade. A single-stage decimation by 25 over 137 taps costs 1.8x
 * as much rewritten this way as it does as an ordinary dot product per output, because splitting
 * into 25 phases is 25 strided gathers over the whole full-rate stream and costs more than the
 * horizontal sums it removes. Use this where the decimation is 2 per stage; measure before
 * assuming it anywhere else.
 */
namespace gr::filter {

template<typename T = std::complex<float>>
requires(std::same_as<T, float> || std::same_as<T, std::complex<float>>)
class HalfbandCascade {
    using SampleValue = typename detail::PolyphaseTraits<T, float>::SampleValue;

public:
    /**
     * @brief One stage per tap set, each halving the rate.
     *
     * Every set must be an odd-length halfband, its cutoff exactly a quarter of its own input
     * rate, or the zeros this skips are not zeros and the output is a different filter. Nothing
     * here checks that; the designs that feed it are pinned where they are built.
     */
    explicit HalfbandCascade(std::span<const std::vector<float>> stages) {
        _stage.reserve(stages.size());
        for (const std::vector<float>& t : stages) {
            _stage.push_back(Stage::of(t));
        }
        _in.resize(_stage.size());
    }

    /**
     * @brief Start every stage as though silence preceded its input.
     *
     * Without this a stage produces nothing until it holds a whole window, so a cascade fed L
     * samples returns fewer than L/2^stages and its stream is offset by the group delay. With it,
     * the first push returns exactly the count the decimation implies and output zero sits where a
     * filter started on a zeroed history would put it, which is what a block with a fixed
     * input-to-output ratio has to deliver.
     *
     * The prefix is `taps - 2` rather than `taps - 1`: an output reads its window forward from the
     * sample it is handed, and one fewer zero lines that up with a window read backward from the
     * newest sample.
     *
     * A caller that feeds its own leading silence must not call this, or the two paddings compound.
     *
     * The length used is the one the stage was designed with, kept rather than reconstructed from the
     * taps that survive: a design whose center index is odd puts its first and last taps at an odd offset
     * from the center, so both survive and it keeps one tap more than a design whose center index is
     * even. Inverting the live count therefore reads two taps long for those, at 19, 23 and 27 taps, and
     * such a stage primes one sample too deep and hands back one output more than the decimation implies.
     */
    void primeWithSilence() {
        for (std::size_t s = 0UZ; s < _stage.size(); ++s) {
            const std::size_t taps = _stage[s].designed;
            if (taps < 2UZ) {
                continue;
            }
            const std::vector<T> zeros(taps - 2UZ, T{});
            room(s, zeros.size()).fill(std::span<const T>(zeros));
        }
    }

    /// @brief Forget the history: the next push() starts a new stream.
    void reset() {
        for (Phases& p : _in) {
            p.endEven = 0UZ;
            p.endOdd  = 0UZ;
            p.parity  = 0UZ;
        }
    }

    [[nodiscard]] std::size_t stages() const noexcept { return _stage.size(); }

    /// @brief The multiplies an output actually costs, against the tap count it was designed with: a
    /// little over half, the rest being by zero.
    [[nodiscard]] std::size_t liveTaps(std::size_t stage) const noexcept { return _stage[stage].bulk.armLength() + 1UZ; }

    /**
     * @brief Filter @p in and append what comes out to @p out.
     *
     * The stream produced is the one a single call over the whole input would have produced: each
     * stage keeps the two phases of whatever it has not consumed, and every output is summed in the
     * same order over the taps whichever path computed it.
     */
    std::size_t push(std::span<const T> in, std::vector<T>& out) {
        const std::size_t before = out.size();
        if (_stage.empty()) {
            out.insert(out.end(), in.begin(), in.end());
            return in.size();
        }
        for (std::size_t at = 0UZ; at < in.size(); at += kInput) {
            const std::span<const T> piece = in.subspan(at, std::min(kInput, in.size() - at));
            // The one place the stream is taken apart; every stage below is handed its two phases
            // already separated by the stage above it.
            room(0UZ, piece.size()).fill(piece);
            runStages(out);
        }
        return out.size() - before;
    }

private:
    /// @brief One halving stage, taken apart into the taps that carry anything.
    struct Stage {
        TapBank<T, float> bulk; /// the surviving taps, less the center tap
        float             center    = 0.0f;
        bool              bulkOnOdd = false; /// which phase @c bulk reads
        std::size_t       centerAt  = 0UZ;   /// the center tap's offset into the other phase
        std::size_t       maxEven   = 0UZ;
        std::size_t       maxOdd    = 0UZ;
        std::size_t       designed  = 0UZ; /// the length it was built with, which the surviving taps do not determine

        [[nodiscard]] static Stage of(const std::vector<float>& taps) {
            Stage      s;
            const auto n   = static_cast<int>(taps.size());
            const int  mid = (n - 1) / 2;
            s.center       = taps[static_cast<std::size_t>(mid)];
            s.designed     = taps.size();

            // The surviving taps have the parity the center tap does not: an offset from the center
            // is odd exactly where the index and the center index disagree.
            const int          first = (mid % 2 == 0) ? 1 : 0;
            std::vector<float> live;
            for (int i = first; i < n; i += 2) {
                live.push_back(taps[static_cast<std::size_t>(i)]);
            }
            s.bulk      = TapBank<T, float>(live);
            s.bulkOnOdd = first == 1;
            // x[2j + i] is the even phase at j + i/2 for even i and the odd phase at j + (i-1)/2
            // for odd i, and integer division gives both.
            s.centerAt = static_cast<std::size_t>(mid / 2);

            const std::size_t bulkMax = live.empty() ? 0UZ : live.size() - 1UZ;
            s.maxOdd                  = s.bulkOnOdd ? bulkMax : s.centerAt;
            s.maxEven                 = s.bulkOnOdd ? s.centerAt : bulkMax;
            return s;
        }
    };

    /// @brief Room for a batch at one stage, as a pointer into each phase and the parity the first
    /// of them takes.
    struct Room {
        T*          even  = nullptr;
        T*          odd   = nullptr;
        std::size_t first = 0UZ;

        /**
         * @brief Take a whole span apart at once, a pair at a time, so the two phases are two walks
         * of fixed shape rather than a parity test per sample.
         *
         * The pairs go through a local block of `kSplit` sample values a phase (32 pairs of `float`,
         * 16 of `std::complex<float>`): a loop whose stores cannot alias its loads and whose count is
         * fixed, which the compilers vectorize where they would not vectorize the same walk over the
         * phases directly. Under Clang 22, 16 `float` values a phase run slower than the direct walk.
         * Kept out of line: inlined into push(), Clang 22 moved the block through general registers
         * instead.
         */
        GR_HALFBAND_NOINLINE void fill(std::span<const T> src) const {
            constexpr std::size_t kLanes = detail::PolyphaseTraits<T, float>::kSampleLanes;
            constexpr std::size_t kPairs = kSplit / kLanes;
            std::size_t           i      = 0UZ;
            T*                    toOdd  = odd;
            if (first == 1UZ && !src.empty()) {
                *toOdd++ = src[0];
                i        = 1UZ;
            }
            const std::size_t        pairs = (src.size() - i) / 2UZ;
            const SampleValue* const from  = reinterpret_cast<const SampleValue*>(src.data() + i);
            SampleValue* const       e     = reinterpret_cast<SampleValue*>(even);
            SampleValue* const       o     = reinterpret_cast<SampleValue*>(toOdd);
            std::size_t              k     = 0UZ;
            for (; k + kPairs <= pairs; k += kPairs) {
                std::array<SampleValue, kSplit> blockEven;
                std::array<SampleValue, kSplit> blockOdd;
                for (std::size_t q = 0UZ; q < kPairs; ++q) {
                    for (std::size_t l = 0UZ; l < kLanes; ++l) {
                        blockEven[kLanes * q + l] = from[2UZ * kLanes * (k + q) + l];
                        blockOdd[kLanes * q + l]  = from[2UZ * kLanes * (k + q) + kLanes + l];
                    }
                }
                std::ranges::copy(blockEven, e + kLanes * k);
                std::ranges::copy(blockOdd, o + kLanes * k);
            }
            for (; k < pairs; ++k) {
                even[k]  = src[i + 2UZ * k];
                toOdd[k] = src[i + 2UZ * k + 1UZ];
            }
            if (i + 2UZ * pairs < src.size()) {
                even[pairs] = src[i + 2UZ * pairs];
            }
        }
    };

    /// @brief `y[j] += c * x[j]` for @p m samples, through a local block of `kCenterBlock` sample values and out of line,
    /// both for the reasons at fill().
    GR_HALFBAND_NOINLINE static void addCenter(float c, const T* x, T* y, std::size_t m) noexcept {
        constexpr std::size_t kLanes = detail::PolyphaseTraits<T, float>::kSampleLanes;
        const SampleValue*    from   = reinterpret_cast<const SampleValue*>(x);
        SampleValue*          to     = reinterpret_cast<SampleValue*>(y);
        const std::size_t     n      = kLanes * m;
        std::size_t           v      = 0UZ;
        for (; v + kCenterBlock <= n; v += kCenterBlock) {
            std::array<SampleValue, kCenterBlock> block;
            std::copy_n(from + v, kCenterBlock, block.begin());
            for (std::size_t q = 0UZ; q < kCenterBlock; ++q) {
                to[v + q] += c * block[q];
            }
        }
        for (; v < n; ++v) {
            to[v] += c * from[v];
        }
    }

    /// @brief A stage's input as its two phases: each runs from the front of its buffer to `endEven` or `endOdd`, and the
    /// buffer beyond is room for the next push.
    struct Phases {
        std::vector<T> even;
        std::vector<T> odd;
        std::size_t    endEven = 0UZ;
        std::size_t    endOdd  = 0UZ;
        std::size_t    parity  = 0UZ; /// the phase the next sample takes
    };

    /// @brief Run every stage over the samples its phases hold and append what the last one makes to @p out.
    void runStages(std::vector<T>& out) {
        const std::size_t n = _stage.size();
        for (std::size_t s = 0UZ; s < n; ++s) {
            const Stage& h = _stage[s];
            Phases&      x = _in[s];

            std::size_t made = 0UZ;
            if (x.endEven > h.maxEven && x.endOdd > h.maxOdd) {
                made = std::min(x.endEven - h.maxEven, x.endOdd - h.maxOdd);
            }
            if (made == 0UZ) { // nothing to make, and a stage not yet handed a sample has no buffer to point into
                continue;
            }

            const T*    along  = (h.bulkOnOdd ? x.odd : x.even).data();
            const T*    single = (h.bulkOnOdd ? x.even : x.odd).data() + h.centerAt;
            const float center = h.center;

            // A stage works in blocks small enough to stay in the first-level cache from its dot
            // products to its last write. The last stage writes its outputs in place; every other
            // stage splits each block into the next stage's phases. A block of even length starts
            // both phases a whole number of samples further on.
            const bool        last = s + 1UZ == n;
            const std::size_t at   = out.size();
            Room              dst;
            if (last) {
                out.resize(at + made);
            } else {
                dst = room(s + 1UZ, made);
            }
            for (std::size_t j0 = 0UZ; j0 < made; j0 += kBlock) {
                const std::size_t m    = std::min(kBlock, made - j0);
                T*                sums = last ? out.data() + at + j0 : _sums.data();
                dotStrided(h.bulk, 0UZ, reinterpret_cast<const SampleValue*>(along + j0), 1UZ, m, sums);
                addCenter(center, single + j0, sums, m);
                if (!last) {
                    Room{dst.even + j0 / 2UZ, dst.odd + j0 / 2UZ, dst.first}.fill(std::span<const T>(sums, m));
                }
            }

            // Output j reads both phases from offset j, so one output consumes one sample of
            // each, and the samples left move to the front of their buffers.
            std::copy(x.even.begin() + static_cast<std::ptrdiff_t>(made), x.even.begin() + static_cast<std::ptrdiff_t>(x.endEven), x.even.begin());
            std::copy(x.odd.begin() + static_cast<std::ptrdiff_t>(made), x.odd.begin() + static_cast<std::ptrdiff_t>(x.endOdd), x.odd.begin());
            x.endEven -= made;
            x.endOdd -= made;
        }
    }

    /// @brief Room for @p n more samples at stage @p s. The buffers keep their size from call to call and grow
    /// only for a piece longer than any before it.
    Room room(std::size_t s, std::size_t n) {
        Phases&           p     = _in[s];
        const std::size_t nEven = (p.parity == 0UZ) ? (n + 1UZ) / 2UZ : n / 2UZ;
        const std::size_t nOdd  = n - nEven;
        if (p.endEven + nEven > p.even.size() || p.endOdd + nOdd > p.odd.size()) {
            const std::size_t need = std::max(p.endEven + nEven, p.endOdd + nOdd);
            p.even.resize(need);
            p.odd.resize(need);
        }
        const Room r{p.even.data() + p.endEven, p.odd.data() + p.endOdd, p.parity};
        p.endEven += nEven;
        p.endOdd += nOdd;
        p.parity = (p.parity + n) % 2UZ;
        return r;
    }

    std::vector<Stage>           _stage;
    std::vector<Phases>          _in;
    static constexpr std::size_t kInput       = 8192UZ / sizeof(T);     /// the input samples every stage runs on before the next are taken
    static constexpr std::size_t kBlock       = 512UZ;                  /// the outputs a stage computes at a time, even
    static constexpr std::size_t kSplit       = 32UZ;                   /// the sample values a phase split takes into each phase at a time
    static constexpr std::size_t kCenterBlock = 64UZ;                   /// the sample values the center tap takes at a time
    std::vector<T>               _sums        = std::vector<T>(kBlock); /// a block's outputs
};

} // namespace gr::filter

#undef GR_HALFBAND_NOINLINE

#endif // GNURADIO_HALFBAND_CASCADE_HPP
