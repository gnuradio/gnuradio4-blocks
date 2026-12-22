#ifndef GNURADIO_ALGORITHM_FEC_CONVOLUTIONAL_HPP
#define GNURADIO_ALGORITHM_FEC_CONVOLUTIONAL_HPP

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include <gnuradio-4.0/meta/Attributes.hpp>

#include <vir/simd.h>

/**
 * Non-recursive, non-systematic convolutional codes of rate 1/n, with a terminated
 * maximum-likelihood Viterbi decoder.
 *
 * A code is a constraint length K, three through nine, and n generator polynomials, two through
 * four of them, each K bits wide and conventionally spelled in octal. Polynomial bit i, counting
 * from the least significant, taps the input delayed by i steps: bit 0 is the current input bit
 * and bit K-1 the oldest the shift register holds. One input step emits one bit per polynomial,
 * in the order the polynomials are given.
 *
 * That convention has an anchor which needs no implementation to check against. Drive the encoder
 * with a single one followed by zeros and step i emits bit i of each polynomial, so the impulse
 * response read least significant bit first is the polynomials themselves. This is what a
 * generator polynomial means, and it is the property against which a code's spelling can be
 * checked against any published statement of a standard code.
 *
 * Frames are terminated. The encoder appends K-1 zero bits after the information, so k
 * information bits become (k + K - 1) * n coded bits and the trellis both starts and ends in the
 * zero state. One record is one such frame, which is what makes the decode exact: the decoder
 * holds the whole trellis and tracks back from the state termination guarantees, so its answer is
 * the maximum-likelihood path over the frame rather than the survivor of a truncated window.
 *
 * The decoder takes a hard-decision word of bit items or a soft-decision word of one float per
 * coded bit, the sign carrying the bit and the magnitude the confidence. Its branch metric is the
 * correlation sum of the inputs, scaled to integers by the frame's own level. A demodulator hands
 * over whatever amplitude it has without a normalization step or a quantization table.
 *
 * A Viterbi decoder always answers. The trellis has a best path through any received word, so
 * there is no validity signal to report and nothing is refused. What the result carries instead
 * is the distance between the received word and the winning path re-encoded, which is the
 * decoder's own account, in bits, of what the channel did.
 */
namespace gr::fec {

/// Constraint lengths the code family accepts. Below three there is no code; above nine the
/// trellis grows past what the exhaustive checks beside this header can afford to sweep.
inline constexpr std::size_t kConvMinConstraintLength = 3UZ;
inline constexpr std::size_t kConvMaxConstraintLength = 9UZ;

/// Generator counts the code family accepts, which are the rates 1/2 through 1/4.
inline constexpr std::size_t kConvMinPolynomials = 2UZ;
inline constexpr std::size_t kConvMaxPolynomials = 4UZ;

/**
 * A code: its constraint length and its generator polynomials.
 *
 * Build one through `configure`, which is where the family's limits are enforced. A code whose
 * `configure` refused is left unconfigured rather than half built, so a caller that ignores the
 * answer encodes nothing rather than encoding under a code nobody named.
 */
struct ConvolutionalCode {
    std::size_t                                    constraintLength = 0UZ; ///< K, the register's width in input bits
    std::size_t                                    polynomialCount  = 0UZ; ///< n, the coded bits one input step emits
    std::array<std::uint32_t, kConvMaxPolynomials> polynomials{};          ///< the generators, in output order
    std::uint32_t                                  outputInversion = 0U;   ///< bit j set: output j is emitted complemented

    /// Accept @p length and @p generators as a code, or refuse them and leave this unconfigured.
    ///
    /// A generator wider than K bits taps a delay the register does not hold, a zero generator
    /// emits a constant output that carries nothing, and two equal generators emit the same bit
    /// twice for a rate the code does not have. None of the three is a code, so each is refused
    /// here rather than left to produce an answer that looks like one.
    ///
    /// @p inversion complements the named outputs on their way out. It is one exclusive-or in one
    /// function, applied identically at both ends, so the trellis keeps its shape and the code
    /// keeps its distance properties; a mask naming an output the code does not have is refused,
    /// because it describes a rate this is not.
    [[nodiscard]] constexpr bool configure(std::size_t length, std::span<const std::uint32_t> generators, std::uint32_t inversion = 0U) noexcept {
        constraintLength = 0UZ;
        polynomialCount  = 0UZ;
        polynomials      = {};
        outputInversion  = 0U;

        if (length < kConvMinConstraintLength || length > kConvMaxConstraintLength) {
            return false;
        }
        if (generators.size() < kConvMinPolynomials || generators.size() > kConvMaxPolynomials) {
            return false;
        }
        const std::uint32_t past = std::uint32_t{1U} << length;
        for (std::size_t i = 0UZ; i < generators.size(); ++i) {
            if (generators[i] == 0U || generators[i] >= past) {
                return false;
            }
            for (std::size_t j = 0UZ; j < i; ++j) {
                if (generators[i] == generators[j]) {
                    return false;
                }
            }
        }
        if ((inversion >> generators.size()) != 0U) {
            return false;
        }

        constraintLength = length;
        polynomialCount  = generators.size();
        outputInversion  = inversion;
        std::copy(generators.begin(), generators.end(), polynomials.begin());
        return true;
    }

    [[nodiscard]] constexpr bool configured() const noexcept { return constraintLength != 0UZ; }

    /// Trellis states, one per pattern of the K-1 input bits the register remembers.
    [[nodiscard]] constexpr std::size_t states() const noexcept { return configured() ? (1UZ << (constraintLength - 1UZ)) : 0UZ; }
};

/// The coded bits one step emits from @p state and @p input, output j in bit j.
///
/// The state holds the K-1 previous input bits, its bit j the input delayed j+1 steps, so the
/// window the polynomials tap is the current bit with the state above it.
[[nodiscard]] inline constexpr std::uint32_t convolutionalBranch(const ConvolutionalCode& code, std::uint32_t state, std::uint32_t input) noexcept {
    const std::uint32_t window = (state << 1U) | (input & 1U);

    std::uint32_t coded = 0U;
    for (std::size_t j = 0UZ; j < code.polynomialCount; ++j) {
        coded |= static_cast<std::uint32_t>(std::popcount(code.polynomials[j] & window) & 1) << j;
    }
    return coded ^ (code.outputInversion & ((std::uint32_t{1U} << code.polynomialCount) - 1U));
}

/// The state @p input leaves the register in, coming from @p state.
[[nodiscard]] inline constexpr std::uint32_t convolutionalNextState(const ConvolutionalCode& code, std::uint32_t state, std::uint32_t input) noexcept {
    const std::uint32_t mask = static_cast<std::uint32_t>(code.states() - 1UZ);
    return ((state << 1U) | (input & 1U)) & mask;
}

/// Coded bits a terminated frame of @p infoBits information bits occupies.
[[nodiscard]] inline constexpr std::size_t convolutionalEncodedBits(const ConvolutionalCode& code, std::size_t infoBits) noexcept { return code.configured() ? (infoBits + code.constraintLength - 1UZ) * code.polynomialCount : 0UZ; }

/**
 * @brief How a decoded record's ends are treated.
 *
 * `terminated` is a frame: the encoder appended `K-1` zero tail bits, the trellis starts and ends
 * in the zero state, and the tail is removed from the information. `open` is a record cut out of a
 * continuous convolutional stream: no state is known at either end unless a caller supplies the
 * initial one, the traceback starts from the best-metric final state, and every step carries an
 * information bit. The last `K-1` information bits of an open decode are decided without the
 * future that would resolve them, so a caller that needs them reliable extracts `K-1` steps past
 * its payload and discards them.
 */
enum class ConvTermination : std::uint8_t { terminated, open };

/// Information bits a frame of @p codedBits coded bits carries under @p termination, or zero when
/// that length is not a frame. Terminated: a nonzero multiple of n holding the K-1 tail steps plus
/// at least one information step. Open: any nonzero multiple of n, every step an information bit.
[[nodiscard]] inline constexpr std::size_t convolutionalInfoBits(const ConvolutionalCode& code, std::size_t codedBits, ConvTermination termination) noexcept {
    if (!code.configured() || codedBits == 0UZ || codedBits % code.polynomialCount != 0UZ) {
        return 0UZ;
    }
    const std::size_t steps = codedBits / code.polynomialCount;
    if (termination == ConvTermination::open) {
        return steps;
    }
    return steps < code.constraintLength ? 0UZ : steps - (code.constraintLength - 1UZ);
}

/// Information bits a terminated frame of @p codedBits coded bits carries, or zero when that
/// length is not a frame: it must be a nonzero multiple of n and hold at least the K-1 tail steps
/// plus one information step.
[[nodiscard]] inline constexpr std::size_t convolutionalInfoBits(const ConvolutionalCode& code, std::size_t codedBits) noexcept { return convolutionalInfoBits(code, codedBits, ConvTermination::terminated); }

/// Encode @p info as one terminated frame into @p out, one bit per item with the low bit
/// significant, and answer the coded bits written.
///
/// The K-1 zero bits that return the register to the zero state are appended here rather than
/// left to the caller, because they are what makes the frame a frame and the decode exact.
/// Nothing is written and zero is answered when the code is unconfigured or @p out is too short
/// for the frame `convolutionalEncodedBits` names.
inline std::size_t convolutionalEncode(const ConvolutionalCode& code, std::span<const std::uint8_t> info, std::span<std::uint8_t> out) noexcept {
    const std::size_t coded = convolutionalEncodedBits(code, info.size());
    if (coded == 0UZ || out.size() < coded) {
        return 0UZ;
    }

    const std::size_t steps = info.size() + code.constraintLength - 1UZ;
    std::uint32_t     state = 0U;
    for (std::size_t t = 0UZ; t < steps; ++t) {
        const std::uint32_t input = (t < info.size()) ? (info[t] & 1U) : 0U;
        const std::uint32_t word  = convolutionalBranch(code, state, input);
        for (std::size_t j = 0UZ; j < code.polynomialCount; ++j) {
            out[t * code.polynomialCount + j] = static_cast<std::uint8_t>((word >> j) & 1U);
        }
        state = convolutionalNextState(code, state, input);
    }
    return coded;
}

/// What a decode reports. There is no validity flag, because a Viterbi decode has no refusal.
struct ViterbiResult {
    std::size_t distance = 0UZ;  ///< bits between the received word, sign-sliced when soft, and the winning path re-encoded
    float       metric   = 0.0F; ///< the winning path's accumulated branch metric: a Hamming distance when hard, a correlation of the quantized values, in the input's units, when soft
};

namespace detail {

/// Trellis steps between two normalizations of the path metrics, and the decisions one survivor word holds. It is at
/// least the K-1 steps after which every state has been reached from the initial one.
inline constexpr std::size_t kViterbiBlock = 8UZ;
static_assert(kViterbiBlock >= kConvMaxConstraintLength - 1UZ);

/// The metric spread of a code's states in units of a quantized value: a state is K-1 steps from any other, and a step
/// moves a path by at most one unit per coded bit in either direction.
[[nodiscard]] constexpr std::size_t viterbiSpread(std::size_t length, std::size_t outputs) noexcept { return 2UZ * (length - 1UZ) * outputs; }

/// The largest quantized magnitude whose path metrics stay inside 16 bits over a block of steps.
[[nodiscard]] constexpr std::int16_t viterbiFullScale(std::size_t length, std::size_t outputs) noexcept { return static_cast<std::int16_t>(32766UZ / (viterbiSpread(length, outputs) + kViterbiBlock * outputs)); }

#if !defined(_MSC_VER) || defined(__clang__)
/// @brief `kLanes` 16-bit integers in the compiler's vector type. The type has a template of its own because GCC 14
/// drops the attribute from an alias that depends on a parameter of the template it is used in.
template<std::size_t kLanes>
struct ViterbiLanes {
    using Vector [[gnu::vector_size(kLanes * sizeof(std::int16_t))]] = std::int16_t;
};
#endif

/**
 * @brief The path metrics of a code's states and the survivors of the current block of steps.
 *
 * State `s` is entered by input `s & 1` from the states `s >> 1` and `(s >> 1) + kHalf`, and keeps the cheaper of the two
 * branches. A branch costs the sum of a step's received values under its row of signs. The rows of an output lie in the
 * order lower predecessor under input 0 and 1, upper predecessor under input 0 and 1. Where every generator taps both
 * ends of the register, the second and third row are the first negated and the fourth equals it, which `kComplementary`
 * states. The survivors are held apart by input until a block ends.
 */
#if !defined(_MSC_VER) || defined(__clang__)
template<std::size_t kStates, std::size_t kOutputs, bool kComplementary>
struct ViterbiTrellis {
    static constexpr std::size_t kHalf    = kStates / 2UZ;
    static constexpr std::size_t kLanes   = std::min(kHalf, std::clamp(vir::stdx::native_simd<std::int16_t>::size(), 8UZ, 16UZ));
    static constexpr std::size_t kVectors = kHalf / kLanes;

    using Lanes = typename ViterbiLanes<kLanes>::Vector;
    static_assert(sizeof(std::array<Lanes, 2UZ * kVectors>) == kStates * sizeof(std::int16_t));

    std::array<Lanes, 2UZ * kVectors> metric;
    std::array<Lanes, 2UZ * kVectors> chosen{};

    GR_ALWAYS_INLINE explicit ViterbiTrellis(const std::array<std::int16_t, kStates>& start) noexcept { __builtin_memcpy(&metric, &start, sizeof(metric)); }

    [[nodiscard]] GR_ALWAYS_INLINE std::array<std::int16_t, kStates> metrics() const noexcept {
        std::array<std::int16_t, kStates> all;
        __builtin_memcpy(&all, &metric, sizeof(all));
        return all;
    }

    /// @brief Advance by @p count steps of @p received values, two at a time so that the metrics change places uncopied.
    GR_ALWAYS_INLINE void advance(const std::int16_t* received, std::size_t count, const std::int16_t* signs) noexcept {
        std::array<Lanes, 2UZ * kVectors> next;
        for (; count >= 2UZ; count -= 2UZ) {
            step(received, signs, metric, next);
            step(received + kOutputs, signs, next, metric);
            received += 2UZ * kOutputs;
        }
        if (count != 0UZ) {
            step(received, signs, metric, next);
            metric = next;
        }
    }

    /// @brief Subtract the zero state's metric from every state's, and answer it.
    GR_ALWAYS_INLINE std::int16_t normalize() noexcept {
        const std::int16_t reference = metric[0UZ][0];
        for (Lanes& lanes : metric) {
            lanes -= reference;
        }
        return reference;
    }

    /// @brief End a block: write its survivors in state order, shifted left by @p shift.
    GR_ALWAYS_INLINE void finishBlock(int shift, std::uint16_t* survivors) noexcept {
        for (std::size_t v = 0UZ; v < kVectors; ++v) {
            chosen[v] <<= shift;
            chosen[kVectors + v] <<= shift;
            std::array<Lanes, 2UZ> ordered;
            interleave(chosen[v], chosen[kVectors + v], ordered[0UZ], ordered[1UZ], std::make_index_sequence<kLanes>{});
            __builtin_memcpy(survivors + 2UZ * v * kLanes, &ordered, sizeof(ordered));
        }
        chosen = {};
    }

private:
    GR_ALWAYS_INLINE void step(const std::int16_t* received, const std::int16_t* signs, const std::array<Lanes, 2UZ * kVectors>& from, std::array<Lanes, 2UZ * kVectors>& to) noexcept {
        std::array<Lanes, kOutputs> values;
        for (std::size_t j = 0UZ; j < kOutputs; ++j) {
            values[j] = Lanes{} + received[j];
        }
        [&]<std::size_t... v>(std::index_sequence<v...>) { (select<v>(values, signs, from, to), ...); }(std::make_index_sequence<kVectors>{});
    }

    template<std::size_t v>
    GR_ALWAYS_INLINE void select(const std::array<Lanes, kOutputs>& values, const std::int16_t* signs, const std::array<Lanes, 2UZ * kVectors>& from, std::array<Lanes, 2UZ * kVectors>& to) noexcept {
        std::array<Lanes, 2UZ> lower{from[v], from[v]};
        std::array<Lanes, 2UZ> upper{from[kVectors + v], from[kVectors + v]};
        if constexpr (kComplementary) {
            Lanes cost{};
            addCost<v, 0UZ>(cost, values, signs);
            lower[0UZ] += cost;
            lower[1UZ] -= cost;
            upper[0UZ] -= cost;
            upper[1UZ] += cost;
        } else {
            addCost<v, 0UZ>(lower[0UZ], values, signs);
            addCost<v, 1UZ>(lower[1UZ], values, signs);
            addCost<v, 2UZ>(upper[0UZ], values, signs);
            addCost<v, 3UZ>(upper[1UZ], values, signs);
        }
        const Lanes even = upper[0UZ] < lower[0UZ]; // -1 in a lane whose upper predecessor wins
        const Lanes odd  = upper[1UZ] < lower[1UZ];
        shiftIn(chosen[v], even);
        shiftIn(chosen[kVectors + v], odd);
        const Lanes bestEven = even ? upper[0UZ] : lower[0UZ];
        const Lanes bestOdd  = odd ? upper[1UZ] : lower[1UZ];
        interleave(bestEven, bestOdd, to[2UZ * v], to[2UZ * v + 1UZ], std::make_index_sequence<kLanes>{});
    }

    template<std::size_t v, std::size_t kBranch>
    GR_ALWAYS_INLINE static void addCost(Lanes& sum, const std::array<Lanes, kOutputs>& values, const std::int16_t* signs) noexcept {
        for (std::size_t j = 0UZ; j < kOutputs; ++j) {
            Lanes sign;
            __builtin_memcpy(&sign, signs + (j * 4UZ + kBranch) * kHalf + v * kLanes, sizeof(sign));
            sum += values[j] * sign;
        }
    }

    GR_ALWAYS_INLINE static void shiftIn(Lanes& bits, const Lanes& upperWins) noexcept { bits = bits + bits - upperWins; }

    template<std::size_t... i>
    GR_ALWAYS_INLINE static void interleave(const Lanes& even, const Lanes& odd, Lanes& low, Lanes& high, std::index_sequence<i...>) noexcept {
        low  = __builtin_shufflevector(even, odd, (i / 2UZ + (i % 2UZ) * kLanes)...);
        high = __builtin_shufflevector(even, odd, (kLanes / 2UZ + i / 2UZ + (i % 2UZ) * kLanes)...);
    }
};
#else
template<std::size_t kStates, std::size_t kOutputs, bool kComplementary>
struct ViterbiTrellis {
    static constexpr std::size_t kHalf = kStates / 2UZ;

    std::array<std::int16_t, kStates>  metric;
    std::array<std::uint16_t, kStates> chosen{};

    explicit ViterbiTrellis(const std::array<std::int16_t, kStates>& start) noexcept : metric(start) {}

    [[nodiscard]] std::array<std::int16_t, kStates> metrics() const noexcept { return metric; }

    void advance(const std::int16_t* received, std::size_t count, const std::int16_t* signs) noexcept {
        for (; count > 0UZ; --count, received += kOutputs) {
            const std::array<std::int16_t, kStates> from = metric;
            for (std::size_t s = 0UZ; s < kStates; ++s) {
                const std::size_t input = s & 1UZ;
                const std::size_t k     = s >> 1U;
                int               lower = from[k];
                int               upper = from[kHalf + k];
                for (std::size_t j = 0UZ; j < kOutputs; ++j) {
                    lower += received[j] * signs[(j * 4UZ + input) * kHalf + k];
                    upper += received[j] * signs[(j * 4UZ + 2UZ + input) * kHalf + k];
                }
                const bool upperWins = upper < lower;
                metric[s]            = static_cast<std::int16_t>(upperWins ? upper : lower);
                chosen[s]            = static_cast<std::uint16_t>(2U * chosen[s] + (upperWins ? 1U : 0U));
            }
        }
    }

    std::int16_t normalize() noexcept {
        const std::int16_t reference = metric[0UZ];
        for (std::int16_t& value : metric) {
            value = static_cast<std::int16_t>(value - reference);
        }
        return reference;
    }

    void finishBlock(int shift, std::uint16_t* survivors) noexcept {
        for (std::size_t s = 0UZ; s < kStates; ++s) {
            survivors[s] = static_cast<std::uint16_t>(chosen[s] << shift);
        }
        chosen = {};
    }
};
#endif

} // namespace detail

/**
 * A whole-frame maximum-likelihood decoder for one code.
 *
 * The decoder owns its working storage: the branch tables, the quantized received word and the
 * survivor decisions of every step. It grows them to the longest frame it has been asked for, so
 * a chain that settles on a frame length stops allocating after its first record.
 *
 * The trellis is walked forward over every step of the frame, each state keeping the better of
 * its two incoming branches. Under `terminated` the traceback starts from the zero state because
 * termination guarantees the transmitted path ended there; under `open` it starts from the
 * best-metric final state, the ends being unknown for a record cut out of a continuous stream.
 * No survivor window is applied and no truncation depth is chosen: the whole frame is in hand,
 * so the path traced back is the maximum-likelihood path over it rather than an approximation
 * of one. An open decode's trellis converges after roughly `5K` input steps from no start
 * knowledge, and its last `K-1` information bits lack the future that would resolve them — the
 * two ends a caller sizes its record around.
 *
 * Path metrics are 16-bit integers at every constraint length and rate. Hard decisions are exact in
 * them. A soft frame is scaled so that its largest magnitude becomes 341 to 1365 units, 819 for
 * constraint length 7 at rate 1/2. A value under half a unit counts as an erasure. Magnitudes above
 * 32 times the frame's mean are limited to that value first, so that a few impulses do not take the
 * resolution from the rest. The limit takes effect only in a frame well over 32 values long: in a
 * shorter one, a value far above the rest can turn the rest into erasures. One scale serves the
 * whole frame. At constraint length 7 and rate 1/2, a level that falls over the frame by 40 dB costs
 * 0.01 dB, by 50 dB 0.2 dB and by 60 dB 2 dB.
 *
 * Both entry points want the information span the frame carries, exactly the length
 * `convolutionalInfoBits` names for the received length. A pair of spans that do not describe a
 * frame of this code is answered with a zero result and nothing written, which is the same
 * refusal `convolutionalEncode` makes and for the same reason.
 */
class ViterbiDecoder {
public:
    ViterbiDecoder() = default;
    explicit ViterbiDecoder(const ConvolutionalCode& code) { configure(code); }

    /// Take @p code, sizing the branch tables for it. An unconfigured code, or an
    /// `initialState` naming a state the code does not have, leaves the decoder unconfigured and
    /// every decode then answers a zero result. `initialState` is meaningful under `open` only:
    /// a terminated frame's initial state is the zero state by construction.
    bool configure(const ConvolutionalCode& code, ConvTermination termination = ConvTermination::terminated, std::optional<std::uint32_t> initialState = std::nullopt) {
        _code         = {};
        _termination  = ConvTermination::terminated;
        _initialState = std::nullopt;
        if (!code.configured()) {
            return false;
        }
        if (initialState.has_value() && *initialState >= code.states()) {
            return false;
        }

        _code         = code;
        _termination  = termination;
        _initialState = termination == ConvTermination::open ? initialState : std::nullopt;

        const std::size_t states = code.states();
        const std::size_t half   = states / 2UZ;
        _outputs.resize(2UZ * states);
        for (std::size_t window = 0UZ; window < _outputs.size(); ++window) {
            _outputs[window] = static_cast<std::uint8_t>(convolutionalBranch(_code, static_cast<std::uint32_t>(window >> 1U), static_cast<std::uint32_t>(window & 1UZ)));
        }

        const std::uint32_t ends = std::uint32_t{1U} | static_cast<std::uint32_t>(states);
        _complementary           = std::ranges::all_of(std::span(_code.polynomials).first(_code.polynomialCount), [ends](std::uint32_t polynomial) { return (polynomial & ends) == ends; });

        _signs.resize(_code.polynomialCount * 4UZ * half);
        for (std::size_t j = 0UZ; j < _code.polynomialCount; ++j) {
            for (std::size_t branch = 0UZ; branch < 4UZ; ++branch) {
                for (std::size_t k = 0UZ; k < half; ++k) {
                    const std::size_t window              = ((branch >> 1U) * states) | (k << 1U) | (branch & 1UZ);
                    _signs[(j * 4UZ + branch) * half + k] = ((_outputs[window] >> j) & 1U) != 0U ? std::int16_t{-1} : std::int16_t{1};
                }
            }
        }
        return true;
    }

    [[nodiscard]] const ConvolutionalCode& code() const noexcept { return _code; }
    [[nodiscard]] ConvTermination          termination() const noexcept { return _termination; }

    /// Decode a received word of bit items, the low bit of each item significant.
    [[nodiscard]] ViterbiResult decodeHard(std::span<const std::uint8_t> received, std::span<std::uint8_t> info) {
        if (!prepare(received.size(), info.size())) {
            return {};
        }
        std::ranges::transform(received, _quantized.begin(), [](std::uint8_t item) { return static_cast<std::int16_t>(2 * (item & 1) - 1); });

        const Decoded decoded = decode(received.size(), info, [&received](std::size_t i) { return received[i] & 1U; });
        return {decoded.distance, static_cast<float>(decoded.distance)};
    }

    /// Decode a received word of one float per coded bit, positive carrying a one and the
    /// magnitude the confidence, zero a pure erasure.
    [[nodiscard]] ViterbiResult decodeSoft(std::span<const float> received, std::span<std::uint8_t> info) {
        if (!prepare(received.size(), info.size())) {
            return {};
        }
        const double  unit    = quantize(received);
        const Decoded decoded = decode(received.size(), info, [&received](std::size_t i) { return static_cast<std::uint32_t>(received[i] > 0.0F); });
        return {decoded.distance, static_cast<float>(-static_cast<double>(decoded.cost) * unit)};
    }

private:
    struct PathEnd {
        std::size_t  state;
        std::int64_t cost; ///< of the path ending there, in quantized units
    };
    struct Decoded {
        std::int64_t cost;
        std::size_t  distance;
    };

    /// Check the spans against the code and size the working storage for the frame. False when the
    /// spans are not a frame of this code.
    [[nodiscard]] bool prepare(std::size_t codedBits, std::size_t infoBits) {
        const std::size_t carried = convolutionalInfoBits(_code, codedBits, _termination);
        if (carried == 0UZ || carried != infoBits) {
            return false;
        }
        const std::size_t blocks = (codedBits / _code.polynomialCount + detail::kViterbiBlock - 1UZ) / detail::kViterbiBlock;
        if (_quantized.size() < codedBits) {
            _quantized.resize(codedBits);
        }
        if (_survivors.size() < blocks * _code.states()) {
            _survivors.resize(blocks * _code.states());
        }
        return true;
    }

    static constexpr std::size_t kChunk = 16UZ; ///< values the loops over the soft input take at a time

    /// A frame whose peak is below `kFaintPeak` is multiplied by `kRaise` before it is measured and quantized. The unit
    /// of such a frame may be subnormal, and the scale may exceed the largest float.
    static constexpr float kFaintPeak = 0x1p-100F;
    static constexpr float kRaise     = 0x1p120F;

    template<bool kRaised>
    [[nodiscard]] GR_ALWAYS_INLINE static float raised(float value) noexcept {
        if constexpr (kRaised) {
            return value * kRaise;
        } else {
            return value;
        }
    }

    struct Level {
        float peak;
        float mean;
    };

    /// The largest and the mean magnitude of @p values, each limited to @p limit.
    template<bool kRaised>
    [[nodiscard]] static Level level(std::span<const float> values, float limit) noexcept {
        std::array<float, kChunk> peak{};
        std::array<float, kChunk> sum{};
        const auto                add = [&peak, &sum, limit] GR_LAMBDA_ALWAYS_INLINE(const float* x) {
            for (std::size_t i = 0UZ; i < kChunk; ++i) {
                const float magnitude = std::abs(raised<kRaised>(x[i]));
                const float limited   = magnitude < limit ? magnitude : limit;
                peak[i]               = peak[i] < limited ? limited : peak[i];
                sum[i] += limited;
            }
        };
        std::size_t i = 0UZ;
        for (; i + kChunk <= values.size(); i += kChunk) {
            add(values.data() + i);
        }
        std::array<float, kChunk> rest{};
        std::copy(values.begin() + static_cast<std::ptrdiff_t>(i), values.end(), rest.begin());
        add(rest.data());
        return {std::ranges::max(peak), std::accumulate(sum.begin(), sum.end(), 0.0F) / static_cast<float>(values.size())};
    }

    /// Quantize @p received against its largest magnitude, and answer the input value of one unit.
    template<bool kRaised = false>
    [[nodiscard]] double quantize(std::span<const float> received) noexcept {
        constexpr float kPeakToMean = 32.0F; // far above the peak of a noisy signal, or of one with most bits punctured
        Level           found       = level<kRaised>(received, std::numeric_limits<float>::max());
        for (std::size_t pass = 0UZ; pass < 4UZ && found.peak > kPeakToMean * found.mean; ++pass) {
            found = level<kRaised>(received, kPeakToMean * found.mean);
        }
        if constexpr (!kRaised) {
            if (found.peak < kFaintPeak) {
                return quantize<true>(received) / static_cast<double>(kRaise);
            }
        }
        const float fullScale = static_cast<float>(detail::viterbiFullScale(_code.constraintLength, _code.polynomialCount));
        const float scale     = found.peak > 0.0F ? fullScale / found.peak : 0.0F;
        const auto  convert   = [scale, fullScale] GR_LAMBDA_ALWAYS_INLINE(const float* __restrict x, std::int16_t* __restrict q) {
            for (std::size_t i = 0UZ; i < kChunk; ++i) {
                const float scaled = raised<kRaised>(x[i]) * scale;
                const float above  = scaled > -fullScale ? scaled : -fullScale;
                const float within = above < fullScale ? above : fullScale;
                q[i]               = static_cast<std::int16_t>(static_cast<std::int32_t>(within + (fullScale + 0.5F)) - static_cast<std::int32_t>(fullScale));
            }
        };
        std::size_t i = 0UZ;
        for (; i + kChunk <= received.size(); i += kChunk) {
            convert(received.data() + i, _quantized.data() + i);
        }
        std::array<float, kChunk>        rest{};
        std::array<std::int16_t, kChunk> tail{};
        std::copy(received.begin() + static_cast<std::ptrdiff_t>(i), received.end(), rest.begin());
        convert(rest.data(), tail.data());
        std::copy_n(tail.begin(), received.size() - i, _quantized.begin() + static_cast<std::ptrdiff_t>(i));
        return static_cast<double>(found.peak / fullScale);
    }

    /// Decode the word in `_quantized` into @p info. @p receivedBit answers the bit a coded position was received as,
    /// which the distance is counted against.
    template<typename FBit>
    [[nodiscard]] Decoded decode(std::size_t codedBits, std::span<std::uint8_t> info, FBit&& receivedBit) noexcept {
        const std::size_t steps = codedBits / _code.polynomialCount;
        const auto        run   = [&]<std::size_t K, std::size_t kOutputs>() {
            const PathEnd end = _complementary ? runTrellis<K, kOutputs, true>(steps) : runTrellis<K, kOutputs, false>(steps);
            return Decoded{end.cost, traceback<K, kOutputs>(steps, end.state, info, receivedBit)};
        };
        const auto withLength = [&]<std::size_t K>() {
            switch (_code.polynomialCount) {
            case 2UZ: return run.template operator()<K, 2UZ>();
            case 3UZ: return run.template operator()<K, 3UZ>();
            default: return run.template operator()<K, 4UZ>();
            }
        };
        switch (_code.constraintLength) {
        case 3UZ: return withLength.template operator()<3UZ>();
        case 4UZ: return withLength.template operator()<4UZ>();
        case 5UZ: return withLength.template operator()<5UZ>();
        case 6UZ: return withLength.template operator()<6UZ>();
        case 7UZ: return withLength.template operator()<7UZ>();
        case 8UZ: return withLength.template operator()<8UZ>();
        default: return withLength.template operator()<9UZ>();
        }
    }

    /// Walk the trellis forward, keeping one survivor per state and step, and answer the final state the traceback
    /// starts from: the zero state when terminated, the cheapest when open.
    template<std::size_t K, std::size_t kOutputs, bool kComplementary>
    [[nodiscard]] PathEnd runTrellis(std::size_t steps) noexcept {
        constexpr std::size_t  kStates      = 1UZ << (K - 1UZ);
        constexpr std::int16_t kUnreachable = static_cast<std::int16_t>(detail::viterbiSpread(K, kOutputs) * static_cast<std::size_t>(detail::viterbiFullScale(K, kOutputs)) + 1UZ);

        std::array<std::int16_t, kStates> start{};
        if (_termination == ConvTermination::terminated || _initialState.has_value()) {
            start.fill(kUnreachable);
            start[_initialState.value_or(0U)] = 0;
        }

        detail::ViterbiTrellis<kStates, kOutputs, kComplementary> trellis(start);

        const std::int16_t* received   = _quantized.data();
        const std::int16_t* signs      = _signs.data();
        std::uint16_t*      survivors  = _survivors.data();
        std::int64_t        normalized = 0;
        for (std::size_t first = 0UZ; first < steps; first += detail::kViterbiBlock) {
            const std::size_t count = std::min(steps - first, detail::kViterbiBlock);
            normalized += trellis.normalize(); // ahead of the steps: after fewer than K-1 the metrics may lie too far apart for it
            trellis.advance(received, count, signs);
            received += count * kOutputs;
            trellis.finishBlock(static_cast<int>(K - 2UZ), survivors);
            survivors += kStates;
        }

        const std::array<std::int16_t, kStates> metrics = trellis.metrics();
        const std::size_t                       state   = _termination == ConvTermination::terminated ? 0UZ : static_cast<std::size_t>(std::ranges::min_element(metrics) - metrics.begin());
        return {state, normalized + metrics[state]};
    }

    /// Walk the survivors back from @p state, writing the information bits, and answer the distance between the
    /// received word and the path being read out.
    template<std::size_t K, std::size_t kOutputs, typename FBit>
    [[nodiscard]] std::size_t traceback(std::size_t steps, std::size_t state, std::span<std::uint8_t> info, FBit&& receivedBit) const noexcept {
        constexpr std::size_t                    kStates = 1UZ << (K - 1UZ);
        constexpr std::array<std::uint8_t, 16UZ> kOnes{0, 1, 1, 2, 1, 2, 2, 3, 1, 2, 2, 3, 2, 3, 3, 4};

        const std::uint8_t* outputs  = _outputs.data();
        std::size_t         distance = 0UZ;
        std::size_t         t        = steps;
        while (t > 0UZ) {
            const std::size_t    first     = (t - 1UZ) / detail::kViterbiBlock * detail::kViterbiBlock;
            const std::uint16_t* survivors = _survivors.data() + first / detail::kViterbiBlock * kStates;
            for (std::uint32_t shift = 0U; t > first; ++shift) {
                --t;
                const std::size_t previous = (state >> 1U) | ((std::uint32_t{survivors[state]} >> shift) & (kStates / 2UZ));
                std::uint32_t     word     = 0U;
                for (std::size_t j = 0UZ; j < kOutputs; ++j) {
                    word |= receivedBit(t * kOutputs + j) << j;
                }
                distance += kOnes[outputs[(previous << 1U) | (state & 1UZ)] ^ word];
                if (t < info.size()) { // the last K-1 steps are the tail, which carries no information
                    info[t] = static_cast<std::uint8_t>(state & 1UZ);
                }
                state = previous;
            }
        }
        return distance;
    }

    ConvolutionalCode            _code{};
    ConvTermination              _termination   = ConvTermination::terminated;
    std::optional<std::uint32_t> _initialState  = std::nullopt; ///< Open only: where the stream's path is known to stand
    bool                         _complementary = false;        ///< every generator taps both ends of the register

    std::vector<std::uint8_t>  _outputs;   ///< branch outputs, indexed by the K bits the generators tap
    std::vector<std::int16_t>  _signs;     ///< a branch's cost per unit received, per output, branch kind and lower predecessor
    std::vector<std::int16_t>  _quantized; ///< the received word
    std::vector<std::uint16_t> _survivors; ///< per block of steps and state, the survivor bits, the latest step lowest
};

/**
 * @brief A named convolutional convention: a constraint length, its generators in this header's
 * spelling, and which outputs are complemented.
 *
 * **The spelling is the trap and it is why these names exist.** A standard writes a connection
 * vector with the current input bit at the **left** — CCSDS 131.0-B-5 3.3.1 (4) gives
 * `G1 = 1111001` and `G2 = 1011011`, octal `171` and `133`. This header reads a polynomial the other
 * way, bit 0 tapping the current input, so the same two vectors enter as their 7-bit reversals,
 * `1001111` and `1101101`, octal `0117` and `0155`. Entering `0171` and `0133` builds the
 * time-reversed code: it has the same distance spectrum and the same bit error rate, so every
 * performance test passes and the link does not decode. That is exactly the failure a name prevents,
 * and the anchor that catches it needs no implementation to check against — drive the encoder with
 * an isolated one and step `i` emits bit `i` of each polynomial, so the impulse response in time
 * order is the standard's own vectors, `1,1,1,1,0,0,1` on `G1` and `1,0,1,1,0,1,1` on `G2` before
 * the inversion 3.3.1 (5) applies to it.
 *
 * The four conventions differ only in which of the two symbols is emitted first and whether the
 * inversion is present. The two uninverted ones are not variants of the standard: a receiver may
 * already have flipped polarity in its demodulator or its soft mapping, and all four are in live
 * use. None of them is a default; each is selected by name.
 */
struct ConvolutionalConvention {
    std::string_view                               name;
    std::size_t                                    constraintLength;
    std::size_t                                    polynomialCount;
    std::array<std::uint32_t, kConvMaxPolynomials> polynomials;
    std::uint32_t                                  outputInversion;
};

/// The named conventions, in the order `conventionByName` reports when it does not find one.
inline constexpr std::array<ConvolutionalConvention, 4> kConvConventions{{
    {"ccsds", 7UZ, 2UZ, {0117U, 0155U, 0U, 0U}, 0b10U},           ///< 3.3.1: G1 first, G2 second with its output inverted
    {"ccsds_uninverted", 7UZ, 2UZ, {0117U, 0155U, 0U, 0U}, 0U},   ///< the same order with the inversion removed downstream
    {"nasa_dsn", 7UZ, 2UZ, {0155U, 0117U, 0U, 0U}, 0b01U},        ///< the inverted G2 symbol emitted first
    {"nasa_dsn_uninverted", 7UZ, 2UZ, {0155U, 0117U, 0U, 0U}, 0U} ///< that order with the inversion removed
}};

/// The convention @p name selects, or `nullptr` when there is none of that name.
[[nodiscard]] inline constexpr const ConvolutionalConvention* conventionByName(std::string_view name) noexcept {
    for (const ConvolutionalConvention& entry : kConvConventions) {
        if (entry.name == name) {
            return &entry;
        }
    }
    return nullptr;
}

/// Configure @p code as the named convention, or leave it unconfigured and answer false.
[[nodiscard]] inline bool configureConvention(ConvolutionalCode& code, std::string_view name) noexcept {
    const ConvolutionalConvention* entry = conventionByName(name);
    if (entry == nullptr) {
        code = {};
        return false;
    }
    return code.configure(entry->constraintLength, std::span<const std::uint32_t>{entry->polynomials.data(), entry->polynomialCount}, entry->outputInversion);
}

} // namespace gr::fec

#endif // GNURADIO_ALGORITHM_FEC_CONVOLUTIONAL_HPP
