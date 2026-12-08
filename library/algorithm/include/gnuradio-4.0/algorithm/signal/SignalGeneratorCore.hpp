#ifndef GNURADIO_ALGORITHM_SIGNAL_GENERATOR_CORE_HPP
#define GNURADIO_ALGORITHM_SIGNAL_GENERATOR_CORE_HPP

#include <algorithm>
#include <array>
#include <complex>
#include <concepts>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>

#include <gnuradio-4.0/algorithm/math/SampleType.hpp>
#include <gnuradio-4.0/algorithm/signal/NoiseGenerator.hpp>
#include <gnuradio-4.0/algorithm/signal/ToneGenerator.hpp>

namespace gr::signal {

enum class SignalType : int { constant, sin, cos, square, saw, triangle, fast_sin, fast_cos, uniform_noise, triangular_noise, gaussian_noise };

namespace detail {

template<typename T>
using is_complex = std::bool_constant<gr::math::RealScalarOf<T>::isComplex>;
template<typename T>
inline constexpr bool is_complex_v = is_complex<T>::value;

// Computation float type: double for all scalar types, base type for complex
template<typename T>
struct compute_float {
    using type = std::conditional_t<gr::math::RealScalarOf<T>::isComplex, gr::math::RealScalarOfT<T>, double>;
};
template<typename T>
using compute_float_t = typename compute_float<T>::type;

constexpr bool isToneType(SignalType t) noexcept { return static_cast<int>(t) <= static_cast<int>(SignalType::fast_cos); }

constexpr ToneType toToneType(SignalType t) noexcept { return static_cast<ToneType>(static_cast<int>(t)); }

constexpr NoiseType toNoiseType(SignalType t) noexcept { return static_cast<NoiseType>(static_cast<int>(t) - static_cast<int>(SignalType::uniform_noise)); }

template<std::integral T, std::floating_point F>
constexpr T clampToInt(F value) noexcept {
    // Comparison is safe even when static_cast<F>(max) rounds up:
    // if value >= rounded_max, we return max; otherwise the cast is in range.
    if (value >= static_cast<F>(std::numeric_limits<T>::max())) {
        return std::numeric_limits<T>::max();
    }
    if (value <= static_cast<F>(std::numeric_limits<T>::min())) {
        return std::numeric_limits<T>::min();
    }
    return static_cast<T>(value);
}

} // namespace detail

/**
 * @brief Unified signal generation core dispatching to ToneGenerator or NoiseGenerator.
 *
 * Template parameter T is the output type (any GR4 fundamental type).
 * Computes in double for scalar output, or in the complex base type for complex output.
 * Integer output: truncate + clamp to [min, max]. Float/double: identity or precision cast.
 */
template<typename T>
struct SignalGeneratorCore {
    using F = detail::compute_float_t<T>;

    SignalType        _type = SignalType::sin;
    ToneGenerator<F>  _tone;
    NoiseGenerator<F> _noise;
    std::uint64_t     _seed = 0;

    void configure(SignalType type, float frequency, float sampleRate, float phase, float amplitude, float offset, std::uint64_t seed) noexcept {
        _type = type;
        _seed = seed;
        if (detail::isToneType(type)) {
            _tone.configure(detail::toToneType(type), static_cast<F>(frequency), static_cast<F>(sampleRate), static_cast<F>(phase), static_cast<F>(amplitude), static_cast<F>(offset));
        } else {
            _noise.configure(detail::toNoiseType(type), static_cast<F>(amplitude), static_cast<F>(offset), seed);
        }
    }

    void reset() noexcept {
        _tone.reset();
        _noise.reset(_seed);
    }

    [[nodiscard]] T generateSample() noexcept {
        if constexpr (detail::is_complex_v<T>) {
            if (detail::isToneType(_type)) {
                return _tone.generateComplexSample();
            } else {
                return _noise.generateComplexSample();
            }
        } else {
            const F raw = detail::isToneType(_type) ? _tone.generateSample() : _noise.generateSample();
            return convert(raw);
        }
    }

    void fill(std::span<T> out) noexcept {
        if constexpr (detail::is_complex_v<T>) {
            if (detail::isToneType(_type)) {
                _tone.fillComplex(out);
            } else {
                _noise.fillComplex(out);
            }
        } else if constexpr (std::floating_point<T>) {
            // float output: computed in F and converted to T as each sample is stored. A separate pass converting a
            // block of doubles to float leaves the upper halves of the AVX registers dirty under Clang at x86-64-v3, and
            // libm calls in the next block then pay a transition each.
            if (detail::isToneType(_type)) {
                _tone.fill(out);
            } else {
                _noise.fill(out);
            }
        } else {
            // integer output: tone or noise computed in F a block at a time, then clamped to T
            std::array<F, kConvertBlock> block;
            for (std::size_t at = 0UZ; at < out.size(); at += kConvertBlock) {
                const std::size_t  take = std::min(kConvertBlock, out.size() - at);
                const std::span<F> part(block.data(), take);
                if (detail::isToneType(_type)) {
                    _tone.fill(part);
                } else {
                    _noise.fill(part);
                }
                for (std::size_t i = 0UZ; i < take; ++i) {
                    out[at + i] = convert(block[i]);
                }
            }
        }
    }

private:
    static constexpr std::size_t kConvertBlock = 256UZ;

    static constexpr T convert(F value) noexcept {
        if constexpr (std::same_as<T, F>) {
            return value;
        } else if constexpr (std::floating_point<T>) {
            return static_cast<T>(value);
        } else if constexpr (std::integral<T>) {
            return detail::clampToInt<T>(value);
        } else {
            static_assert(std::floating_point<T> || std::integral<T>, "unsupported output type");
        }
    }
};

} // namespace gr::signal

#endif // GNURADIO_ALGORITHM_SIGNAL_GENERATOR_CORE_HPP
