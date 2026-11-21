#ifndef GNURADIO_CONSTELLATION_SETTINGS_HPP
#define GNURADIO_CONSTELLATION_SETTINGS_HPP

#include <concepts>
#include <cstdint>
#include <expected>
#include <span>

#include <gnuradio-4.0/Message.hpp>
#include <gnuradio-4.0/annotated.hpp>
#include <gnuradio-4.0/meta/utils.hpp>

#include <gnuradio-4.0/algorithm/digital/Constellation.hpp>

namespace gr::blocks::digital {

/**
 * @brief The constellation as a setting - a family and its parameters - rather than a shared mutable object.
 *
 * Each block owns its own value, built once per settings change from `constellation`, `arity`, `phase_offset`,
 * `label_xor`, `points` and `normalization`, so there is nothing to share between blocks and nothing to reallocate
 * while `work()` is reading it. The families themselves live beside the kernel in the library; what this adds is the
 * settings types the blocks carry and the setting a block names when the library refuses them.
 */
template<std::floating_point F>
[[nodiscard]] std::expected<gr::digital::Constellation<F>, gr::Error> constellationFromSettings(gr::digital::ConstellationFamily family, gr::Size_t arity, F phaseOffset, gr::Size_t labelXor, std::span<const F> interleavedPoints, gr::digital::Normalization normalization) {
    return gr::digital::constellationOfFamily<F>(family, static_cast<std::size_t>(arity), phaseOffset, static_cast<std::uint8_t>(labelXor), interleavedPoints, normalization);
}

/**
 * @brief Hands @p report the setting a refused constellation is about: `points` for `custom`, whose list sets the
 * arity; `arity` when the family refuses it; else `phase_offset`, the one other value that leaves a PSK no scale to
 * normalize by.
 */
template<typename TSettings, typename TReport>
void forConstellationSetting(const TSettings& s, TReport&& report) {
    using gr::digital::ConstellationFamily;
    const ConstellationFamily family     = s.constellation.value;
    const std::size_t         arity      = static_cast<std::size_t>(s.arity.value);
    const bool                powerOfTwo = arity >= 2UZ && arity <= gr::digital::Constellation<float>::kMaxPoints && (arity & (arity - 1UZ)) == 0UZ;
    if (family == ConstellationFamily::custom) {
        report(s.points);
    } else if (family == ConstellationFamily::psk && powerOfTwo) {
        report(s.phase_offset);
    } else {
        report(s.arity);
    }
}

/// @brief The shared documentation of the six settings that name a constellation, quoted by each block that carries them.
using ConstellationSettingsDoc = Doc<R""(
`constellation` names one of `bpsk`, `qpsk`, `psk8`, `psk`, `qam` or `custom`. `arity` is M and is read by `psk` and
`qam` only; `phase_offset` and `label_xor` are read by `psk` only; `points` is the interleaved re,im list `custom`
reads. `normalization` is `power`, `amplitude` or `none`, and `power` is the default: the points are scaled to unit mean
power rather than to unit peak amplitude, which differ by 0.471 dB on 16QAM and not at all on any
constant-modulus constellation.
)"">;

} // namespace gr::blocks::digital

#endif // GNURADIO_CONSTELLATION_SETTINGS_HPP
