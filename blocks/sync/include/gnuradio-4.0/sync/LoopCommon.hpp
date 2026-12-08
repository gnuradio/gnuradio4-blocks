#ifndef GNURADIO_SYNC_LOOP_COMMON_HPP
#define GNURADIO_SYNC_LOOP_COMMON_HPP

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <expected>
#include <format>
#include <optional>
#include <string_view>
#include <tuple>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/Tag.hpp>

#include <gnuradio-4.0/algorithm/sync/ControlLoop.hpp>

namespace gr::blocks::sync {

/// @brief Stream tag: sets the loop phase, in radians, before the tagged sample is processed.
inline constexpr std::string_view kPhaseEstKey = "phase_est";
/// @brief Stream tag: sets the loop frequency, in radians per sample, before the tagged sample is processed.
inline constexpr std::string_view kFreqEstKey = "freq_est";

namespace detail {

/// @brief The loop every block in this module holds by value: `float` state, phase reduced modulo `2*pi` every step.
using CarrierLoop = gr::sync::ControlLoop<float>;

/// @brief Hands the shared loop settings to the kernel without disturbing its two state variables; what the loop refuses
/// is returned before any of it changes.
[[nodiscard]] inline std::expected<void, gr::Error> applyCarrierSettings(CarrierLoop& loop, double noiseBandwidth, double damping, float minFrequency, float maxFrequency) {
    if (std::expected<gr::sync::LoopGains, gr::Error> designed = gr::sync::designLoopGains(noiseBandwidth, damping, loop.detectorGain(), loop.order()); !designed) {
        return std::unexpected(designed.error());
    }
    if (std::expected<void, gr::Error> bounded = loop.setFrequencyLimits(minFrequency, maxFrequency); !bounded) {
        return bounded;
    }
    // designLoopGains refuses only a value that is not positive; the design above accepted both new values, and the loop holds an accepted bandwidth and gain
    std::ignore = loop.setDamping(damping);
    std::ignore = loop.setNoiseBandwidth(noiseBandwidth);
    return {};
}

/// @brief The fault in the shared loop settings @p s, under the setting at fault, or nothing when the loop can take them.
template<typename TSettings>
[[nodiscard]] std::optional<gr::Refused> checkCarrierSettings(const TSettings& s) {
    if (std::isnan(s.min_frequency.value)) {
        return gr::Refused(s.min_frequency, std::format("not a number: {}", s.min_frequency.value));
    }
    if (std::isnan(s.max_frequency.value)) {
        return gr::Refused(s.max_frequency, std::format("not a number: {}", s.max_frequency.value));
    }
    if (s.min_frequency.value > s.max_frequency.value) {
        return gr::Refused(s.min_frequency, std::format("above max_frequency: {}", s.min_frequency.value));
    }
    return {};
}

/// @brief The samples a 1:1 call may produce: the shortest connected span, ignoring the optional ports left unwired.
[[nodiscard]] inline std::size_t syncCount(std::size_t nSamples, const auto& span) noexcept { return span.isConnected ? std::min(nSamples, span.size()) : nSamples; }

/// @brief `exp(-j*p)` for a loop's phase, `|p| <= pi`, from the sine and cosine of `p/2` and the double-angle forms.
///
/// The phase sits on the loop's carried path: the next phase waits for this rotor, the sample it derotates and the
/// detector. On `[-pi/2, pi/2]` the Taylor series of degree 11 and 12 are within `6e-8` of the half-angle's sine and
/// cosine with no reduction of the argument. Each is evaluated in `float` in Estrin's form, a few multiply-adds deep.
/// The rotor is within `6e-7` of `exp(-j*p)`. Past `|p| = pi` the series are not reduced and the rotor leaves the unit
/// circle: 9e-4 off at `2*pi`, magnitude 16 at `4*pi`. A `CarrierLoop`'s phase is always in range: the step,
/// `setPhase` and `reset` each reduce it into `[-pi, pi]`.
[[nodiscard]] inline std::complex<float> derotator(float phase) noexcept {
    const float h  = 0.5f * phase;
    const float z  = h * h;
    const float z2 = z * z;
    const float z4 = z2 * z2;
    // sin(h) = h * (1 - z/3! + z^2/5! - z^3/7! + z^4/9! - z^5/11!)
    const float sineLow  = 1.f - z * 1.6666667e-1f;
    const float sineMid  = 8.3333333e-3f - z * 1.9841270e-4f;
    const float sineHigh = 2.7557319e-6f - z * 2.5052108e-8f;
    const float sine     = h * (sineLow + z2 * sineMid + z4 * sineHigh);
    // cos(h) = 1 - z/2! + z^2/4! - z^3/6! + z^4/8! - z^5/10! + z^6/12!
    const float cosineLow  = 1.f - z * 0.5f;
    const float cosineMid  = 4.1666667e-2f - z * 1.3888889e-3f;
    const float cosineHigh = (2.4801587e-5f - z * 2.7557319e-7f) + z2 * 2.0876757e-9f;
    const float cosine     = cosineLow + z2 * cosineMid + z4 * cosineHigh;
    const float twiceSine  = 2.f * sine;
    return {cosine * cosine - sine * sine, -twiceSine * cosine};
}

/// @brief A tag payload read as a real number, or nothing when it is a different type or is not finite.
[[nodiscard]] inline std::optional<float> finiteReal(const pmt::Value& value) noexcept {
    double number = 0.0;
    if (const auto* asDouble = value.get_if<double>(); asDouble != nullptr) {
        number = *asDouble;
    } else if (const auto* asFloat = value.get_if<float>(); asFloat != nullptr) {
        number = static_cast<double>(*asFloat);
    } else {
        return std::nullopt;
    }
    return std::isfinite(number) ? std::optional<float>(static_cast<float>(number)) : std::nullopt;
}

/// @brief Apply whichever of the two estimate keys @p source holds, counting a payload that is not a finite number.
template<typename TLoop>
inline void steerLoop(const property_map& source, TLoop& loop, std::uint64_t& ignored) {
    if (const auto freq = source.find(property_map::key_type{kFreqEstKey}); freq != source.end()) {
        if (const std::optional<float> value = finiteReal(freq->second); value.has_value()) {
            loop.setFrequency(*value);
        } else {
            ++ignored;
        }
    }
    if (const auto phase = source.find(property_map::key_type{kPhaseEstKey}); phase != source.end()) {
        if (const std::optional<float> value = finiteReal(phase->second); value.has_value()) {
            loop.setPhase(*value);
        } else {
            ++ignored;
        }
    }
}

/**
 * @brief The family's stream-tag contract: `phase_est` and `freq_est` steer the loop and are consumed, the same two
 * keys inside a trigger's `gr:trigger_meta_info` steer it and ride on, and everything else rides through at its own
 * offset.
 *
 * A detector states a burst's estimates inside the trigger's own map, where the framework keeps a trigger's additional
 * information. A `NoTagPropagation` block forwards nothing through the framework, and a `forwardTags()` override
 * forwards what it writes. A block that lists `phase_est` or `freq_est` in `DroppedTagKeys` drops that key at the top
 * level and inside `gr:trigger_meta_info`. Those estimates are read but not taken out: the map describes the trigger,
 * and the framer and the symbol synchronizer downstream read it too.
 * A top-level key is a directive addressed to this block, is applied after the trigger's and is consumed.
 *
 * Payloads are validated before they reach the loop — an unchecked phase would reach a subtractive wrap
 * with an argument it cannot reduce — and a non-finite one is ignored and counted.
 */
template<typename TLoop, typename FPublish>
inline void routeTag(const property_map& map, TLoop& loop, std::uint64_t& ignored, FPublish&& publish) {
    const property_map::key_type phaseKey{kPhaseEstKey};
    const property_map::key_type freqKey{kFreqEstKey};

    if (const auto meta = map.find(property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}); meta != map.end()) {
        if (const auto* estimates = meta->second.get_if<property_map>(); estimates != nullptr) {
            steerLoop(*estimates, loop, ignored);
        }
    }

    const auto phase = map.find(phaseKey);
    const auto freq  = map.find(freqKey);
    if (phase == map.end() && freq == map.end()) {
        publish(map);
        return;
    }

    steerLoop(map, loop, ignored);

    property_map rest = map;
    rest.erase(phaseKey);
    rest.erase(freqKey);
    if (!rest.empty()) {
        publish(rest);
    }
}

} // namespace detail

} // namespace gr::blocks::sync

#endif // GNURADIO_SYNC_LOOP_COMMON_HPP
