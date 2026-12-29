#ifndef GNURADIO_ALGORITHM_SAMPLE_RATE_HPP
#define GNURADIO_ALGORITHM_SAMPLE_RATE_HPP

#include <optional>

#include <gnuradio-4.0/Value.hpp>

namespace gr::algorithm {

/**
 * @brief A sample rate that a tag or a record states, with the type it was stated in.
 *
 * A `float` or a `double` value states a rate. A block computes on `hz`, and `value()` gives the result in the type that
 * arrived. Equality compares `hz` and ignores the type.
 */
struct SampleRate {
    double hz      = 0.0;
    bool   isFloat = true; ///< `value()` gives a `float`, else a `double`

    /// @brief The rate @p value states, or nothing for a value of another type.
    [[nodiscard]] static std::optional<SampleRate> of(const pmt::Value& value) noexcept {
        if (const float* single = value.get_if<float>(); single != nullptr) {
            return SampleRate{static_cast<double>(*single), true};
        }
        if (const double* wide = value.get_if<double>(); wide != nullptr) {
            return SampleRate{*wide, false};
        }
        return std::nullopt;
    }

    [[nodiscard]] pmt::Value value() const { return isFloat ? pmt::Value(static_cast<float>(hz)) : pmt::Value(hz); }

    [[nodiscard]] bool operator==(const SampleRate& other) const noexcept { return hz == other.hz; }
};

} // namespace gr::algorithm

#endif // GNURADIO_ALGORITHM_SAMPLE_RATE_HPP
