#ifndef DATASETHELPER_HPP
#define DATASETHELPER_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <expected>
#include <limits>
#include <numeric>
#include <utility>

#include <gnuradio-4.0/algorithm/dataset/DataSetAxis.hpp>
#include <gnuradio-4.0/algorithm/math/Decibel.hpp>
#include <gnuradio-4.0/algorithm/math/UncertainValue.hpp>
#include <gnuradio-4.0/algorithm/timing/SampleClock.hpp>

namespace gr::dataset {
namespace dim {
// N.B. explicitly and individually defined indices, rather than enum class
// since dimensionality is a priori open
inline static constexpr std::size_t X = 0UZ; /// X-axis index
inline static constexpr std::size_t Y = 1UZ; /// Y-axis index
inline static constexpr std::size_t Z = 2UZ; /// Z-axis index
} // namespace dim

enum class ProcessMode : std::uint8_t {
    InPlace = 0U, /// in-place processing
    Copy          /// copy first, then process
};

enum class MetaInfo : std::uint8_t {
    None = 0U, /// do nothing
    Apply      /// add meta-info to DataSet<T>::meta_information[] or ::timing_events[] where applicable
};

namespace detail {

/// @brief the checked upper index: max_size selects the axis length; an index or signal out of range is an error
template<typename T>
[[nodiscard]] std::expected<std::size_t, gr::Error> checkIndexRange(const DataSet<T>& ds, std::size_t minIndex = 0UZ, std::size_t maxIndex = 0UZ, std::size_t signalIndex = 0UZ, std::source_location location = std::source_location::current()) {
    const std::size_t maxDataSetIndex = ds.axisValues(dim::X).size();
    if (maxIndex == max_size) { // renormalise default range
        maxIndex = maxDataSetIndex;
    }
    if (minIndex > maxIndex || minIndex >= maxDataSetIndex || maxIndex > maxDataSetIndex || signalIndex >= ds.size()) {
        return std::unexpected(gr::Error(std::format("DataSet<{}> ({}/{}: \"{}\") indices [{}, {}] out of range [0, {}]",                                    //
                                             gr::meta::type_name<T>(), signalIndex, ds.size(), signalIndex < ds.size() ? ds.signalName(signalIndex) : "???", //
                                             minIndex, maxIndex, maxDataSetIndex),
            location));
    }
    return maxIndex;
}

// Keep fractional weights and small separations between large coordinates. Preserve arithmetic
// on uncertainty-carrying values when the axis or signal carries them.
template<typename T>
using Calculation = std::conditional_t<std::integral<T>, long double, std::conditional_t<std::same_as<T, float>, double, T>>;

template<typename Axis>
[[nodiscard]] constexpr auto axisDifference(Axis high, Axis low) {
    if constexpr (std::integral<Axis>) {
        // Unsigned subtraction keeps the exact magnitude even across zero or beyond the signed range.
        const auto a = static_cast<std::uintmax_t>(high);
        const auto b = static_cast<std::uintmax_t>(low);
        return high >= low ? static_cast<long double>(a - b) : -static_cast<long double>(b - a);
    } else {
        return axisCast<Calculation<Axis>>(high) - axisCast<Calculation<Axis>>(low);
    }
}

template<std::integral T>
[[nodiscard]] constexpr std::expected<T, gr::Error> integerDistance(T high, T low, std::source_location location) {
    if ((low > 0 && high < std::numeric_limits<T>::lowest() + low) || (low < 0 && high > std::numeric_limits<T>::max() + low)) {
        return std::unexpected(gr::Error("distance outside the sample type's range", location));
    }
    return high - low;
}

// Accumulate integer multiples of the stored coordinates without rounding a
// difference or product. A fixed binary point covers subnormals as well as the
// largest finite coordinate. Reserve another 64 bits for the integer factor
// and enough carry bits for four terms per sample. No heap allocation.
template<typename Axis>
class CoordinateSum {
    using U      = std::uint64_t;
    using Limits = std::numeric_limits<Axis>;
    static_assert(Limits::radix == 2);
    // frexp may place the first bit at min_exponent - digits. Allow
    // enough whole words below it to extract the entire significand.
    static constexpr int chunks      = (Limits::digits + 63) / 64;
    static constexpr int fractional  = std::integral<Axis> ? 0 : (Limits::digits - Limits::min_exponent + 63) / 64 + chunks;
    static constexpr int integerBits = std::max(64, Limits::max_exponent) + 64 + std::numeric_limits<std::size_t>::digits + 2;
    using Words                      = std::array<U, static_cast<std::size_t>(fractional + (integerBits + 63) / 64)>;
    Words positive{}, negative{};

    static constexpr void addWord(Words& sum, std::size_t index, U word) {
        while (word != 0) {
            sum[index] += word;
            word = sum[index] < word ? 1U : 0U;
            ++index;
        }
    }

    static constexpr void addProduct(Words& sum, U factor, U part, int exponent) {
        const auto product = gr::timing::detail::mul(factor, part);
        const auto bit     = static_cast<std::size_t>(exponent + fractional * 64);
        const auto index   = bit / 64;
        const auto shift   = bit % 64;
        addWord(sum, index, product.lo << shift);
        addWord(sum, index + 1, product.hi << shift);
        if (shift != 0) {
            addWord(sum, index + 1, product.lo >> (64 - shift));
            addWord(sum, index + 2, product.hi >> (64 - shift));
        }
    }

public:
    // Coordinates must be finite. Split the significand into exact 64-bit
    // chunks, including on platforms with a wider long double.
    template<typename X, std::integral T>
    constexpr void add(X x, T y, bool subtract = false) {
        if (x == 0 || y == 0) {
            return;
        }
        auto&   sum    = ((x < 0) != (y < 0)) != subtract ? negative : positive;
        const U factor = y < 0 ? U{0} - static_cast<U>(y) : static_cast<U>(y);
        if constexpr (std::integral<X>) {
            addProduct(sum, factor, x < 0 ? U{0} - static_cast<U>(x) : static_cast<U>(x), 0);
        } else {
            int  exponent{};
            auto part = std::frexp(std::abs(x), &exponent);
            do {
                part = std::ldexp(part, 64);
                exponent -= 64;
                const auto word = static_cast<U>(part);
                addProduct(sum, factor, word, exponent);
                part -= static_cast<X>(word);
            } while (part != 0);
        }
    }

    [[nodiscard]] constexpr int sign() const {
        for (auto i = positive.size(); i-- > 0;) {
            if (positive[i] != negative[i]) {
                return positive[i] > negative[i] ? 1 : -1;
            }
        }
        return 0;
    }

    // The accumulator holds twice the area. For its magnitude m the answer
    // is ceil(floor(m) / 2). Subtract through the fractional words first so
    // a borrow just below a half-unit boundary is preserved.
    template<std::integral T>
    [[nodiscard]] constexpr std::expected<T, gr::Error> roundedHalf(std::source_location location) const {
        const bool  belowZero = sign() < 0;
        const auto& larger    = belowZero ? negative : positive;
        const auto& smaller   = belowZero ? positive : negative;
        U           borrow = 0, low = 0, high = 0;
        for (std::size_t i = 0; i < larger.size(); ++i) {
            const U word = larger[i] - smaller[i] - borrow;
            borrow       = larger[i] < smaller[i] || (borrow && larger[i] == smaller[i]);
            if (i == fractional) {
                low = word;
            } else if (i == fractional + 1) {
                high = word;
            } else if (i > fractional + 1 && word != 0) {
                return std::unexpected(gr::Error("integral outside the sample type's range", location));
            }
        }
        const U whole = (high << 63) | (low >> 1);
        const U limit = belowZero ? U{0} - static_cast<U>(std::numeric_limits<T>::lowest()) : static_cast<U>(std::numeric_limits<T>::max());
        if (high > 1 || whole > limit || (whole == limit && (low & 1U))) {
            return std::unexpected(gr::Error("integral outside the sample type's range", location));
        }
        const U rounded = whole + (low & 1U);
        return static_cast<T>(belowZero ? U{0} - rounded : rounded);
    }
};

struct IntegerStep {
    std::uint64_t whole;
    bool          fractional;
};

// The search bracket guarantees x0 < x < x1. Use a floating estimate only
// to pick the first boundary. The original coordinates decide which side
// of that boundary the query is on, even if both subtractions lost bits.
template<typename Axis, typename X>
[[nodiscard]] constexpr IntegerStep integerStep(std::uint64_t span, Axis x0, Axis x1, X x) {
    using U = std::uint64_t;
    if constexpr (std::integral<Axis> && std::integral<X>) {
        const U numerator   = static_cast<U>(x) - static_cast<U>(x0);
        const U denominator = static_cast<U>(x1) - static_cast<U>(x0);
        if (span <= std::numeric_limits<U>::max() / numerator) {
            const U product = span * numerator;
            return {product / denominator, product % denominator != 0};
        }
    }

    using Coordinate   = std::common_type_t<Axis, X>;
    const auto compare = [&](U step) {
        // span * (x - x0) - step * (x1 - x0)
        CoordinateSum<Coordinate> difference;
        difference.add(x, span);
        difference.add(x0, span - step, true);
        difference.add(x1, step, true);
        return difference.sign();
    };
    const auto offset   = axisCast<long double>(x) - axisCast<long double>(x0);
    const auto width    = axisCast<long double>(x1) - axisCast<long double>(x0);
    const auto estimate = static_cast<long double>(span) * (offset / width);
    U          low = 0, high = span;
    U          candidate = estimate > 0 && estimate < 0x1p64L ? static_cast<U>(estimate) : std::midpoint(low, high);
    bool       first     = true;
    while (high - low > 1) {
        candidate       = std::clamp(candidate, low + 1, high - 1);
        const int order = compare(candidate);
        if (order == 0) {
            return {candidate, false};
        }
        if (order < 0) {
            high = candidate;
        } else {
            low = candidate;
        }
        // Usually the adjacent boundary brackets the answer. Bisect if
        // the estimate was further away, e.g. with a 53-bit long double.
        candidate = first ? (order < 0 ? high - 1 : low + 1) : std::midpoint(low, high);
        first     = false;
    }
    return {low, true};
}

template<std::integral T, typename Axis, typename X>
[[nodiscard]] constexpr T interpolateInteger(T a, T b, Axis x0, Axis x1, X x) {
    if (a == b || !std::isfinite(x0) || !std::isfinite(x1)) {
        return a;
    }
    const auto [lo, hi] = std::minmax(a, b);
    const auto span     = static_cast<std::uint64_t>(hi) - static_cast<std::uint64_t>(lo);
    const auto step     = integerStep(span, x0, x1, x);
    // Apply the signed step in unsigned arithmetic, then truncate the final value
    // toward zero, including when the line crosses zero.
    const auto start  = static_cast<std::uint64_t>(a);
    T          result = static_cast<T>(a < b ? start + step.whole : start - step.whole);
    if (step.fractional) {
        if (a < b && result < 0) {
            ++result;
        } else if (a > b && result > 0) {
            --result;
        }
    }
    return result;
}

// Legacy APIs return the sample type even for coordinates. Check before casting,
// including the exclusive upper bound when max() rounds up in floating point.
template<typename T, typename X>
[[nodiscard]] constexpr std::expected<T, gr::Error> checkedCoordinate(X x, std::source_location location) {
    using V = gr::meta::fundamental_base_value_type_t<T>;
    if constexpr (std::same_as<T, X>) {
        return x;
    } else if constexpr (std::integral<T> && std::integral<X>) {
        // Unary plus promotes character types to standard integers accepted by cmp_less.
        if (std::cmp_less(+x, +std::numeric_limits<T>::lowest()) || std::cmp_greater(+x, +std::numeric_limits<T>::max())) {
            return std::unexpected(gr::Error("coordinate outside the sample type's range", location));
        }
    } else if constexpr (std::integral<T>) {
        const auto limit = std::ldexp(1.L, std::numeric_limits<T>::digits);
        if (!(axisCast<long double>(x) >= static_cast<long double>(std::numeric_limits<T>::lowest()) && axisCast<long double>(x) < limit)) {
            return std::unexpected(gr::Error("coordinate outside the sample type's range", location));
        }
    } else if constexpr (std::floating_point<V> && std::floating_point<X> && (sizeof(X) > sizeof(V))) {
        if (std::isfinite(x) && std::abs(x) > axisCast<X>(std::numeric_limits<V>::max())) {
            return std::unexpected(gr::Error("coordinate outside the sample type's range", location));
        }
    }
    return axisCast<T>(x);
}

/// @brief the value of signal @p signalIndex at @p sampleIndex, NaN for a signal or sample out of range
template<typename T, typename TValue = gr::meta::fundamental_base_value_type_t<T>>
[[nodiscard]] constexpr T yValue(const DataSet<T>& dataSet, std::size_t sampleIndex, std::size_t signalIndex = 0UZ) {
    if (signalIndex >= dataSet.size()) {
        return std::numeric_limits<TValue>::quiet_NaN();
    }
    std::span<const T> vals = dataSet.signalValues(signalIndex);
    if (vals.size() <= sampleIndex) {
        return std::numeric_limits<TValue>::quiet_NaN();
    }
    return static_cast<T>(vals[sampleIndex]);
}

template<typename T, typename U>
[[nodiscard]] constexpr U linearInterpolate(T x0, T x1, U y0, U y1, U y) noexcept {
    if (y1 == y0) {
        return U(x0);
    }
    return x0 + (y - y0) * (x1 - x0) / (y1 - y0);
}

template<typename T>
[[nodiscard]] constexpr T sign(T positiveFactor, int val) noexcept {
    return (val >= 0) ? positiveFactor : -positiveFactor;
}

} // namespace detail

/// Read a coordinate without converting it to the signal's sample type.
template<typename T>
[[nodiscard]] constexpr std::expected<axis_value_t<DataSet<T>>, gr::Error> getAxisValue(const DataSet<T>& dataSet, std::size_t sampleIndex, std::source_location location = std::source_location::current()) {
    if (dataSet.axisCount() == 0UZ || sampleIndex >= dataSet.axisValues(dim::X).size()) {
        return std::unexpected(gr::Error("coordinate index outside the X axis", location));
    }
    return dataSet.axisValues(dim::X)[sampleIndex];
}

/// Legacy sample-typed lookup. Use getAxisValue for full X precision. An out-of-range
/// coordinate is an error. Floating samples retain the past-end NaN convention.
template<typename T>
[[nodiscard]] constexpr std::expected<T, gr::Error> getIndexValue(const DataSet<T>& dataSet, std::size_t dimIndex, std::size_t sampleIndex, std::size_t signalIndex = 0UZ, std::source_location location = std::source_location::current()) {
    if (dimIndex == dim::X) {
        const auto x = getAxisValue(dataSet, sampleIndex, location);
        if (!x) {
            using V = gr::meta::fundamental_base_value_type_t<T>;
            if constexpr (std::numeric_limits<V>::has_quiet_NaN) {
                return T(std::numeric_limits<V>::quiet_NaN());
            }
            return std::unexpected(x.error());
        }
        return detail::checkedCoordinate<T>(*x, location);
    }
    if (dimIndex == dim::Y) {
        return detail::yValue(dataSet, sampleIndex, signalIndex);
    }
    return std::unexpected(gr::Error(std::format("axis dimIndex {} is out of range [0, {}] and", dimIndex, dataSet.axisCount()), location));
}

/// @brief the X (dim::X) or signal (dim::Y) difference between @p indexMax and @p indexMin; an index range out of range or another dimIndex is an error
template<typename T>
[[nodiscard]] std::expected<T, gr::Error> getDistance(const DataSet<T>& dataSet, std::size_t dimIndex, std::size_t indexMin = 0UZ, std::size_t indexMax = max_size, std::size_t signalIndex = 0UZ, std::source_location location = std::source_location::current()) {
    if (indexMax == max_size) { // renormalise default range
        indexMax = dataSet.axisValues(dim::X).size() - 1UZ;
    }
    auto checkedMax = detail::checkIndexRange(dataSet, indexMin, indexMax, signalIndex, location);
    if (!checkedMax) {
        return std::unexpected(checkedMax.error());
    }
    indexMax = *checkedMax;

    if (dimIndex == dim::X) {
        const auto axis = dataSet.axisValues(dim::X);
        if (indexMax == axis.size()) { // checkIndexRange also accepts an exclusive end
            return std::unexpected(gr::Error("distance requires two axis indices", location));
        }
        if constexpr (std::integral<axis_value_t<DataSet<T>>>) {
            return detail::integerDistance(axis[indexMax], axis[indexMin], location);
        } else {
            return detail::checkedCoordinate<T>(detail::axisDifference(axis[indexMax], axis[indexMin]), location);
        }
    }
    if (dimIndex == dim::Y) {
        const T high = detail::yValue(dataSet, indexMax, signalIndex);
        const T low  = detail::yValue(dataSet, indexMin, signalIndex);
        if constexpr (std::integral<T>) {
            return detail::integerDistance(high, low, location);
        } else {
            return high - low;
        }
    }
    return std::unexpected(gr::Error(std::format("axis dimIndex {} is out of range [0, {}] and", dimIndex, dataSet.axisCount()), location));
}

namespace detail {
/// @brief signal @p signalIndex interpolated linearly at @p xValue, clamped to the end values, NaN without data
template<typename T, typename TValue = gr::meta::fundamental_base_value_type_t<T>, std::convertible_to<TValue> U>
[[nodiscard]] constexpr T interpolateY(const DataSet<T>& dataSet, U xValue, std::size_t signalIndex = 0) {
    if (dataSet.axisCount() == 0) {
        return std::numeric_limits<TValue>::quiet_NaN();
    }
    const auto& xAxis = dataSet.axisValues(dim::X);
    const auto  ySpan = dataSet.signalValues(signalIndex);

    if (xAxis.empty() || ySpan.empty()) {
        return std::numeric_limits<TValue>::quiet_NaN();
    }

    using Axis = axis_value_t<DataSet<T>>;
    using X    = std::conditional_t<std::integral<T> || (std::floating_point<Axis> && std::integral<U>), long double, Calculation<Axis>>;
    using Y    = Calculation<T>;

    constexpr bool integerLookup = std::integral<Axis> && std::integral<U>;
    const auto     less          = [](auto a, auto b) {
        if constexpr (integerLookup) {
            return std::cmp_less(+a, +b);
        } else {
            return axisCast<X>(a) < axisCast<X>(b);
        }
    };
    const auto it = std::lower_bound(xAxis.begin(), xAxis.end(), xValue, less);
    if (it == xAxis.end()) {
        return ySpan.back();
    }
    const auto high = static_cast<std::size_t>(it - xAxis.begin());
    if (high == 0UZ || !less(xValue, *it)) {
        return ySpan[high]; // Clamped or exact: never round-trip a stored sample through floating point.
    }

    const auto low = high - 1UZ;
    if constexpr (std::integral<T>) {
        return interpolateInteger(ySpan[low], ySpan[high], xAxis[low], xAxis[high], xValue);
    } else {
        const X dx = axisCast<X>(xAxis[high]) - axisCast<X>(xAxis[low]);
        if (gr::value(dx) == 0) {
            return ySpan[low];
        }
        const X offset = axisCast<X>(xValue) - axisCast<X>(xAxis[low]);
        const X weight = offset / dx;
        const Y yLow   = axisCast<Y>(ySpan[low]);
        const Y yHigh  = axisCast<Y>(ySpan[high]);
        return axisCast<T>(yLow + axisCast<Y>(weight) * (yHigh - yLow));
    }
}
} // namespace detail

/*!
 * \brief Interpolate in Y dimension at a given X coordinate xValue.
 *        If out of range, we clamp or return NaN. A dimIndex other than dim::X or dim::Y is an error.
 */
template<typename T, typename TValue = gr::meta::fundamental_base_value_type_t<T>, std::convertible_to<TValue> U>
[[nodiscard]] constexpr std::expected<T, gr::Error> getValue(const DataSet<T>& dataSet, std::size_t dimIndex, U xValue, std::size_t signalIndex = 0, std::source_location location = std::source_location::current()) {
    if (dimIndex == dim::X) {
        return detail::checkedCoordinate<T>(xValue, location);
    }
    if (dimIndex == dim::Y) { // linear interpolation in X-axis=0
        return detail::interpolateY(dataSet, xValue, signalIndex);
    }
    return std::unexpected(gr::Error(std::format("axis dimIndex {} is out of range [0, {}] and", dimIndex, dataSet.axisCount()), location));
}

/// @brief a copy of signal @p signalIndex over [indexMin, indexMax), empty for an empty range; an index range out of range is an error
template<typename T>
[[nodiscard]] std::expected<std::vector<T>, gr::Error> getSubArrayCopy(const DataSet<T>& ds, std::size_t indexMin, std::size_t indexMax, std::size_t signalIndex = 0, std::source_location location = std::source_location::current()) {
    if (indexMax <= indexMin) {
        return std::vector<T>{};
    }
    auto checkedMax = detail::checkIndexRange(ds, indexMin, indexMax, signalIndex, location);
    if (!checkedMax) {
        return std::unexpected(checkedMax.error());
    }
    std::span<const T> values = ds.signalValues(signalIndex);
    return std::vector<T>(values.begin() + static_cast<std::ptrdiff_t>(indexMin), values.begin() + static_cast<std::ptrdiff_t>(*checkedMax));
}

template<typename T, typename TValue = gr::meta::fundamental_base_value_type_t<T>>
[[nodiscard]] constexpr T tenLog10(T x) noexcept {
    if (gr::value(x) < static_cast<TValue>(gr::math::kDbFloorPower)) {
        return T(static_cast<TValue>(gr::math::kDbFloor));
    }
    return T(10) * gr::math::log10(x); // 10 * log10(x)
}

template<typename T, typename TValue = gr::meta::fundamental_base_value_type_t<T>>
[[nodiscard]] constexpr T decibel(T x) noexcept {
    if (gr::value(x) < static_cast<TValue>(gr::math::kDbFloorAmplitude)) {
        return T(static_cast<TValue>(gr::math::kDbFloor));
    }
    return T(20) * gr::math::log10(x); // 20 * log10(x)
}

template<typename T>
[[nodiscard]] constexpr T inverseDecibel(T x) noexcept {
    return gr::math::pow(T(10), x / T(20)); // Inverse decibel => 10^(value / 20)
}

template<typename T>
[[nodiscard]] std::expected<void, gr::Error> checkConsistency(const DataSet<T>& ds, std::string_view dsName = "unnamed", std::source_location location = std::source_location::current()) {
    auto handleFailure = [&](std::string_view fmtStr, auto&&... args) -> std::expected<void, gr::Error> {
        auto formatted = std::vformat(fmtStr, std::make_format_args(args...));
        auto fullMsg   = std::format("Mismatch in DataSet<{}>-\"{}\": {}\n", gr::meta::type_name<T>(), dsName, formatted);
        return std::unexpected(gr::Error(std::move(fullMsg), location));
    };

    // check all extents are non-negative
    if (std::ranges::any_of(ds.extents, [](std::int32_t e) { return e <= 0; })) { // clang-20 bug workaround "immediate function 'operator()<const std::string &>' used before it is defined"
        // return std::unexpected(gr::Error(std::format("Mismatch in DataSet<{}>-\"{}\": found bad extents [{}]\n", gr::meta::type_name<T>(), dsName, gr::join(ds.extents, ", ")), location));
        return handleFailure("found 0 or negative extent values [{}]", gr::join(ds.extents));
    }

    // check axis-related sizes: axisCount() == extents.size() == axis_units.size() == axis_values.size().
    // a record may also carry no axis at all — a packet's payload index is not a physical axis —
    // in which case every axis-related vector is empty and the per-axis checks are moot
    if (ds.axisCount() == 0UZ) {
        if (!ds.axis_units.empty() || !ds.axis_values.empty()) {
            return handleFailure("axis-free record carries axis_units.size()={}, axis_values.size()={}", ds.axis_units.size(), ds.axis_values.size());
        }
    } else {
        if (ds.nDimensions() != ds.axisCount() || ds.axisCount() != ds.axis_units.size() || ds.axisCount() != ds.axis_values.size()) {
            return handleFailure("nDimensions()={}, axisCount()={}, axis_units.size()={}, axis_values.size()={}", ds.nDimensions(), ds.axisCount(), ds.axis_units.size(), ds.axis_values.size());
        }

        // for each axis index i, check axisValues(i).size() == extents[i]
        for (std::size_t i = 0UZ; i < ds.extents.size(); i++) {
            if (ds.axis_values[i].size() != static_cast<std::size_t>(ds.extents[i])) {
                return handleFailure("axisValues({}) size={} != extents[{}]={}", i, ds.axis_values[i].size(), i, ds.extents[i]);
            }
        }
    }

    // check the number of signals matches the signal-related arrays; the descriptive arrays —
    // quantities, units, ranges — may each also be absent altogether (a payload carries none of
    // them), but a partially filled one is inconsistent
    const std::size_t n_signals    = ds.size();
    const auto        absentOrFull = [n_signals](const auto& v) { return v.empty() || v.size() == n_signals; };
    if (!absentOrFull(ds.signal_quantities) || !absentOrFull(ds.signal_units) || !absentOrFull(ds.signal_ranges)) {
        return handleFailure(" ds.size()={}, signal_names.size()={}, signal_quantities.size()={}, signal_units.size()={}, signal_ranges.size()={}", n_signals, ds.signal_names.size(), ds.signal_quantities.size(), ds.signal_units.size(), ds.signal_ranges.size());
    }

    // check meta_information.size() == timing_events.size() == number of signals
    if (ds.meta_information.size() != n_signals) {
        return handleFailure("meta_information.size()={} != number_of_signals={}", ds.meta_information.size(), n_signals);
    }
    if (ds.timing_events.size() != n_signals) {
        return handleFailure("timing_events.size()={} != number_of_signals={}", ds.timing_events.size(), n_signals);
    }

    // check product_of_extents * number_of_signals == signal_values.size()
    const std::size_t product_of_extents = std::accumulate(ds.extents.begin(), ds.extents.end(), static_cast<std::size_t>(1), [](std::size_t acc, std::int32_t v) { return acc * static_cast<std::size_t>(v); });
    const std::size_t expected_size      = product_of_extents * n_signals;
    if (expected_size != ds.signal_values.size()) {
        return handleFailure("signal_values.size()={} != product_of_extents({}) * n_signals({})={}", ds.signal_values.size(), product_of_extents, n_signals, expected_size);
    }

    return {};
}

/// observed min/max, one range per signal; for complex types the range is component-wise —
/// the real and imaginary extremes independently — which Range<T> can represent faithfully,
/// where samples ordered by magnitude cannot
template<typename T>
void updateMinMax(DataSet<T>& dataSet) {
    static_assert(std::is_arithmetic_v<T> || gr::meta::complex_like<T>, "Unsupported type for DataSet");
    const std::size_t nSignals = dataSet.size();
    dataSet.signal_ranges.resize(nSignals);
    for (std::size_t i = 0UZ; i < nSignals; ++i) {
        const std::span<const T> values = dataSet.signalValues(i);
        if (values.empty()) {
            continue;
        }
        if constexpr (std::is_arithmetic_v<T>) {
            const auto [min, max]        = std::ranges::minmax_element(values);
            dataSet.signal_ranges[i].min = *min;
            dataSet.signal_ranges[i].max = *max;
        } else {
            using TValue = typename T::value_type;
            TValue reMin = values[0].real(), reMax = values[0].real();
            TValue imMin = values[0].imag(), imMax = values[0].imag();
            for (const T& v : values) {
                reMin = std::min(reMin, v.real());
                reMax = std::max(reMax, v.real());
                imMin = std::min(imMin, v.imag());
                imMax = std::max(imMax, v.imag());
            }
            dataSet.signal_ranges[i].min = T{reMin, imMin};
            dataSet.signal_ranges[i].max = T{reMax, imMax};
        }
    }
}

} // namespace gr::dataset

#endif // DATASETHELPER_HPP
