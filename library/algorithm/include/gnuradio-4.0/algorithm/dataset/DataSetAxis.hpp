#ifndef GNURADIO_ALGORITHM_DATASET_DATASETAXIS_HPP
#define GNURADIO_ALGORITHM_DATASET_DATASETAXIS_HPP

#include <concepts>
#include <ranges>
#include <type_traits>

#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/meta/utils.hpp>

namespace gr::dataset {

/// The type of a DataSet's axis coordinates. It is read off `axis_values` rather than assumed to be the sample type,
/// which a DataSet's axis need not be.
template<typename TDataSet>
using axis_value_t = std::ranges::range_value_t<std::ranges::range_value_t<decltype(std::remove_cvref_t<TDataSet>::axis_values)>>;

/// Converts to or from an axis coordinate. The axis type varies with the DataSet, so the cast is skipped when the two
/// types already match, where a static_cast would draw -Wuseless-cast. Otherwise the value converts to the fundamental
/// type of T first, so that a T such as UncertainValue<float> or std::complex<float> is built from a float rather than
/// narrowing a double inside its constructor.
template<typename T, typename U>
[[nodiscard]] constexpr T axisCast(U value) {
    if constexpr (std::same_as<T, U>) {
        return value;
    } else {
        return static_cast<T>(static_cast<gr::meta::fundamental_base_value_type_t<T>>(value));
    }
}

} // namespace gr::dataset

#endif // GNURADIO_ALGORITHM_DATASET_DATASETAXIS_HPP
