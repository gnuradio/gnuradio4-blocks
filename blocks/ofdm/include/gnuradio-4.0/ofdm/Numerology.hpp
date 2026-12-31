#ifndef GNURADIO_OFDM_NUMEROLOGY_HPP
#define GNURADIO_OFDM_NUMEROLOGY_HPP

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <source_location>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/Settings.hpp>
#include <gnuradio-4.0/annotated.hpp>

#include <gnuradio-4.0/algorithm/dataset/DataSetAxis.hpp>
#include <gnuradio-4.0/algorithm/ofdm/CarrierMap.hpp>

// The symbol record the blocks of this family exchange, and the settings vocabulary they share.
//
// One OFDM symbol is one `DataSet<std::complex<float>>` of `fft_len` values in FFT bin order. DC is at index 0, the
// positive carriers ascend, and the negative ones fill the upper half. Settings name carriers by signed logical index,
// and `gr::ofdm::CarrierMap` converts them to bins. The record's axis holds the signed index of each value.

namespace gr::blocks::ofdm {

using Complex = std::complex<float>;

namespace detail {

/// The transform lengths the blocks accept. Eight bins is the family's minimum.
/// The upper bound is the carrier map's own.
inline constexpr std::size_t kMinFftLength = 8UZ;
inline constexpr std::size_t kMaxFftLength = gr::ofdm::CarrierMap::kMaxFftLength;

/// @brief The limits of every block's `fft_len`, from `kMinFftLength` to `kMaxFftLength`; each block's check refuses a
/// length in range that is no power of two.
using FftLengthLimits = Limits<Min<static_cast<gr::Size_t>(kMinFftLength)>, Max<static_cast<gr::Size_t>(kMaxFftLength)>>;

/// @brief The meta keys a symbol record carries.
inline constexpr std::string_view kFftLenKey       = "fft_len";
inline constexpr std::string_view kSymbolIndexKey  = "symbol_index";
inline constexpr std::string_view kFrameIndexKey   = "frame_index";
inline constexpr std::string_view kSymbolInFrame   = "symbol_in_frame";
inline constexpr std::string_view kSymbolKindKey   = "symbol_kind";
inline constexpr std::string_view kSampleStartKey  = "sample_start";
inline constexpr std::string_view kPadCarriersKey  = "pad_carriers";
inline constexpr std::string_view kDiscardedKey    = "discarded_samples";
inline constexpr std::string_view kCpeRadKey       = "cpe_rad";
inline constexpr std::string_view kEvmDbKey        = "evm_db";
inline constexpr std::string_view kFrameEvmDbKey   = "frame_evm_db";
inline constexpr std::string_view kTimingOffsetKey = "timing_offset";

/// The record kinds written under `symbol_kind`.
inline constexpr std::string_view kKindSync      = "sync";
inline constexpr std::string_view kKindData      = "data";
inline constexpr std::string_view kKindEqualized = "equalized";

/**
 * @brief Complex multiply, reciprocal and divide, written out in real arithmetic.
 *
 * The `std::complex` operators call library helpers that handle infinities and scale the division. Each helper is a
 * function call in a loop that runs once per carrier per symbol. These functions make no such check. A divisor must be
 * finite and nonzero.
 */
[[nodiscard]] inline constexpr Complex multiply(Complex a, Complex b) noexcept { return Complex(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()); }

[[nodiscard]] inline constexpr Complex reciprocal(Complex a) noexcept {
    const float scale = 1.f / (a.real() * a.real() + a.imag() * a.imag());
    return Complex(a.real() * scale, -a.imag() * scale);
}

[[nodiscard]] inline constexpr Complex divide(Complex a, Complex b) noexcept { return multiply(a, reciprocal(b)); }

/// @brief Builds the numerology. A numerology the carrier map refuses throws the map's gr::exception.
[[nodiscard]] inline gr::ofdm::CarrierMap buildMap(gr::Size_t fftLength, std::span<const std::int32_t> dataCarriers, std::span<const std::int32_t> pilotCarriers) {
    // The carrier map takes `int`, and the settings hold `std::int32_t`. The copy converts between the two.
    const std::vector<int> data(dataCarriers.begin(), dataCarriers.end());
    const std::vector<int> pilots(pilotCarriers.begin(), pilotCarriers.end());
    return gr::ofdm::CarrierMap(static_cast<std::size_t>(fftLength), std::span<const int>(data), std::span<const int>(pilots));
}

/// @brief The refusal of a numerology the carrier map refuses, naming the setting that causes it, or none for one it builds.
template<typename TSettings>
[[nodiscard]] std::optional<gr::Refused> numerologyRefusal(const TSettings& s) {
    const std::vector<int> data(s.data_carriers.value.begin(), s.data_carriers.value.end());
    const std::vector<int> pilots(s.pilot_carriers.value.begin(), s.pilot_carriers.value.end());
    const auto             valid = gr::ofdm::CarrierMap::validate(static_cast<std::size_t>(s.fft_len), std::span<const int>(data), std::span<const int>(pilots));
    if (valid) {
        return std::nullopt;
    }
    switch (valid.error().parameter) {
    case gr::ofdm::CarrierMap::Parameter::fftLength: return gr::Refused(s.fft_len, valid.error().error.message);
    case gr::ofdm::CarrierMap::Parameter::dataCarriers: return gr::Refused(s.data_carriers, valid.error().error.message);
    case gr::ofdm::CarrierMap::Parameter::pilotCarriers: return gr::Refused(s.pilot_carriers, valid.error().error.message);
    }
    return gr::Refused(s.fft_len, valid.error().error.message);
}

/// @brief The signed carrier of FFT bin @p bin. A bin outside the transform is the carrier map's error.
[[nodiscard]] inline std::expected<int, gr::Error> carrierAt(std::size_t fftLength, std::size_t bin, std::source_location location = std::source_location::current()) { return gr::ofdm::CarrierMap::carrierOf(fftLength, bin, location); }

/// @brief The FFT bin of signed carrier @p carrier. A carrier outside the transform is the carrier map's error.
[[nodiscard]] inline std::expected<std::size_t, gr::Error> binAt(std::size_t fftLength, int carrier, std::source_location location = std::source_location::current()) { return gr::ofdm::CarrierMap::binOf(fftLength, carrier, location); }

/// @brief Converts an interleaved re,im setting of even length to complex values.
[[nodiscard]] inline std::vector<Complex> complexFrom(std::span<const float> interleaved) {
    std::vector<Complex> values(interleaved.size() / 2UZ);
    for (std::size_t k = 0UZ; k < values.size(); ++k) {
        values[k] = Complex(interleaved[2UZ * k], interleaved[2UZ * k + 1UZ]);
    }
    return values;
}

/**
 * @brief The sync words a setting holds, one whole symbol each.
 *
 * The setting holds the words as one concatenation of interleaved re,im pairs, and its length, a whole number of
 * symbols, gives the word count.
 */
[[nodiscard]] inline std::vector<std::vector<Complex>> syncWordsFrom(std::span<const float> interleaved, std::size_t fftLength) {
    const std::vector<Complex>        flat = complexFrom(interleaved);
    std::vector<std::vector<Complex>> words(flat.size() / fftLength);
    for (std::size_t w = 0UZ; w < words.size(); ++w) {
        words[w].assign(flat.begin() + static_cast<std::ptrdiff_t>(w * fftLength), flat.begin() + static_cast<std::ptrdiff_t>((w + 1UZ) * fftLength));
    }
    return words;
}

/// @brief The cyclic-prefix length of symbol @p symbolInFrame.
///
/// One entry is a constant prefix. Several entries form a cycle indexed by the symbol's position in its frame. The
/// cycle restarts with every frame. The position is 64 bits wide on every target, and the cycle index is the whole
/// position modulo the cycle length.
[[nodiscard]] inline std::size_t cyclicPrefixLength(std::span<const gr::Size_t> cycle, std::uint64_t symbolInFrame) noexcept {
    const std::uint64_t entry = symbolInFrame % cycle.size();
    return static_cast<std::size_t>(cycle[static_cast<std::size_t>(entry)]);
}

/**
 * @brief One OFDM symbol as a record in the layout above.
 *
 * @param values     the symbol's values: `fft_len` values in bin order, or a subset such as the data carriers
 * @param carriers   the signed carrier index of each value, written as the record's axis
 */
[[nodiscard]] inline DataSet<Complex> makeSymbolRecord(std::vector<Complex> values, std::span<const int> carriers, std::string_view kind, std::string_view signalName, property_map extra) {
    DataSet<Complex>  ds;
    const std::size_t count = values.size();

    ds.extents = {static_cast<std::int32_t>(count)};
    ds.layout  = gr::LayoutRight{};

    ds.axis_names = {"Carrier"};
    ds.axis_units = {"1"};
    ds.axis_values.resize(1UZ);
    ds.axis_values[0UZ].resize(count);
    for (std::size_t k = 0UZ; k < count; ++k) {
        // A carrier index is real. Where the axis follows a complex sample type, its imaginary part stays zero.
        ds.axis_values[0UZ][k] = gr::dataset::axisCast<gr::dataset::axis_value_t<DataSet<Complex>>>(carriers[k]);
    }

    ds.signal_names      = {std::string(signalName)};
    ds.signal_quantities = {"OfdmSymbol"};
    ds.signal_units      = {"a.u."};
    ds.signal_values     = std::move(values);
    // Complex values have no ordering. The range vector holds one default entry, `{0, 0}`.
    ds.signal_ranges.resize(1UZ);

    ds.meta_information.resize(1UZ);
    property_map& meta                     = ds.meta_information[0UZ];
    meta[std::pmr::string(kSymbolKindKey)] = pmt::Value(std::string(kind));
    for (auto& [key, value] : extra) {
        meta[key] = value;
    }

    ds.timing_events.resize(1UZ);
    ds.timestamp = 0;
    return ds;
}

/**
 * @brief The invariant part of a symbol record, built once and copy-assigned into each output slot.
 *
 * Copy assignment reuses the storage of a slot the port has used before. Vectors keep their capacity, strings their
 * buffers and the map its nodes. Each record then writes only its values and the meta entries that change.
 */
class SymbolRecordShape {
public:
    /// @brief Builds the shape for a record with one value per entry of @p carriers. Every record carries
    /// @p constantMeta.
    void build(std::span<const int> carriers, std::string_view signalName, property_map constantMeta) { _skeleton = makeSymbolRecord(std::vector<Complex>(carriers.size(), Complex{}), carriers, kKindData, signalName, std::move(constantMeta)); }

    [[nodiscard]] bool built() const noexcept { return !_skeleton.signal_values.empty(); }

    /// @brief Writes @p values into @p target on this shape and returns the record's meta map.
    [[nodiscard]] property_map& emitInto(DataSet<Complex>& target, std::span<const Complex> values, std::string_view kind) const {
        target = _skeleton;
        std::ranges::copy(values, target.signal_values.begin());
        property_map& meta                     = target.meta_information[0UZ];
        meta[std::pmr::string(kSymbolKindKey)] = pmt::Value(std::string(kind));
        return meta;
    }

private:
    DataSet<Complex> _skeleton{};
};

/// @brief The unsigned meta value under @p key, or @p fallback when the record does not carry one.
[[nodiscard]] inline std::uint64_t metaCount(const DataSet<Complex>& record, std::string_view key, std::uint64_t fallback) noexcept {
    if (record.meta_information.empty()) {
        return fallback;
    }
    const auto entry = record.meta_information[0UZ].find(std::pmr::string(key));
    if (entry == record.meta_information[0UZ].end()) {
        return fallback;
    }
    if (const auto* value = entry->second.get_if<std::uint64_t>(); value != nullptr) {
        return *value;
    }
    return fallback;
}

} // namespace detail

} // namespace gr::blocks::ofdm

#endif // GNURADIO_OFDM_NUMEROLOGY_HPP
