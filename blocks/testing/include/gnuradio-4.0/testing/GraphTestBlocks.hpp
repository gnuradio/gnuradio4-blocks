#ifndef GNURADIO_TESTING_GRAPH_TEST_BLOCKS_HPP
#define GNURADIO_TESTING_GRAPH_TEST_BLOCKS_HPP

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <format>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/DataSet.hpp>
#include <gnuradio-4.0/PmtTypeHelpers.hpp>
#include <gnuradio-4.0/Tag.hpp>
#include <gnuradio-4.0/Tensor.hpp>
#include <gnuradio-4.0/algorithm/dataset/DataSetRecords.hpp>
#include <gnuradio-4.0/algorithm/dataset/IndexedMaps.hpp>
#include <gnuradio-4.0/formatter/ValueFormatter.hpp>
#include <gnuradio-4.0/meta/formatter.hpp>

namespace gr::blocks::testing {

namespace detail {

/// Returns whether the distance between the samples is at most `tolerance + relativeTolerance * |reference|`.
/// With finite tolerances, the comparison runs at a quarter of the scale when the distance or the bound exceeds
/// the largest double. At that scale the distance between two finite samples, real or complex, stays finite.
/// A bound that still exceeds the largest double then exceeds every such distance.
/// With a non-finite tolerance, the comparison runs at full scale. A quarter of a subnormal expected sample can
/// round to zero, and an infinite relative tolerance times zero is NaN.
template<typename Sample>
[[nodiscard]] bool withinDistance(const Sample& value, const Sample& reference, double tolerance, double relativeTolerance) {
    const double distance = std::abs(value - reference);
    const double bound    = tolerance + relativeTolerance * std::abs(reference);
    if (!std::isfinite(tolerance) || !std::isfinite(relativeTolerance)) {
        return distance <= bound;
    }
    if (std::isfinite(distance) && std::isfinite(bound)) {
        return distance <= bound;
    }
    constexpr double scale = 0.25;
    return std::abs(value * scale - reference * scale) <= tolerance * scale + relativeTolerance * std::abs(reference * scale);
}

/// A NaN matches a NaN. An infinity, or a complex value with an infinite part, matches only an equal value. Any other
/// value matches within the tolerances.
template<typename T>
[[nodiscard]] bool withinTolerance(const T& value, const T& reference, double tolerance, double relativeTolerance) {
    if constexpr (meta::complex_like<T>) {
        const bool valueNan     = std::isnan(value.real()) || std::isnan(value.imag());
        const bool referenceNan = std::isnan(reference.real()) || std::isnan(reference.imag());
        if (valueNan || referenceNan) {
            return valueNan && referenceNan;
        }
        const bool valueInf     = std::isinf(value.real()) || std::isinf(value.imag());
        const bool referenceInf = std::isinf(reference.real()) || std::isinf(reference.imag());
        if (valueInf || referenceInf) {
            return value == reference;
        }
        return withinDistance(std::complex<double>(value), std::complex<double>(reference), tolerance, relativeTolerance);
    } else {
        if constexpr (std::floating_point<T>) {
            if (std::isnan(value) || std::isnan(reference)) {
                return std::isnan(value) && std::isnan(reference);
            }
            if (std::isinf(value) || std::isinf(reference)) {
                return value == reference;
            }
        }
        if constexpr (std::same_as<T, double>) {
            return withinDistance(value, reference, tolerance, relativeTolerance);
        } else {
            return withinDistance(static_cast<double>(value), static_cast<double>(reference), tolerance, relativeTolerance);
        }
    }
}

/// Calls `fn` with the identity of the numeric type `type` names. Returns false for a type that is not numeric.
template<typename Fn>
[[nodiscard]] bool withNumericType(pmt::Value::ValueType type, Fn&& fn) {
    using enum pmt::Value::ValueType;
    switch (type) {
    case Int8: return fn(std::type_identity<std::int8_t>{});
    case Int16: return fn(std::type_identity<std::int16_t>{});
    case Int32: return fn(std::type_identity<std::int32_t>{});
    case Int64: return fn(std::type_identity<std::int64_t>{});
    case UInt8: return fn(std::type_identity<std::uint8_t>{});
    case UInt16: return fn(std::type_identity<std::uint16_t>{});
    case UInt32: return fn(std::type_identity<std::uint32_t>{});
    case UInt64: return fn(std::type_identity<std::uint64_t>{});
    case Float32: return fn(std::type_identity<float>{});
    case Float64: return fn(std::type_identity<double>{});
    default: return false;
    }
}

/// Converts `value` to `U` and compares it with `reference`. The converted value must convert back to `value`.
template<typename U>
[[nodiscard]] bool equalAs(const pmt::Value& value, const pmt::Value& reference) {
    const std::expected<U, std::string> converted = pmt::convert_numerically<U>(value);
    const U*                            wanted    = reference.get_if<U>();
    if (!converted.has_value() || wanted == nullptr || *converted != *wanted) {
        return false;
    }
    return withNumericType(value.value_type(), [&]<typename V>(std::type_identity<V>) {
        const std::expected<V, std::string> back     = pmt::convert_numerically<V>(pmt::Value(*converted));
        const V*                            received = value.get_if<V>();
        return back.has_value() && received != nullptr && *back == *received;
    });
}

/// Compares a numeric expected value in its own type and any other value by type and content.
[[nodiscard]] inline bool valueMatches(const pmt::Value& value, const pmt::Value& reference) {
    if (!reference.is_integral() && !reference.is_floating_point()) {
        return value == reference;
    }
    return withNumericType(reference.value_type(), [&]<typename U>(std::type_identity<U>) { return equalAs<U>(value, reference); });
}

/// Formats a value. A floating-point value takes the shortest text that reads back to the same value.
[[nodiscard]] inline std::string describe(const pmt::Value& value) {
    if (const float* single = value.get_if<float>(); single != nullptr) {
        return std::format("{}", *single);
    }
    if (const double* wide = value.get_if<double>(); wide != nullptr) {
        return std::format("{}", *wide);
    }
    return std::format("{}", value);
}

/// Formats a received and an expected value as "<received>, expected <expected>". Each value carries its type
/// when the types differ.
[[nodiscard]] inline std::string describeMismatch(const pmt::Value& value, const pmt::Value& reference) {
    if (value.value_type() == reference.value_type() && value.container_type() == reference.container_type()) {
        return std::format("{}, expected {}", describe(value), describe(reference));
    }
    return std::format("{} ({}), expected {} ({})", describe(value), pmt::detail::type_name(value), describe(reference), pmt::detail::type_name(reference));
}

/// Returns the first difference between a received map and an expected one. Each listed key must arrive with a
/// matching value, and a key listed with a null value must be missing. With `exact`, an unlisted key is a difference.
[[nodiscard]] inline std::optional<std::string> mapMismatch(const property_map& value, const property_map& reference, bool exact) {
    for (const auto& [key, wanted] : reference) {
        const auto found = value.find(key);
        if (wanted.is_monostate()) {
            if (found != value.end()) {
                return std::format("key '{}' is {}, expected no such key", std::string_view(key), describe(found->second));
            }
            continue;
        }
        if (found == value.end()) {
            return std::format("key '{}' is missing, expected {}", std::string_view(key), describe(wanted));
        }
        if (!valueMatches(found->second, wanted)) {
            return std::format("key '{}' is {}", std::string_view(key), describeMismatch(found->second, wanted));
        }
    }
    if (exact) {
        for (const auto& [key, received] : value) {
            if (!reference.contains(key)) {
                return std::format("key '{}' is {}, expected no such key", std::string_view(key), describe(received));
            }
        }
    }
    return std::nullopt;
}

/// Returns whether two sets of timing events hold equal indices in the same order, their maps compared by
/// `mapMismatch`.
[[nodiscard]] inline bool eventsMatch(const gr::dataset::TimingEvents& value, const gr::dataset::TimingEvents& reference, bool exact) {
    if (value.size() != reference.size()) {
        return false;
    }
    for (std::size_t list = 0UZ; list < value.size(); ++list) {
        if (value[list].size() != reference[list].size()) {
            return false;
        }
        for (std::size_t event = 0UZ; event < value[list].size(); ++event) {
            if (value[list][event].first != reference[list][event].first || mapMismatch(value[list][event].second, reference[list][event].second, exact).has_value()) {
                return false;
            }
        }
    }
    return true;
}

/// One record of ExpectDataSetSink's `records`: the DataSet fields it lists, and the keys of `meta_absent` and
/// `meta_present`.
template<typename T>
struct ExpectedRecord {
    gr::dataset::DataSetRecord<T> fields{};
    std::vector<std::string>      metaAbsent{};
    std::vector<std::string>      metaPresent{};
};

/// Reads record `index`: `meta_absent` and `meta_present` here, the other fields as `gr::dataset::readDataSetRecord`.
template<typename T>
[[nodiscard]] std::expected<ExpectedRecord<T>, std::string> readExpectedRecord(std::size_t index, const property_map& fields) {
    ExpectedRecord<T> result;
    property_map      dataSetFields;
    for (const auto& [key, value] : fields) {
        const std::string_view field(key);
        if (field != "meta_absent" && field != "meta_present") {
            dataSetFields.emplace(key, value);
            continue;
        }
        std::expected<std::vector<std::string>, std::string> keys = gr::dataset::readStrings(value);
        if (!keys.has_value()) {
            return std::unexpected(std::format("record {} field '{}' {}", index, field, keys.error()));
        }
        (field == "meta_absent" ? result.metaAbsent : result.metaPresent) = std::move(*keys);
    }
    std::expected<gr::dataset::DataSetRecord<T>, std::string> record = gr::dataset::readDataSetRecord<T>(index, dataSetFields);
    if (!record.has_value()) {
        return std::unexpected(record.error());
    }
    result.fields = std::move(*record);
    return result;
}

} // namespace detail

GR_REGISTER_BLOCK(gr::blocks::testing::ExpectSink, [T], [ uint8_t, int16_t, uint16_t, int32_t, uint32_t, float, double, std::complex<float>, std::complex<double> ])

template<typename T>
struct ExpectSink : Block<ExpectSink<T>> {
    using Description = Doc<R""(@brief Compares the input stream with `expected` and reports the first difference as an error.

A sample matches when its distance from the expected sample is at most
`tolerance + relative_tolerance * |expected|`. A NaN matches a NaN, and an infinity matches the same infinity.
A complex sample with an infinite part matches only an equal sample.
The first sample that does not match ends the run with an error that names its index, its value and the
expected value. A stream shorter than `expected` ends with an error that names both counts. A sample past the
end of `expected` ends the run with an error that names its index.
A non-empty `tag_key` also checks the tags. The sample indices of the tags carrying that key must equal
`tag_indices` when the stream ends, each index counted once. An empty `tag_indices` requires that no tag
carries the key. A tag at the end-of-stream index, one past the last sample, has the sample count as its index.
`expected_tags` maps sample indices to the tags expected there, in the form of the `tags` setting of
`basic::VectorSource`. Each key of the map is a sample index written as a decimal string, and each value is a map of
tag keys and values or a list of such maps. The block reads `expected_tags` when it starts.
A map checks keys. Every key it lists must arrive on a tag at its index, on one tag or spread over several.
A list checks tags. As many tags as the list holds must arrive at its index, and the tag at each position must carry
every key of the map at that position. A tag that carries only the end-of-stream key is not counted. A tag a block
forwards from its settings counts as a tag of the list at its index.
A tag key matches a listed key only as spelled. A numeric expected value is compared in its
own type: the received value must convert to that type and back without loss and be equal. Any other
value must have the same type and be equal. A wrong value ends the run with an error that names the index, the key,
the received value and the expected value. A listed key still missing at the end of the stream ends the run
with an error that names the index, the key and the expected value. For a list, the error also names the position
of the tag. A tag past the end of a list ends the run with an error that names the index and the tag. A list
with tags still missing at the end of the stream ends the run with an error that names the index and both counts.
With `tags_exact`, a tag key not listed at its index ends the run with an error that names the index, the key
and the value. At an index with a list, the map at the tag's position lists the keys. This check skips the
end-of-stream key. A listed end-of-stream key is matched like any other.
`tags_exact` also refuses a setting an upstream block forwards as a tag, such as `gr:sample_rate`, unless
`expected_tags` lists it.
Two keys that name one index end the run with an error that names both spellings.
)"">;

    PortIn<T> in;

    struct Settings {
        Annotated<std::vector<T>, Doc<"expected samples">>            expected{};
        Annotated<double, Doc<"absolute tolerance">>                  tolerance          = 0.0;
        Annotated<double, Doc<"relative tolerance">>                  relative_tolerance = 0.0;
        Annotated<std::string, Doc<"checked tag key">>                tag_key{};
        Annotated<std::vector<gr::Size_t>, Doc<"tag indices">>        tag_indices{};
        Annotated<property_map, Doc<"expected tags by sample index">> expected_tags{};
        Annotated<bool, Doc<"exact tags">>                            tags_exact = false;

        GR_MAKE_REFLECTABLE(Settings, expected, tolerance, relative_tolerance, tag_key, tag_indices, expected_tags, tags_exact);
    } settings;

    struct Status {
        Annotated<gr::Size_t, Doc<"samples matched">> received = 0U;

        GR_MAKE_REFLECTABLE(Status, received);
    } status;

    GR_MAKE_REFLECTABLE(ExpectSink, in, settings, status);

    struct ExpectedTag {
        std::size_t index = 0UZ;
        std::string key{};
        pmt::Value  value{};
        bool        seen = false;
    };

    /// The tags a list expects at one index, in order, and the number that has arrived.
    struct ExpectedList {
        std::size_t               index = 0UZ;
        std::vector<property_map> maps{};
        std::size_t               seen = 0UZ;
    };

    bool                      _failed = false;
    std::vector<std::size_t>  _tagged{};
    std::vector<ExpectedTag>  _expectedTags{};
    std::vector<ExpectedList> _expectedLists{};

    void start() {
        status.received = 0U;
        _failed         = false;
        _tagged.clear();
        _expectedTags.clear();
        _expectedLists.clear();
        std::vector<std::pair<std::size_t, std::string_view>> spellings;
        for (const auto& [indexKey, entry] : settings.expected_tags.value) {
            const std::optional<std::size_t> index = gr::dataset::parseIndex<std::size_t>(std::string_view(indexKey));
            if (!index.has_value()) {
                failAtStart(std::format("expected_tags key '{}' is not a sample index", indexKey));
                return;
            }
            spellings.emplace_back(*index, std::string_view(indexKey));
            if (const property_map* tagMap = entry.template get_if<property_map>(); tagMap != nullptr) {
                for (const auto& [key, value] : *tagMap) {
                    _expectedTags.push_back(ExpectedTag{.index = *index, .key = std::string(key), .value = value});
                }
                continue;
            }
            const Tensor<pmt::Value>* list = entry.template get_if<Tensor<pmt::Value>>();
            if (list == nullptr) {
                failAtStart(std::format("expected_tags entry at sample {} is {}, expected a map of tag keys and values or a list of such maps", *index, entry));
                return;
            }
            ExpectedList expectedList{.index = *index};
            for (const pmt::Value& element : *list) {
                const property_map* map = element.get_if<property_map>();
                if (map == nullptr) {
                    failAtStart(std::format("expected_tags entry at sample {} holds {}, expected a map of tag keys and values", *index, element));
                    return;
                }
                expectedList.maps.push_back(*map);
            }
            _expectedLists.push_back(std::move(expectedList));
        }
        std::ranges::sort(spellings);
        if (const auto twice = std::ranges::adjacent_find(spellings, {}, &std::pair<std::size_t, std::string_view>::first); twice != spellings.end()) {
            failAtStart(std::format("expected_tags keys '{}' and '{}' both name sample {}", twice->second, std::next(twice)->second, twice->first));
            return;
        }
        std::ranges::sort(_expectedTags, {}, [](const ExpectedTag& tag) { return std::tie(tag.index, tag.key); });
        std::ranges::sort(_expectedLists, {}, &ExpectedList::index);
    }

    void stop() {
        if (!_failed && static_cast<std::size_t>(status.received.value) != settings.expected->size()) {
            _failed = true;
            this->emitErrorMessage("stop", std::format("the stream ended after {} samples, expected {}", status.received.value, settings.expected->size()));
        }
        if (!_failed && !settings.tag_key->empty()) {
            std::vector<std::size_t> wanted(settings.tag_indices->begin(), settings.tag_indices->end());
            std::ranges::sort(wanted);
            wanted.erase(std::ranges::unique(wanted).begin(), wanted.end());
            std::ranges::sort(_tagged);
            if (wanted != _tagged) {
                _failed = true;
                this->emitErrorMessage("stop", std::format("tags with key '{}' at {}, expected at {}", settings.tag_key.value, _tagged, wanted));
            }
        }
        if (!_failed && static_cast<std::size_t>(status.received.value) == settings.expected->size()) {
            if (std::optional<std::string> error = missingTag()) {
                _failed = true;
                this->emitErrorMessage("stop", *error);
            }
        }
    }

    /// Matches the samples, then assigns `received` once when samples matched.
    [[nodiscard]] work::Status processBulk(InputSpanLike auto& input) {
        std::size_t        nMatched = 0UZ;
        const work::Status result   = matchSamples(input, nMatched);
        if (nMatched > 0UZ) {
            status.received = static_cast<gr::Size_t>(status.received.value + nMatched);
        }
        return result;
    }

    [[nodiscard]] work::Status matchSamples(InputSpanLike auto& input, std::size_t& nMatched) {
        if (_failed) {
            return work::Status::ERROR;
        }
        if (!settings.tag_key->empty() || checksTags()) {
            if (std::optional<std::string> error = readTags(input)) {
                return fail("processBulk", *error);
            }
        }
        for (std::size_t i = 0UZ; i < input.size(); ++i) {
            const std::size_t index = static_cast<std::size_t>(status.received.value) + i;
            if (index >= settings.expected->size()) {
                nMatched = i;
                return fail("processBulk", std::format("sample {} is {}, beyond the {} expected samples", index, input[i], settings.expected->size()));
            }
            if (!detail::withinTolerance(input[i], settings.expected.value[index], settings.tolerance.value, settings.relative_tolerance.value)) {
                nMatched = i;
                return fail("processBulk", std::format("sample {} is {}, expected {}", index, input[i], settings.expected.value[index]));
            }
        }
        nMatched = input.size();
        return work::Status::OK;
    }

    /// The stream's last samples, then the tags at or past the end of the stream, which no sample carries.
    /// A listed tag still missing then fails the run. A wrong sample count fails the run in `stop()` instead.
    /// `stop()` repeats the missing-tag check for a stream that ends without the epilogue.
    [[nodiscard]] work::Status processEpilogue(InputSpanLike auto& input) {
        const work::Status result = processBulk(input);
        if (result != work::Status::OK || (settings.tag_key->empty() && !checksTags())) {
            return result;
        }
        const std::size_t end = input.streamIndex + input.size();
        for (const gr::Tag& tag : in.tagReader().get()) {
            if (tag.index < end) {
                continue;
            }
            if (std::optional<std::string> error = readTag(static_cast<std::size_t>(status.received.value) + (tag.index - end), tag.map)) {
                return fail("processEpilogue", *error);
            }
        }
        if (static_cast<std::size_t>(status.received.value) != settings.expected->size()) {
            return result;
        }
        if (std::optional<std::string> error = missingTag()) {
            return fail("processEpilogue", *error);
        }
        return result;
    }

    /// Returns the error for the lowest index with a listed key that has not arrived or a list with tags missing.
    [[nodiscard]] std::optional<std::string> missingTag() const {
        const auto missing   = std::ranges::find_if(_expectedTags, [](const ExpectedTag& tag) { return !tag.seen; });
        const auto shortList = std::ranges::find_if(_expectedLists, [](const ExpectedList& list) { return list.seen < list.maps.size(); });
        if (missing != _expectedTags.end() && (shortList == _expectedLists.end() || missing->index < shortList->index)) {
            return std::format("tag '{}' at sample {} is missing, expected {}", missing->key, missing->index, detail::describe(missing->value));
        }
        if (shortList != _expectedLists.end()) {
            return std::format("sample {} carries {} tags, expected {}", shortList->index, shortList->seen, shortList->maps.size());
        }
        return std::nullopt;
    }

    [[nodiscard]] bool checksTags() const { return !_expectedTags.empty() || !_expectedLists.empty() || settings.tags_exact.value; }

    /// A tag at a negative relative index belongs to an earlier call and is skipped.
    [[nodiscard]] std::optional<std::string> readTags(InputSpanLike auto& input) {
        for (const auto& [relIndex, tagMap] : input.tags()) {
            if (relIndex < 0 || static_cast<std::size_t>(relIndex) >= input.size()) {
                continue;
            }
            if (std::optional<std::string> error = readTag(static_cast<std::size_t>(status.received.value) + static_cast<std::size_t>(relIndex), tagMap.get())) {
                return error;
            }
        }
        return std::nullopt;
    }

    /// Records the index of a tag carrying `tag_key` and checks each key of the tag against `expected_tags`.
    [[nodiscard]] std::optional<std::string> readTag(std::size_t index, const property_map& map) {
        if (!settings.tag_key->empty() && map.contains(settings.tag_key.value) && !std::ranges::contains(_tagged, index)) {
            _tagged.push_back(index);
        }
        if (!checksTags()) {
            return std::nullopt;
        }
        if (const auto list = std::ranges::find(_expectedLists, index, &ExpectedList::index); list != _expectedLists.end()) {
            return readListedTag(*list, map);
        }
        for (const auto& [mapKey, value] : map) {
            const std::string_view key(mapKey);
            const auto             listed = std::ranges::find_if(_expectedTags, [index, key](const ExpectedTag& tag) { return tag.index == index && key == tag.key; });
            if (listed == _expectedTags.end()) {
                if (settings.tags_exact.value && key != tag::END_OF_STREAM.key()) {
                    return std::format("tag '{}' at sample {} is {}, expected no such tag", key, index, detail::describe(value));
                }
                continue;
            }
            if (!detail::valueMatches(value, listed->value)) {
                return std::format("tag '{}' at sample {} is {}", listed->key, index, detail::describeMismatch(value, listed->value));
            }
            listed->seen = true;
        }
        return std::nullopt;
    }

    /// Checks a tag at the index of `list` against the map at the next position of the list.
    [[nodiscard]] std::optional<std::string> readListedTag(ExpectedList& list, const property_map& map) {
        if (map.size() == 1UZ && map.contains(tag::END_OF_STREAM.key())) {
            return std::nullopt;
        }
        const std::size_t position = list.seen;
        if (position >= list.maps.size()) {
            return std::format("tag {} at sample {} is {}, beyond the {} tags expected there", position, list.index, pmt::Value(map), list.maps.size());
        }
        ++list.seen;
        const property_map& wanted = list.maps[position];
        for (const auto& [wantedKey, wantedValue] : wanted) {
            const auto found = map.find(wantedKey);
            if (found == map.end()) {
                return std::format("tag {} at sample {} lacks key '{}', expected {}", position, list.index, std::string_view(wantedKey), detail::describe(wantedValue));
            }
            if (!detail::valueMatches(found->second, wantedValue)) {
                return std::format("tag {} at sample {} key '{}' is {}", position, list.index, std::string_view(wantedKey), detail::describeMismatch(found->second, wantedValue));
            }
        }
        if (settings.tags_exact.value) {
            for (const auto& [mapKey, value] : map) {
                const std::string_view key(mapKey);
                if (!wanted.contains(mapKey) && key != tag::END_OF_STREAM.key()) {
                    return std::format("tag {} at sample {} key '{}' is {}, expected no such key", position, list.index, key, detail::describe(value));
                }
            }
        }
        return std::nullopt;
    }

    void failAtStart(const std::string& message) {
        _failed = true;
        this->emitErrorMessage("start", message);
    }

    [[nodiscard]] work::Status fail(std::string_view endpoint, const std::string& message) {
        _failed = true;
        this->emitErrorMessage(endpoint, message);
        return work::Status::ERROR;
    }
};

GR_REGISTER_BLOCK(gr::blocks::testing::ExpectDataSetSink, [T], [ uint8_t, float ])

template<typename T>
struct ExpectDataSetSink : Block<ExpectDataSetSink<T>> {
    using Description = Doc<R""(@brief Compares each input DataSet with the record of `records` at its index and reports the first difference as an error.

`records` takes the form of the `records` setting of `basic::DataSetSource`, and a record checks only the fields it
lists. An empty record accepts any DataSet.
`signal_values` must hold as many values as the record lists. A value matches when its distance from the expected
value is at most `tolerance + relative_tolerance * |expected|`. A NaN matches a NaN, and an infinity matches the
same infinity. `signal_names`, `signal_quantities`, `signal_units`, `axis_names`, `extents` and `timestamp` must be
equal.
`meta_information` must hold as many maps as the record lists. Each key of a listed map must arrive in the map at
the same position. A numeric expected value is compared in its own type: the received value must convert to that
type and back without loss and be equal. Any other value must have the same type and be equal. A key listed with a
null value must be missing. `meta_absent` lists keys that every map of the DataSet must lack. `meta_present` lists
keys that every map of the DataSet must carry, with any value, and a DataSet without a meta map lacks them.
With `meta_exact`, a key that a listed meta map or event map does not list ends the run with an error. A record
without `meta_information` accepts any meta map.
`timing_events` must hold as many lists as the record lists, each with the listed events in order. Two events match
when their indices are equal and their maps match as the meta maps do.
The block reads `records` when it starts and refuses a malformed record as `basic::DataSetSource` does.
A DataSet that does not match ends the run with an error that names the record index, the field, the received value
and the expected value. A DataSet past the last record ends the run with an error that names its index. A stream
that ends with fewer DataSets than `records` lists ends with an error that names both counts.
)"">;

    PortIn<DataSet<T>, Async> in;

    struct Settings {
        Annotated<property_map, Doc<"expected DataSets by record index">> records{};
        Annotated<double, Doc<"absolute tolerance">>                      tolerance          = 0.0;
        Annotated<double, Doc<"relative tolerance">>                      relative_tolerance = 0.0;
        Annotated<bool, Doc<"exact metadata">>                            meta_exact         = false;

        GR_MAKE_REFLECTABLE(Settings, records, tolerance, relative_tolerance, meta_exact);
    } settings;

    struct Status {
        Annotated<gr::Size_t, Doc<"DataSets matched">> received = 0U;

        GR_MAKE_REFLECTABLE(Status, received);
    } status;

    GR_MAKE_REFLECTABLE(ExpectDataSetSink, in, settings, status);

    std::vector<detail::ExpectedRecord<T>> _expected{};
    bool                                   _failed = false;

    void start() {
        status.received = 0U;
        _failed         = false;
        _expected.clear();
        std::expected<std::vector<property_map>, std::string> maps = gr::dataset::readRecordMaps(settings.records.value);
        if (!maps.has_value()) {
            failAtStart(maps.error());
            return;
        }
        _expected.reserve(maps->size());
        for (std::size_t i = 0UZ; i < maps->size(); ++i) {
            std::expected<detail::ExpectedRecord<T>, std::string> record = detail::readExpectedRecord<T>(i, (*maps)[i]);
            if (!record.has_value()) {
                failAtStart(record.error());
                return;
            }
            _expected.push_back(std::move(*record));
        }
    }

    void stop() {
        if (!_failed && static_cast<std::size_t>(status.received.value) != _expected.size()) {
            _failed = true;
            this->emitErrorMessage("stop", std::format("the stream ended after {} DataSets, expected {}", status.received.value, _expected.size()));
        }
    }

    /// Matches the records, then assigns `received` once when records matched.
    [[nodiscard]] work::Status processBulk(InputSpanLike auto& input) {
        std::size_t        nMatched = 0UZ;
        const work::Status result   = matchRecords(input, nMatched);
        if (nMatched > 0UZ) {
            status.received = static_cast<gr::Size_t>(status.received.value + nMatched);
        }
        return result;
    }

    [[nodiscard]] work::Status matchRecords(InputSpanLike auto& input, std::size_t& nMatched) {
        if (_failed) {
            return work::Status::ERROR;
        }
        for (std::size_t i = 0UZ; i < input.size(); ++i) {
            const std::size_t index = static_cast<std::size_t>(status.received.value) + i;
            if (index >= _expected.size()) {
                return fail(std::format("record {} is beyond the {} expected records", index, _expected.size()));
            }
            if (std::optional<std::string> error = mismatch(index, input[i], _expected[index])) {
                return fail(*error);
            }
            nMatched = i + 1UZ;
        }
        std::ignore = input.consume(input.size());
        return work::Status::OK;
    }

    /// Returns the first difference between DataSet `index` and its record, in the order of the Description.
    [[nodiscard]] std::optional<std::string> mismatch(std::size_t index, const DataSet<T>& value, const detail::ExpectedRecord<T>& expectedRecord) const {
        const gr::dataset::DataSetRecord<T>& record    = expectedRecord.fields;
        const DataSet<T>&                    reference = record.dataSet;
        const auto                           differs   = [index, &record]<typename Field>(std::string_view field, const Field& actual, const Field& wanted) -> std::optional<std::string> {
            if (!record.lists(field) || actual == wanted) {
                return std::nullopt;
            }
            return std::format("record {} field '{}' is {}, expected {}", index, field, actual, wanted);
        };
        if (record.lists("signal_values")) {
            if (value.signal_values.size() != reference.signal_values.size()) {
                return std::format("record {} field 'signal_values' holds {} values, expected {}", index, value.signal_values.size(), reference.signal_values.size());
            }
            for (std::size_t v = 0UZ; v < value.signal_values.size(); ++v) {
                if (!detail::withinTolerance(value.signal_values[v], reference.signal_values[v], settings.tolerance.value, settings.relative_tolerance.value)) {
                    return std::format("record {} field 'signal_values' value {} is {}, expected {}", index, v, value.signal_values[v], reference.signal_values[v]);
                }
            }
        }
        if (auto error = differs("signal_names", value.signal_names, reference.signal_names)) {
            return error;
        }
        if (auto error = differs("signal_quantities", value.signal_quantities, reference.signal_quantities)) {
            return error;
        }
        if (auto error = differs("signal_units", value.signal_units, reference.signal_units)) {
            return error;
        }
        if (auto error = differs("axis_names", value.axis_names, reference.axis_names)) {
            return error;
        }
        if (auto error = differs("extents", value.extents, reference.extents)) {
            return error;
        }
        if (auto error = differs("timestamp", value.timestamp, reference.timestamp)) {
            return error;
        }
        if (record.lists("meta_information")) {
            if (value.meta_information.size() != reference.meta_information.size()) {
                return std::format("record {} field 'meta_information' holds {} maps, expected {}", index, value.meta_information.size(), reference.meta_information.size());
            }
            for (std::size_t m = 0UZ; m < value.meta_information.size(); ++m) {
                if (std::optional<std::string> error = detail::mapMismatch(value.meta_information[m], reference.meta_information[m], settings.meta_exact.value)) {
                    const std::string position = value.meta_information.size() > 1UZ ? std::format("map {} ", m) : std::string{};
                    return std::format("record {} field 'meta_information' {}{}", index, position, *error);
                }
            }
        }
        for (const property_map& map : value.meta_information) {
            for (const std::string& key : expectedRecord.metaAbsent) {
                if (const auto found = map.find(key); found != map.end()) {
                    return std::format("record {} field 'meta_absent' key '{}' is {}, expected no such key", index, key, detail::describe(found->second));
                }
            }
        }
        for (const std::string& key : expectedRecord.metaPresent) {
            if (value.meta_information.empty()) {
                return std::format("record {} field 'meta_present' key '{}' is missing, the DataSet has no meta map", index, key);
            }
            for (const property_map& map : value.meta_information) {
                if (!map.contains(key)) {
                    return std::format("record {} field 'meta_present' key '{}' is missing", index, key);
                }
            }
        }
        if (record.lists("timing_events") && !detail::eventsMatch(value.timing_events, reference.timing_events, settings.meta_exact.value)) {
            return std::format("record {} field 'timing_events' is {}, expected {}", index, value.timing_events, reference.timing_events);
        }
        return std::nullopt;
    }

    void failAtStart(const std::string& message) {
        _failed = true;
        this->emitErrorMessage("start", message);
    }

    [[nodiscard]] work::Status fail(const std::string& message) {
        _failed = true;
        this->emitErrorMessage("processBulk", message);
        return work::Status::ERROR;
    }
};

} // namespace gr::blocks::testing

#endif // GNURADIO_TESTING_GRAPH_TEST_BLOCKS_HPP
