#ifndef GNURADIO_TESTING_INIT_CHECKS_HPP
#define GNURADIO_TESTING_INIT_CHECKS_HPP

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <expected>
#include <format>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include <gnuradio-4.0/Exception.hpp>
#include <gnuradio-4.0/Settings.hpp>
#include <gnuradio-4.0/Tag.hpp>

namespace gr::testing {

namespace detail {

// the failed keys of a set's result; a key that still waits throws, and the exception names every waiting key with its
// cause and every failed key of the call
[[nodiscard]] inline settings::Rejected failedOrThrow(std::string_view caller, const settings::Values& values) {
    settings::Rejected waiting;
    settings::Rejected failed;
    for (const auto& [key, entry] : values) {
        if (entry.isPending()) {
            waiting.push_back(settings::Rejection{.key = std::string(key), .reason = entry.reason});
        } else if (entry.isFailed()) {
            failed.push_back(settings::Rejection{.key = std::string(key), .reason = entry.reason});
        }
    }
    if (!waiting.empty()) {
        throw gr::exception(std::format("{}: the set left keys waiting: {}; failed: {}", caller, settings::describeRejected(waiting), failed.empty() ? std::string("none") : settings::describeRejected(failed)));
    }
    return failed;
}

} // namespace detail

/// The value a read of `block` returns for each key that holds one.
template<typename TBlock>
[[nodiscard]] property_map inForce(const TBlock& block) {
    return settings::heldValues(block.get());
}

/// Sets `changes` on `block` and waits for their apply: at the call on a block that no graph holds and that does not
/// run, at its next work call on a block a scheduler runs. Returns the call's refusals, or each key that failed; empty
/// when every key applied. A key that still waits, on a block of a graph that does not run or one whose work call did
/// not come within the timeout, would read as a refusal that never happened: the call throws a gr::exception that
/// names every waiting key with its cause and every failed key, so the case fails and the cases after it run.
template<typename TBlock>
settings::Rejected setAndApply(TBlock& block, const property_map& changes) {
    const std::expected<settings::Values, settings::Rejected> result = block.set(changes);
    if (!result.has_value()) {
        return result.error();
    }
    return detail::failedOrThrow("setAndApply()", *result);
}

/// Sets `changes` on `block`, which runs outside a graph and which the test feeds through direct work calls: the test's
/// thread is the block's worker. A second thread makes a waiting set, and this thread applies it with
/// `applyChangedSettings()`, the call a block that applies on its own thread makes, so the change lands at the sample
/// the test reached; a key the block forwards goes out as a tag at the port's next sample. The result, and the
/// exception on a key that still waits at the set's timeout, are those of setAndApply. The set waits `timeout` and not
/// the block's own, which a check of a large value outlasts on a slow machine.
template<typename TBlock>
settings::Rejected setAndApplyFedByHand(TBlock& block, const property_map& changes, std::chrono::milliseconds timeout = std::chrono::seconds{60}) {
    std::expected<settings::Values, settings::Rejected> result;
    std::atomic<bool>                                   returned{false};
    std::thread                                         setter([&] {
        result = block.set(changes, timeout);
        returned.store(true, std::memory_order_release);
    });
    while (!returned.load(std::memory_order_acquire)) {
        block.applyChangedSettings();
        std::this_thread::yield();
    }
    setter.join();
    if (!result.has_value()) {
        return result.error();
    }
    return detail::failedOrThrow("setAndApplyFedByHand()", *result);
}

/// Sets `changes` on `block`, which a graph holds and which does not run, so they wait for its next start. Returns the
/// call's refusals, or each key that failed; empty when every key applied or waits for the start.
template<typename TBlock>
settings::Rejected setBeforeStart(TBlock& block, const property_map& changes) {
    const std::expected<settings::Values, settings::Rejected> result = block.set(changes);
    if (!result.has_value()) {
        return result.error();
    }
    settings::Rejected failed;
    for (const auto& [key, entry] : *result) {
        if (entry.isFailed()) {
            failed.push_back(settings::Rejection{.key = key, .reason = entry.reason});
        }
    }
    return failed;
}

/// True when a block built from `constructed` refuses its initialization.
template<typename TBlock>
[[nodiscard]] bool initRefused(property_map constructed) {
    TBlock block(std::move(constructed));
    return !block.check({}).has_value();
}

/// Sets `changes` on `block`, which no graph holds, so they apply at the call. True when the block refuses every key,
/// in its check or in its apply.
template<typename TBlock>
[[nodiscard]] bool refusesAll(TBlock& block, property_map changes) {
    const std::size_t keys   = changes.size();
    const auto        result = block.set(std::move(changes));
    if (!result.has_value()) {
        return true; // the check refused the whole call
    }
    return static_cast<std::size_t>(std::ranges::count_if(*result, [](const auto& entry) { return entry.second.isFailed(); })) == keys;
}

/// Initializes `block`, which no graph holds, as its first check does. A refusal throws a gr::exception that names each
/// refused key with its reason.
template<typename TBlock>
void initialize(TBlock& block) {
    if (const auto initialized = block.check({}); !initialized.has_value()) {
        throw gr::exception(std::format("the block refused its settings: {}", settings::describeRejected(initialized.error())));
    }
}

/// Sets `changes` on `block` and waits for their apply, as setAndApply does. A refused or failed key throws a
/// gr::exception that names each such key with its reason.
template<typename TBlock>
void applyOrThrow(TBlock& block, const property_map& changes) {
    if (const settings::Rejected failed = setAndApply(block, changes); !failed.empty()) {
        throw gr::exception(std::format("the block refused the change: {}", settings::describeRejected(failed)));
    }
}

} // namespace gr::testing

#endif // GNURADIO_TESTING_INIT_CHECKS_HPP
