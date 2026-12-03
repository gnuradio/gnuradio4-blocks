#ifndef GNURADIO_TESTING_BACKGROUND_RUN_HPP
#define GNURADIO_TESTING_BACKGROUND_RUN_HPP

#include <chrono>
#include <concepts>
#include <expected>
#include <thread>

#include <gnuradio-4.0/LifeCycle.hpp>
#include <gnuradio-4.0/Message.hpp>

namespace gr::testing {

/// Runs the graph `scheduler` holds on a thread of its own from construction until `stop()`, which the destructor
/// calls; `result` holds the run's result after it. The graph must run until the stop: a set on a block of a run that
/// ended waits for nothing and fails the case. A test sets a block of the run through the block's own calls, and a
/// waiting set returns once the block applies it at its next work call.
template<typename TScheduler>
struct BackgroundRun {
    TScheduler&                scheduler;
    std::expected<void, Error> result{};
    std::thread                runner;

    explicit BackgroundRun(TScheduler& running) : scheduler(running), runner([this] { result = scheduler.runAndWait(); }) {}
    BackgroundRun(const BackgroundRun&)            = delete;
    BackgroundRun& operator=(const BackgroundRun&) = delete;
    ~BackgroundRun() { stop(); }

    void stop() {
        if (runner.joinable()) {
            scheduler.requestStop();
            runner.join();
        }
    }
};

/// True once `holds()` returns true, false when it does not within `timeout`.
template<std::predicate TCondition>
[[nodiscard]] bool awaitCondition(TCondition holds, std::chrono::milliseconds timeout = std::chrono::seconds(5)) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!holds()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

/// True once `block` runs, false when it does not within `timeout`. The state reads RUNNING before the block's start
/// hook runs and before its settings take a waiting set, so a test that reads a member the start hook writes, or sets
/// the block, first waits for a sign of the block's first work call that the test can read.
template<typename TBlock>
[[nodiscard]] bool awaitRunning(const TBlock& block, std::chrono::milliseconds timeout = std::chrono::seconds(5)) {
    return awaitCondition([&block] { return block.state() == lifecycle::State::RUNNING; }, timeout);
}

} // namespace gr::testing

#endif // GNURADIO_TESTING_BACKGROUND_RUN_HPP
