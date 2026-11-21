#include <atomic>
#include <cstdint>
#include <future>
#include <ranges>
#include <thread>

#include <boost/ut.hpp>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/Buffer.hpp>
#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/meta/UnitTestHelper.hpp>
#include <gnuradio-4.0/meta/formatter.hpp>
#include <gnuradio-4.0/meta/reflection.hpp>

#include <gnuradio-4.0/basic/DataSink.hpp>
#include <gnuradio-4.0/basic/NullSources.hpp>
#include <gnuradio-4.0/basic/StreamToDataSet.hpp>
#include <gnuradio-4.0/testing/Delay.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>
#include <gnuradio-4.0/testing/TestSpans.hpp>

using namespace std::chrono_literals;

namespace gr::blocks::basic::data_sink_test {

constexpr auto kProcessingDelayMs = 600u;

template<typename T>
std::vector<T> getIota(std::size_t n, const T& first = {}) {
    std::vector<T> v(n);
    std::iota(v.begin(), v.end(), first);
    return v;
}

/**
 * Example tag matcher (trigger::Matcher implementation) for the multiplexed listener case (interleaved data). As a toy example, we use
 * data tagged as Year/Month/Day.
 *
 * For each of year, month, day, the user can specify whether:
 *
 *  - option not set: The field is to be ignored
 *  - -1: Whenever a change between the previous and the current tag is observed, start a new data set (StopAndStart)
 *  - other values >= 0: A new dataset is started when the tag matches, and stopped, when a tag doesn't match
 *
 * (Note that this Matcher is stateful and remembers the last tag seen)
 */
struct Matcher {
    std::optional<int>                       year;
    std::optional<int>                       month;
    std::optional<int>                       day;
    std::optional<std::tuple<int, int, int>> last_seen;
    bool                                     last_matched = false;

    explicit Matcher(std::optional<int> year_, std::optional<int> month_, std::optional<int> day_) : year(year_), month(month_), day(day_) {}

    static inline bool same(int x, std::optional<int> other) { return other && x == *other; }

    static inline bool changed(int x, std::optional<int> other) { return !same(x, other); }

    [[nodiscard]] trigger::MatchResult operator()(std::string_view /* filterSpec */, const Tag& tag, const property_map& /* filter state */) {
        const auto ty = tag.get("YEAR");
        const auto tm = tag.get("MONTH");
        const auto td = tag.get("DAY");
        if (!ty || !tm || !td) {
            return trigger::MatchResult::Ignore;
        }

        const auto tup        = std::make_tuple(ty->get().value_or(0), tm->get().value_or(0), td->get().value_or(0));
        const auto& [y, m, d] = tup;
        const auto ly         = last_seen ? std::optional<int>(std::get<0>(*last_seen)) : std::nullopt;
        const auto lm         = last_seen ? std::optional<int>(std::get<1>(*last_seen)) : std::nullopt;
        const auto ld         = last_seen ? std::optional<int>(std::get<2>(*last_seen)) : std::nullopt;

        const auto yearRestart  = year && *year == -1 && changed(y, ly);
        const auto yearMatches  = !year || *year == -1 || same(y, year);
        const auto monthRestart = month && *month == -1 && changed(m, lm);
        const auto monthMatches = !month || *month == -1 || same(m, month);
        const auto dayRestart   = day && *day == -1 && changed(d, ld);
        const auto dayMatches   = !day || *day == -1 || same(d, day);
        const auto matches      = yearMatches && monthMatches && dayMatches;
        const auto restart      = yearRestart || monthRestart || dayRestart;

        auto r = trigger::MatchResult::Ignore;

        if (!matches) {
            r = trigger::MatchResult::NotMatching;
        } else if (!last_matched || restart) {
            r = trigger::MatchResult::Matching;
        }

        last_seen    = tup;
        last_matched = matches;
        return r;
    }
};

static Tag makeTag(std::size_t index, int year, int month, int day) { return Tag{index, {{"YEAR", year}, {"MONTH", month}, {"DAY", day}}}; }

static std::vector<Tag> makeTestTags(std::size_t firstIndex, std::size_t interval, std::size_t nTagsPerIndex = 1UZ) {
    std::vector<Tag> tags;
    for (int y = 1; y <= 3; ++y) {
        for (int m = 1; m <= 2; ++m) {
            for (int d = 1; d <= 3; ++d) {
                for (int iT = 0; iT < static_cast<int>(nTagsPerIndex); ++iT) {
                    tags.push_back(makeTag(firstIndex, y + iT, m + iT, d + iT));
                }
                firstIndex += interval;
            }
        }
    }
    return tags;
}

static std::string toAsciiArt(std::span<trigger::MatchResult> states) {
    bool        started = false;
    std::string r;
    for (auto s : states) {
        switch (s) {
        case trigger::MatchResult::Matching:
            r += started ? "||#" : "|#";
            started = true;
            break;
        case trigger::MatchResult::NotMatching:
            r += started ? "|_" : "_";
            started = false;
            break;
        case trigger::MatchResult::Ignore: r += started ? "#" : "_"; break;
        }
    };
    return r;
}

template<trigger::Matcher TMatcher>
std::string runMatcherTest(std::span<const Tag> tags, TMatcher matcher) {
    std::vector<trigger::MatchResult> result;
    result.reserve(tags.size());
    for (const auto& tag : tags) {
        result.push_back(matcher("", tag, {}));
    }
    return toAsciiArt(result);
}

bool spinUntil(std::chrono::milliseconds timeout, auto fnc) {
    const auto start = std::chrono::steady_clock::now();

    while (std::chrono::steady_clock::now() - start < timeout) {
        if (fnc()) {
            return true;
        }
    }

    return false;
}

trigger::MatchResult isTrigger(std::string_view /* filterSpec */, const Tag& tag, const property_map& /* filter state */) {
    const auto v = tag.get(gr::tag::TRIGGER_NAME.key());
    return (v && gr::test::get_value_or_fail<std::string>(v->get()) == "TRIGGER") ? trigger::MatchResult::Matching : trigger::MatchResult::Ignore;
};

/// @brief Couples the sink's stream description to the `gr:` keys of the tags it receives.
template<typename TSink>
void coupleStreamDescription(TSink& sink) {
    using namespace gr::tag;
    boost::ut::expect(sink.setTagCouplings({{SAMPLE_RATE.name(), std::string(SAMPLE_RATE.key())}, {SIGNAL_NAME.name(), std::string(SIGNAL_NAME.key())},            //
                                               {SIGNAL_QUANTITY.name(), std::string(SIGNAL_QUANTITY.key())}, {SIGNAL_UNIT.name(), std::string(SIGNAL_UNIT.key())}, //
                                               {SIGNAL_MIN.name(), std::string(SIGNAL_MIN.key())}, {SIGNAL_MAX.name(), std::string(SIGNAL_MAX.key())}})
                          .has_value());
}

/// @brief Couples the rate, name, quantity and unit a StreamToDataSet writes into each DataSet to the stream's tags.
template<typename TFilter>
void coupleFilterDescription(TFilter& filter) {
    using namespace gr::tag;
    boost::ut::expect(filter
                          .setTagCouplings({{SAMPLE_RATE.name(), std::string(SAMPLE_RATE.key())}, {SIGNAL_NAME.name(), std::string(SIGNAL_NAME.key())}, //
                              {SIGNAL_QUANTITY.name(), std::string(SIGNAL_QUANTITY.key())}, {SIGNAL_UNIT.name(), std::string(SIGNAL_UNIT.key())}})
                          .has_value());
}

struct DataSetTestParams {
    std::size_t nSignalValues  = 0;
    std::string signalName     = "TestName";
    std::string signalUnit     = "TestUnit";
    std::string signalQuantity = "TestQuantity";
    float       rangeMin       = -2.f;
    float       rangeMax       = 2.f;

    std::ptrdiff_t timingEventIndex = 0;
    std::string    triggerName      = "TRIGGER";
    std::uint64_t  triggerTimeMax   = 0;
};

void checkDataSet(const DataSet<float>& dataset, std::vector<float>& receivedData, std::size_t& nReceivedTags, DataSetTestParams expectedParams = {}, std::source_location location = std::source_location::current()) {
    using namespace boost::ut;
    using namespace gr::tag;

    const auto                     locationStr = std::format("{}:{} ", location.file_name(), location.line());
    std::expected<void, gr::Error> dsCheck     = dataset::checkConsistency(dataset, "dataset - blocking polling trigger mode overlapping");
    expect(dsCheck.has_value()) << [&] { return std::format("unexpected: {}", dsCheck.error()); } << fatal;
    expect(eq(dataset.size(), 1UZ)) << locationStr;

    expect(eq(dataset.signal_values.size(), expectedParams.nSignalValues)) << locationStr;

    expect(eq(dataset.signalName(0UZ), expectedParams.signalName)) << locationStr;
    expect(eq(dataset.signalUnit(0UZ), expectedParams.signalUnit)) << locationStr;
    expect(eq(dataset.signalQuantity(0UZ), expectedParams.signalQuantity)) << locationStr;
    expect(eq(dataset.signalRange(0UZ), gr::Range<float>{expectedParams.rangeMin, expectedParams.rangeMax})) << locationStr;

    expect(eq(dataset.timingEvents(0UZ).size(), 1UZ)) << locationStr; // only trigger is stored
    expect(eq(dataset.timingEvents(0UZ)[0UZ].first, static_cast<std::ptrdiff_t>(expectedParams.timingEventIndex))) << locationStr;
    const auto eventMap = dataset.timingEvents(0UZ)[0UZ].second;
    expect(eq(eventMap.size(), 2UZ)) << locationStr;
    const bool containsTriggerName = eventMap.contains(TRIGGER_NAME.key());
    expect(containsTriggerName) << locationStr;
    if (containsTriggerName) {
        expect(eq(gr::test::get_value_or_fail<std::string>(eventMap.at(TRIGGER_NAME.key())), expectedParams.triggerName)) << locationStr;
    }
    const bool containsTriggerTime = eventMap.contains(TRIGGER_TIME.key());
    expect(containsTriggerTime) << locationStr;
    if (containsTriggerTime) {
        expect(lt(gr::test::get_value_or_fail<std::uint64_t>(eventMap.at(TRIGGER_TIME.key())), static_cast<std::uint64_t>(expectedParams.triggerTimeMax))) << locationStr;
    }

    receivedData.insert(receivedData.end(), dataset.signal_values.begin(), dataset.signal_values.end());
    nReceivedTags += dataset.timingEvents(0UZ).size();
};

// Publishes into every free slot of a poller. A sink that hands the poller anything then waits for space.
template<typename TPoller>
void fillPoller(TPoller& poller) {
    auto span = poller.writer.reserve(poller.writer.available());
    span.publish(span.size());
}

// Requests a stop of a running scheduler from another thread and returns how long the stop took. Past `bound`, it
// calls `drain` until the stop returns. A sink whose stop waits for poller space then still stops.
template<typename TScheduler, typename FDrain>
std::chrono::milliseconds timeStop(TScheduler& sched, std::chrono::milliseconds bound, FDrain&& drain) {
    using Clock = std::chrono::steady_clock;
    std::atomic<bool>       stopped{false};
    Clock::time_point       stoppedAt;
    const Clock::time_point requested = Clock::now();
    std::thread             stopper([&sched, &stopped, &stoppedAt] {
        sched.requestStop();
        stoppedAt = Clock::now();
        stopped.store(true, std::memory_order_release);
    });
    while (!stopped.load(std::memory_order_acquire)) {
        if (Clock::now() - requested > bound) {
            drain();
        }
        std::this_thread::sleep_for(1ms);
    }
    stopper.join();
    return std::chrono::duration_cast<std::chrono::milliseconds>(stoppedAt - requested);
}

// matches the tag that opens a window
struct StartMatcher {
    trigger::MatchResult operator()(std::string_view, const Tag& tag, const property_map&) const { return tag.get("START") ? trigger::MatchResult::Matching : trigger::MatchResult::Ignore; }
};

constexpr std::string_view policyName(OverflowPolicy policy) { return policy == OverflowPolicy::Backpressure ? "Backpressure" : "BoundedBackpressure"; }

} // namespace gr::blocks::basic::data_sink_test

using Scheduler = gr::scheduler::Simple<gr::scheduler::ExecutionPolicy::multi_threaded>;

const boost::ut::suite DataSinkTests = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::basic;
    using namespace gr::blocks::basic::data_sink_test;
    using namespace std::string_literals;
    using namespace gr::test;

    "continuous mode - callback"_test = [] {
        using namespace gr::tag;
        constexpr gr::Size_t  kSamples      = 200005;
        constexpr std::size_t kMaxChunkSize = 1000;

        const std::vector<Tag> srcTags = makeTestTags(0, 1234, 1);

        gr::Graph testGraph;
        auto&     src   = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float>>({{"n_samples_max", kSamples}, {"mark_tag", false}, //
                  {SIGNAL_NAME.name(), "TestName"}, {SIGNAL_UNIT.name(), "TestUnit"}, {SIGNAL_QUANTITY.name(), "TestQuantity"}, {SIGNAL_MIN.name(), -42.f}, {SIGNAL_MAX.name(), 42.f}});
        auto&     delay = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", kProcessingDelayMs}});
        auto&     sink  = testGraph.emplaceBlock<DataSink<float>>({{"name", "test_sink"}, {SIGNAL_NAME.name(), "TestName"}});
        coupleStreamDescription(sink);
        src._tags = srcTags;

        expect(testGraph.connect<"out", "in">(src, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, sink).has_value());

        std::atomic<std::size_t> samplesSeen1 = 0;
        std::atomic<std::size_t> chunksSeen1  = 0;
        auto                     callback     = [&samplesSeen1, &chunksSeen1, &kMaxChunkSize](std::span<const float> buffer) {
            for (std::size_t i = 0; i < buffer.size(); ++i) {
                expect(eq(buffer[i], static_cast<float>(samplesSeen1 + i)));
            }
            samplesSeen1 += buffer.size();
            chunksSeen1++;
            expect(le(buffer.size(), kMaxChunkSize));
        };

        std::mutex       m2;
        std::size_t      samplesSeen2 = 0;
        std::size_t      chunksSeen2  = 0;
        std::vector<Tag> receivedTags;
        auto             callbackWithTags = [&samplesSeen2, &chunksSeen2, &m2, &receivedTags, &kMaxChunkSize](std::span<const float> buffer, std::span<const Tag> tags) {
            for (std::size_t i = 0; i < buffer.size(); ++i) {
                expect(eq(buffer[i], static_cast<float>(samplesSeen2 + i)));
            }

            for (const auto& tag : tags) {
                expect(ge(tag.index, 0UZ));
                expect(lt(tag.index, buffer.size()));
            }

            auto lg       = std::lock_guard{m2};
            auto absolute = tags | std::views::transform([&samplesSeen2](const auto& t) { return gr::Tag{t.index + samplesSeen2, t.map}; });
            receivedTags.insert(receivedTags.end(), absolute.begin(), absolute.end());
            samplesSeen2 += buffer.size();
            chunksSeen2++;
            expect(le(buffer.size(), kMaxChunkSize));
        };

        auto callbackWithTagsAndSink = [&sink](std::span<const float>, std::span<const Tag>, const DataSink<float>& passedSink) {
            expect(eq(passedSink.name.value, "test_sink"s));
            expect(eq(sink.unique_name, passedSink.unique_name));
        };

        auto registerThread = std::thread([&] {
            gr::thread_pool::thread::setThreadName("qa_DS:registerThread");
            bool callbackRegistered                = false;
            bool callbackWithTagsRegistered        = false;
            bool callbackWithTagsAndSinkRegistered = false;

            expect(spinUntil(4s, [&] {
                if (!callbackRegistered) {
                    callbackRegistered = globalDataSinkRegistry().registerStreamingCallback<float>(DataSinkQuery::sinkName("test_sink"), kMaxChunkSize, callback);
                }
                if (!callbackWithTagsRegistered) {
                    callbackWithTagsRegistered = globalDataSinkRegistry().registerStreamingCallback<float>(DataSinkQuery::sinkName("test_sink"), kMaxChunkSize, callbackWithTags);
                }
                if (!callbackWithTagsAndSinkRegistered) {
                    callbackWithTagsAndSinkRegistered = globalDataSinkRegistry().registerStreamingCallback<float>(DataSinkQuery::sinkName("test_sink"), kMaxChunkSize, callbackWithTagsAndSink);
                }
                return callbackRegistered && callbackWithTagsRegistered && callbackWithTagsAndSinkRegistered;
            })) << boost::ut::fatal;
        });

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());
        registerThread.join();

        expect(eq(src._nSamplesProduced, kSamples));

        auto lg = std::lock_guard{m2};
        expect(ge(chunksSeen1.load(), 201UZ));
        expect(ge(chunksSeen2, 201UZ));
        expect(eq(samplesSeen1.load(), static_cast<std::size_t>(kSamples)));
        expect(eq(samplesSeen2, static_cast<std::size_t>(kSamples)));

        std::vector<Tag> srcAndMetaTags;
        // Add metadata tag published by DataSink
        srcAndMetaTags.emplace_back(0UZ, property_map{{SAMPLE_RATE.key(), src.settings.sample_rate.value}, {SIGNAL_MAX.key(), 42.f}, {SIGNAL_MIN.key(), -42.f}, //
                                             {SIGNAL_NAME.key(), "TestName"}, {SIGNAL_QUANTITY.key(), "TestQuantity"}, {SIGNAL_UNIT.key(), "TestUnit"}});
        // Add tag published by TagSource init with parameters
        srcAndMetaTags.emplace_back(0UZ, property_map{{SIGNAL_MAX.key(), 42.f}, {SIGNAL_MIN.key(), -42.f}, {SIGNAL_NAME.key(), "TestName"}, {SIGNAL_UNIT.key(), "TestUnit"}, //
                                             {SIGNAL_QUANTITY.key(), "TestQuantity"}});
        // Add the rate tag TagSource writes on its first sample
        srcAndMetaTags.emplace_back(0UZ, property_map{{SAMPLE_RATE.key(), src.settings.sample_rate.value}});

        // Add sources tags
        srcAndMetaTags.insert(srcAndMetaTags.end(), srcTags.begin(), srcTags.end());
        expect(gr::blocks::testing::equal_tag_lists(receivedTags, srcAndMetaTags));
    };

    "continuous mode - blocking/non-blocking polling"_test = [](bool isBlocking) {
        using namespace gr::tag;
        OverflowPolicy       overflowPolicy = isBlocking ? OverflowPolicy::Backpressure : OverflowPolicy::Drop;
        constexpr gr::Size_t kSamples       = 200005;

        gr::Graph  testGraph;
        const auto srcTags = makeTestTags(0, 1234, 2);
        auto&      src     = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float>>({{"n_samples_max", kSamples}, {"mark_tag", false}, //
                     {SIGNAL_NAME.name(), "TestName"}, {SIGNAL_UNIT.name(), "TestUnit"}, {SIGNAL_QUANTITY.name(), "TestQuantity"}, {SIGNAL_MIN.name(), -42.f}, {SIGNAL_MAX.name(), 42.f}});
        src._tags          = srcTags;
        auto& delay        = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", kProcessingDelayMs}});
        auto& sink         = testGraph.emplaceBlock<DataSink<float>>({{"name", "test_sink"}, {SIGNAL_NAME.name(), "TestName"}});
        coupleStreamDescription(sink);

        expect(testGraph.connect<"out", "in">(src, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, sink).has_value());

        auto invalidTypePoller = globalDataSinkRegistry().getStreamingPoller<double>(DataSinkQuery::sinkName("test_sink"));
        expect(eq(invalidTypePoller, nullptr));

        auto runner1 = std::async([overflowPolicy] {
            std::shared_ptr<StreamingPoller<float>> poller;
            expect(spinUntil(4s, [&poller, overflowPolicy] {
                poller = globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::sinkName("test_sink"), {.overflowPolicy = overflowPolicy});
                return poller != nullptr;
            })) << boost::ut::fatal;

            std::vector<float> received;
            bool               seenFinished = false;
            while (!seenFinished) {
                std::this_thread::sleep_for(50ms); // always wait to force full buffer
                seenFinished = poller->finished;
                while (poller->process([&received](const auto& data) { received.insert(received.end(), data.begin(), data.end()); })) {
                }
            }

            return std::make_tuple(poller, received);
        });

        auto runner2 = std::async([overflowPolicy] {
            std::shared_ptr<StreamingPoller<float>> poller;
            expect(spinUntil(4s, [&poller, overflowPolicy] {
                poller = globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::signalName("TestName"), {.overflowPolicy = overflowPolicy});
                return poller != nullptr;
            })) << boost::ut::fatal;
            std::vector<float> received;
            std::vector<Tag>   receivedTags;
            bool               seenFinished = false;
            while (!seenFinished) {
                std::this_thread::sleep_for(50ms); // always wait to force full buffer
                seenFinished = poller->finished;
                while (poller->process([&received, &receivedTags](const auto& data, const auto& tags_) {
                    auto absolute = tags_ | std::views::transform([&received](const auto& t) { return gr::Tag{t.index + received.size(), t.map}; });
                    receivedTags.insert(receivedTags.end(), absolute.begin(), absolute.end());
                    received.insert(received.end(), data.begin(), data.end());
                })) {
                }
            }

            return std::make_tuple(poller, received, receivedTags);
        });

        const float srcSampleRate = src.settings.sample_rate; // src is destroyed with the scheduler below
        {
            Scheduler sched;
            if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
                throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
            }
            expect(sched.runAndWait().has_value());

            const auto pollerAfterStop = globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::sinkName("test_sink"));
            expect(eq(pollerAfterStop, nullptr));
        }

        const auto pollerAfterDestruction = globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::sinkName("test_sink"));
        expect(!pollerAfterDestruction);

        std::vector<float> expected(kSamples);
        std::iota(expected.begin(), expected.end(), 0.0);

        const auto& [pollerDataOnly, received1]               = runner1.get();
        const auto& [pollerWithTags, received2, receivedTags] = runner2.get();

        if (isBlocking) {
            std::vector<Tag> srcAndMetaTags;
            // Add metadata tag published by DataSink
            srcAndMetaTags.emplace_back(0UZ, property_map{{SAMPLE_RATE.key(), srcSampleRate}, {SIGNAL_MAX.key(), 42.f}, {SIGNAL_MIN.key(), -42.f}, //
                                                 {SIGNAL_NAME.key(), "TestName"}, {SIGNAL_QUANTITY.key(), "TestQuantity"}, {SIGNAL_UNIT.key(), "TestUnit"}});
            // Add tag published by TagSource init with parameters
            srcAndMetaTags.emplace_back(0UZ, property_map{{SIGNAL_MAX.key(), 42.f}, {SIGNAL_MIN.key(), -42.f}, {SIGNAL_NAME.key(), "TestName"}, {SIGNAL_UNIT.key(), "TestUnit"}, //
                                                 {SIGNAL_QUANTITY.key(), "TestQuantity"}});
            srcAndMetaTags.emplace_back(0UZ, property_map{{SAMPLE_RATE.key(), srcSampleRate}});
            // Add sources tags
            srcAndMetaTags.insert(srcAndMetaTags.end(), srcTags.begin(), srcTags.end());
            expect(gr::blocks::testing::equal_tag_lists(receivedTags, srcAndMetaTags));

            expect(eq(received1.size(), expected.size()));
            expect(eq(received1, expected));
            expect(eq(received2.size(), expected.size()));
            expect(eq(received2, expected));

            expect(eq(pollerWithTags->droppedSampleCount.load(), 0UZ));
            expect(eq(pollerWithTags->droppedTagCount.load(), 0UZ));
            expect(eq(pollerDataOnly->droppedSampleCount.load(), 0UZ));
            expect(eq(pollerDataOnly->droppedTagCount.load(), 0UZ));
        } else {
            expect(eq(received1.size() + pollerDataOnly->droppedSampleCount.load(), expected.size()));
            expect(eq(received2.size() + pollerWithTags->droppedSampleCount.load(), expected.size()));
            expect(gt(pollerWithTags->droppedSampleCount.load(), 0UZ));
            expect(gt(pollerDataOnly->droppedSampleCount.load(), 0UZ));
        }
    } | std::vector<bool>{true, false};

    "continuous mode - BoundedBackpressure drops rather than freezing the graph"_test = [] {
        using namespace gr::tag;
        constexpr gr::Size_t kSamples = 200000; // 3x the 65536-sample poller ring, so backpressure is unavoidable

        gr::Graph testGraph;
        auto&     src = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float>>({{"n_samples_max", kSamples}, {"mark_tag", false}});
        // only needs to hold the stream until the poller is registered, which spinUntil does at once
        auto& delay = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", 100u}});
        auto& sink  = testGraph.emplaceBlock<DataSink<float>>({{"name", "stalled_sink"}, {SIGNAL_NAME.name(), "StalledName"}});
        expect(testGraph.connect<"out", "in">(src, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, sink).has_value());

        auto run = std::async([&testGraph] {
            Scheduler sched;
            if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
                throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
            }
            return sched.runAndWait().has_value();
        });

        std::shared_ptr<StreamingPoller<float>> poller;
        expect(spinUntil(4s, [&poller] {
            poller = globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::sinkName("stalled_sink"), {.overflowPolicy = OverflowPolicy::BoundedBackpressure, .backpressureTimeout = 50ms});
            return poller != nullptr;
        })) << boost::ut::fatal;

        expect(run.wait_for(10s) == std::future_status::ready) << "graph must finish although the bounded poller never consumes" << boost::ut::fatal;
        expect(run.get());
        expect(gt(poller->droppedSampleCount.load(), 0UZ)) << "samples the stalled poller could not take must be counted";
    };

    "continuous mode - Backpressure loses nothing to a consumer slower than the timeout"_test = [] {
        using namespace gr::tag;
        constexpr gr::Size_t kSamples = 200000; // 3x the 65536-sample poller ring, so backpressure is unavoidable
        constexpr auto       kStall   = 500ms;  // several times the bounded policy's default timeout

        gr::Graph testGraph;
        auto&     src = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float>>({{"n_samples_max", kSamples}, {"mark_tag", false}});
        // only needs to hold the stream until the poller is registered, which spinUntil does at once
        auto& delay = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", 100u}});
        auto& sink  = testGraph.emplaceBlock<DataSink<float>>({{"name", "patient_sink"}, {SIGNAL_NAME.name(), "PatientName"}});
        expect(testGraph.connect<"out", "in">(src, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, sink).has_value());

        // the consumer stays away for longer than a BoundedBackpressure poller would wait, then drains
        // everything: Backpressure promises reliable delivery, so nothing may be dropped meanwhile
        auto consumer = std::async([kStall] {
            std::shared_ptr<StreamingPoller<float>> poller;
            expect(spinUntil(4s, [&poller] {
                poller = globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::sinkName("patient_sink"), {.overflowPolicy = OverflowPolicy::Backpressure});
                return poller != nullptr;
            })) << boost::ut::fatal;

            std::this_thread::sleep_for(kStall);

            std::size_t received     = 0UZ;
            bool        seenFinished = false;
            while (!seenFinished) {
                seenFinished = poller->finished;
                while (poller->process([&received](const auto& data) { received += data.size(); })) {
                }
            }
            return std::make_tuple(poller, received);
        });

        Scheduler sched;
        expect(sched.exchange(std::move(testGraph)).has_value());
        expect(sched.runAndWait().has_value());

        const auto& [poller, received] = consumer.get();
        expect(eq(received, static_cast<std::size_t>(kSamples))) << "an unbounded Backpressure poller must receive every sample";
        expect(eq(poller->droppedSampleCount.load(), 0UZ)) << "Backpressure must not drop, however late the consumer is";
    };

    "continuous mode - a stop ends a Backpressure wait for poller space"_test = [] {
        using namespace gr::tag;
        constexpr auto kBound = 2000ms;
        gr::Graph      testGraph;
        auto&          src  = testGraph.emplaceBlock<gr::blocks::basic::NullSource<float>>();
        auto&          sink = testGraph.emplaceBlock<DataSink<float>>({{"name", "full_sink"}, {SIGNAL_NAME.name(), "FullName"}});
        expect(testGraph.connect<"out", "in">(src, sink).has_value());

        // the poller is full before the graph runs, and nothing drains it. Every call of the sink waits for space.
        auto poller = sink.getStreamingPoller({.overflowPolicy = OverflowPolicy::Backpressure});
        fillPoller(*poller);
        // a callback listener runs ahead of the poller's listener in each call
        std::atomic<std::size_t> nCalls{0UZ};
        sink.registerStreamingCallback(0UZ, [&nCalls](std::span<const float>) { nCalls.fetch_add(1UZ, std::memory_order_release); });

        Scheduler sched;
        expect(fatal(sched.exchange(std::move(testGraph)).has_value()));
        std::thread runner([&sched] { std::ignore = sched.runAndWait(); });
        while (nCalls.load(std::memory_order_acquire) == 0UZ) {
            std::this_thread::sleep_for(1ms);
        }
        const auto took = timeStop(sched, kBound, [&poller] {
            while (poller->process([](const auto&) {})) {
            }
        });
        runner.join();

        expect(lt(took.count(), kBound.count())) << std::format("the stop took {} ms", took.count());
        expect(gt(poller->droppedSampleCount.load(), 0UZ)) << "the call the stop cut short counts its samples as dropped";
        expect(poller->finished.load()) << "the stop marks the poller finished";
    };

    "DataSet - a stop ends a Backpressure wait for poller space"_test = [] {
        constexpr auto kBound = 2000ms;
        gr::Graph      testGraph;
        auto&          src  = testGraph.emplaceBlock<gr::blocks::basic::NullSource<DataSet<float>>>();
        auto&          sink = testGraph.emplaceBlock<DataSetSink<float>>({{"name", "full_data_set_sink"}, {"signal_name", "full signal"}});
        expect(testGraph.connect<"out", "in">(src, sink).has_value());

        // the poller is full before the graph runs, and nothing drains it. Every call of the sink waits for space.
        auto poller = sink.getPoller({.overflowPolicy = OverflowPolicy::Backpressure});
        fillPoller(*poller);
        // a callback listener runs ahead of the poller's listener in each call
        std::atomic<std::size_t> nCalls{0UZ};
        sink.registerCallback([&nCalls](const DataSet<float>&) { nCalls.fetch_add(1UZ, std::memory_order_release); });

        Scheduler sched;
        expect(fatal(sched.exchange(std::move(testGraph)).has_value()));
        std::thread runner([&sched] { std::ignore = sched.runAndWait(); });
        while (nCalls.load(std::memory_order_acquire) == 0UZ) {
            std::this_thread::sleep_for(1ms);
        }
        const auto took = timeStop(sched, kBound, [&poller] {
            while (poller->process([](const auto&) {})) {
            }
        });
        runner.join();

        expect(lt(took.count(), kBound.count())) << std::format("the stop took {} ms", took.count());
        expect(gt(poller->dropCount.load(), 0UZ)) << "the call the stop cut short counts its data set as dropped";
        expect(poller->finished.load()) << "the stop marks the poller finished";
    };

    "multiplexed mode - the end of a stream delivers the open window into a full poller"_test = [] {
        constexpr auto kHold = 200ms;
        for (const OverflowPolicy policy : {OverflowPolicy::Backpressure, OverflowPolicy::BoundedBackpressure}) {
            gr::Graph testGraph;
            auto&     src = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", gr::Size_t{1000}}, {"mark_tag", false}});
            src._tags     = {Tag{10UZ, {{"START", true}}}};
            auto& sink    = testGraph.emplaceBlock<DataSink<float>>({{"name", "eos_sink"}, {"signal_name", "eos signal"}});
            expect(testGraph.connect<"out", "in">(src, sink).has_value());

            // the window opens at the START tag and closes only when the stream ends, when the sink's stop() flushes it
            auto poller = sink.getMultiplexedPoller(StartMatcher{}, {.overflowPolicy = policy, .backpressureTimeout = 60s, .maximumWindowSize = 0UZ});
            fillPoller(*poller);
            const std::size_t nPrefilled = poller->reader.available();

            // the consumer starts to drain kHold after the sink begins to stop, so the flush meets a full poller
            std::atomic<std::size_t> nWindows{0UZ};
            std::atomic<std::size_t> nFillers{0UZ};
            std::thread              consumer([&] {
                while (!lifecycle::isShuttingDown(sink.state())) {
                    std::this_thread::sleep_for(1ms);
                }
                std::this_thread::sleep_for(kHold);
                while (nFillers.load() < nPrefilled || nWindows.load() == 0UZ) {
                    const bool any = poller->process([&](const auto& dataSets) {
                        for (const auto& dataSet : dataSets) {
                            (dataSet.signal_values.empty() ? nFillers : nWindows).fetch_add(1UZ);
                        }
                    });
                    if (!any && poller->finished.load()) {
                        break;
                    }
                    if (!any) {
                        std::this_thread::sleep_for(1ms);
                    }
                }
            });

            Scheduler sched;
            expect(fatal(sched.exchange(std::move(testGraph)).has_value()));
            expect(sched.runAndWait().has_value());
            consumer.join();

            expect(eq(nWindows.load(), 1UZ)) << std::format("{}: the flush delivers the open window", policyName(policy));
            expect(eq(poller->dropCount.load(), 0UZ)) << std::format("{}: the flush drops nothing", policyName(policy));
        }
    };

    "trigger mode - polling/callback overlapping/non-overlapping"_test = [] {
        using namespace gr::tag;
        const std::uint32_t nSamples    = 150000;
        const std::size_t   preSamples  = 5;
        const std::size_t   postSamples = 7;

        const std::vector<std::size_t> triggerIndices = {1001, 1001, 1002, 1003, 1003, 1005, 1007, 10000, 10000, 20000};
        std::vector<Tag>               srcTags;
        std::uint64_t                  timeCounter = 0;
        for (std::size_t i : triggerIndices) {
            // tags should not be identical, duplicates are ignored by Block::inputTags()
            srcTags.push_back(Tag{i, {{TRIGGER_NAME.key(), "TRIGGER"}, {TRIGGER_TIME.key(), timeCounter++}}});
        }
        srcTags.push_back(Tag{21000, {{TRIGGER_NAME.key(), "NO_TRIGGER1"}, {TRIGGER_TIME.key(), timeCounter + 1}}});
        srcTags.push_back(Tag{21000, {{TRIGGER_NAME.key(), "NO_TRIGGER2"}, {TRIGGER_TIME.key(), timeCounter + 2}}});
        srcTags.push_back(Tag{22000, {{TRIGGER_NAME.key(), "NO_TRIGGER3"}, {TRIGGER_TIME.key(), timeCounter + 3}}});

        gr::Graph testGraph;
        auto&     src = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float>>({{"n_samples_max", nSamples}, {"mark_tag", false}, {"verbose_console", true}, //
                {SIGNAL_NAME.name(), "TestName"}, {SIGNAL_UNIT.name(), "TestUnit"}, {SIGNAL_QUANTITY.name(), "TestQuantity"}, {SIGNAL_MIN.name(), -2.f}, {SIGNAL_MAX.name(), 2.f}});

        src._tags   = srcTags;
        auto& delay = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", kProcessingDelayMs}});
        auto& sink  = testGraph.emplaceBlock<DataSink<float>>({{"name", "test_sink"}, {"signal_name", "TestName"}});
        coupleStreamDescription(sink);

        expect(testGraph.connect<"out", "in">(src, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, sink).has_value());

        std::mutex         mutexCallback;
        std::vector<float> receivedDataCallback;
        std::size_t        nReceivedTagsCallback = 0;
        auto               callback              = [&receivedDataCallback, &nReceivedTagsCallback, &mutexCallback, timeCounter](auto&& dataset) {
            std::lock_guard lg{mutexCallback};
            checkDataSet(dataset, receivedDataCallback, nReceivedTagsCallback, {.nSignalValues = preSamples + postSamples, .timingEventIndex = preSamples, .triggerTimeMax = timeCounter});
        };
        auto callbackThread = std::thread([&] { //
            gr::thread_pool::thread::setThreadName("qa_DS:registerThread");
            expect(spinUntil(4s, [&] { return globalDataSinkRegistry().registerTriggerCallback<float>(DataSinkQuery::sinkName("test_sink"), isTrigger, preSamples, postSamples, callback); })) << boost::ut::fatal;
        });

        auto polling = std::async([timeCounter, preSamples, postSamples] {
            std::shared_ptr<DataSetPoller<float>> poller;
            expect(spinUntil(4s, [&] {
                poller = globalDataSinkRegistry().getTriggerPoller<float>(DataSinkQuery::sinkName("test_sink"), isTrigger, {.preSamples = preSamples, .postSamples = postSamples});
                return poller != nullptr;
            })) << boost::ut::fatal;
            std::vector<float> receivedData;
            std::size_t        nReceivedTags = 0;
            bool               seenFinished  = false;
            while (!seenFinished) {
                seenFinished = poller->finished.load();
                while (poller->process([&receivedData, &nReceivedTags, timeCounter, preSamples, postSamples](const auto& datasets) {
                    for (const auto& dataset : datasets) {
                        checkDataSet(dataset, receivedData, nReceivedTags, {.nSignalValues = preSamples + postSamples, .timingEventIndex = preSamples, .triggerTimeMax = timeCounter});
                    }
                })) {
                }
            }
            return std::make_tuple(poller, receivedData, nReceivedTags);
        });

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());
        callbackThread.join();

        expect(eq(src._nSamplesProduced, nSamples));

        const auto& [poller, receivedData, nReceivedTags] = polling.get();
        expect(eq(poller->dropCount.load(), 0u));

        std::vector<float> expectedData;
        expectedData.reserve(triggerIndices.size() * (preSamples + postSamples));
        for (std::size_t i : triggerIndices) {
            for (std::size_t k = i - preSamples; k < i + postSamples; k++) {
                expectedData.push_back(static_cast<float>(k));
            }
        }

        // polling
        expect(eq(receivedData.size(), triggerIndices.size() * (preSamples + postSamples)));
        expect(eq(receivedData, expectedData));
        expect(eq(nReceivedTags, triggerIndices.size()));

        // callback
        expect(eq(receivedDataCallback.size(), triggerIndices.size() * (preSamples + postSamples)));
        expect(eq(receivedDataCallback, expectedData));
        expect(eq(nReceivedTagsCallback, triggerIndices.size()));
    };

    "snapshot mode - polling/callback"_test = [] {
        using namespace gr::tag;
        constexpr gr::Size_t kSamples      = 200000;
        constexpr float      kSampleRate   = 10000.f;
        constexpr auto       kDelay        = std::chrono::milliseconds{500}; // sample rate 10000 -> 5000 samples
        const double         seconds       = std::chrono::duration<double>(kDelay).count();
        const std::size_t    nSamplesDelay = static_cast<std::size_t>(seconds * static_cast<double>(kSampleRate));

        const std::vector<std::size_t> triggerIndices = {1001, 1001, 1002, 1003, 1003, 1005, 1007, 10000, 10000, 20000};
        std::vector<Tag>               srcTags;
        std::uint64_t                  timeCounter = 0;
        for (std::size_t i : triggerIndices) {
            srcTags.push_back(Tag{i, {{TRIGGER_NAME.key(), "TRIGGER"}, {TRIGGER_TIME.key(), timeCounter++}}});
        }
        srcTags.push_back(Tag{21000, {{TRIGGER_NAME.key(), "NO_TRIGGER1"}, {TRIGGER_TIME.key(), timeCounter + 1}}});
        srcTags.push_back(Tag{21000, {{TRIGGER_NAME.key(), "NO_TRIGGER2"}, {TRIGGER_TIME.key(), timeCounter + 2}}});
        srcTags.push_back(Tag{22000, {{TRIGGER_NAME.key(), "NO_TRIGGER3"}, {TRIGGER_TIME.key(), timeCounter + 3}}});

        gr::Graph testGraph;
        auto&     src = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float>>({{"n_samples_max", kSamples}, {"mark_tag", false},                         //
                {SAMPLE_RATE.name(), kSampleRate}, {SIGNAL_NAME.name(), "TestName"}, {SIGNAL_UNIT.name(), "TestUnit"}, {SIGNAL_QUANTITY.name(), "TestQuantity"}, //
                {SIGNAL_MIN.name(), 0.f}, {SIGNAL_MAX.name(), static_cast<float>(kSamples - 1)}});
        src._tags     = srcTags;
        auto& delay   = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", kProcessingDelayMs}});
        auto& sink    = testGraph.emplaceBlock<DataSink<float>>({{"name", "test_sink"}, {SIGNAL_NAME.name(), "TestName"}});
        coupleStreamDescription(sink);

        expect(testGraph.connect<"out", "in">(src, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, sink).has_value());

        DataSetTestParams dataSetTestParams = {.nSignalValues = 1, .rangeMin = 0.f, .rangeMax = static_cast<float>(kSamples - 1.), .timingEventIndex = -static_cast<std::ptrdiff_t>(nSamplesDelay), .triggerTimeMax = timeCounter};

        std::vector<float> receivedDataCallback;
        std::size_t        nReceivedTagsCallback = 0;
        auto               callback              = [&receivedDataCallback, &nReceivedTagsCallback, &dataSetTestParams](const auto& dataset) { //
            checkDataSet(dataset, receivedDataCallback, nReceivedTagsCallback, dataSetTestParams);
        };

        auto callbackThread = std::thread([&] {
            gr::thread_pool::thread::setThreadName("qa_DS:registerThread");
            expect(spinUntil(4s, [&] { return globalDataSinkRegistry().registerSnapshotCallback<float>(DataSinkQuery::sinkName("test_sink"), isTrigger, kDelay, callback); })) << boost::ut::fatal;
        });

        auto polling = std::async([kDelay, &dataSetTestParams] {
            std::shared_ptr<DataSetPoller<float>> poller;
            expect(spinUntil(4s, [&] {
                poller = globalDataSinkRegistry().getSnapshotPoller<float>(DataSinkQuery::sinkName("test_sink"), isTrigger, {.delay = kDelay});
                return poller != nullptr;
            })) << boost::ut::fatal;

            std::vector<float> receivedData;
            std::size_t        nReceivedTags = 0;

            bool seenFinished = false;
            while (!seenFinished) {
                seenFinished            = poller->finished;
                [[maybe_unused]] auto r = poller->process([&receivedData, &nReceivedTags, &dataSetTestParams](const auto& datasets) {
                    for (const auto& dataset : datasets) {
                        checkDataSet(dataset, receivedData, nReceivedTags, dataSetTestParams);
                    }
                });
            }
            return std::make_tuple(poller, receivedData, nReceivedTags);
        });

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());
        callbackThread.join();

        expect(eq(src._nSamplesProduced, kSamples));

        const auto& [poller, receivedData, nReceivedTags] = polling.get();
        expect(eq(poller->dropCount.load(), 0u));

        std::vector<float> expectedData;
        std::ranges::transform(triggerIndices, std::back_inserter(expectedData), [nSamplesDelay](std::size_t i) { return static_cast<float>(i + nSamplesDelay); });

        // polling
        expect(eq(receivedData.size(), triggerIndices.size()));
        expect(eq(receivedData, expectedData));
        expect(eq(nReceivedTags, triggerIndices.size()));

        // callback
        expect(eq(receivedDataCallback.size(), triggerIndices.size()));
        expect(eq(receivedDataCallback, expectedData));
        expect(eq(nReceivedTagsCallback, triggerIndices.size()));
    };

    "multiplexed mode - blocking polling"_test = [] {
        // Use large delay and timeout to ensure this also works in debug/coverage builds
        const auto tags = makeTestTags(0, 10000);

        const gr::Size_t n_samples = static_cast<gr::Size_t>(tags.size() * 10000 + 100000);
        gr::Graph        testGraph;
        auto&            src = testGraph.emplaceBlock<gr::blocks::testing::TagSource<int32_t>>({{"n_samples_max", n_samples}, {"mark_tag", false}});
        src._tags            = tags;
        auto& delay          = testGraph.emplaceBlock<gr::blocks::testing::Delay<int32_t>>({{"delay_ms", 2500u}});
        auto& sink           = testGraph.emplaceBlock<DataSink<int32_t>>({{"name", "test_sink"}, {"signal_name", "test signal"}});

        expect(testGraph.connect<"out", "in">(src, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, sink).has_value());

        {
            const auto t = std::span(tags);

            // Test the test matcher
            expect(eq(runMatcherTest(t, Matcher({}, -1, {})), "|###||###||###||###||###||###"s));
            expect(eq(runMatcherTest(t, Matcher(-1, {}, {})), "|######||######||######"s));
            expect(eq(runMatcherTest(t, Matcher(1, {}, {})), "|######|____________"s));
            expect(eq(runMatcherTest(t, Matcher(1, {}, 2)), "_|#|__|#|_____________"s));
            expect(eq(runMatcherTest(t, Matcher({}, {}, 1)), "|#|__|#|__|#|__|#|__|#|__|#|__"s));
        }

        const auto matchers = std::array{Matcher({}, -1, {}), Matcher(-1, {}, {}), Matcher(1, {}, {}), Matcher(1, {}, 2), Matcher({}, {}, 1)};

        // Following the patterns above, where each #/_ is 10000 samples
        const auto                                        expected = std::array<std::vector<int32_t>, matchers.size()>{{{0, 29999, 30000, 59999, 60000, 89999, 90000, 119999, 120000, 149999, 150000, 249999}, {0, 59999, 60000, 119999, 120000, 219999}, {0, 59999}, {10000, 19999, 40000, 49999}, {0, 9999, 30000, 39999, 60000, 69999, 90000, 99999, 120000, 129999, 150000, 159999}}};
        std::vector<std::future<std::vector<int32_t>>>    results;
        std::array<std::vector<int32_t>, matchers.size()> resultsCb;

        auto registerThread = std::thread([&] {
            gr::thread_pool::thread::setThreadName("qa_DS:registerThread");
            std::array<bool, resultsCb.size()> registered;
            std::ranges::fill(registered, false);
            expect(spinUntil(3s, [&] {
                for (auto i = 0UZ; i < registered.size(); ++i) {
                    if (!registered[i]) {
                        auto callback = [&r = resultsCb[i]](const auto& dataset) {
                            r.push_back(dataset.signal_values.front());
                            r.push_back(dataset.signal_values.back());
                        };
                        registered[i] = globalDataSinkRegistry().registerMultiplexedCallback<int32_t>(DataSinkQuery::sinkName("test_sink"), Matcher(matchers[i]), 100000, std::move(callback));
                    }
                }
                return std::ranges::all_of(registered, [](bool b) { return b; });
            })) << boost::ut::fatal;
        });

        for (std::size_t i = 0; i < matchers.size(); ++i) {
            auto f = std::async([i, &matchers]() {
                std::shared_ptr<DataSetPoller<int32_t>> poller;
                expect(spinUntil(4s, [&] {
                    poller = globalDataSinkRegistry().getMultiplexedPoller<int32_t>(DataSinkQuery::sinkName("test_sink"), Matcher(matchers[i]), {.maximumWindowSize = 100000});
                    return poller != nullptr;
                })) << boost::ut::fatal;
                std::vector<int32_t> ranges;
                bool                 seenFinished = false;
                while (!seenFinished) {
                    seenFinished = poller->finished.load();
                    while (poller->process([&ranges](const auto& datasets) {
                        for (const auto& dataset : datasets) {
                            std::expected<void, gr::Error> dsCheck = dataset::checkConsistency(dataset, "dataset - blocking multiplexed mode");
                            expect(dsCheck.has_value()) << [&] { return std::format("unexpected: {}", dsCheck.error()); } << fatal;
                            expect(eq(dataset.size(), 1UZ)) << "DataSink supports only 1 signal per DataSet<T> (for the time being)";

                            // default signal info, we didn't set anything
                            expect(eq(dataset.signalName(0UZ), "test signal"s));
                            expect(eq(dataset.signalUnit(0UZ), "a.u."s));
                            ranges.push_back(dataset.signal_values.front());
                            ranges.push_back(dataset.signal_values.back());
                        }
                    })) {
                    }
                }
                return ranges;
            });
            results.push_back(std::move(f));
        }

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());
        registerThread.join();

        for (std::size_t i = 0UZ; i < results.size(); ++i) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnull-dereference" // false positive for GCC13
            expect(eq(results[i].get(), expected[i]));
            expect(eq(resultsCb[i], expected[i]));
#pragma GCC diagnostic pop
        }
    };

    "DataSet - polling"_test = [] {
        gr::Graph testGraph;
        auto&     source          = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"signal_name", "test signal"}, {"signal_unit", "test unit"}, {"mark_tag", false}});
        auto&     delay           = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", kProcessingDelayMs}});
        auto&     streamToDataSet = testGraph.emplaceBlock<StreamToDataSet<float>>({{"filter", "CMD_DIAG_TRIGGER1"}, {"n_pre", static_cast<gr::Size_t>(100)}, {"n_post", static_cast<gr::Size_t>(200)}});
        coupleFilterDescription(streamToDataSet);
        auto& sink = testGraph.emplaceBlock<DataSetSink<float>>({{"name", "test_sink"}, {"signal_name", "test signal"}});
        expect(testGraph.connect<"out", "in">(source, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, streamToDataSet).has_value());
        expect(testGraph.connect<"out", "in">(streamToDataSet, sink).has_value());

        auto genTrigger = [](std::size_t index, std::string triggerName, std::string triggerCtx = {}) {
            return Tag{index, {{gr::tag::TRIGGER_NAME.key(), triggerName}, {gr::tag::TRIGGER_TIME.key(), std::uint64_t(0)}, {gr::tag::TRIGGER_OFFSET.key(), 0.f}, //
                                  {gr::tag::CONTEXT.key(), triggerCtx},                                                                                           //
                                  {gr::tag::TRIGGER_META_INFO.key(), gr::property_map{}}}};
        };

        source._tags.push_back(genTrigger(400, "CMD_DIAG_TRIGGER1", ""));
        source._tags.push_back(genTrigger(800, "CMD_DIAG_TRIGGER1", ""));

        auto polling = std::async([] {
            std::shared_ptr<DataSetPoller<float>> poller;
            expect(spinUntil(4s, [&poller] {
                poller = globalDataSinkRegistry().getDataSetPoller<float>(DataSinkQuery::sinkName("test_sink"));
                return poller != nullptr;
            })) << boost::ut::fatal;
            std::vector<DataSet<float>> receivedDataSets;
            bool                        seenFinished = false;
            while (!seenFinished) {
                seenFinished = poller->finished.load();
                while (poller->process([&receivedDataSets](const auto& dataSets) { receivedDataSets.insert(receivedDataSets.end(), dataSets.begin(), dataSets.end()); })) {
                }
            }
            return std::pair(poller, receivedDataSets);
        });

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());

        const auto& [poller, receivedDataSets] = polling.get();
        expect(eq(receivedDataSets.size(), 2UZ));
        std::expected<void, gr::Error> dsCheck = dataset::checkConsistency(receivedDataSets[1UZ], "receivedDataSets[1UZ]");
        expect(dsCheck.has_value()) << [&] { return std::format("unexpected: {}", dsCheck.error()); } << fatal;
        expect(eq(receivedDataSets[1UZ].size(), 1UZ)) << "DataSink supports only 1 signal per DataSet<T> (for the time being)";

        expect(eq_collections(receivedDataSets[0UZ].signalValues(0UZ), getIota(300, 300.f)));
        expect(eq(receivedDataSets[0UZ].signalName(0UZ), "test signal"s));
        expect(eq(receivedDataSets[0UZ].signalUnit(0UZ), "test unit"s));
        expect(eq(receivedDataSets[0UZ].timingEvents(0UZ).size(), 1UZ));
        expect(eq(receivedDataSets[0UZ].timingEvents(0UZ)[0UZ].first, 100));
        expect(eq_collections(receivedDataSets[1UZ].signalValues(0UZ), getIota(300, 700.f)));
        expect(eq(receivedDataSets[1UZ].signalName(0UZ), "test signal"s));
        expect(eq(receivedDataSets[1UZ].signalUnit(0UZ), "test unit"s));
        expect(eq(receivedDataSets[1UZ].timingEvents(0UZ).size(), 1UZ));
        expect(eq(receivedDataSets[1UZ].timingEvents(0UZ)[0UZ].first, 100));
    };

    "DataSet - a poller holds dataSetDepth records and drops and counts the next"_test = [] {
        constexpr std::size_t kDepth   = 2UZ;
        constexpr std::size_t kRecords = 3UZ;

        gr::Graph testGraph;
        auto&     source          = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"signal_name", "depth signal"}, {"mark_tag", false}});
        auto&     streamToDataSet = testGraph.emplaceBlock<StreamToDataSet<float>>({{"filter", "CMD_DIAG_TRIGGER1"}, {"n_pre", static_cast<gr::Size_t>(0)}, {"n_post", static_cast<gr::Size_t>(64)}});
        auto&     sink            = testGraph.emplaceBlock<DataSetSink<float>>({{"name", "depth_sink"}, {"signal_name", "depth signal"}});
        expect(testGraph.connect<"out", "in">(source, streamToDataSet).has_value());
        expect(testGraph.connect<"out", "in">(streamToDataSet, sink).has_value());

        for (std::size_t k = 0UZ; k < kRecords; ++k) {
            source._tags.push_back(Tag{128UZ + 256UZ * k, {{gr::tag::TRIGGER_NAME.key(), "CMD_DIAG_TRIGGER1"}, {gr::tag::TRIGGER_TIME.key(), std::uint64_t(0)}, {gr::tag::TRIGGER_OFFSET.key(), 0.f}, //
                                                              {gr::tag::CONTEXT.key(), std::string()}, {gr::tag::TRIGGER_META_INFO.key(), gr::property_map{}}}});
        }

        // nothing reads the poller while the graph runs: the third record finds both places taken
        auto poller = sink.getPoller({.overflowPolicy = OverflowPolicy::Drop, .dataSetDepth = kDepth});
        expect(poller != nullptr) << fatal;
        expect(eq(poller->buffer.size(), kDepth));

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());

        std::vector<DataSet<float>> received;
        while (poller->process([&received](const auto& dataSets) { received.insert(received.end(), dataSets.begin(), dataSets.end()); })) {
        }
        expect(eq(received.size(), kDepth)) << "the poller holds the first two records";
        expect(eq(poller->dropCount.load(), kRecords - kDepth)) << "the third record is dropped and counted";
        if (received.size() == kDepth) {
            expect(eq_collections(received[0UZ].signalValues(0UZ), getIota(64, 128.f))) << "the first record is held";
            expect(eq_collections(received[1UZ].signalValues(0UZ), getIota(64, 384.f))) << "the second record is held";
        }
    };

    "DataSet - a poller refuses a depth that cannot hold its smallest batch"_test = [] {
        DataSetSink<float> sink;
        expect(throws<gr::exception>([&sink] { std::ignore = sink.getPoller({.dataSetDepth = 0UZ}); }));
        expect(throws<gr::exception>([&sink] { std::ignore = sink.getPoller({.minRequiredSamples = 3UZ, .dataSetDepth = 2UZ}); }));
    };

    // `uint8_t` is the item type of every framed-byte record in the tree, so the byte sink is the one a decoded-packet
    // chain names. Nothing above the item type is specialized, so what this asserts is that the registration exists
    // and that a record's payload, annotations and timing events reach a poller found by sink name unchanged.
    "DataSet<uint8_t> - polling by sink name"_test = [] {
        gr::Graph testGraph;
        auto&     source          = testGraph.emplaceBlock<gr::blocks::testing::TagSource<std::uint8_t, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"signal_name", "byte signal"}, {"signal_unit", "byte"}, {"mark_tag", false}});
        auto&     delay           = testGraph.emplaceBlock<gr::blocks::testing::Delay<std::uint8_t>>({{"delay_ms", kProcessingDelayMs}});
        auto&     streamToDataSet = testGraph.emplaceBlock<StreamToDataSet<std::uint8_t>>({{"filter", "CMD_DIAG_TRIGGER1"}, {"n_pre", static_cast<gr::Size_t>(100)}, {"n_post", static_cast<gr::Size_t>(200)}});
        coupleFilterDescription(streamToDataSet);
        auto& sink = testGraph.emplaceBlock<DataSetSink<std::uint8_t>>({{"name", "byte_sink"}, {"signal_name", "byte signal"}});
        expect(testGraph.connect<"out", "in">(source, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, streamToDataSet).has_value());
        expect(testGraph.connect<"out", "in">(streamToDataSet, sink).has_value());

        source._tags.push_back(Tag{400UZ, {{gr::tag::TRIGGER_NAME.key(), "CMD_DIAG_TRIGGER1"}, {gr::tag::TRIGGER_TIME.key(), std::uint64_t(0)}, {gr::tag::TRIGGER_OFFSET.key(), 0.f}, {gr::tag::CONTEXT.key(), std::string()}, {gr::tag::TRIGGER_META_INFO.key(), gr::property_map{}}}});
        source._tags.push_back(Tag{800UZ, {{gr::tag::TRIGGER_NAME.key(), "CMD_DIAG_TRIGGER1"}, {gr::tag::TRIGGER_TIME.key(), std::uint64_t(0)}, {gr::tag::TRIGGER_OFFSET.key(), 0.f}, {gr::tag::CONTEXT.key(), std::string()}, {gr::tag::TRIGGER_META_INFO.key(), gr::property_map{}}}});

        auto polling = std::async([] {
            std::shared_ptr<DataSetPoller<std::uint8_t>> poller;
            expect(spinUntil(4s,
                [&poller] {
                    poller = globalDataSinkRegistry().getDataSetPoller<std::uint8_t>(DataSinkQuery::sinkName("byte_sink"));
                    return poller != nullptr;
                }))
                << "a uint8_t sink has to be findable by name, which is the registration this asserts" << boost::ut::fatal;
            std::vector<DataSet<std::uint8_t>> receivedDataSets;
            bool                               seenFinished = false;
            while (!seenFinished) {
                seenFinished = poller->finished.load();
                while (poller->process([&receivedDataSets](const auto& dataSets) { receivedDataSets.insert(receivedDataSets.end(), dataSets.begin(), dataSets.end()); })) {
                }
            }
            return receivedDataSets;
        });

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());

        const auto receivedDataSets = polling.get();
        expect(eq(receivedDataSets.size(), 2UZ)) << fatal;
        for (const auto& dataSet : receivedDataSets) {
            std::expected<void, gr::Error> dsCheck = dataset::checkConsistency(dataSet, "byte record");
            expect(dsCheck.has_value()) << [&] { return std::format("unexpected: {}", dsCheck.error()); } << fatal;
            expect(eq(dataSet.size(), 1UZ));
            expect(eq(dataSet.signalName(0UZ), "byte signal"s));
            expect(eq(dataSet.signalUnit(0UZ), "byte"s));
            expect(eq(dataSet.timingEvents(0UZ).size(), 1UZ));
            expect(eq(dataSet.timingEvents(0UZ)[0UZ].first, 100));
        }
        // the source counts modulo the item type, and so does the expectation: the payload crosses byte for byte
        expect(eq_collections(receivedDataSets[0UZ].signalValues(0UZ), getIota(300, static_cast<std::uint8_t>(300U))));
        expect(eq_collections(receivedDataSets[1UZ].signalValues(0UZ), getIota(300, static_cast<std::uint8_t>(700U))));
    };

    "DataSet - callback"_test = [] {
        gr::Graph testGraph;
        auto&     source          = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"signal_name", "test signal"}, {"signal_unit", "test unit"}, {"mark_tag", false}});
        auto&     delay           = testGraph.emplaceBlock<gr::blocks::testing::Delay<float>>({{"delay_ms", kProcessingDelayMs}});
        auto&     streamToDataSet = testGraph.emplaceBlock<StreamToDataSet<float>>({{"filter", "CMD_DIAG_TRIGGER1"}, {"n_pre", static_cast<gr::Size_t>(100)}, {"n_post", static_cast<gr::Size_t>(200)}});
        coupleFilterDescription(streamToDataSet);
        auto& sink = testGraph.emplaceBlock<DataSetSink<float>>({{"name", "test_sink"}, {"signal_name", "test signal"}});
        expect(testGraph.connect<"out", "in">(source, delay).has_value());
        expect(testGraph.connect<"out", "in">(delay, streamToDataSet).has_value());
        expect(testGraph.connect<"out", "in">(streamToDataSet, sink).has_value());

        auto genTrigger = [](std::size_t index, std::string triggerName, std::string triggerCtx = {}) {
            return Tag{index, {{gr::tag::TRIGGER_NAME.key(), triggerName}, {gr::tag::TRIGGER_TIME.key(), std::uint64_t(0)}, {gr::tag::TRIGGER_OFFSET.key(), 0.f}, //
                                  {gr::tag::CONTEXT.key(), triggerCtx},                                                                                           //
                                  {gr::tag::TRIGGER_META_INFO.key(), gr::property_map{}}}};
        };

        source._tags.push_back(genTrigger(400, "CMD_DIAG_TRIGGER1", ""));
        source._tags.push_back(genTrigger(800, "CMD_DIAG_TRIGGER1", ""));

        std::vector<DataSet<float>> receivedDataSets;
        auto                        callback = [&receivedDataSets](const auto& ds) { receivedDataSets.push_back(ds); };

        auto registerThread = std::thread([&] { //
            gr::thread_pool::thread::setThreadName("qa_DS:registerThread");
            expect(spinUntil(4s, [&] { return globalDataSinkRegistry().registerDataSetCallback<float>(DataSinkQuery::sinkName("test_sink"), callback); })) << boost::ut::fatal;
        });

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());
        registerThread.join();

        expect(eq(receivedDataSets.size(), 2UZ));
        std::expected<void, gr::Error> dsCheck = dataset::checkConsistency(receivedDataSets[1UZ], "receivedDataSets[1UZ]");
        expect(dsCheck.has_value()) << [&] { return std::format("unexpected: {}", dsCheck.error()); } << fatal;
        expect(eq(receivedDataSets[1UZ].size(), 1UZ)) << "DataSink supports only 1 signal per DataSet<T> (for the time being)";

        expect(eq_collections(receivedDataSets[0UZ].signalValues(0UZ), getIota(300, 300.f)));
        expect(eq(receivedDataSets[0UZ].signalName(0UZ), "test signal"s));
        expect(eq(receivedDataSets[0UZ].signalUnit(0UZ), "test unit"s));
        expect(eq(receivedDataSets[0UZ].timingEvents(0UZ).size(), 1UZ));
        expect(eq(receivedDataSets[0UZ].timingEvents(0UZ)[0UZ].first, 100));
        expect(eq_collections(receivedDataSets[1UZ].signalValues(0UZ), getIota(300, 700.f)));
        expect(eq(receivedDataSets[1UZ].signalName(0UZ), "test signal"s));
        expect(eq(receivedDataSets[1UZ].signalUnit(0UZ), "test unit"s));
        expect(eq(receivedDataSets[1UZ].timingEvents(0UZ).size(), 1UZ));
        expect(eq(receivedDataSets[1UZ].timingEvents(0UZ)[0UZ].first, 100));
    };

    "DataSet - unregistering sinks of different sample types"_test = [] {
        gr::Graph testGraph;
        auto&     floatSource = testGraph.emplaceBlock<gr::blocks::testing::TagSource<float, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"signal_name", "float signal"}, {"mark_tag", false}});
        auto&     floatFilter = testGraph.emplaceBlock<StreamToDataSet<float>>({{"filter", "CMD_DIAG_TRIGGER1"}, {"n_pre", static_cast<gr::Size_t>(100)}, {"n_post", static_cast<gr::Size_t>(200)}});
        coupleFilterDescription(floatFilter);
        auto& floatSink  = testGraph.emplaceBlock<DataSetSink<float>>({{"name", "float_data_set_sink"}, {"signal_name", "float signal"}});
        auto& byteSource = testGraph.emplaceBlock<gr::blocks::testing::TagSource<std::uint8_t, gr::blocks::testing::ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", static_cast<gr::Size_t>(1024)}, {"signal_name", "byte signal"}, {"mark_tag", false}});
        auto& byteFilter = testGraph.emplaceBlock<StreamToDataSet<std::uint8_t>>({{"filter", "CMD_DIAG_TRIGGER1"}, {"n_pre", static_cast<gr::Size_t>(100)}, {"n_post", static_cast<gr::Size_t>(200)}});
        coupleFilterDescription(byteFilter);
        auto& byteSink = testGraph.emplaceBlock<DataSetSink<std::uint8_t>>({{"name", "byte_data_set_sink"}, {"signal_name", "byte signal"}});
        expect(testGraph.connect<"out", "in">(floatSource, floatFilter).has_value());
        expect(testGraph.connect<"out", "in">(floatFilter, floatSink).has_value());
        expect(testGraph.connect<"out", "in">(byteSource, byteFilter).has_value());
        expect(testGraph.connect<"out", "in">(byteFilter, byteSink).has_value());

        const Tag trigger{400UZ, {{gr::tag::TRIGGER_NAME.key(), "CMD_DIAG_TRIGGER1"s}, {gr::tag::TRIGGER_TIME.key(), std::uint64_t(0)}, {gr::tag::TRIGGER_OFFSET.key(), 0.f}, //
                                     {gr::tag::CONTEXT.key(), ""s}, {gr::tag::TRIGGER_META_INFO.key(), gr::property_map{}}}};
        floatSource._tags.push_back(trigger);
        byteSource._tags.push_back(trigger);

        Scheduler sched;
        if (auto ret = sched.exchange(std::move(testGraph)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(sched.runAndWait().has_value());

        expect(eq(globalDataSinkRegistry().getDataSetPoller<float>(DataSinkQuery::sinkName("float_data_set_sink")), nullptr));
        expect(eq(globalDataSinkRegistry().getDataSetPoller<float>(DataSinkQuery::signalName("float signal")), nullptr));
        expect(eq(globalDataSinkRegistry().getDataSetPoller<std::uint8_t>(DataSinkQuery::sinkName("byte_data_set_sink")), nullptr));
        expect(eq(globalDataSinkRegistry().getDataSetPoller<std::uint8_t>(DataSinkQuery::signalName("byte signal")), nullptr));
    };
};

const boost::ut::suite<"DataSink registry entries"> DataSinkRegistryEntryTests = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::basic;
    using namespace std::string_literals;

    "a DataSink stopped by a run frees its signal name for the next graph"_test = [] {
        std::optional<Scheduler> sched{std::in_place};
        {
            gr::Graph graph;
            auto&     source = graph.emplaceBlock<gr::blocks::testing::TagSource<float>>({{"n_samples_max", gr::Size_t{1024}}, {"mark_tag", false}});
            auto&     first  = graph.emplaceBlock<DataSink<float>>({{"name", "run_sink"}, {"signal_name", "run signal"}});
            expect(first._registered) << "the first sink registers when its settings apply" << fatal;
            expect(graph.connect<"out", "in">(source, first).has_value()) << fatal;
            expect(sched->exchange(std::move(graph)).has_value()) << fatal;
        }
        expect(sched->runAndWait().has_value()) << fatal;
        expect(eq(globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::signalName("run signal")), nullptr)) << "the stopped sink is not found";

        gr::Graph reloaded;
        auto&     second = reloaded.emplaceBlock<DataSink<float>>({{"name", "reloaded_sink"}, {"signal_name", "run signal"}});
        expect(second._registered) << "the second sink takes the name" << fatal;

        sched.reset(); // destroys the stopped sink
        expect(second._registered) << "the stopped sink's destruction keeps the second sink registered";
        expect(globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::signalName("run signal")) != nullptr) << "the second sink is found";
    };

    "a DataSink destroyed without a run frees its signal name"_test = [] {
        {
            gr::Graph graph;
            auto&     first = graph.emplaceBlock<DataSink<float>>({{"name", "unrun_sink"}, {"signal_name", "unrun signal"}});
            expect(first._registered) << "the first sink registers when its settings apply" << fatal;
        }
        gr::Graph graph;
        auto&     second = graph.emplaceBlock<DataSink<float>>({{"name", "unrun_sink_again"}, {"signal_name", "unrun signal"}});
        expect(second._registered) << "the second sink takes the name" << fatal;
        expect(globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::signalName("unrun signal")) != nullptr) << "the second sink is found";
    };

    "a DataSetSink destroyed without a run frees its signal name"_test = [] {
        {
            gr::Graph graph;
            auto&     first = graph.emplaceBlock<DataSetSink<float>>({{"name", "unrun_data_set_sink"}, {"signal_name", "unrun data set"}});
            expect(first._registered) << "the first sink registers when its settings apply" << fatal;
        }
        gr::Graph graph;
        auto&     second = graph.emplaceBlock<DataSetSink<float>>({{"name", "unrun_data_set_sink_again"}, {"signal_name", "unrun data set"}});
        expect(second._registered) << "the second sink takes the name" << fatal;
        expect(globalDataSinkRegistry().getDataSetPoller<float>(DataSinkQuery::signalName("unrun data set")) != nullptr) << "the second sink is found";
    };

    "a DataSink refused a new signal name keeps the name it held, and destroyed frees it"_test = [] {
        {
            DataSink<float> owner({{"name", "owner_sink"}, {"signal_name", "owned signal"}});
            DataSink<float> renamed({{"name", "renamed_sink"}, {"signal_name", "held signal"}});
            expect(owner.check({}).has_value() && renamed.check({}).has_value()) << fatal;
            expect(owner._registered && renamed._registered) << "both sinks register when their settings apply" << fatal;

            // The registry refuses the taken name. The sink's entry stays under the held name, and its signal_name reads it.
            const std::string held = renamed.settings.signal_name.value;
            // neither sink is in a graph, so the change applies, and fails, at the call
            const bool refused = !gr::testing::setAndApply(renamed, {{"signal_name", "owned signal"s}}).empty();
            expect(refused) << "the registry refuses the taken name" << fatal;
            const std::string reported = renamed.get<std::string>("signal_name").value_or(std::string{});
            expect(eq(renamed.settings.signal_name.value, held) && reported == held) << "the held name is written back to signal_name and get()";
        }
        gr::Graph graph;
        auto&     heldAgain  = graph.emplaceBlock<DataSink<float>>({{"name", "held_sink_again"}, {"signal_name", "held signal"}});
        auto&     ownedAgain = graph.emplaceBlock<DataSink<float>>({{"name", "owned_sink_again"}, {"signal_name", "owned signal"}});
        expect(ownedAgain._registered) << "the owner's name is free";
        expect(heldAgain._registered) << "the name the refused sink held is free" << fatal;
        expect(globalDataSinkRegistry().getStreamingPoller<float>(DataSinkQuery::signalName("held signal")) != nullptr) << "the new sink is found under the held name";
    };

    "a DataSink refused a taken signal name gives its listeners the metadata in force"_test = [] {
        DataSink<float> owner({{"name", "unit_owner_sink"}, {"signal_name", "unit owned signal"}});
        DataSink<float> sink({{"name", "unit_sink"}, {"signal_name", "unit held signal"}});
        expect(owner.check({}).has_value() && sink.check({}).has_value()) << fatal;
        expect(owner._registered && sink._registered) << "both sinks register when their settings apply" << fatal;
        const std::shared_ptr<StreamingPoller<float>> poller = sink.getStreamingPoller(PollerConfig{});

        const bool refused = !gr::testing::setAndApply(sink, {{"signal_name", "unit owned signal"s}, {"signal_unit", "V"s}}).empty();
        expect(refused) << "the registry refuses the taken name" << fatal;
        expect(eq(sink.settings.signal_unit.value, "a.u."s)) << "the settings read the unit in force";

        const std::vector<float>                    samples{1.f};
        gr::blocks::testing::span::InputSpan<float> input{std::span<const float>(samples)};
        expect(sink.processBulk(input) == work::Status::OK);
        std::vector<std::string> units;
        const bool               polled = poller->process([&units](std::span<const float>, std::span<const Tag> tags) {
            for (const Tag& tag : tags) {
                if (const auto unit = tag.map.find(std::pmr::string(gr::tag::SIGNAL_UNIT.key())); unit != tag.map.end()) {
                    units.push_back(unit->second.value_or(std::string{}));
                }
            }
        });
        expect(polled) << "the poller receives the sample" << fatal;
        expect(eq(units, std::vector<std::string>{"a.u."s})) << "the listener's metadata carries the unit in force, not the refused batch's";
    };
};

int main() { /* tests are statically executed */ }
