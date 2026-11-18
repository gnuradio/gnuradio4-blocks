#include <boost/ut.hpp>

#include <gnuradio-4.0/fileio/BasicFileIo.hpp>

#include <gnuradio-4.0/Scheduler.hpp>
#include <gnuradio-4.0/basic/NullSources.hpp>
#include <gnuradio-4.0/testing/BackgroundRun.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/NullSources.hpp>

#include "FileOpenCounter.hpp"
#include "ScopedWorkingDirectory.hpp"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#if defined(__linux__) && !defined(__EMSCRIPTEN__)
#include <sys/stat.h>
#endif

namespace {
using namespace std::chrono_literals;
template<typename Scheduler>
auto createWatchdog(Scheduler& sched, std::chrono::seconds timeOut = 2s, std::chrono::milliseconds pollingPeriod = 40ms) {
    auto externalInterventionNeeded = std::make_shared<std::atomic_bool>(false);

    std::thread watchdogThread([&sched, externalInterventionNeeded, timeOut, pollingPeriod]() {
        auto timeout = std::chrono::steady_clock::now() + timeOut;
        while (std::chrono::steady_clock::now() < timeout) {
            // a run ends in STOPPED, or in ERROR when the scheduler's start could not complete
            if (const auto state = sched.state(); state == gr::lifecycle::State::STOPPED || state == gr::lifecycle::State::ERROR) {
                return;
            }
            std::this_thread::sleep_for(pollingPeriod);
        }
        std::println("watchdog kicked in");
        externalInterventionNeeded->store(true, std::memory_order_relaxed);
        sched.requestStop();
        std::println("requested scheduler to stop");
    });

    return std::make_pair(std::move(watchdogThread), externalInterventionNeeded);
}

template<typename Scheduler>
std::expected<void, gr::Error> runSchedulerAndWait(Scheduler& sched) {
#ifdef __EMSCRIPTEN__
    std::optional<std::expected<void, gr::Error>> result;
    std::thread                                   worker([&sched, &result]() { result = sched.runAndWait(); });
    worker.join();
    return std::move(*result);
#else
    return sched.runAndWait();
#endif
}

template<typename DataType>
void runTest(const gr::blocks::fileio::Mode mode) {
    using namespace boost::ut;
    using namespace gr::blocks::fileio;
    using namespace gr::blocks::testing;
    using gr::blocks::basic::ConstantSource;
    using scheduler = gr::scheduler::Simple<>;

    constexpr gr::Size_t nSamples    = 1024U;
    const gr::Size_t     maxFileSize = mode == gr::blocks::fileio::Mode::multi ? 256U : 0U;
    std::string          modeName{magic_enum::enum_name(mode)};
    std::string          fileName = std::format("/tmp/gr4_file_sink_test/TestFileName_{}.bin", modeName);
    gr::blocks::fileio::detail::deleteFilesContaining(fileName);

    "BasicFileSink"_test = [&] { // NOSONAR capture all
        std::string testCaseName = std::format("BasicFileSink: failed for type '{}' and '{}", gr::meta::type_name<DataType>(), modeName);
        gr::Graph   flow;

        auto& source   = flow.emplaceBlock<ConstantSource<DataType>>({{"n_samples_max", nSamples}});
        auto& fileSink = flow.emplaceBlock<BasicFileSink<DataType>>({{"file_name", fileName}, {"mode", modeName}, {"max_bytes_per_file", maxFileSize}});
        expect(flow.connect<"out", "in">(source, fileSink).has_value());

        scheduler sched;
        if (auto ret = sched.exchange(std::move(flow)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        auto [watchdogThread, externalInterventionNeeded] = createWatchdog(sched, 2s);
        expect(runSchedulerAndWait(sched).has_value()) << testCaseName;

        if (watchdogThread.joinable()) {
            watchdogThread.join();
        }
        expect(!externalInterventionNeeded->load(std::memory_order_relaxed)) << testCaseName;
        expect(eq(source.status.count.value, static_cast<std::uint64_t>(nSamples))) << testCaseName;
        expect(eq(fileSink._totalBytesWritten / sizeof(DataType), nSamples)) << testCaseName;

        std::vector<std::filesystem::path> files = gr::blocks::fileio::detail::getSortedFilesContaining(fileName).value();
        if (mode == gr::blocks::fileio::Mode::multi) {
            // greater-equal 'ge' because files can be legitimally zero-sized
            expect(ge(files.size(), (nSamples * sizeof(DataType)) / maxFileSize)) << testCaseName;
        } else {
            expect(eq(files.size(), 1U)) << testCaseName;
        }
        for (const auto& file : files) {
            auto fileSize = gr::blocks::fileio::detail::getFileSize(file).value();
            if (mode == gr::blocks::fileio::Mode::multi) {
                // less-equal 'le' because files can be legitimally zero-sized
                expect(le(fileSize, maxFileSize)) << testCaseName;
            } else {
                expect(eq(fileSize, nSamples * sizeof(DataType))) << testCaseName;
            }
        }
    };

    // N.B. test directory contains the output files from the previous sink test
    "BasicFileSource"_test = [&] { // NOSONAR capture all
        std::string testCaseName = std::format("BasicFileSource: failed for type '{}' and '{}", gr::meta::type_name<DataType>(), modeName);
        gr::Graph   flow;
        auto&       fileSource = flow.emplaceBlock<BasicFileSource<DataType>>({{"file_name", fileName}, {"mode", modeName}});
        auto&       sink       = flow.emplaceBlock<CountingSink<DataType>>();

        expect(flow.connect<"out", "in">(fileSource, sink).has_value());

        scheduler schedRead;
        if (auto ret = schedRead.exchange(std::move(flow)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        auto [watchdogThreadRead, externalInterventionNeededRead] = createWatchdog(schedRead, 2s);
        expect(runSchedulerAndWait(schedRead).has_value()) << testCaseName;

        if (watchdogThreadRead.joinable()) {
            watchdogThreadRead.join();
        }
        expect(!externalInterventionNeededRead->load(std::memory_order_relaxed)) << testCaseName;
        expect(eq(sink.status.count.value, static_cast<std::uint64_t>(nSamples))) << testCaseName;
        expect(eq(fileSource._totalBytesRead, nSamples * sizeof(DataType))) << testCaseName;
    };

    // Test for `offset` and `length` parameters
    "BasicFileSource with offset and length"_test = [&] { // NOSONAR capture all
        constexpr gr::Size_t offsetSamples = 8U;
        constexpr gr::Size_t lengthSamples = 8U;
        std::string          testCaseName  = std::format("BasicFileSource with offset and length: failed for type '{}' and '{}", gr::meta::type_name<DataType>(), modeName);
        gr::Graph            flow;
        auto&                fileSource = flow.emplaceBlock<BasicFileSource<DataType>>({{"file_name", fileName}, {"mode", modeName}, {"offset", offsetSamples}, {"length", lengthSamples}});
        auto&                sink       = flow.emplaceBlock<CountingSink<DataType>>();

        expect(flow.connect<"out", "in">(fileSource, sink).has_value());

        scheduler schedRead;
        if (auto ret = schedRead.exchange(std::move(flow)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        auto [watchdogThreadRead, externalInterventionNeededRead] = createWatchdog(schedRead, 2s);
        expect(runSchedulerAndWait(schedRead).has_value()) << testCaseName;

        if (watchdogThreadRead.joinable()) {
            watchdogThreadRead.join();
        }
        expect(!externalInterventionNeededRead->load(std::memory_order_relaxed)) << testCaseName;

        auto nonEmptyFileCount = static_cast<gr::Size_t>(std::ranges::count_if(gr::blocks::fileio::detail::getSortedFilesContaining(fileName).value(), [](const auto& file) { return std::filesystem::file_size(file) > 0; }));
        expect(eq(sink.status.count.value, static_cast<std::uint64_t>(nonEmptyFileCount * lengthSamples))) << testCaseName;
        expect(eq(fileSource._totalBytesRead, nonEmptyFileCount * lengthSamples * sizeof(DataType))) << testCaseName;
    };

    expect(!gr::blocks::fileio::detail::deleteFilesContaining(fileName).empty());
}

using gr::blocks::fileio::test::ScopedWorkingDirectory;

// the reason the reader gives for a path it cannot open as a regular file
constexpr std::string_view kReaderRefusal = "file not found or not a regular file";

template<typename TValue>
std::string errorMessage(const std::expected<TValue, gr::Error>& result) {
    return result.has_value() ? std::string{} : result.error().message;
}

std::expected<void, gr::Error> writeFloatFile(const std::string& fileName, const std::string& modeName, gr::Size_t nSamples, gr::Size_t maxBytesPerFile = 0U) {
    using namespace boost::ut;
    using namespace gr::blocks::fileio;
    using namespace gr::blocks::testing;
    using gr::blocks::basic::ConstantSource;

    gr::Graph flow;
    auto&     source   = flow.emplaceBlock<ConstantSource<float>>({{"n_samples_max", nSamples}});
    auto&     fileSink = flow.emplaceBlock<BasicFileSink<float>>({{"file_name", fileName}, {"mode", modeName}, {"max_bytes_per_file", maxBytesPerFile}});
    expect(flow.connect<"out", "in">(source, fileSink).has_value());

    gr::scheduler::Simple<> sched;
    if (auto ret = sched.exchange(std::move(flow)); !ret) {
        throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
    }
    auto [watchdogThread, externalInterventionNeeded] = createWatchdog(sched, 2s);
    auto result                                       = runSchedulerAndWait(sched);
    if (watchdogThread.joinable()) {
        watchdogThread.join();
    }
    expect(!externalInterventionNeeded->load(std::memory_order_relaxed)) << fileName;
    return result;
}

// the result of a BasicFileSource run, with the source's name and its lifecycle state once the run ended
struct SourceRun {
    std::expected<void, gr::Error> result;
    std::string                    sourceName;
    gr::lifecycle::State           sourceState;
    std::uint64_t                  nSamples;
};

SourceRun runFloatSource(const std::string& fileName, const std::string& modeName) {
    using namespace boost::ut;
    using namespace gr::blocks::fileio;
    using namespace gr::blocks::testing;

    gr::Graph flow;
    auto&     fileSource = flow.emplaceBlock<BasicFileSource<float>>({{"file_name", fileName}, {"mode", modeName}});
    auto&     sink       = flow.emplaceBlock<CountingSink<float>>();
    expect(flow.connect<"out", "in">(fileSource, sink).has_value());

    gr::scheduler::Simple<> sched;
    if (auto ret = sched.exchange(std::move(flow)); !ret) {
        throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
    }
    auto [watchdogThread, externalInterventionNeeded] = createWatchdog(sched, 2s);
    auto result                                       = runSchedulerAndWait(sched);
    if (watchdogThread.joinable()) {
        watchdogThread.join();
    }
    expect(!externalInterventionNeeded->load(std::memory_order_relaxed)) << fileName;
    return {std::move(result), fileSource.unique_name.value(), fileSource.state(), sink.status.count.value};
}

// returns the number of samples the source delivered
std::expected<std::uint64_t, gr::Error> readFloatFile(const std::string& fileName, const std::string& modeName) {
    auto run = runFloatSource(fileName, modeName);
    if (!run.result.has_value()) {
        return std::unexpected(run.result.error());
    }
    return run.nSamples;
}

// Points HOME at the given directory and restores it on exit.
struct ScopedHomeDirectory {
    std::optional<std::string> previous = std::getenv("HOME") != nullptr ? std::optional<std::string>{std::getenv("HOME")} : std::nullopt;

    explicit ScopedHomeDirectory(const std::filesystem::path& directory) { ::setenv("HOME", directory.c_str(), 1); }
    ScopedHomeDirectory(const ScopedHomeDirectory&)            = delete;
    ScopedHomeDirectory& operator=(const ScopedHomeDirectory&) = delete;
    ~ScopedHomeDirectory() {
        if (previous.has_value()) {
            ::setenv("HOME", previous->c_str(), 1);
        } else {
            ::unsetenv("HOME");
        }
    }
};

// expects a run that the source ended at its start, with an error naming the source and each of the given texts
void expectRefusedStart(const SourceRun& run, std::initializer_list<std::string_view> texts) {
    using namespace boost::ut;

    const std::string message = errorMessage(run.result);
    expect(!run.result.has_value()) << "the run must fail";
    expect(run.sourceState == gr::lifecycle::State::ERROR) << "the source's start() must fail, state " << gr::meta::enumName(run.sourceState).value_or("");
    expect(eq(run.nSamples, 0U));
    expect(message.contains(run.sourceName)) << "names " << run.sourceName << ": " << message;
    for (const auto text : texts) {
        expect(message.contains(text)) << "names " << text << ": " << message;
    }
}

} // anonymous namespace

const boost::ut::suite<"basic file IO tests"> basicFileIOTests = [] {
    using namespace std::chrono_literals;
    using namespace boost::ut;
    using namespace gr;

    constexpr auto kArithmeticTypes = std::tuple<uint8_t, int16_t, int32_t, float, std::complex<float>>();

    using enum gr::blocks::fileio::Mode;
    "overwrite mode"_test = []<typename T>(const T&) { runTest<T>(overwrite); } | kArithmeticTypes;

    "append mode"_test = []<typename T>(const T&) { runTest<T>(append); } | kArithmeticTypes;

    "create new mode"_test = []<typename T>(const T&) { runTest<T>(multi); } | kArithmeticTypes;

    "double header type smoke test"_test = [] { runTest<double>(overwrite); };

    "BasicFileSink rejects a rotation cap outside multi mode"_test = [] {
        using namespace gr::blocks::fileio;
        using gr::testing::initRefused;
        const auto built = [](const char* modeName, gr::Size_t cap) { return gr::property_map{{"file_name", "/tmp/gr4_file_sink_test/cap.bin"}, {"mode", modeName}, {"max_bytes_per_file", cap}}; };
        expect(initRefused<BasicFileSink<float>>(built("overwrite", 256U)));
        expect(initRefused<BasicFileSink<float>>(built("append", 256U)));
        expect(!initRefused<BasicFileSink<float>>(built("multi", 256U)));
        expect(!initRefused<BasicFileSink<float>>(built("overwrite", 0U)));

        BasicFileSink<float> sink(built("multi", 256U));
        const auto           refused = sink.set({{"mode", "append"}});
        expect(!refused.has_value()) << "a set that leaves the cap outside multi mode is refused at the call";
        expect(sink.settings.mode.value == Mode::multi);
    };

    "a file block built without a file name is not ready"_test = [] {
        using namespace gr::blocks::fileio;
        expect(gr::testing::initRefused<BasicFileSink<float>>({})) << "a sink with no file name";
        expect(gr::testing::initRefused<BasicFileSource<float>>({})) << "a source with no file name";
    };

#ifndef __EMSCRIPTEN__
    // fileio refuses a file write from the main WASM thread
    "a running BasicFileSink moves to a new file name, and keeps its file when the new one cannot be created"_test = [] {
        using namespace gr::blocks::fileio;
        ScopedWorkingDirectory workingDirectory;
        const std::string      first  = (workingDirectory.directory / "first.f32").string();
        const std::string      second = (workingDirectory.directory / "second.f32").string();
        std::ofstream(workingDirectory.directory / "plain", std::ios::binary) << "0123";
        const std::string blocked = (workingDirectory.directory / "plain" / "third.f32").string(); // under a regular file

        // the source emits one sample and then nothing, so the run lasts until the test stops it
        gr::Graph graph;
        auto&     source = graph.emplaceBlock<gr::blocks::testing::SlowSource<float>>({{"delay", gr::Size_t{3'600'000U}}});
        auto&     sink   = graph.emplaceBlock<BasicFileSink<float>>({{"file_name", first}});
        expect(fatal(graph.connect<"out", "in">(source, sink).has_value()));
        gr::scheduler::Simple<> scheduler;
        expect(fatal(scheduler.exchange(std::move(graph)).has_value()));
        gr::testing::BackgroundRun run(scheduler);
        expect(fatal(gr::testing::awaitRunning(sink)));
        // RUNNING comes before the start hook opens the file: the first sample in it is the sign of the first work call
        expect(fatal(gr::testing::awaitCondition([&first] {
            std::error_code error;
            const auto      size = std::filesystem::file_size(first, error);
            return !error && size >= sizeof(float);
        })));
        expect(eq(sink._actualFileName, first));

        expect(gr::testing::setAndApply(sink, {{"file_name", second}}).empty());
        expect(eq(sink._actualFileName, second)) << "the running sink writes the new file";
        expect(std::filesystem::exists(second));

        const gr::settings::Rejected failed = gr::testing::setAndApply(sink, {{"file_name", blocked}});
        expect(eq(failed.size(), 1UZ));
        expect(!failed.empty() && failed.front().key == "file_name" && failed.front().reason.contains("cannot open the next file")) << (failed.empty() ? std::string{} : failed.front().reason);
        expect(eq(sink._actualFileName, second)) << "the sink keeps the file it had";
        expect(eq(sink.get<std::string>("file_name").value_or(std::string{}), second)) << "the failed key takes back its value";

        run.stop();
        expect(run.result.has_value());
    };
#endif

    "round-trip of a recording larger than one output span"_test = [] {
        using namespace gr::blocks::fileio;
        using namespace gr::blocks::testing;
        using gr::blocks::basic::ConstantSource;
        using scheduler = gr::scheduler::Simple<>;

        constexpr gr::Size_t nSamples = 100'000U; // 24x the 4096-sample output ring: one span cannot hold it
        const std::string    fileName = "/tmp/gr4_file_sink_test/TestLargeRoundTrip.bin";
        gr::blocks::fileio::detail::deleteFilesContaining(fileName);

        gr::Graph writeFlow;
        auto&     source   = writeFlow.emplaceBlock<ConstantSource<float>>({{"n_samples_max", nSamples}});
        auto&     fileSink = writeFlow.emplaceBlock<BasicFileSink<float>>({{"file_name", fileName}, {"mode", "overwrite"}});
        expect(writeFlow.connect<"out", "in">(source, fileSink).has_value());

        scheduler schedWrite;
        if (auto ret = schedWrite.exchange(std::move(writeFlow)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        expect(runSchedulerAndWait(schedWrite).has_value());
        expect(eq(fileSink._totalBytesWritten, nSamples * sizeof(float)));

        gr::Graph readFlow;
        auto&     fileSource = readFlow.emplaceBlock<BasicFileSource<float>>({{"file_name", fileName}, {"mode", "overwrite"}});
        auto&     sink       = readFlow.emplaceBlock<CountingSink<float>>();
        expect(readFlow.connect<"out", "in">(fileSource, sink).has_value());

        scheduler schedRead;
        if (auto ret = schedRead.exchange(std::move(readFlow)); !ret) {
            throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
        }
        auto [watchdogThread, externalInterventionNeeded] = createWatchdog(schedRead, 5s);
        expect(runSchedulerAndWait(schedRead).has_value());
        if (watchdogThread.joinable()) {
            watchdogThread.join();
        }
        expect(!externalInterventionNeeded->load(std::memory_order_relaxed)) << "reading a multi-span recording must not stall";
        expect(eq(sink.status.count.value, static_cast<std::uint64_t>(nSamples)));
        expect(eq(fileSource._totalBytesRead, nSamples * sizeof(float)));

        expect(!gr::blocks::fileio::detail::deleteFilesContaining(fileName).empty());
    };

    "BasicFileSink writes a bare file name into the working directory"_test = [] {
        constexpr gr::Size_t nSamples        = 1024U;
        constexpr gr::Size_t maxBytesPerFile = 256U;

        for (const std::string modeName : {"overwrite", "multi"}) {
            ScopedWorkingDirectory workingDirectory;
            const auto             written = writeFloatFile("tone.f32", modeName, nSamples, modeName == "multi" ? maxBytesPerFile : 0U);
            expect(written.has_value()) << modeName << ": " << errorMessage(written);

            // the multi mode names each file '<time>_<index>_tone.f32'
            std::size_t    nFiles = 0UZ;
            std::uintmax_t nBytes = 0U;
            for (const auto& entry : std::filesystem::directory_iterator(workingDirectory.directory)) {
                expect(entry.is_regular_file() && entry.path().filename().string().ends_with("tone.f32")) << modeName << ": " << entry.path().string();
                nFiles++;
                nBytes += entry.file_size();
            }
            if (modeName == "multi") {
                expect(ge(nFiles, nSamples * sizeof(float) / maxBytesPerFile)) << modeName;
                expect(eq(gr::blocks::fileio::detail::deleteFilesContaining("tone.f32").size(), nFiles)) << modeName;
            } else {
                expect(eq(nFiles, 1UZ)) << modeName;
            }
            expect(eq(nBytes, nSamples * sizeof(float))) << modeName;
        }
    };

    "BasicFileSource reads a bare file name from the working directory"_test = [] {
        constexpr gr::Size_t nSamples        = 1024U;
        constexpr gr::Size_t maxBytesPerFile = 256U;

        for (const std::string modeName : {"overwrite", "multi"}) {
            ScopedWorkingDirectory workingDirectory;
            const auto             written = writeFloatFile((workingDirectory.directory / "tone.f32").string(), modeName, nSamples, modeName == "multi" ? maxBytesPerFile : 0U);
            expect(written.has_value()) << modeName << ": " << errorMessage(written);

            const auto nRead = readFloatFile("tone.f32", modeName);
            expect(nRead.has_value()) << modeName << ": " << errorMessage(nRead);
            expect(eq(nRead.value_or(0U), nSamples)) << modeName;
        }
    };

    "getFileSize returns an error for a directory and for a missing file"_test = [] {
        const std::filesystem::path directory = std::filesystem::temp_directory_path();
        expect(!gr::blocks::fileio::detail::getFileSize(directory).has_value());
        expect(!gr::blocks::fileio::detail::getFileSize(directory / "qa_BasicFileIo_no_such_file").has_value());
    };

    "BasicFileSink creates the missing directories of a file name"_test = [] {
        constexpr gr::Size_t nSamples = 1024U;

        for (const std::string modeName : {"overwrite", "append", "multi"}) {
            ScopedWorkingDirectory workingDirectory;
            const auto             written = writeFloatFile("missing/sub/tone.f32", modeName, nSamples);
            expect(written.has_value()) << modeName << ": " << errorMessage(written);

            std::size_t     nFiles = 0UZ;
            std::uintmax_t  nBytes = 0U;
            std::error_code ec;
            for (const auto& entry : std::filesystem::directory_iterator(workingDirectory.directory / "missing/sub", ec)) {
                expect(entry.is_regular_file() && entry.path().filename().string().ends_with("tone.f32")) << modeName << ": " << entry.path().string();
                nFiles++;
                nBytes += entry.file_size();
            }
            expect(!ec) << modeName << ": " << ec.message();
            expect(eq(nFiles, 1UZ)) << modeName;
            expect(eq(nBytes, nSamples * sizeof(float))) << modeName;
        }
    };

    "BasicFileSink names the reason it cannot create the directory of a file name"_test = [] {
        ScopedWorkingDirectory workingDirectory;
        std::ofstream(workingDirectory.directory / "plain", std::ios::binary) << "0123";

        const auto        written = writeFloatFile("plain/sub/tone.f32", "overwrite", 1024U);
        const std::string reason  = std::make_error_code(std::errc::not_a_directory).message();
        expect(!written.has_value());
        expect(errorMessage(written).contains("failed to create directory")) << errorMessage(written);
        expect(errorMessage(written).contains(reason)) << reason << ": " << errorMessage(written);
    };

    "BasicFileSink refuses an unsupported address at start and creates no directory"_test = [] {
        using namespace gr::blocks::fileio;
        using gr::blocks::basic::ConstantSource;

        for (const std::string fileName : {"ftp://host/tone.f32", "ftp:/host/tone.f32", "download:/tone.f32"}) {
            ScopedWorkingDirectory workingDirectory;
            // HOME points at the working directory: the emptiness check below covers HOME too.
            const ScopedHomeDirectory home(workingDirectory.directory);

            gr::Graph flow;
            auto&     source   = flow.emplaceBlock<ConstantSource<float>>({{"n_samples_max", gr::Size_t{1024U}}});
            auto&     fileSink = flow.emplaceBlock<BasicFileSink<float>>({{"file_name", fileName}, {"mode", "overwrite"}});
            expect(flow.connect<"out", "in">(source, fileSink).has_value());

            gr::scheduler::Simple<> sched;
            if (auto ret = sched.exchange(std::move(flow)); !ret) {
                throw std::runtime_error(std::format("failed to initialize scheduler: {}", ret.error()));
            }
            auto [watchdogThread, externalInterventionNeeded] = createWatchdog(sched, 2s);
            const auto result                                 = runSchedulerAndWait(sched);
            if (watchdogThread.joinable()) {
                watchdogThread.join();
            }
            expect(!externalInterventionNeeded->load(std::memory_order_relaxed)) << fileName;
            expect(!result.has_value()) << fileName << ": the run must fail";
            expect(fileSink.state() == gr::lifecycle::State::ERROR) << fileName << ": the sink's start() must fail, state " << gr::meta::enumName(fileSink.state()).value_or("");
            expect(errorMessage(result).contains("Unsupported URI scheme")) << fileName << ": " << errorMessage(result);
            expect(std::filesystem::is_empty(workingDirectory.directory)) << fileName << ": the working directory stays empty";
        }
    };

    "BasicFileSource refuses a file name whose directory does not exist"_test = [] {
        ScopedWorkingDirectory workingDirectory;

        const auto nRead = readFloatFile("missing/tone.f32", "overwrite");
        expect(!nRead.has_value());
        expect(errorMessage(nRead).contains("missing/tone.f32")) << errorMessage(nRead);
        expect(errorMessage(nRead).contains(kReaderRefusal)) << errorMessage(nRead);
        expect(!std::filesystem::exists(workingDirectory.directory / "missing"));
    };

    "BasicFileSource refuses at start a file that does not exist or is not a regular file"_test = [] {
        ScopedWorkingDirectory workingDirectory;
        const std::string      fileName = (workingDirectory.directory / "tone.f32").string();

        for (const std::string modeName : {"overwrite", "append"}) {
            expectRefusedStart(runFloatSource(fileName, modeName), {fileName, kReaderRefusal});
        }

        std::filesystem::create_directory(fileName);
        expectRefusedStart(runFloatSource(fileName, "overwrite"), {fileName, kReaderRefusal});
    };

    "BasicFileSource in multi mode refuses at start a base name that no file name holds"_test = [] {
        ScopedWorkingDirectory workingDirectory;
        std::ofstream(workingDirectory.directory / "noise.f32", std::ios::binary) << "0123";

        expectRefusedStart(runFloatSource((workingDirectory.directory / "tone.f32").string(), "multi"), {workingDirectory.directory.string(), "tone.f32"});
    };

#if defined(__linux__) && !defined(__EMSCRIPTEN__)
    "BasicFileSource opens its file once"_test = [] {
        using gr::blocks::fileio::test::FileOpenCounter;
        ScopedWorkingDirectory workingDirectory;
        constexpr gr::Size_t   nSamples = 1024U;
        const auto             written  = writeFloatFile("tone.f32", "overwrite", nSamples);
        expect(written.has_value()) << errorMessage(written);

        const FileOpenCounter opens(workingDirectory.directory / "tone.f32");
        const auto            nRead = readFloatFile("tone.f32", "overwrite");
        expect(eq(nRead.value_or(0U), nSamples)) << errorMessage(nRead);
        expect(eq(opens.count(), 1UZ));
    };

    "BasicFileSource refuses at start a FIFO without opening it"_test = [] {
        using gr::blocks::fileio::test::FileOpenCounter;
        ScopedWorkingDirectory workingDirectory;
        const std::string      fileName = (workingDirectory.directory / "tone.f32").string();
        expect((::mkfifo(fileName.c_str(), 0600) == 0) >> fatal);

        const FileOpenCounter opens(fileName);
        expectRefusedStart(runFloatSource(fileName, "overwrite"), {fileName, kReaderRefusal});
        expect(eq(opens.count(), 0UZ));
    };
#endif
};

int main() { /* not needed for UT */ }
