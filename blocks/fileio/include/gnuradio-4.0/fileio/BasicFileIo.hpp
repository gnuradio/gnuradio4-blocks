#ifndef BASICFILEIO_HPP
#define BASICFILEIO_HPP

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/algorithm/fileio/FileIo.hpp>
#include <gnuradio-4.0/fileio/FileIoTypes.hpp>
#include <gnuradio-4.0/meta/MagicEnum.hpp>
#include <gnuradio-4.0/meta/formatter.hpp>

#include <chrono>
#include <complex>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <fstream>
#include <optional>
#include <set>
#include <source_location>
#include <span>
#include <string_view>

namespace gr::blocks::fileio {

namespace detail {

// the regular files of the file name's directory whose names hold its file name, sorted by path, or an error when the
// directory cannot be listed; a file that cannot be examined is left out
[[nodiscard]] inline std::expected<std::vector<std::filesystem::path>, gr::Error> getSortedFilesContaining(const std::string& fileName, std::source_location location = std::source_location::current()) {
    const std::filesystem::path filePath(fileName);
    const std::filesystem::path directory = parentDirectory(filePath);
    const std::string           baseName  = filePath.filename().string();

    std::vector<std::filesystem::path> matchingFiles;
    std::error_code                    listError;
    for (std::filesystem::directory_iterator entries(directory, listError); !listError && entries != std::filesystem::directory_iterator{}; entries.increment(listError)) {
        std::error_code entryError;
        if (entries->is_regular_file(entryError) && entries->path().filename().string().contains(baseName)) {
            matchingFiles.push_back(entries->path());
        }
    }
    if (listError) {
        return std::unexpected(gr::Error(std::format("cannot list directory '{}' for the file names containing '{}': {}", directory.string(), baseName, listError.message()), location));
    }

    std::sort(matchingFiles.begin(), matchingFiles.end());
    return matchingFiles;
}

// the size of a regular file, or an error for any other path
[[nodiscard]] inline std::expected<std::uintmax_t, gr::Error> getFileSize(const std::filesystem::path& filePath, std::source_location location = std::source_location::current()) {
    std::error_code                    error;
    const std::filesystem::file_status status = std::filesystem::status(filePath, error);
    if (status.type() == std::filesystem::file_type::not_found) {
        return std::unexpected(gr::Error(std::format("file '{}' does not exist.", filePath.string()), location));
    }
    if (!error && !std::filesystem::is_regular_file(status)) {
        return std::unexpected(gr::Error(std::format("'{}' is not a regular file.", filePath.string()), location));
    }
    const std::uintmax_t size = error ? 0U : std::filesystem::file_size(filePath, error);
    if (error) {
        return std::unexpected(gr::Error(std::format("cannot read the size of file '{}': {}", filePath.string(), error.message()), location));
    }
    return size;
}

// Deletes the regular files of the file name's directory whose names hold its file name. A directory that cannot be
// listed counts as empty.
[[maybe_unused]] inline std::vector<std::string> deleteFilesContaining(const std::string& fileName) {
    const std::filesystem::path         filePath(fileName);
    std::error_code                     listError;
    std::filesystem::directory_iterator entries(parentDirectory(filePath), listError);
    if (listError) {
        return {};
    }

    std::vector<std::string> deletedFiles;
    for (const auto& entry : entries) {
        if (entry.is_regular_file() && entry.path().filename().string().contains(filePath.filename().string())) {
            deletedFiles.push_back(entry.path().string());
            std::filesystem::remove(entry.path());
        }
    }

    return deletedFiles;
}

} // namespace detail

GR_REGISTER_BLOCK(gr::blocks::fileio::BasicFileSink, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])

template<typename T>
struct BasicFileSink : Block<BasicFileSink<T>> {
    using Description = Doc<R""(A sink block for writing a stream to a binary file.
The file can be played back using a 'BasicFileSource' or read by any program that supports binary files (e.g. Python, C, C++, MATLAB).
For complex types, the binary file contains [float, double]s in IQIQIQ order. No metadata is included with the binary data.)
Important: this implementation assumes a host-order, CPU architecture specific byte order!)"">;
    template<typename U, typename... Arguments>
    using A = gr::Annotated<U, Arguments...>; // optional shortening

    PortIn<T> in;

    struct Settings {
        A<std::string, Doc<"base file name">, Visible>                               file_name;
        A<Mode, Doc<"file mode">, Visible>                                           mode               = Mode::overwrite;
        A<gr::Size_t, Unit<"byte">, Doc<"file size limit (0 = unlimited)">, Visible> max_bytes_per_file = 0U;

        GR_MAKE_REFLECTABLE(Settings, file_name, mode, max_bytes_per_file);
    } settings;

    GR_MAKE_REFLECTABLE(BasicFileSink, in, settings);

    std::size_t _totalBytesWritten{0UZ};
    std::size_t _totalBytesWrittenFile{0UZ};
    std::size_t _fileCounter{0UZ};
    std::string _actualFileName;

    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if (s.file_name.value.empty()) {
            return gr::Refused(s.file_name, "required");
        }
        if (!gr::algorithm::fileio::localFileName("file_name", s.file_name.value).has_value()) {
            return gr::Refused(s.file_name, "not a local file");
        }
        // only Mode::multi has a next file to rotate to: in overwrite mode the cap would truncate the
        // recording in place and in append mode it would do nothing, so reject the combination outright
        if (s.max_bytes_per_file != 0U && s.mode != Mode::multi) {
            return gr::Refused(s.max_bytes_per_file, "nonzero without mode multi");
        }
        return {};
    }

    // A running sink starts the next file when its name or mode changes. When that file cannot be created, the sink
    // keeps writing the file it had and fails the change.
    void applySettings(const Settings& s) {
        if (_actualFileName.empty()) {
            return; // no file is open: start() opens one
        }
        const bool reopen = s.file_name.changed() || s.mode.changed();
        if (!reopen) {
            return;
        }
        if (auto opened = openNextFile(); !opened) {
            const std::string reason = std::format("cannot open the next file: {}", opened.error().message);
            if (s.file_name.changed()) {
                this->fail(s.file_name, reason);
            }
            if (s.mode.changed()) {
                this->fail(s.mode, reason);
            }
        }
    }

    void start() {
        _totalBytesWritten = 0UZ;
        if (auto opened = openNextFile(); !opened) {
            throw gr::exception(opened.error().message, opened.error().sourceLocation);
        }
    }

    void stop() { closeFile(); }

    [[nodiscard]] constexpr work::Status processBulk(InputSpanLike auto& dataIn) {
        if (dataIn.empty()) {
            return work::Status::INSUFFICIENT_INPUT_ITEMS;
        }
        if (settings.max_bytes_per_file.value != 0U && _totalBytesWrittenFile >= settings.max_bytes_per_file.value) {
            closeFile();
            if (auto opened = openNextFile(); !opened) {
                this->emitErrorMessage("processBulk", opened.error());
                return work::Status::ERROR;
            }
        }

        std::size_t nBytesMax = dataIn.size() * sizeof(T);
        if (settings.max_bytes_per_file.value != 0U) {
            nBytesMax = std::min(nBytesMax, static_cast<std::size_t>(settings.max_bytes_per_file.value) - _totalBytesWrittenFile);
        }
        const auto bytes          = std::span<const std::uint8_t>(reinterpret_cast<const std::uint8_t*>(dataIn.data()), nBytesMax);
        auto       writeResultExp = gr::algorithm::fileio::write(_actualFileName, bytes, gr::algorithm::fileio::WriterConfig{.mode = currentWriteMode()});

        if (!writeResultExp.has_value()) {
            this->emitErrorMessage("processBulk", writeResultExp.error());
            return work::Status::ERROR;
        }
        if (!dataIn.consume(nBytesMax / sizeof(T))) {
            throw gr::exception("could not consume input samples");
        }

        _totalBytesWritten += nBytesMax;
        _totalBytesWrittenFile += nBytesMax;

        return work::Status::OK;
    }

private:
    [[nodiscard]] gr::algorithm::fileio::WriteMode currentWriteMode() const { return _totalBytesWrittenFile == 0UZ && settings.mode.value != Mode::append ? gr::algorithm::fileio::WriteMode::overwrite : gr::algorithm::fileio::WriteMode::append; }

    void closeFile() { _actualFileName.clear(); }

    // Creates the next file, then makes it the file written to; on an error the file written to does not change.
    [[nodiscard]] std::expected<void, gr::Error> openNextFile() {
        const auto localName = gr::algorithm::fileio::localFileName("file_name", settings.file_name.value);
        if (!localName) {
            return std::unexpected(localName.error());
        }
        std::filesystem::path filePath(*localName);
        std::string           nextFileName;
        // Open file handle based on mode
        switch (settings.mode) {
        case Mode::overwrite: {
            nextFileName = *localName;
        } break;
        case Mode::append: {
            nextFileName = *localName;
        } break;
        case Mode::multi: {
            // _fileCounter ensures that the filenames are unique and still sortable by date-time, with an additional counter to handle rapid successive file creation.
            nextFileName = (filePath.parent_path() / (gr::time::getIsoTime() + "_" + std::to_string(_fileCounter) + "_" + filePath.filename().string())).string();
            break;
        }
        default: throw gr::exception("unsupported file mode.");
        }

        auto createResultExp = gr::algorithm::fileio::write(nextFileName, std::span<const std::uint8_t>{}, gr::algorithm::fileio::WriterConfig{.mode = settings.mode.value == Mode::append ? gr::algorithm::fileio::WriteMode::append : gr::algorithm::fileio::WriteMode::overwrite});
        if (!createResultExp.has_value()) {
            return std::unexpected(createResultExp.error());
        }
        _actualFileName        = std::move(nextFileName);
        _totalBytesWrittenFile = 0UZ;
        if (settings.mode == Mode::multi) {
            ++_fileCounter;
        }
        return {};
    }
};

GR_REGISTER_BLOCK(gr::blocks::fileio::BasicFileSource, [T], [ uint8_t, int16_t, int32_t, float, std::complex<float> ])

template<typename T>
struct BasicFileSource : Block<BasicFileSource<T>> {
    using Description = Doc<R""(A source block for reading a binary file and outputting the data.
This source is the counterpart to 'BasicFileSink'.
For complex types, the binary file contains [float, double]s in IQIQIQ order. No metadata is expected in the binary data.
Important: this implementation assumes a host-order, CPU architecture specific byte order!

With `repeat`, the files are read again back to back. `trigger name` is added to each file chunk.
)"">;

    template<typename U, typename... Arguments>
    using A = gr::Annotated<U, Arguments...>; // optional shortening

    PortOut<T> out;

    struct Settings {
        A<std::string, Doc<"base file name">, Visible, StoppedOnly>  file_name;
        A<Mode, Doc<"file mode">, Visible, StoppedOnly>              mode         = Mode::overwrite;
        A<bool, Doc<"repetition">>                                   repeat       = false;
        A<gr::Size_t, Unit<"samples">, Doc<"start offset">, Visible> offset       = 0U;
        A<gr::Size_t, Doc<"sample limit (0 = unlimited)">, Visible>  length       = 0U;
        A<std::string, Doc<"file chunk trigger name">>               trigger_name = "BasicFileSource::start";

        GR_MAKE_REFLECTABLE(Settings, file_name, mode, repeat, offset, length, trigger_name);
    } settings;

    GR_MAKE_REFLECTABLE(BasicFileSource, out, settings);

    gr::algorithm::fileio::Reader             _reader;
    std::set<std::filesystem::path>           _filesToRead; // sorted by path, so a multi-mode set plays in name order
    std::set<std::filesystem::path>::iterator _nextFile{_filesToRead.end()};
    bool                                      _emittedStartTrigger = false;
    bool                                      _readerActive        = false;
    std::size_t                               _totalBytesRead      = 0UZ;
    std::size_t                               _totalBytesReadFile  = 0UZ;

    ~BasicFileSource() {
        // cancel before ~Block() runs — derived members are destroyed before the CRTP base destructor
        _reader.cancel();
        if (lifecycle::isActive(this->state())) {
            std::ignore = this->changeStateTo(lifecycle::State::REQUESTED_STOP);
            std::ignore = this->changeStateTo(lifecycle::State::STOPPED);
        }
    }

    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if (s.file_name.value.empty()) {
            return gr::Refused(s.file_name, "required");
        }
        if (!gr::algorithm::fileio::localFileName("file_name", s.file_name.value).has_value()) {
            return gr::Refused(s.file_name, "not a local file");
        }
        return {};
    }

    // Throws when there is nothing to read. That is when the reader cannot open the file, or, in multi mode, when the
    // directory cannot be listed or no file name in it holds the base name.
    void start() {
        _totalBytesRead = 0UZ;
        _filesToRead.clear();
        _reader       = {};
        _readerActive = false;

        const auto localName = gr::algorithm::fileio::localFileName("file_name", settings.file_name.value);
        if (!localName) {
            throw gr::exception(localName.error().message, localName.error().sourceLocation);
        }
        std::filesystem::path filePath(*localName);
        switch (settings.mode) {
        case Mode::overwrite:
        case Mode::append: {
            _filesToRead.insert(filePath);
        } break;
        case Mode::multi: {
            const auto listed = detail::getSortedFilesContaining(*localName);
            if (!listed) {
                throw gr::exception(listed.error().message, listed.error().sourceLocation);
            }
            const std::vector<std::filesystem::path>& matchingFiles = *listed;
            if (matchingFiles.empty()) {
                throw gr::exception(std::format("no file in '{}' has a name containing '{}'", detail::parentDirectory(filePath).string(), filePath.filename().string()));
            }
            _filesToRead.insert(matchingFiles.begin(), matchingFiles.end());
        } break;
        default: throw gr::exception("unsupported file mode.");
        }
        _nextFile = _filesToRead.begin();

        if (auto opened = openNextFile(); !opened) {
            throw gr::exception(opened.error().message, opened.error().sourceLocation);
        }
        awaitFirstRead();
    }

    void stop() { closeFile(); }

    [[nodiscard]] work::Status processBulk(OutputSpanLike auto& dataOut) {
        if (dataOut.empty()) {
            return work::Status::INSUFFICIENT_OUTPUT_ITEMS;
        }

        std::size_t nSamplesToPublish = 0UZ;
        if (!_readerActive) {
            dataOut.publish(nSamplesToPublish);
            return work::Status::DONE;
        }
        const std::size_t nOutAvailable = dataOut.size() * sizeof(T);
        if (settings.length.value != 0U) {
            const std::size_t totalBytesToRead = static_cast<std::size_t>(settings.length.value) * sizeof(T);
            if (_totalBytesReadFile >= totalBytesToRead) {
                dataOut.publish(nSamplesToPublish);
                return workStatusOf(finishCurrentFile());
            }
        }

        std::optional<gr::Error>   error;
        std::optional<std::size_t> requiredOutputSize;
        bool                       finished = false;

        _reader.poll(
            [&](const auto& res) {
                finished           = res.isFinal;
                requiredOutputSize = res.requiredOutputSize;

                if (res.data.has_value()) {
                    const auto bytes = res.data.value();
                    if (bytes.empty()) {
                        return;
                    }

                    std::size_t bytesToPublish = bytes.size();
                    if (settings.length.value != 0U) {
                        const std::size_t totalBytesToRead = static_cast<std::size_t>(settings.length.value) * sizeof(T);
                        bytesToPublish                     = std::min(bytesToPublish, totalBytesToRead - _totalBytesReadFile);
                    }
                    bytesToPublish -= bytesToPublish % sizeof(T);

                    if (bytesToPublish == 0U) {
                        return;
                    }

                    std::memcpy(dataOut.data(), bytes.data(), bytesToPublish);
                    nSamplesToPublish = bytesToPublish / sizeof(T);
                    _totalBytesRead += bytesToPublish;
                    _totalBytesReadFile += bytesToPublish;
                    return;
                }

                error = res.data.error();
            },
            nOutAvailable, true);

        if (requiredOutputSize.has_value()) {
            dataOut.publish(nSamplesToPublish);
            return work::Status::INSUFFICIENT_OUTPUT_ITEMS;
        }
        if (error.has_value()) {
            this->emitErrorMessage("processBulk", *error);
            return work::Status::ERROR;
        }

        if (nSamplesToPublish > 0U && !_emittedStartTrigger && !settings.trigger_name.value.empty()) {
            dataOut.publishTag(
                property_map{
                    {std::pmr::string(tag::TRIGGER_NAME.key()), settings.trigger_name.value},                                                                                                                   //
                    {std::pmr::string(tag::TRIGGER_TIME.key()), static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count())}, //
                    {std::pmr::string(tag::TRIGGER_OFFSET.key()), 0.f}                                                                                                                                          //
                },
                0UZ);
            _emittedStartTrigger = true;
        }
        dataOut.publish(nSamplesToPublish);

        if (finished || (settings.length.value != 0U && _totalBytesReadFile >= static_cast<std::size_t>(settings.length.value) * sizeof(T))) {
            return workStatusOf(finishCurrentFile());
        }

        return work::Status::OK;
    }

private:
    void closeFile() {
        if (_readerActive) {
            _reader.cancel();
        }
        _reader       = {};
        _readerActive = false;
    }

    // Opens the reader of the next file, if there is one; returns an error when the reader refuses it.
    [[nodiscard]] std::expected<void, gr::Error> openNextFile() {
        if (_nextFile == _filesToRead.end()) {
            return {};
        }
        _totalBytesReadFile  = 0UZ;
        _emittedStartTrigger = false;

        // the reader hands one chunk to one processBulk call, so the chunk must fit an output span:
        // size it from the actual ring, capped so a large ring does not turn into a whole-file read
        constexpr std::size_t               kMaxChunkSamples = 64UZ * 1024UZ / sizeof(T);
        gr::algorithm::fileio::ReaderConfig config;
        std::size_t                         chunkSamples = std::clamp(out.bufferSize(), 1UZ, kMaxChunkSamples);
        if (settings.length.value != 0U) {
            chunkSamples = std::min(chunkSamples, static_cast<std::size_t>(settings.length.value));
        }
        const std::size_t chunkBytes = chunkSamples * sizeof(T);

        config.offset              = static_cast<std::size_t>(settings.offset.value) * sizeof(T);
        config.chunkBytes          = chunkBytes;
        config.chunkAlignmentBytes = sizeof(T);

        auto readerExp = gr::algorithm::fileio::readAsync(_nextFile->string(), std::move(config));
        if (!readerExp.has_value()) {
            return std::unexpected(readerExp.error());
        }
        _reader       = std::move(readerExp.value());
        _readerActive = true;
        ++_nextFile;
        return {};
    }

    // Waits for the reader's first message, which comes after the reader opens the file. An error refuses the start.
    // A chunk stays queued for processBulk(), since this poll accepts no data. At the end of an empty file the block
    // finishes that file and opens the next one, if any.
    void awaitFirstRead() {
        std::optional<gr::Error> error;
        bool                     finished = false;
        _reader.poll(
            [&](const auto& res) {
                finished = res.isFinal;
                if (!res.data.has_value() && !res.requiredOutputSize.has_value()) {
                    error = res.data.error();
                }
            },
            0UZ, true);
        if (error.has_value()) {
            throw gr::exception(error->message, error->sourceLocation);
        }
        if (finished) {
            if (auto next = finishCurrentFile(); !next) {
                throw gr::exception(next.error().message, next.error().sourceLocation);
            }
        }
    }

    // DONE after the last file without repeat, OK when the next file opens, an error when its reader refuses it
    [[nodiscard]] std::expected<work::Status, gr::Error> finishCurrentFile() {
        closeFile();
        if (_nextFile == _filesToRead.end()) {
            if (!settings.repeat || _filesToRead.empty()) {
                return work::Status::DONE;
            }
            _nextFile = _filesToRead.begin();
        }
        if (auto opened = openNextFile(); !opened) {
            return std::unexpected(opened.error());
        }
        return work::Status::OK;
    }

    // the work status of a file change, which emits the error of a next file that does not open
    [[nodiscard]] work::Status workStatusOf(std::expected<work::Status, gr::Error> next) {
        if (!next) {
            this->emitErrorMessage("processBulk", next.error());
            return work::Status::ERROR;
        }
        return *next;
    }
};

} // namespace gr::blocks::fileio

#endif // BASICFILEIO_HPP
