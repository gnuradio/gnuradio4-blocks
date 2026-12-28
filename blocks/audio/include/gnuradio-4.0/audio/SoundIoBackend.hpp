#ifndef GNURADIO_AUDIO_SOUNDIO_BACKEND_HPP
#define GNURADIO_AUDIO_SOUNDIO_BACKEND_HPP

#include <gnuradio-4.0/audio/AudioBackends.hpp>

#if !defined(__EMSCRIPTEN__)
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wold-style-cast"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif
#include <soundio/soundio.h>
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#endif

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <expected>
#include <format>
#include <limits>
#include <optional>
#include <source_location>
#include <string>
#include <string_view>

namespace gr::blocks::audio::detail {

#if !defined(__EMSCRIPTEN__)

template<AudioSample T>
[[nodiscard]] constexpr SoundIoFormat soundIoFormatFor();

template<>
[[nodiscard]] constexpr SoundIoFormat soundIoFormatFor<float>() {
    return SoundIoFormatFloat32NE;
}

template<>
[[nodiscard]] constexpr SoundIoFormat soundIoFormatFor<std::int16_t>() {
    return SoundIoFormatS16NE;
}

inline gr::Error makeSoundIoError(std::string_view operation, int error, std::source_location location = std::source_location::current()) { return gr::Error(std::format("{}: {}", operation, soundio_strerror(error)), location); }

// the backends this libsoundio was built with, in its own spelling, lower-cased
[[nodiscard]] inline std::string availableBackendNames() {
    std::string names;
    for (int index = 1; index <= static_cast<int>(SoundIoBackendDummy); ++index) {
        const auto backend = static_cast<SoundIoBackend>(index);
        if (!soundio_have_backend(backend)) {
            continue;
        }
        if (!names.empty()) {
            names += ", ";
        }
        names += asciiToLower(soundio_backend_name(backend));
    }
    return names;
}

[[nodiscard]] inline std::optional<SoundIoBackend> parseBackendName(std::string_view name) {
    for (int index = 1; index <= static_cast<int>(SoundIoBackendDummy); ++index) {
        const auto backend = static_cast<SoundIoBackend>(index);
        if (caseInsensitiveEquals(name, soundio_backend_name(backend))) {
            return backend;
        }
    }
    return std::nullopt;
}

// 'auto' connects the way the device selector asks: PulseAudio first for a default device, because
// soundio_connect() would pick JACK first and address raw ports instead of the desktop's routing,
// and libsoundio's own order for an explicit selector, which names a device inside one backend. Any
// other value names one backend, and a backend this build or host does not offer is an error here
// rather than a silent connection to a different one.
[[nodiscard]] inline std::expected<void, gr::Error> connectSoundIo(SoundIo* sio, const AudioDeviceConfig& config) {
    if (config.useDummyBackendForTests) {
        if (const int error = soundio_connect_backend(sio, SoundIoBackendDummy); error != SoundIoErrorNone) {
            return std::unexpected(makeSoundIoError("soundio_connect_backend(dummy)", error));
        }
        return {};
    }

    if (!isAutoBackend(config.backend)) {
        const auto named = parseBackendName(config.backend);
        if (!named.has_value() || !soundio_have_backend(*named)) {
            return std::unexpected(gr::Error(std::format("audio backend '{}' is not available; this build offers: {}", config.backend, availableBackendNames())));
        }
        if (const int error = soundio_connect_backend(sio, *named); error != SoundIoErrorNone) {
            return std::unexpected(makeSoundIoError(std::format("soundio_connect_backend({})", config.backend), error));
        }
        return {};
    }

    if (prefersPulseAudioFirst(config) && soundio_connect_backend(sio, SoundIoBackendPulseAudio) == SoundIoErrorNone) {
        return {};
    }
    if (const int error = soundio_connect(sio); error != SoundIoErrorNone) {
        return std::unexpected(makeSoundIoError("soundio_connect()", error));
    }
    return {};
}

// true when the channel areas form one interleaved block that can be copied in one go
template<AudioSample T>
[[nodiscard]] inline bool areasAreInterleaved(const SoundIoChannelArea* areas, std::size_t channelCount) {
    const auto step = static_cast<int>(channelCount * sizeof(T));
    for (std::size_t channel = 0U; channel < channelCount; ++channel) {
        if (areas[channel].step != step || areas[channel].ptr != areas[0].ptr + static_cast<int>(channel * sizeof(T))) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] inline std::vector<AudioDeviceInfo> enumerateSoundIoDevices(SoundIo* sio, bool isInput) {
    const int                    count = isInput ? soundio_input_device_count(sio) : soundio_output_device_count(sio);
    std::vector<AudioDeviceInfo> result;
    result.reserve(static_cast<std::size_t>(std::max(0, count)));
    for (int i = 0; i < count; ++i) {
        SoundIoDevice* dev = isInput ? soundio_get_input_device(sio, i) : soundio_get_output_device(sio, i);
        if (dev != nullptr) {
            result.push_back({.name = dev->name != nullptr ? dev->name : "", .id = dev->id != nullptr ? dev->id : ""});
            soundio_device_unref(dev);
        }
    }
    return result;
}

[[nodiscard]] inline std::expected<SoundIoDevice*, gr::Error> resolveSoundIoDevice(SoundIo* sio, std::string_view deviceSpec, bool isInput, std::span<const AudioDeviceInfo> deviceInfos) {
    auto resolved = resolveDeviceIndex(deviceSpec, deviceInfos);
    if (resolved.has_value()) {
        SoundIoDevice* dev = isInput ? soundio_get_input_device(sio, static_cast<int>(*resolved)) : soundio_get_output_device(sio, static_cast<int>(*resolved));
        if (dev == nullptr) {
            return std::unexpected(gr::Error(std::format("failed to acquire {} device at index {}", isInput ? "input" : "output", *resolved)));
        }
        return dev;
    }

    if (!isDefaultDevice(deviceSpec)) {
        return std::unexpected(gr::Error(std::format("no {} device matching '{}' found", isInput ? "input" : "output", deviceSpec)));
    }

    const int defaultIndex = isInput ? soundio_default_input_device_index(sio) : soundio_default_output_device_index(sio);
    if (defaultIndex < 0) {
        return std::unexpected(gr::Error(std::format("no default {} device found", isInput ? "input" : "output")));
    }
    SoundIoDevice* dev = isInput ? soundio_get_input_device(sio, defaultIndex) : soundio_get_output_device(sio, defaultIndex);
    if (dev == nullptr) {
        return std::unexpected(gr::Error(std::format("failed to acquire default {} device", isInput ? "input" : "output")));
    }
    return dev;
}

template<AudioSample T>
struct SoundIoSinkBackend {
    static constexpr double kNoRingStart = -std::numeric_limits<double>::infinity();

    AudioSinkState<T>          _state{};
    SoundIo*                   _soundio{nullptr};
    SoundIoDevice*             _device{nullptr};
    SoundIoOutStream*          _outstream{nullptr};
    std::atomic<int>           _pendingError{SoundIoErrorNone};
    std::atomic<std::uint64_t> _starvedFills{0};             // writeCallback latency-floor servo fills; diagnostic
    std::atomic<std::uint64_t> _underflows{0};               // backend underflow_callback fires; diagnostic
    std::atomic<double>        _ringStartTime{kNoRingStart}; // steady wallClockNs() time in seconds at which the device ring's first frame plays; silence written by the callback delays it
    std::atomic<double>        _deviceCapacitySeconds{0.0};  // the audio the device or its server can hold
    std::atomic<std::size_t>   _takenByDevice{0UZ};          // the ring position after the last finished callback, stored after the two values above
    std::atomic<double>        _longestInterval{0.0};        // the longest recent time between two callbacks, in seconds
    std::optional<double>      _lastCallback{};              // for the callback alone
    std::vector<std::string>   _availableDevices;

    [[nodiscard]] std::expected<AudioStreamFormat, gr::Error> start(const AudioDeviceConfig& config) {
        shutdown();

        if (config.sampleRate == 0U || config.numChannels == 0U) {
            return std::unexpected(gr::Error("AudioSink requires sample_rate > 0 and num_channels > 0"));
        }

        _soundio = soundio_create();
        if (_soundio == nullptr) {
            return std::unexpected(gr::Error("soundio_create(): out of memory"));
        }

        if (auto connectResult = connectSoundIo(_soundio, config); !connectResult) {
            shutdown();
            return std::unexpected(connectResult.error());
        }

        soundio_flush_events(_soundio);

        const auto deviceInfos = enumerateSoundIoDevices(_soundio, false);
        _availableDevices      = formatDeviceList(deviceInfos);

        auto deviceResult = resolveSoundIoDevice(_soundio, config.device, false, deviceInfos);
        if (!deviceResult) {
            shutdown();
            return std::unexpected(deviceResult.error());
        }
        _device = *deviceResult;

        _outstream = soundio_outstream_create(_device);
        if (_outstream == nullptr) {
            shutdown();
            return std::unexpected(gr::Error("soundio_outstream_create(): out of memory"));
        }

        const int                   channelCount = static_cast<int>(config.numChannels);
        const SoundIoChannelLayout* layout       = soundio_channel_layout_get_default(channelCount);
        if (layout == nullptr) {
            shutdown();
            return std::unexpected(gr::Error(std::format("libsoundio does not provide a default layout for {} channels", channelCount)));
        }

        _outstream->userdata    = this;
        _outstream->format      = soundIoFormatFor<T>();
        _outstream->sample_rate = static_cast<int>(config.sampleRate);
        _outstream->layout      = *layout;
        // leave software_latency at its default: a non-default value requests PA_STREAM_ADJUST_LATENCY
        // with tlength = maxlength, a tight buffer PipeWire suspends the node over after a few underruns
        _outstream->write_callback     = &SoundIoSinkBackend::writeCallback;
        _outstream->underflow_callback = &SoundIoSinkBackend::underflowCallback;
        _outstream->error_callback     = &SoundIoSinkBackend::errorCallback;
        _outstream->name               = "GNU Radio AudioSink";

        const int openError = soundio_outstream_open(_outstream);
        if (openError != SoundIoErrorNone) {
            shutdown();
            return std::unexpected(makeSoundIoError("soundio_outstream_open()", openError));
        }

        if (_outstream->layout_error != SoundIoErrorNone) {
            // advisory per the libsoundio docs (JACK/PipeWire report it whenever the device port
            // count differs from the request) — continue with the device-provided layout; the
            // actual channel count reaches the caller via AudioStreamFormat below
            std::fprintf(stderr, "[gr-audio] output layout not honored (%s); using device layout (%d ch)\n", soundio_strerror(_outstream->layout_error), _outstream->layout.channel_count);
        }

        _state.recreateBuffer(AudioSinkState<T>::bufferCapacitySamples(config.numChannels, config.bufferFrames));
        _state.stopRequested.store(false, std::memory_order_release);
        _pendingError.store(SoundIoErrorNone, std::memory_order_release);
        _ringStartTime.store(kNoRingStart, std::memory_order_relaxed);
        _deviceCapacitySeconds.store(0.0, std::memory_order_relaxed);
        _takenByDevice.store(_state.reader.position(), std::memory_order_relaxed);
        _longestInterval.store(0.0, std::memory_order_relaxed);
        _lastCallback.reset();

        const int startError = soundio_outstream_start(_outstream);
        if (startError != SoundIoErrorNone) {
            shutdown();
            return std::unexpected(makeSoundIoError("soundio_outstream_start()", startError));
        }

        return AudioStreamFormat{
            .sampleRate  = static_cast<std::uint32_t>(std::max(1, _outstream->sample_rate)),
            .numChannels = static_cast<std::uint32_t>(std::max(1, _outstream->layout.channel_count)),
        };
    }

    void shutdown() {
        _state.stopRequested.store(true, std::memory_order_release);

        if (const auto sf = _starvedFills.exchange(0, std::memory_order_relaxed); sf > 0 && std::getenv("GR_AUDIO_DEBUG") != nullptr) {
            std::fprintf(stderr, "[gr-audio] latency-floor servo fills this stream: %llu\n", static_cast<unsigned long long>(sf));
        }
        if (const auto uf = _underflows.exchange(0, std::memory_order_relaxed); uf > 0 && std::getenv("GR_AUDIO_DEBUG") != nullptr) {
            std::fprintf(stderr, "[gr-audio] backend underflows this stream: %llu\n", static_cast<unsigned long long>(uf));
        }
        if (_outstream != nullptr) {
            soundio_outstream_destroy(_outstream);
            _outstream = nullptr;
        }
        if (_device != nullptr) {
            soundio_device_unref(_device);
            _device = nullptr;
        }
        if (_soundio != nullptr) {
            soundio_destroy(_soundio);
            _soundio = nullptr;
        }

        _pendingError.store(SoundIoErrorNone, std::memory_order_release);
        _state.recreateBuffer(1U);
    }

    [[nodiscard]] std::expected<void, gr::Error> poll() {
        const int error = _pendingError.exchange(SoundIoErrorNone, std::memory_order_acq_rel);
        if (error != SoundIoErrorNone) {
            return std::unexpected(makeSoundIoError("libsoundio stream error", error));
        }
        return {};
    }

    void requestStop() { _state.stopRequested.store(true, std::memory_order_release); }

    [[nodiscard]] bool        isStreamActive() const { return _outstream != nullptr; }
    [[nodiscard]] std::string activeBackendName() const { return _soundio != nullptr ? asciiToLower(soundio_backend_name(_soundio->current_backend)) : std::string(); }

    [[nodiscard]] double softwareLatency() const { return _outstream != nullptr ? _outstream->software_latency : 0.0; }

    [[nodiscard]] double deviceCapacitySeconds() const { return _deviceCapacitySeconds.load(std::memory_order_relaxed); }
    [[nodiscard]] double longestCallbackInterval() const { return _longestInterval.load(std::memory_order_relaxed); }

    /// @brief Seconds of audio in the device ring and the device at time @p now, once the first callback has told when the
    /// ring plays. A device that never reports its latency gives none, and its sink corrects nothing. For the thread that
    /// writes the ring.
    [[nodiscard]] std::optional<double> queuedSeconds(double now, std::size_t channelCount, double sampleRate) const {
        const double ringStart = _ringStartTime.load(std::memory_order_relaxed);
        if (ringStart == kNoRingStart) {
            return std::nullopt;
        }
        return std::max(0.0, ringStart + static_cast<double>(_state.writer.position() / channelCount) / sampleRate - now);
    }

    /// @brief Samples written to the ring that no finished callback has given to the device. When it is zero, a time from
    /// queuedSeconds() includes the last sample. For the thread that writes the ring.
    [[nodiscard]] std::size_t samplesNotTaken() const { return _state.writer.position() - _takenByDevice.load(std::memory_order_acquire); }

    template<typename InputSpan>
    [[nodiscard]] std::size_t writeFromInput(const InputSpan& inSpan, std::size_t channelCount) {
        return _state.writeFromInput(inSpan, channelCount);
    }

private:
    static void underflowCallback(SoundIoOutStream* outstream) {
        if (auto* self = static_cast<SoundIoSinkBackend*>(outstream->userdata); self != nullptr) {
            self->_underflows.fetch_add(1, std::memory_order_relaxed);
        }
    }

    static void errorCallback(SoundIoOutStream* outstream, int error) {
        auto* self = static_cast<SoundIoSinkBackend*>(outstream->userdata);
        if (self != nullptr) {
            self->storePendingError(error);
        }
    }

    void storePendingError(int error) {
        int expected = SoundIoErrorNone;
        std::ignore  = _pendingError.compare_exchange_strong(expected, error, std::memory_order_acq_rel);
    }

    static void writeCallback(SoundIoOutStream* outstream, int frameCountMin, int frameCountMax) {
        auto* self = static_cast<SoundIoSinkBackend*>(outstream->userdata);
        if (self == nullptr || frameCountMax <= 0) {
            return;
        }

        const std::size_t channelCount = std::max<std::size_t>(1U, static_cast<std::size_t>(outstream->layout.channel_count));

        // real samples up to frameCountMax, zeros only up to frameCountMin, and padding where the ring leaves
        // the device short of kDeviceFloorSeconds: the Pulse stream runs with prebuf=0, so a callback that
        // writes less than the device consumed lets the server's read pointer pass the write pointer
        const std::size_t availFrames   = channelCount > 0U ? self->_state.reader.available() / channelCount : 0U;
        const double      sampleRate    = static_cast<double>(outstream->sample_rate);
        const double      now           = static_cast<double>(wallClockNs()) * 1e-9;
        double            queuedSeconds = 0.0;
        const bool        queueKnown    = soundio_outstream_get_latency(outstream, &queuedSeconds) == SoundIoErrorNone && std::isfinite(queuedSeconds) && queuedSeconds >= 0.0;
        if (!queueKnown) {
            queuedSeconds = 0.0;
        }
        const double knownInterval = self->_longestInterval.load(std::memory_order_relaxed);
        if (self->_lastCallback) {
            self->_longestInterval.store(AudioQueueServo::longestInterval(knownInterval, now - *self->_lastCallback), std::memory_order_relaxed);
        }
        self->_lastCallback = now;

        const auto padFrames = static_cast<std::size_t>(AudioQueueServo::silenceSeconds(queuedSeconds, static_cast<double>(availFrames) / sampleRate, queueKnown ? knownInterval : 0.0) * sampleRate);
        if (padFrames > 0U) {
            self->_starvedFills.fetch_add(1, std::memory_order_relaxed);
        }
        int       framesLeft    = static_cast<int>(std::clamp<std::size_t>(availFrames + padFrames, static_cast<std::size_t>(std::max(0, frameCountMin)), static_cast<std::size_t>(frameCountMax)));
        const int framesToWrite = framesLeft;

        while (framesLeft > 0) {
            SoundIoChannelArea* areas      = nullptr;
            int                 frameCount = framesLeft;
            const int           beginError = soundio_outstream_begin_write(outstream, &areas, &frameCount);
            if (beginError != SoundIoErrorNone) {
                if (beginError != SoundIoErrorUnderflow) {
                    self->storePendingError(beginError);
                }
                return;
            }

            if (frameCount <= 0) {
                break;
            }

            if (areas == nullptr) {
                const int endError = soundio_outstream_end_write(outstream);
                if (endError != SoundIoErrorNone && endError != SoundIoErrorUnderflow) {
                    self->storePendingError(endError);
                    return;
                }
                framesLeft -= frameCount;
                continue;
            }

            const std::size_t requestedFrames = static_cast<std::size_t>(frameCount);
            const std::size_t availableFrames = channelCount > 0U ? self->_state.reader.available() / channelCount : 0U;
            const std::size_t copiedFrames    = std::min(requestedFrames, availableFrames);

            const bool interleaved = areasAreInterleaved<T>(areas, channelCount);

            if (copiedFrames > 0U) {
                auto readSpan = self->_state.reader.get(copiedFrames * channelCount);
                if (interleaved) {
                    std::memcpy(areas[0].ptr, readSpan.data(), copiedFrames * channelCount * sizeof(T));
                    if (requestedFrames > copiedFrames) {
                        std::memset(areas[0].ptr + copiedFrames * channelCount * sizeof(T), 0, (requestedFrames - copiedFrames) * channelCount * sizeof(T));
                    }
                } else {
                    for (std::size_t frame = 0U; frame < requestedFrames; ++frame) {
                        for (std::size_t channel = 0U; channel < channelCount; ++channel) {
                            const T value = frame < copiedFrames ? readSpan[frame * channelCount + channel] : T{};
                            std::memcpy(areas[channel].ptr + areas[channel].step * static_cast<int>(frame), &value, sizeof(T));
                        }
                    }
                }
                std::ignore = readSpan.consume(copiedFrames * channelCount);
            } else if (interleaved) {
                std::memset(areas[0].ptr, 0, requestedFrames * channelCount * sizeof(T));
            } else {
                for (std::size_t frame = 0U; frame < requestedFrames; ++frame) {
                    for (std::size_t channel = 0U; channel < channelCount; ++channel) {
                        const T value{};
                        std::memcpy(areas[channel].ptr + areas[channel].step * static_cast<int>(frame), &value, sizeof(T));
                    }
                }
            }

            const int endError = soundio_outstream_end_write(outstream);
            if (endError != SoundIoErrorNone && endError != SoundIoErrorUnderflow) {
                self->storePendingError(endError);
                return;
            }

            framesLeft -= frameCount;
        }

        // one value carries the device's queue and the ring's read position, so the thread that writes the ring adds what it
        // has written and needs no other field of the same callback
        if (queueKnown) {
            const double queueEnd = now + queuedSeconds + static_cast<double>(framesToWrite - framesLeft) / sampleRate;
            self->_ringStartTime.store(queueEnd - static_cast<double>(self->_state.reader.position() / channelCount) / sampleRate, std::memory_order_relaxed);
            self->_deviceCapacitySeconds.store(queuedSeconds + static_cast<double>(frameCountMax) / sampleRate, std::memory_order_relaxed);
        }
        self->_takenByDevice.store(self->_state.reader.position(), std::memory_order_release);
    }
};

template<AudioSample T>
struct SoundIoSourceBackend {
    AudioSourceState<T>      _state{};
    SoundIo*                 _soundio{nullptr};
    SoundIoDevice*           _device{nullptr};
    SoundIoInStream*         _instream{nullptr};
    std::atomic<int>         _pendingError{SoundIoErrorNone};
    std::vector<std::string> _availableDevices;

    [[nodiscard]] std::expected<AudioStreamFormat, gr::Error> start(const AudioDeviceConfig& config) {
        shutdown();

        if (config.sampleRate == 0U || config.numChannels == 0U) {
            return std::unexpected(gr::Error("AudioSource requires sample_rate > 0 and num_channels > 0"));
        }

        _soundio = soundio_create();
        if (_soundio == nullptr) {
            return std::unexpected(gr::Error("soundio_create(): out of memory"));
        }

        if (auto connectResult = connectSoundIo(_soundio, config); !connectResult) {
            shutdown();
            return std::unexpected(connectResult.error());
        }

        soundio_flush_events(_soundio);

        const auto deviceInfos = enumerateSoundIoDevices(_soundio, true);
        _availableDevices      = formatDeviceList(deviceInfos);

        auto deviceResult = resolveSoundIoDevice(_soundio, config.device, true, deviceInfos);
        if (!deviceResult) {
            shutdown();
            return std::unexpected(deviceResult.error());
        }
        _device = *deviceResult;

        _instream = soundio_instream_create(_device);
        if (_instream == nullptr) {
            shutdown();
            return std::unexpected(gr::Error("soundio_instream_create(): out of memory"));
        }

        const int                   channelCount = static_cast<int>(config.numChannels);
        const SoundIoChannelLayout* layout       = soundio_channel_layout_get_default(channelCount);
        if (layout == nullptr) {
            shutdown();
            return std::unexpected(gr::Error(std::format("libsoundio does not provide a default input layout for {} channels", channelCount)));
        }

        _instream->userdata                 = this;
        _instream->format                   = soundIoFormatFor<T>();
        _instream->sample_rate              = static_cast<int>(config.sampleRate);
        _instream->layout                   = *layout;
        constexpr double kMaxLatencySeconds = 0.05; // 50ms max — ensures frequent callbacks even with large ring buffers
        _instream->software_latency         = std::min(kMaxLatencySeconds, static_cast<double>(std::max<std::size_t>(1U, config.bufferFrames)) / static_cast<double>(config.sampleRate));
        _instream->read_callback            = &SoundIoSourceBackend::readCallback;
        _instream->overflow_callback        = &SoundIoSourceBackend::overflowCallback;
        _instream->error_callback           = &SoundIoSourceBackend::errorCallback;
        _instream->name                     = "GNU Radio AudioSource";
        _instream->non_terminal_hint        = true;

        const int openError = soundio_instream_open(_instream);
        if (openError != SoundIoErrorNone) {
            shutdown();
            return std::unexpected(makeSoundIoError("soundio_instream_open()", openError));
        }

        if (_instream->layout_error != SoundIoErrorNone) {
            // advisory per the libsoundio docs — see the outstream path
            std::fprintf(stderr, "[gr-audio] input layout not honored (%s); using device layout (%d ch)\n", soundio_strerror(_instream->layout_error), _instream->layout.channel_count);
        }

        const auto activeChannelCount = static_cast<std::uint32_t>(std::max(1, _instream->layout.channel_count));
        const auto activeSampleRate   = static_cast<std::uint32_t>(std::max(1, _instream->sample_rate));
        _state.recreateBuffer(AudioSourceState<T>::bufferCapacitySamples(activeChannelCount, config.bufferFrames));
        _state.stopRequested.store(false, std::memory_order_release);
        _pendingError.store(SoundIoErrorNone, std::memory_order_release);

        const int startError = soundio_instream_start(_instream);
        if (startError != SoundIoErrorNone) {
            shutdown();
            return std::unexpected(makeSoundIoError("soundio_instream_start()", startError));
        }

        return AudioStreamFormat{
            .sampleRate  = activeSampleRate,
            .numChannels = activeChannelCount,
        };
    }

    // destroying the instream joins libsoundio's capture thread, so no callback can add to the
    // counters after this returns; the ring and its counts stand for the caller's final collection
    void quiesceCapture() {
        _state.stopRequested.store(true, std::memory_order_release);

        if (_instream != nullptr) {
            soundio_instream_destroy(_instream);
            _instream = nullptr;
        }
    }

    void shutdown() {
        quiesceCapture();

        if (_device != nullptr) {
            soundio_device_unref(_device);
            _device = nullptr;
        }
        if (_soundio != nullptr) {
            soundio_destroy(_soundio);
            _soundio = nullptr;
        }

        _pendingError.store(SoundIoErrorNone, std::memory_order_release);
        _state.recreateBuffer(1U);
    }

    [[nodiscard]] std::expected<void, gr::Error> poll() {
        const int error = _pendingError.exchange(SoundIoErrorNone, std::memory_order_acq_rel);
        if (error != SoundIoErrorNone) {
            return std::unexpected(makeSoundIoError("libsoundio capture error", error));
        }
        return {};
    }

    void requestStop() { _state.stopRequested.store(true, std::memory_order_release); }

    [[nodiscard]] bool        isStreamActive() const { return _instream != nullptr; }
    [[nodiscard]] std::string activeBackendName() const { return _soundio != nullptr ? asciiToLower(soundio_backend_name(_soundio->current_backend)) : std::string(); }

    [[nodiscard]] double softwareLatency() const { return _instream != nullptr ? _instream->software_latency : 0.0; }

    [[nodiscard]] std::size_t readToOutput(std::span<T> output, std::size_t channelCount) { return _state.readToOutput(output, channelCount); }

private:
    static void overflowCallback(SoundIoInStream* instream) {
        if (auto* self = static_cast<SoundIoSourceBackend*>(instream->userdata); self != nullptr) {
            self->_state.overflowCount.fetch_add(1U, std::memory_order_relaxed);
            self->_state.noteCaptureLoss();
        }
    }

    static void errorCallback(SoundIoInStream* instream, int error) {
        auto* self = static_cast<SoundIoSourceBackend*>(instream->userdata);
        if (self != nullptr) {
            self->storePendingError(error);
        }
    }

    void storePendingError(int error) {
        int expected = SoundIoErrorNone;
        std::ignore  = _pendingError.compare_exchange_strong(expected, error, std::memory_order_acq_rel);
    }

    // every path that writes fewer samples than the device offered loses capture: count the shortfall
    void countDroppedSamples(std::size_t offered, std::size_t written) {
        if (written < offered) {
            _state.droppedSamples.fetch_add(offered - written, std::memory_order_relaxed);
            _state.noteCaptureLoss();
        }
    }

    void writeSilenceFrames(std::size_t frameCount, std::size_t channelCount) {
        if (frameCount == 0U || channelCount == 0U) {
            return;
        }
        const std::size_t offered = frameCount * channelCount;

        const std::size_t nSamplesToWrite = std::min(offered, wholeFrameSamples(_state.writer.available(), channelCount));
        if (nSamplesToWrite == 0U) {
            countDroppedSamples(offered, 0UZ);
            return;
        }

        auto writeSpan = _state.writer.tryReserve(nSamplesToWrite);
        if (writeSpan.empty()) {
            countDroppedSamples(offered, 0UZ);
            return;
        }

        const std::size_t published = wholeFrameSamples(writeSpan.size(), channelCount);
        if (published == 0U) {
            countDroppedSamples(offered, 0UZ);
            return;
        }

        std::fill_n(writeSpan.begin(), static_cast<std::ptrdiff_t>(published), T{});
        _state.beginSegmentAfterLoss();
        writeSpan.publish(published);
        // silence that was stored is delivered as data; what was not stored is a drop, not silence
        _state.silenceSamples.fetch_add(published, std::memory_order_relaxed);
        _state.silenceInRing.fetch_add(published, std::memory_order_relaxed);
        countDroppedSamples(offered, published);
    }

    void writeFramesFromAreas(SoundIoChannelArea* areas, std::size_t frameCount, std::size_t channelCount) {
        if (areas == nullptr || frameCount == 0U || channelCount == 0U) {
            return;
        }
        const std::size_t offered = frameCount * channelCount;

        const std::size_t nSamplesToWrite = std::min(offered, wholeFrameSamples(_state.writer.available(), channelCount));
        if (nSamplesToWrite == 0U) {
            countDroppedSamples(offered, 0UZ);
            return;
        }

        auto writeSpan = _state.writer.tryReserve(nSamplesToWrite);
        if (writeSpan.empty()) {
            countDroppedSamples(offered, 0UZ);
            return;
        }

        const std::size_t published = wholeFrameSamples(writeSpan.size(), channelCount);
        if (published == 0U) {
            countDroppedSamples(offered, 0UZ);
            return;
        }

        const std::size_t chunkFrames = published / channelCount;
        if (areasAreInterleaved<T>(areas, channelCount)) {
            std::memcpy(writeSpan.data(), areas[0].ptr, published * sizeof(T));
            for (std::size_t channel = 0U; channel < channelCount; ++channel) {
                areas[channel].ptr += areas[channel].step * static_cast<int>(chunkFrames);
            }
        } else {
            for (std::size_t frame = 0U; frame < chunkFrames; ++frame) {
                for (std::size_t channel = 0U; channel < channelCount; ++channel) {
                    T value{};
                    std::memcpy(&value, areas[channel].ptr, sizeof(T));
                    writeSpan[frame * channelCount + channel] = value;
                    areas[channel].ptr += areas[channel].step;
                }
            }
        }

        _state.beginSegmentAfterLoss();
        writeSpan.publish(published);
        countDroppedSamples(offered, published);
    }

    static void readCallback(SoundIoInStream* instream, int /*frameCountMin*/, int frameCountMax) {
        auto* self = static_cast<SoundIoSourceBackend*>(instream->userdata);
        if (self == nullptr || frameCountMax <= 0) {
            return;
        }

        const std::size_t channelCount  = std::max<std::size_t>(1U, static_cast<std::size_t>(instream->layout.channel_count));
        const std::size_t firstPosition = self->_state.writer.position();
        int               framesLeft    = frameCountMax;

        while (framesLeft > 0) {
            SoundIoChannelArea* areas      = nullptr;
            int                 frameCount = framesLeft;
            const int           beginError = soundio_instream_begin_read(instream, &areas, &frameCount);
            if (beginError != SoundIoErrorNone) {
                self->storePendingError(beginError);
                return;
            }

            if (frameCount <= 0) {
                break;
            }

            const std::size_t frames = static_cast<std::size_t>(frameCount);
            if (areas == nullptr) {
                self->writeSilenceFrames(frames, channelCount);
            } else {
                self->writeFramesFromAreas(areas, frames, channelCount);
            }

            const int endError = soundio_instream_end_read(instream);
            if (endError != SoundIoErrorNone) {
                self->storePendingError(endError);
                return;
            }

            framesLeft -= frameCount;
        }

        // libsoundio defines soundio_instream_get_latency() as the time the next captured frame takes
        // to reach its buffer, plus the duration of the frames buffered there. The call works only
        // inside this callback. After the reads, the answer is the age of the oldest unread
        // frame. The newest frame read was captured one sample period before that frame.
        const double sampleRate = static_cast<double>(instream->sample_rate);
        double       latency    = 0.0;
        if (self->_state.writer.position() != firstPosition && sampleRate > 0.0 && soundio_instream_get_latency(instream, &latency) == SoundIoErrorNone && std::isfinite(latency) && latency >= 0.0) {
            const auto tNowNs = static_cast<std::int64_t>(wallClockNs());
            self->_state.recordCaptureTime(tNowNs - static_cast<std::int64_t>(std::llround((latency + 1.0 / sampleRate) * 1e9)), channelCount, sampleRate);
        }
    }
};

#endif

} // namespace gr::blocks::audio::detail

#endif // GNURADIO_AUDIO_SOUNDIO_BACKEND_HPP
