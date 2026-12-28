#ifndef GNURADIO_AUDIO_BLOCKS_HPP
#define GNURADIO_AUDIO_BLOCKS_HPP

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/Tag.hpp>
#include <gnuradio-4.0/algorithm/SampleRateEstimator.hpp>
#include <gnuradio-4.0/audio/AudioBackends.hpp>
#include <gnuradio-4.0/audio/EmscriptenAudioBackend.hpp>
#include <gnuradio-4.0/audio/SoundIoBackend.hpp>
#include <gnuradio-4.0/fileio/WavBlocks.hpp>
#include <gnuradio-4.0/meta/formatter.hpp>
#include <gnuradio-4.0/meta/reflection.hpp>
#include <gnuradio-4.0/thread/thread_pool.hpp>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <expected>
#include <format>
#include <limits>
#include <mutex>
#include <optional>
#include <print>
#include <shared_mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace gr::blocks::audio {

GR_REGISTER_BLOCK(gr::blocks::audio::AudioSource, [T], [ float, int16_t ])

template<detail::AudioSample T>
struct AudioSource : gr::Block<AudioSource<T>> {
    using Description = Doc<R""(Capture interleaved PCM samples from the platform audio input device.

`AudioSource` is intentionally PCM-only. It captures microphone or default input-device samples and
publishes them downstream as interleaved float or signed 16-bit PCM.
Publishes timing tags with estimated sample rate and optional GPS/PPS clock discipline.

`current_sample_rate` and `current_num_channels` report what the device negotiated. `device` is empty or 'default' for
the system default, a substring of a device name, or '@id:...' for an exact ID. A default selection prefers PulseAudio;
an explicit one keeps the platform's own backend order. `backend` 'auto' leaves the choice to the device selector;
otherwise it names one of the platform's backends, such as 'pulseaudio', 'jack', 'alsa' or 'dummy'. An unavailable
backend is a start error, never a connection to another one. Timing tags carry timestamps and rate estimates;
`trigger_name` names them in free-running mode, with no external clock. `available_devices` lists the input devices
found, each as 'name [id]'; `dropped_samples` counts captured samples lost to a full ring or a driver hole.

`drift_correction` 'none' passes every captured sample, at the rate of the device's clock. The other modes insert, drop
or resample frames to hold the nominal rate against the system clock. Their rate estimate is noisy: 'linear' and 'cubic'
insert or drop a frame several times a second, even when the device keeps its rate.
)"">;

    gr::PortIn<std::uint8_t, gr::Optional> clk_in;
    gr::PortOut<T>                         out;

    struct Settings {
        gr::Annotated<float, gr::Visible, gr::Unit<"Hz">, gr::Doc<"requested sample rate">, gr::Limits<gr::Over<0.f>>>                            sample_rate    = 48000.f;
        gr::Annotated<gr::Size_t, gr::Visible, gr::Doc<"requested channel count">, gr::Limits<gr::Min<1U>>>                                       num_channels   = 1U;
        gr::Annotated<float, gr::Visible, gr::Unit<"s">, gr::Limits<gr::Min<0.1f>, gr::Max<10.f>>, gr::Doc<"I/O buffer length">, gr::StoppedOnly> io_buffer_size = 5.0f;
        gr::Annotated<std::string, gr::Visible, gr::Doc<"device selector">, gr::StoppedOnly>                                                      device;
        gr::Annotated<std::string, gr::Visible, gr::Doc<"audio backend">, gr::StoppedOnly>                                                        backend          = std::string("auto");
        gr::Annotated<bool, gr::Doc<"timing tag output">>                                                                                         emit_timing_tags = true;
        gr::Annotated<bool, gr::Doc<"timing tag metadata">>                                                                                       emit_meta_info   = true;
        gr::Annotated<float, gr::Unit<"s">, gr::Doc<"timing tag interval">>                                                                       tag_interval     = 1.0f;
        gr::Annotated<std::string, gr::Doc<"free-running trigger name">>                                                                          trigger_name     = std::string("AUDIO_WALLCLOCK");
        gr::Annotated<float, gr::Unit<"Hz">, gr::Doc<"rate estimator cutoff">>                                                                    ppm_estimator_cutoff =
#if defined(__EMSCRIPTEN__)
            0.01f;
#else
            0.1f;
#endif
        gr::Annotated<algorithm::DriftCorrection, gr::Doc<"drift correction">> drift_correction = algorithm::DriftCorrection::none;

        GR_MAKE_REFLECTABLE(Settings, sample_rate, num_channels, io_buffer_size, device, backend, emit_timing_tags, emit_meta_info, tag_interval, trigger_name, ppm_estimator_cutoff, drift_correction);
    } settings;

    struct Status {
        gr::Annotated<float, gr::Unit<"Hz">, gr::Doc<"negotiated sample rate">> current_sample_rate  = 0.f;
        gr::Annotated<gr::Size_t, gr::Doc<"negotiated channel count">>          current_num_channels = 0U;
        gr::Annotated<std::vector<std::string>, gr::Doc<"available devices">>   available_devices;
        gr::Annotated<std::string, gr::Doc<"active backend">>                   active_backend;
        gr::Annotated<bool, gr::Doc<"input permission">>                        permission      = false;
        gr::Annotated<gr::Size_t, gr::Doc<"dropped samples">>                   dropped_samples = 0U;

        GR_MAKE_REFLECTABLE(Status, current_sample_rate, current_num_channels, available_devices, active_backend, permission, dropped_samples);
    } status;

    bool _useDummyBackendForTests{false};

    GR_MAKE_REFLECTABLE(AudioSource, clk_in, out, settings, status);

    using gr::Block<AudioSource<T>>::Block;
#if defined(__EMSCRIPTEN__)
    using BackendImpl = detail::EmscriptenAudioWorkletSourceBackend<T>;
#else
    using BackendImpl = detail::SoundIoSourceBackend<T>;
#endif

    BackendImpl                    _backendImpl{};
    bool                           _ioThreadDone{true};
    bool                           _failed{false};
    bool                           _formatTagPending{true};
    detail::AudioDeviceConfig      _activeConfig{};
    algorithm::SampleRateEstimator _rateEstimator;
    algorithm::DriftCompensator<T> _driftCompensator;
    std::uint64_t                  _lastTagTimeNs{0U};
    std::int64_t                   _clockOffsetNs{0};
    bool                           _clockOffsetValid{false};
    std::string                    _clockTriggerName;
    std::size_t                    _lastReportedOverflows{0U};
    std::size_t                    _backendDroppedSamples{0U};   // capture the device offered that the ring could not take
    std::size_t                    _backendSilenceSamples{0U};   // silence the driver put in place of capture it had lost
    std::size_t                    _backlogDiscardedSamples{0U}; // backlog dropped here because downstream stalled
    std::uint64_t                  _lastDropLogNs{0U};

    // what the device negotiated, handed to the work function for `status`
    struct NegotiatedFormat {
        float                    sampleRate{0.f};
        gr::Size_t               numChannels{0U};
        std::vector<std::string> availableDevices{};
        std::string              backendName{};
        bool                     pending{false};
    };

    // the I/O thread writes no member core reads: it hands the format, the stream state and the lost count over here,
    // and the work function assigns them to `status`
    std::mutex              _reportMutex;
    NegotiatedFormat        _negotiated{};
    std::atomic<bool>       _streamActive{false};
    std::atomic<gr::Size_t> _lostSamples{0U};

    struct IoThreadGuard {
        bool& done;
        ~IoThreadGuard() { gr::atomic_ref(done).wait(false); }
    };
    IoThreadGuard _ioGuard{_ioThreadDone};

    // start() throws when the device cannot be opened, and the run fails with the reason. The backend is shut down
    // before the throw.
    void start() {
        if (auto result = initialiseBackend(); !result) {
            _backendImpl.shutdown();
            throw gr::exception(std::format("AudioSource::start(): {}", result.error().message));
        }
        reportStatus();
        gr::atomic_ref(_ioThreadDone).store_release(false);
        gr::thread_pool::Manager::defaultIoPool()->execute([this]() { ioReadLoop(); });
    }

    void stop() {
        gr::atomic_ref(_ioThreadDone).wait(false);
        // a capture callback still in flight would add to the counts after they were taken, and
        // shutdown() drops them with the ring, so capture is quiesced before the final collection
        _backendImpl.quiesceCapture();
        collectBackendLosses();
        _backendImpl.shutdown();
        // a stopped block gets no more work calls, so the final count is reported here
        _lostSamples.store(lostSamples(), std::memory_order_relaxed);
        reportStatus();
    }

    gr::work::Result work(std::size_t requestedWork = std::numeric_limits<std::size_t>::max()) noexcept {
        reportStatus();
        if (!gr::lifecycle::isActive(this->state())) {
            return {requestedWork, 0UZ, gr::work::Status::DONE};
        }
        if (gr::atomic_ref(_ioThreadDone).load_acquire()) {
            this->requestStop();
            return {requestedWork, 0UZ, gr::work::Status::DONE};
        }
        return {requestedWork, 1UZ, gr::work::Status::OK};
    }

    void ioReadLoop() {
        gr::thread_pool::thread::setThreadName(std::format("audio-src:{}", this->name.value));

        auto& outWriter = out.streamWriter();
        auto& clkReader = clk_in.streamReader();
        auto& clkTagRdr = clk_in.tagReader();

        std::size_t channelCount = std::max<std::size_t>(1U, static_cast<std::size_t>(_activeConfig.numChannels));

        while (gr::lifecycle::isActive(this->state())) {
            this->applyChangedSettings();

            if (_failed) {
                // retry: quiesce capture, take its final counts, then shut down and re-initialise
                _backendImpl.quiesceCapture();
                collectBackendLosses();
                _backendImpl.shutdown();
                std::this_thread::sleep_for(std::chrono::seconds(2));
                if (!gr::lifecycle::isActive(this->state())) {
                    break;
                }
                auto result = initialiseBackend();
                if (!result) {
                    this->emitErrorMessage("AudioSource::ioReadLoop()", result.error());
                    continue;
                }
                channelCount = std::max<std::size_t>(1U, static_cast<std::size_t>(result->numChannels));
            }

            if (auto pollResult = _backendImpl.poll(); !pollResult) {
                this->emitErrorMessage("AudioSource::ioReadLoop()", pollResult.error());
                _failed = true;
                continue;
            }
            // the capture callback loses samples exactly when this loop cannot place them, so the
            // count is taken on every pass, not only where samples reach the output
            collectBackendLosses();

            const std::size_t available = _backendImpl._state.reader.available();
            if (available == 0U) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            const std::size_t nFrameAligned = detail::wholeFrameSamples(available, channelCount);
            if (nFrameAligned == 0U) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            drainClockInput(clkReader, clkTagRdr);
            publishSamples(outWriter, nFrameAligned, channelCount);
        }
        collectBackendLosses();

        this->publishEoS();
        gr::atomic_ref(_ioThreadDone).store_release(true);
        gr::atomic_ref(_ioThreadDone).notify_all();
    }

private:
    // assigns `status` the values the I/O thread and the hooks handed over; on the block's own thread alone
    void reportStatus() noexcept {
        {
            std::lock_guard reportLock(_reportMutex);
            if (_negotiated.pending) {
                status.current_sample_rate  = _negotiated.sampleRate;
                status.current_num_channels = _negotiated.numChannels;
                status.available_devices    = std::move(_negotiated.availableDevices);
                status.active_backend       = std::move(_negotiated.backendName);
                _negotiated.pending         = false;
            }
        }
        status.permission      = _streamActive.load(std::memory_order_relaxed);
        status.dropped_samples = _lostSamples.load(std::memory_order_relaxed);
    }

    [[nodiscard]] std::uint32_t currentSampleRate() const {
        const auto rounded = std::lround(static_cast<double>(settings.sample_rate.value));
        return rounded > 0L ? static_cast<std::uint32_t>(rounded) : 0U;
    }

    [[nodiscard]] std::uint32_t currentChannelCount() const { return settings.num_channels; }

    [[nodiscard]] std::size_t ioBufferSamples(float rate, gr::Size_t channels) const { return static_cast<std::size_t>(settings.io_buffer_size.value * rate * static_cast<float>(std::max(1U, channels))); }

    [[nodiscard]] std::size_t backendBufferFrames(float rate, gr::Size_t channels) const { return std::max<std::size_t>(8192UZ, ioBufferSamples(rate, channels)); }

    // every captured sample the block lost, which `dropped_samples` counts
    [[nodiscard]] gr::Size_t lostSamples() const { return static_cast<gr::Size_t>(_backendDroppedSamples + _backendSilenceSamples + _backlogDiscardedSamples); }

    // the backend ring holds io_buffer_size seconds (240k samples at the 5 s default) against a far
    // smaller port ring, so the take is clamped to what the port ring can accept. The take leaves one frame
    // of room for the insert modes. Under AdaptiveResampling it is at most 8/9 of the room less four frames,
    // so that the chunk and the eighth the resampler may add to it fit the reserved span.
    void publishSamples(auto& writer, std::size_t nFrameAligned, std::size_t channelCount) {
        // The resampler may return more frames than it gets: the estimate is clamped to +-10 %, so a chunk grows by
        // at most 1/0.9 (a ninth), and one eighth plus a few frames is room for it. The other modes add one frame.
        const bool        resampling      = _driftCompensator.mode == algorithm::DriftCorrection::adaptive_resampling;
        const auto        headroomOf      = [&](std::size_t nSamples) { return resampling ? (nSamples / channelCount / 8UZ + 4UZ) * channelCount : channelCount; };
        const std::size_t available       = writer.available();
        const std::size_t availableFrames = available / channelCount;
        const std::size_t capacityFrames  = resampling ? (availableFrames > 4UZ ? (availableFrames - 4UZ) * 8UZ / 9UZ : 0UZ) : (availableFrames > 1UZ ? availableFrames - 1UZ : 0UZ);
        const std::size_t capacity        = capacityFrames * channelCount;
        const std::size_t nToTake         = std::min(nFrameAligned, capacity);
        const std::size_t headroom        = headroomOf(nToTake);

        if (nToTake == 0UZ) {
            // drop only what would overflow the backend ring, keeping the rest for the next call
            const std::size_t backendCapacity = _backendImpl._state.buffer.size();
            const std::size_t backlog         = _backendImpl._state.reader.available();
            if (backlog >= backendCapacity) {
                const std::size_t excess = detail::wholeFrameSamples(backlog - backendCapacity + channelCount, channelCount);
                // a silence placeholder was counted when the driver's hole was stored, so only the
                // capture that eviction loses for the first time is counted here
                const std::size_t nUncounted = _backendImpl._state.discardOldest(std::min(excess, backlog));
                _backlogDiscardedSamples += nUncounted;
                reportDiscardedSamples(nUncounted);
            }
            return;
        }

        auto outSpan = writer.template tryReserve<gr::SpanReleasePolicy::ProcessNone>(nToTake + headroom);
        if (outSpan.empty()) {
            return;
        }

        const std::size_t firstFrame = _backendImpl._state.reader.position() / channelCount;
        std::size_t       nProduced  = _backendImpl.readToOutput(std::span<T>(outSpan.data(), nToTake), channelCount);

        _streamActive.store(_backendImpl.isStreamActive(), std::memory_order_relaxed);

        if (nProduced > 0U) {
            const std::uint64_t tNowNs     = detail::wallClockNs();
            std::int64_t        tCaptureNs = captureTimeNs(firstFrame, nProduced / channelCount, channelCount);
            _rateEstimator.update(static_cast<double>(tNowNs) * 1e-9, nProduced / channelCount);

            const double nomRate       = static_cast<double>(_activeConfig.sampleRate);
            const double estimatedRate = _rateEstimator.estimatedRate();
            const double clampedRate   = std::clamp(estimatedRate, nomRate * 0.9, nomRate * 1.1);
            if (clampedRate > 0.0) {
                // the resampled chunk starts at the carried position, not at its first input frame
                if (_driftCompensator.mode == algorithm::DriftCorrection::adaptive_resampling) {
                    tCaptureNs += static_cast<std::int64_t>(std::llround(_driftCompensator.nextOutputPhase() * 1e9 / nomRate));
                }
                nProduced = _driftCompensator.compensateSource(std::span<T>(outSpan.data(), outSpan.size()), nProduced, clampedRate, nomRate, channelCount);
            }

            if (_formatTagPending) {
                auto tagMap = property_map{};
                // the negotiated format, which `status` reports from the next work call
                gr::tag::put(tagMap, gr::tag::SAMPLE_RATE, static_cast<float>(_activeConfig.sampleRate));
                gr::tag::put(tagMap, gr::tag::NUM_CHANNELS, static_cast<gr::Size_t>(_activeConfig.numChannels));
                gr::tag::put(tagMap, gr::tag::SIGNAL_NAME, std::string("audio_capture"));
                out.publishTag(std::move(tagMap), 0UZ);
                _formatTagPending = false;
            }

            if (settings.emit_timing_tags.value) {
                maybeEmitTimingTag(tNowNs, tCaptureNs);
            }
        }

        const auto overflows = _backendImpl._state.overflowCount.load(std::memory_order_relaxed);
        if (overflows > _lastReportedOverflows) {
            std::println(stderr, "[AudioSource] device overflow #{} (silence-filled holes: {} samples)", overflows, _backendSilenceSamples);
            _lastReportedOverflows = overflows;
        }

        outSpan.publish(nProduced);
        this->progress->incrementAndGet();
        this->progress->notify_all();
    }

    // the backend counts what its ring refused and what it filled with silence; the two are disjoint
    // and both are capture the block cannot deliver, so both are collected into the block's count
    void collectBackendLosses() {
        const std::size_t dropped = _backendImpl._state.droppedSamples.exchange(0U, std::memory_order_relaxed);
        const std::size_t silence = _backendImpl._state.silenceSamples.exchange(0U, std::memory_order_relaxed);
        _backendDroppedSamples += dropped;
        _backendSilenceSamples += silence;
        reportDiscardedSamples(dropped + silence);
    }

    void reportDiscardedSamples(std::size_t nDiscarded) {
        if (nDiscarded == 0UZ) {
            return;
        }
        // the I/O loop and stop() both count, and the work function reports the total
        const gr::Size_t total = lostSamples();
        _lostSamples.store(total, std::memory_order_relaxed);

        constexpr std::uint64_t kLogIntervalNs = 1'000'000'000ULL;
        const std::uint64_t     tNowNs         = detail::wallClockNs();
        if (tNowNs - _lastDropLogNs >= kLogIntervalNs) {
            _lastDropLogNs = tNowNs;
            std::println(stderr, "[AudioSource] lost {} captured samples (total {})", nDiscarded, total);
        }
    }

    // Returns the capture time of the chunk that starts at ring frame firstFrame, on the wallClockNs() clock.
    // The backend's measurement for that frame is used when one exists. Otherwise the result is the present time less
    // the duration of the chunk and of the frames stored after it.
    [[nodiscard]] std::int64_t captureTimeNs(std::size_t firstFrame, std::size_t nFrames, std::size_t channelCount) const {
        const double rate = static_cast<double>(_activeConfig.sampleRate);
        if (const auto measured = _backendImpl._state.captureTimeNs(firstFrame, rate)) {
            return *measured;
        }
        const std::size_t nBehind = _backendImpl._state.reader.available() / channelCount;
        return static_cast<std::int64_t>(detail::wallClockNs()) - detail::AudioSourceState<T>::framesToNs(nFrames - 1U + nBehind, rate);
    }

    // gr:trigger_time marks the capture of the chunk's first sample, the sample the tag is published on
    void maybeEmitTimingTag(std::uint64_t tNowNs, std::int64_t tCaptureNs) {
        const auto intervalNs = static_cast<std::uint64_t>(settings.tag_interval.value * 1e9f);
        if (tNowNs - _lastTagTimeNs < intervalNs) {
            return;
        }
        _lastTagTimeNs = tNowNs;

        const auto tUtcNs   = static_cast<std::uint64_t>(std::max(std::int64_t{0}, tCaptureNs + _clockOffsetNs));
        const bool hasClock = clk_in.isConnected() && !_clockTriggerName.empty();

        auto tagMap = out.makeTagMap();
        gr::tag::put(tagMap, gr::tag::TRIGGER_NAME, hasClock ? _clockTriggerName : settings.trigger_name.value);
        gr::tag::put(tagMap, gr::tag::TRIGGER_TIME, tUtcNs);
        gr::tag::put(tagMap, gr::tag::TRIGGER_OFFSET, 0.0f);

        if (settings.emit_meta_info.value) {
            auto metaInfo = out.makeTagMap();
            gr::tag::put(metaInfo, "trigger_source", std::string("AudioSource"));
            gr::tag::put(metaInfo, "clock_source", hasClock ? _clockTriggerName : std::string("wallclock"));
            gr::tag::put(metaInfo, "software_latency", static_cast<float>(_backendImpl.softwareLatency()));
            if (_rateEstimator.estimatedRate() > 0.0) {
                gr::tag::put(metaInfo, "sample_rate", static_cast<float>(_rateEstimator.estimatedRate()));
                gr::tag::put(metaInfo, "ppm_error", _rateEstimator.estimatedPpm());
            }
            if (_clockOffsetValid) {
                gr::tag::put(metaInfo, "clock_offset_ns", _clockOffsetNs);
            }
            gr::tag::put(tagMap, gr::tag::TRIGGER_META_INFO, std::move(metaInfo));
        }

        out.publishTag(std::move(tagMap), 0UZ);
    }

    void drainClockInput(auto& clkReader, auto& clkTagRdr) {
        if (!clk_in.isConnected()) {
            return;
        }

        auto nAvailable = clkReader.available();
        if (nAvailable == 0) {
            return;
        }

        auto        tagData       = clkTagRdr.get(clkTagRdr.available());
        std::size_t nTagsConsumed = 0;

        for (const auto& clkTag : tagData) {
            ++nTagsConsumed;

            if (auto it = clkTag.map.find(std::pmr::string(gr::tag::TRIGGER_TIME.key())); it != clkTag.map.end()) {
                if (auto* timePtr = it->second.template get_if<std::uint64_t>()) {
                    auto triggerUtcNs = static_cast<std::int64_t>(*timePtr);

                    std::int64_t localNs      = 0;
                    bool         hasLocalTime = false;

                    if (auto metaIt = clkTag.map.find(std::pmr::string(gr::tag::TRIGGER_META_INFO.key())); metaIt != clkTag.map.end()) {
                        if (auto* metaMap = metaIt->second.template get_if<property_map>()) {
                            if (auto ltIt = metaMap->find(std::pmr::string("local_time")); ltIt != metaMap->end()) {
                                if (auto* ltPtr = ltIt->second.template get_if<std::uint64_t>()) {
                                    localNs      = static_cast<std::int64_t>(*ltPtr);
                                    hasLocalTime = true;
                                }
                            }
                        }
                    }

                    _clockOffsetNs    = hasLocalTime ? (triggerUtcNs - localNs) : (triggerUtcNs - static_cast<std::int64_t>(detail::wallClockNs()));
                    _clockOffsetValid = true;
                }
            }

            if (auto it = clkTag.map.find(std::pmr::string(gr::tag::TRIGGER_NAME.key())); it != clkTag.map.end()) {
                if (auto* namePtr = it->second.template get_if<std::pmr::string>()) {
                    if (!namePtr->empty()) {
                        _clockTriggerName = std::string(*namePtr);
                    }
                }
            }
        }

        std::ignore  = tagData.consume(nTagsConsumed);
        auto clkSpan = clkReader.get(nAvailable);
        std::ignore  = clkSpan.consume(nAvailable);
    }

    // Returns the format the device negotiated, which the block reports: its sample rate, channel count, device list
    // and backend.
    [[nodiscard]] std::expected<detail::AudioDeviceConfig, gr::Error> initialiseBackend() {
        const detail::AudioDeviceConfig config{.sampleRate = currentSampleRate(), .numChannels = currentChannelCount(), .bufferFrames = backendBufferFrames(settings.sample_rate.value, settings.num_channels.value), .device = settings.device.value, .backend = settings.backend.value, .useDummyBackendForTests = _useDummyBackendForTests};
        auto                            result = _backendImpl.start(config);
        if (!result) {
            return std::unexpected(result.error());
        }

        if (result->sampleRate != config.sampleRate && config.sampleRate != 0U) {
            this->emitErrorMessage("AudioSource::start()", gr::Error(std::format("requested sample rate {} Hz, device negotiated {} Hz", config.sampleRate, result->sampleRate)));
        }

        const auto negotiatedRate     = static_cast<float>(result->sampleRate);
        const auto negotiatedChannels = static_cast<gr::Size_t>(result->numChannels);
        {
            std::lock_guard reportLock(_reportMutex);
            _negotiated = {.sampleRate = negotiatedRate, .numChannels = negotiatedChannels, .availableDevices = _backendImpl._availableDevices, .backendName = _backendImpl.activeBackendName(), .pending = true};
        }
        _activeConfig     = {.sampleRate = result->sampleRate, .numChannels = result->numChannels, .bufferFrames = backendBufferFrames(negotiatedRate, negotiatedChannels), .device = settings.device.value, .backend = settings.backend.value};
        _formatTagPending = true;
        _failed           = false;
        _lastTagTimeNs    = 0U;
        _clockOffsetNs    = 0;
        _clockOffsetValid = false;
        _clockTriggerName.clear();
        _driftCompensator.mode = settings.drift_correction.value;
        _driftCompensator.reset();
        _lastReportedOverflows = 0U;

        const double expectedChunkRate  = static_cast<double>(result->sampleRate) / static_cast<double>(backendBufferFrames(negotiatedRate, negotiatedChannels));
        const float  cutoffBefore       = _rateEstimator.filter_cutoff_hz;
        _rateEstimator.filter_cutoff_hz = settings.ppm_estimator_cutoff.value;
        if (std::expected<void, gr::Error> estimating = _rateEstimator.reset(static_cast<double>(result->sampleRate), expectedChunkRate); !estimating) {
            _rateEstimator.filter_cutoff_hz = cutoffBefore;
            return std::unexpected(estimating.error());
        }

        return _activeConfig;
    }
};

static_assert(gr::BlockLike<AudioSource<float>>);

GR_REGISTER_BLOCK(gr::blocks::audio::AudioSink, [T], [ float, int16_t ])

template<detail::AudioSample T>
struct AudioSink : gr::Block<AudioSink<T>> {
    using Description = Doc<R""(Play interleaved PCM samples on the platform audio output device.

`AudioSink` is intentionally PCM-only. It does not parse container formats or fetch files.
Pair it with `WavSource` or any other block that already produces decoded PCM.
Publishes timing tags with estimated consumption rate and software latency.

A source that keeps its own time, such as a radio, is heard about 230 ms after its samples arrive, or after half of what
the buffers hold if that is less. A device that asks for audio less often than every 80 ms is given a longer delay.
`io_buffer_size` sets how much a burst or a waiting source can queue. The sink plays up to 0.3 % faster or slower to hold
the delay against the difference between the source's clock and the device's. A source that waits for the sink, such as a
file, fills the buffers and plays at most 0.05 % fast. `drift_correction` 'none' plays every sample as it comes.

At the end of its stream the sink plays what is queued and then ends. If the device stops taking samples during that time,
the run ends with an error after a time limit. Before the end of the stream the sink waits for the device. A stop discards
what is queued and is silent at once.

`sample_rate` and `num_channels` can follow gr:sample_rate and gr:num_channels. `current_sample_rate` and
`current_num_channels` report what the device negotiated. `device` is empty or 'default' for the system default, a
substring of a device name, or '@id:...' for an exact ID. A default selection prefers PulseAudio; an explicit one keeps
the platform's own backend order. `backend` 'auto' leaves the choice to the device selector; otherwise it names one of
the platform's backends, such as 'pulseaudio', 'jack', 'alsa' or 'dummy'. An unavailable backend is a start error, never
a connection to another one. `debug_console` logs diagnostics to stderr. `available_devices` lists the output devices
found, each as 'name [id]'; `dropped_samples` counts the staged samples lost when the format changes
and those the device did not take in time, not what a stop discards.
)"">;

    gr::PortIn<T> in;

    struct Settings {
        gr::Annotated<float, gr::Visible, gr::Unit<"Hz">, gr::Doc<"requested sample rate">, gr::Limits<gr::Over<0.f>>>           sample_rate    = 48000.f;
        gr::Annotated<gr::Size_t, gr::Visible, gr::Doc<"channel count">, gr::Limits<gr::Min<1U>>>                                num_channels   = 1U;
        gr::Annotated<float, gr::Visible, gr::Unit<"s">, gr::Limits<gr::Min<0.1f>, gr::Max<10.f>>, gr::Doc<"I/O buffer length">> io_buffer_size = 5.0f;
        gr::Annotated<std::string, gr::Visible, gr::Doc<"device selector">>                                                      device;
        gr::Annotated<std::string, gr::Visible, gr::Doc<"audio backend">>                                                        backend = std::string("auto");
        gr::Annotated<float, gr::Unit<"Hz">, gr::Doc<"rate estimator cutoff">>                                                   ppm_estimator_cutoff =
#if defined(__EMSCRIPTEN__)
            0.01f;
#else
            0.1f;
#endif
        gr::Annotated<algorithm::DriftCorrection, gr::Doc<"drift correction">> drift_correction = algorithm::DriftCorrection::adaptive_resampling;
        gr::Annotated<bool, gr::Doc<"diagnostic logging">>                     debug_console    = false;

        GR_MAKE_REFLECTABLE(Settings, sample_rate, num_channels, io_buffer_size, device, backend, ppm_estimator_cutoff, drift_correction, debug_console);
    } settings;

    struct Status {
        gr::Annotated<float, gr::Unit<"Hz">, gr::Doc<"negotiated sample rate">> current_sample_rate  = 0.f;
        gr::Annotated<gr::Size_t, gr::Doc<"negotiated channel count">>          current_num_channels = 0U;
        gr::Annotated<std::vector<std::string>, gr::Doc<"available devices">>   available_devices;
        gr::Annotated<std::string, gr::Doc<"active backend">>                   active_backend;
        gr::Annotated<bool, gr::Doc<"output active">>                           permission      = false;
        gr::Annotated<gr::Size_t, gr::Doc<"dropped samples">>                   dropped_samples = 0U;

        GR_MAKE_REFLECTABLE(Status, current_sample_rate, current_num_channels, available_devices, active_backend, permission, dropped_samples);
    } status;

    bool _useDummyBackendForTests{false};

    GR_MAKE_REFLECTABLE(AudioSink, in, settings, status);

    using gr::Block<AudioSink<T>>::Block;
#if defined(__EMSCRIPTEN__)
    using BackendImpl = detail::EmscriptenAudioWorkletSinkBackend<T>;
#else
    using BackendImpl = detail::SoundIoSinkBackend<T>;
#endif

    using StagingBuffer = gr::CircularBuffer<T, std::dynamic_extent, gr::ProducerType::Single>;
    using StagingWriter = decltype(std::declval<StagingBuffer&>().new_writer());
    using StagingReader = decltype(std::declval<StagingBuffer&>().new_reader());

    // what the I/O thread needs from the settings, handed over with the reconfigure request: the I/O
    // thread reads no setting, so nothing it uses can change under it while the scheduler thread writes
    struct IoConfig {
        detail::AudioDeviceConfig  device{};
        std::size_t                stagingCapacity{1U};
        float                      ppmEstimatorCutoff{0.1f};
        algorithm::DriftCorrection driftCorrection{algorithm::DriftCorrection::adaptive_resampling};
        bool                       debugConsole{false};
    };

    // what the device negotiated, handed back for the scheduler thread to report in `status`
    struct NegotiatedFormat {
        float                    sampleRate{0.f};
        gr::Size_t               numChannels{0U};
        std::vector<std::string> availableDevices{};
        std::string              backendName{};
        bool                     pending{false};
    };

    BackendImpl                    _backendImpl{};
    bool                           _failed{false};
    detail::AudioDeviceConfig      _activeConfig{};
    std::mutex                     _deviceMutex;
    std::shared_mutex              _ringMutex;   // unique: the I/O thread replaces the staging generation; shared: the producer holds one generation across a reservation
    std::mutex                     _configMutex; // the configuration handed to the I/O thread and the format handed back
    algorithm::SampleRateEstimator _rateEstimator;
    algorithm::DriftCompensator<T> _driftCompensator;
    detail::AudioQueueServo        _queueServo;
    double                         _ringCapacitySeconds{0.0}; // what the staging ring and the device ring hold together
    std::size_t                    _lastReportedUnderruns{0U};
    StagingBuffer                  _stagingBuffer{1U};
    StagingWriter                  _stagingWriter{_stagingBuffer.new_writer()};
    StagingReader                  _stagingReader{_stagingBuffer.new_reader()};
    std::vector<T>                 _driftAdjustedBuffer{};
    bool                           _ioThreadDone{true};
    bool                           _ioStopRequested{false};
    bool                           _ioAbortRequested{false};
    bool                           _reconfigureRequested{false};
    bool                           _streamActive{false};
    bool                           _producerHeld{false}; // the staging ring had no room for all the input since the I/O thread last looked
    IoConfig                       _pendingIoConfig{};
    detail::AudioDeviceConfig      _requestedDevice{}; // the device configuration last handed to the I/O thread
    NegotiatedFormat               _negotiated{};
    IoConfig                       _ioConfig{};
    std::atomic<std::size_t>       _uncollectedDropped{0U};
    std::size_t                    _ioDroppedSamples{0U};
    std::size_t                    _totalStagedSamples{0U};
    std::size_t                    _totalIoWrittenSamples{0U};
    std::uint64_t                  _lastDropLogNs{0U};

    // declared last so it destructs first: the I/O task must be joined before any state it touches
    struct IoThreadGuard {
        AudioSink& parent;
        ~IoThreadGuard() { parent.endIoThread(); }
    };

    // start() throws when the device cannot be opened, and the run fails with the reason before a sample arrives. The
    // backend is shut down before the throw. A device lost during the run is reported by failUnlocked().
    void start() {
        std::lock_guard deviceLock(_deviceMutex);
        gr::atomic_ref(_reconfigureRequested).store_release(false);
        const IoConfig requested = makeIoConfig(settings);
        _requestedDevice         = requested.device;
        if (auto result = initialiseBackendUnlocked(requested); !result) {
            _backendImpl.shutdown();
            gr::atomic_ref(_streamActive).store_release(false);
            throw gr::exception(std::format("AudioSink::start(): {}", result.error().message));
        }
        reportState();
        // start I/O thread that drains the staging buffer into the backend
        gr::atomic_ref(_ioAbortRequested).store_release(false);
        gr::atomic_ref(_ioStopRequested).store_release(false);
        gr::atomic_ref(_ioThreadDone).store_release(false);
        gr::thread_pool::Manager::defaultIoPool()->execute([this]() { ioWriteLoop(); });
    }

    // Discards what is queued and closes the device, silent at once. At the end of a stream work() has let the queue play
    // first. The device closes after the I/O thread is done, since that thread uses it
    void stop() {
        endIoThread();
        shutdownDevice();
        reportState(StreamState::keep); // permission keeps what the run last saw
    }

    // At the end of the stream the I/O thread plays what is queued to its last frame. Until then each call returns at once,
    // and a stop can reach the block. The first call after that ends the block
    [[nodiscard]] gr::work::Result work(std::size_t requestedWork = std::numeric_limits<std::size_t>::max()) noexcept {
        if (gr::lifecycle::isActive(this->state()) && atStreamEnd()) {
            // a pending format change comes first: the samples of the new format still wait in the input
            if (!gr::atomic_ref(_reconfigureRequested).load_acquire()) {
                gr::atomic_ref(_ioStopRequested).store_release(true);
            }
            if (!gr::atomic_ref(_ioThreadDone).load_acquire()) {
                return {requestedWork, 0UZ, gr::work::Status::INSUFFICIENT_OUTPUT_ITEMS};
            }
            if (_failed) { // written before _ioThreadDone, which was read above
                return {requestedWork, 0UZ, gr::work::Status::ERROR};
            }
        }
        return gr::Block<AudioSink<T>>::work(requestedWork);
    }

    // reconfiguring rebuilds the rings and the stream the I/O thread holds spans into and opens a
    // device (hundreds of ms), so only the request is recorded here; the whole configuration the I/O
    // thread will need is taken here, on the thread that owns the settings. A device that negotiated
    // another format than the one requested is asked again only when the request changes.
    void applySettings(const Settings& s) {
        IoConfig         requested = makeIoConfig(s);
        std::shared_lock ringLock(_ringMutex);
        if (_activeConfig.sampleRate == 0U) {
            return;
        }
        if (sameFormatAndDevice(requested.device, _requestedDevice)) {
            return;
        }
        _requestedDevice = requested.device;
        std::lock_guard configLock(_configMutex);
        _pendingIoConfig = std::move(requested);
        gr::atomic_ref(_reconfigureRequested).store_release(true);
    }

    [[nodiscard]] gr::work::Status processBulk(gr::InputSpanLike auto& inSpan) {
        if (inSpan.empty()) {
            return gr::work::Status::INSUFFICIENT_INPUT_ITEMS;
        }

        reportState();

        // the I/O thread replaces the whole staging generation; the shared lock holds the replacement
        // off across the reservation, so no span outlives the ring it was taken from
        std::shared_lock ringLock(_ringMutex);
        if (_failed) {
            std::ignore = inSpan.consume(0U);
            return gr::work::Status::ERROR;
        }
        // these samples have the new format. An I/O thread that is done opens no device for them
        if (gr::atomic_ref(_reconfigureRequested).load_acquire() && !gr::atomic_ref(_ioThreadDone).load_acquire()) {
            std::ignore = inSpan.consume(0U);
            return gr::work::Status::INSUFFICIENT_OUTPUT_ITEMS;
        }

        const std::size_t channelCount  = std::max<std::size_t>(1U, static_cast<std::size_t>(_activeConfig.numChannels));
        const std::size_t nFrameSamples = inSpan.size() - (inSpan.size() % channelCount);
        if (nFrameSamples == 0U) {
            std::ignore = inSpan.consume(0U);
            return gr::work::Status::INSUFFICIENT_INPUT_ITEMS;
        }

        // push to staging buffer — consume only what fits (natural backpressure to scheduler)
        const std::size_t stagingAvail = _stagingWriter.available();
        const std::size_t toPush       = detail::wholeFrameSamples(std::min(nFrameSamples, stagingAvail), channelCount);
        std::size_t       nPushed      = 0U;
        if (toPush < nFrameSamples) {
            gr::atomic_ref(_producerHeld).store_release(true);
        }
        if (toPush > 0U) {
            auto span = _stagingWriter.tryReserve(toPush);
            if (!span.empty()) {
                nPushed = detail::wholeFrameSamples(span.size(), channelCount);
                std::copy_n(inSpan.begin(), static_cast<std::ptrdiff_t>(nPushed), span.begin());
                span.publish(nPushed);
            }
        }
        _totalStagedSamples += nPushed;

        std::ignore = inSpan.consume(nPushed);
        return nPushed > 0U ? gr::work::Status::OK : gr::work::Status::INSUFFICIENT_OUTPUT_ITEMS;
    }

private:
    // less than one frame is left before the end of the stream
    [[nodiscard]] bool atStreamEnd() {
        std::shared_lock  ringLock(_ringMutex);
        const std::size_t channelCount = std::max<std::size_t>(1U, static_cast<std::size_t>(_activeConfig.numChannels));
        return gr::samples_to_eos_tag(in).value_or(channelCount) < channelCount;
    }

    [[nodiscard]] static bool sameFormatAndDevice(const auto& a, const auto& b) { return a.sampleRate == b.sampleRate && a.numChannels == b.numChannels && a.device == b.device && a.backend == b.backend; }

    void endIoThread() {
        gr::atomic_ref(_ioAbortRequested).store_release(true);
        gr::atomic_ref(_ioStopRequested).store_release(true);
        while (!gr::atomic_ref(_ioThreadDone).load_acquire()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    [[nodiscard]] std::uint32_t currentSampleRate() const {
        const auto rounded = std::lround(static_cast<double>(settings.sample_rate.value));
        return rounded > 0L ? static_cast<std::uint32_t>(rounded) : 0U;
    }

    [[nodiscard]] std::uint32_t currentChannelCount() const { return settings.num_channels; }

    [[nodiscard]] std::size_t ioBufferSamples() const { return static_cast<std::size_t>(settings.io_buffer_size.value * settings.sample_rate.value * static_cast<float>(settings.num_channels.value)); }

    [[nodiscard]] std::size_t backendBufferFrames() const { return std::max<std::size_t>(8192UZ, ioBufferSamples()); }

    // only the scheduler thread reads the settings; every value the I/O thread needs is taken here
    [[nodiscard]] IoConfig makeIoConfig(const Settings& s) const {
        return IoConfig{.device = {.sampleRate = currentSampleRate(), .numChannels = currentChannelCount(), .bufferFrames = backendBufferFrames(), .device = s.device.value, .backend = s.backend.value, .useDummyBackendForTests = _useDummyBackendForTests}, //
            .stagingCapacity    = std::max<std::size_t>(1U, ioBufferSamples()),
            .ppmEstimatorCutoff = s.ppm_estimator_cutoff.value,
            .driftCorrection    = s.drift_correction.value,
            .debugConsole       = s.debug_console.value};
    }

    enum class StreamState : std::uint8_t { report, keep };

    // The negotiated format, the stream state and the dropped count reach `status` from the scheduler thread, never
    // from the I/O thread.
    void reportState(StreamState stream = StreamState::report) {
        NegotiatedFormat negotiated;
        {
            std::lock_guard configLock(_configMutex);
            if (_negotiated.pending) {
                negotiated          = std::move(_negotiated);
                _negotiated.pending = false;
            }
        }
        if (negotiated.pending) {
            status.current_sample_rate  = negotiated.sampleRate;
            status.current_num_channels = negotiated.numChannels;
            status.available_devices    = std::move(negotiated.availableDevices);
            status.active_backend       = std::move(negotiated.backendName);
        }
        if (stream == StreamState::report) {
            status.permission = gr::atomic_ref(_streamActive).load_acquire();
        }
        status.dropped_samples = collectDroppedSamples();
    }

    void ioWriteLoop() {
        gr::thread_pool::thread::setThreadName(std::format("audio-sink:{}", this->name.value));

        std::size_t channelCount = std::max<std::size_t>(1U, static_cast<std::size_t>(_activeConfig.numChannels));
        double      nominalRate  = static_cast<double>(_activeConfig.sampleRate);

        // pre-fill: wait for staging buffer to accumulate ~50ms before feeding the backend
        const std::size_t prefillSamples  = static_cast<std::size_t>(nominalRate * 0.05) * channelCount;
        const auto        prefillDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        while (!gr::atomic_ref(_ioStopRequested).load_acquire() && !gr::atomic_ref(_reconfigureRequested).load_acquire() && std::chrono::steady_clock::now() < prefillDeadline) {
            if (_stagingReader.available() >= prefillSamples) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        while (!gr::atomic_ref(_ioStopRequested).load_acquire()) {
            if (gr::atomic_ref(_reconfigureRequested).load_acquire()) {
                applyPendingReconfigure();
                channelCount = std::max<std::size_t>(1U, static_cast<std::size_t>(_activeConfig.numChannels));
                nominalRate  = static_cast<double>(_activeConfig.sampleRate);
            }

            if (auto pollResult = _backendImpl.poll(); !pollResult) {
                std::lock_guard deviceLock(_deviceMutex);
                reportDroppedSamples(_stagingReader.available() + _backendImpl.samplesNotTaken());
                failUnlocked("AudioSink::ioWriteLoop()", pollResult.error()); // processBulk() then fails the run
                break;
            }

            // wait for backend to be ready (WASM AudioWorklet may take time to initialise)
            const bool streamActive = _backendImpl.isStreamActive();
            gr::atomic_ref(_streamActive).store_release(streamActive);
            if (!streamActive) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }

            const std::size_t stagingAvail = _stagingReader.available();
            const std::size_t backendSpace = _backendImpl._state.writer.available();
            // observed on idle passes too, since the queue is shortest just before a chunk arrives
            const double tNowSeconds = static_cast<double>(detail::wallClockNs()) * 1e-9;
            if (const std::optional<double> beyondStaging = _backendImpl.queuedSeconds(tNowSeconds, channelCount, nominalRate)) {
                const double stagedSeconds = static_cast<double>(stagingAvail / channelCount) / nominalRate;
                _queueServo.observe(tNowSeconds, stagedSeconds + *beyondStaging, _ringCapacitySeconds + _backendImpl.deviceCapacitySeconds(), _backendImpl.longestCallbackInterval(), gr::atomic_ref(_producerHeld).exchange(false));
            }
            if (stagingAvail == 0U || backendSpace == 0U) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            // read only as much from staging as the backend can accept
            const std::size_t nToTransfer = transferableSamples(stagingAvail, backendSpace, _queueServo.ratio, channelCount);
            if (nToTransfer == 0U) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            auto readSpan = _stagingReader.get(nToTransfer);
            if (readSpan.empty()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            const std::size_t nFrameAligned = detail::wholeFrameSamples(readSpan.size(), channelCount);
            transferToBackend(std::span<const T>(readSpan.begin(), nFrameAligned), _queueServo.ratio, nominalRate, channelCount);

            const std::uint64_t tNowNs = detail::wallClockNs();
            _rateEstimator.update(static_cast<double>(tNowNs) * 1e-9, nFrameAligned / channelCount);

            std::ignore = readSpan.consume(nFrameAligned);

            // check underrun — throttle log to once per second
            const auto underruns = _backendImpl._state.underrunCount.load(std::memory_order_relaxed);
            if (underruns > _lastReportedUnderruns && _ioConfig.debugConsole) {
                const auto  now     = std::chrono::steady_clock::now();
                static auto lastLog = now;
                if (now - lastLog >= std::chrono::seconds(1)) {
                    std::println(stderr, "[AudioSink] buffer underrun: total {}", underruns);
                    lastLog = now;
                }
            }
            _lastReportedUnderruns = underruns;
        }

        if (!_failed && !gr::atomic_ref(_ioAbortRequested).load_acquire()) {
            playQueued(channelCount, nominalRate);
        }

        if (_ioConfig.debugConsole) {
            std::unique_lock  ringLock(_ringMutex);
            const std::size_t underruns = _backendImpl._state.underrunCount.load(std::memory_order_relaxed);
            const std::size_t overflows = _backendImpl._state.overflowCount.load(std::memory_order_relaxed);
            std::println(stderr, "[AudioSink] I/O thread done: staged={} ioWritten={} dropped={} backendAvail={} underruns={} overflows={}", _totalStagedSamples, _totalIoWrittenSamples, _ioDroppedSamples, _backendImpl._state.reader.available(), underruns, overflows);
        }
        const std::shared_ptr<gr::Sequence> graphProgress = this->progress; // the block may be gone once the flag is set
        gr::atomic_ref(_ioThreadDone).store_release(true);
        graphProgress->incrementAndGet();
        graphProgress->notify_all();
    }

    void playQueued(std::size_t channelCount, double nominalRate) {
        // drain staging → backend, then wait for playout. The deadline is 2 s past the time that full rings and a full
        // device take to play
        const auto deadlineAfter = [](double seconds) { return std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(seconds * 1000.0) + 2000); };
        auto       drainDeadline = deadlineAfter(_ringCapacitySeconds + _backendImpl.deviceCapacitySeconds());

        // The scheduler reports a graph without progress as stalled. Sound that plays is progress, counted once a second
        auto                     nextProgress = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        std::optional<gr::Error> streamError;
        auto                     mayPlay = [&] {
            const auto now = std::chrono::steady_clock::now();
            if (now >= nextProgress) {
                this->progress->incrementAndGet();
                nextProgress = now + std::chrono::seconds(1);
            }
            if (auto pollResult = _backendImpl.poll(); !pollResult && !streamError) {
                streamError = pollResult.error();
            }
            return !streamError && !gr::atomic_ref(_ioAbortRequested).load_acquire() && now < drainDeadline;
        };

        // phase 1: transfer all remaining staging samples into the backend ring buffer
        while (_stagingReader.available() > 0U && mayPlay()) {
            if (!_backendImpl.isStreamActive()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }

            const std::size_t remaining = _stagingReader.available();
            const std::size_t aligned   = detail::wholeFrameSamples(remaining, channelCount);
            if (aligned == 0U) {
                break;
            }

            const std::size_t backendSpace = _backendImpl._state.writer.available();
            if (backendSpace == 0U) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            const std::size_t toWrite = transferableSamples(aligned, backendSpace, 1.0, channelCount);
            if (toWrite == 0U) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            auto readSpan = _stagingReader.get(toWrite);
            if (readSpan.empty()) {
                break;
            }
            // the resampler holds the stream's last frames, so the rest follows them through it, uncorrected
            transferToBackend(std::span<const T>(readSpan.begin(), readSpan.size()), 1.0, nominalRate, channelCount);
            std::ignore = readSpan.consume(readSpan.size());
        }
        if (gr::atomic_ref(_ioAbortRequested).load_acquire()) {
            return;
        }
        // the resampler still holds the stream's last two frames
        const std::size_t nHeldAtMost = 2UZ * channelCount;
        while (_backendImpl._state.writer.available() < nHeldAtMost && _backendImpl.isStreamActive() && mayPlay()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        _driftAdjustedBuffer.resize(std::max(_driftAdjustedBuffer.size(), nHeldAtMost));
        writeAdjusted(_driftCompensator.flushSink(std::span<T>(_driftAdjustedBuffer), channelCount), channelCount);

        // whatever the drain could not place is lost with the ring, so it is counted as dropped
        reportDroppedSamples(_stagingReader.available());

        // phase 2: wait until the audio callback has given the device the backend buffer and stored when it plays
        while (_backendImpl.samplesNotTaken() >= channelCount && _backendImpl.isStreamActive() && mayPlay()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (gr::atomic_ref(_ioAbortRequested).load_acquire()) {
            return;
        }
        // a device can stop asking for audio without an error. What it did take counts as played
        const std::size_t nLeftInRing = _backendImpl.samplesNotTaken();
        reportDroppedSamples(nLeftInRing);
        if (!streamError && _stagingReader.available() + nLeftInRing >= channelCount) {
            streamError = gr::Error{"the audio device did not take all samples of the stream in time"};
        }

        // phase 3: wait until the device or its sound server has played what the callback gave it, since closing the stream
        // discards the rest. The callback goes on with silence, so the end is computed once, when the device has the last
        // sample. The latency a server reports can leave out several milliseconds in its rate converter. A device that stalled
        // and went on may have used up most of the first time limit
        drainDeadline                       = deadlineAfter(_backendImpl.deviceCapacitySeconds());
        constexpr double kUnreportedSeconds = 0.05;
        const double     tRingEmpty         = static_cast<double>(detail::wallClockNs()) * 1e-9;
        const double     tPlayed            = tRingEmpty + _backendImpl.queuedSeconds(tRingEmpty, channelCount, nominalRate).value_or(_backendImpl.softwareLatency()) + kUnreportedSeconds;
        while (static_cast<double>(detail::wallClockNs()) * 1e-9 < tPlayed && _backendImpl.isStreamActive() && mayPlay()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (streamError) {
            std::lock_guard deviceLock(_deviceMutex);
            failUnlocked("AudioSink::playQueued()", *streamError); // work() then fails the run
        }
    }

    // the staged samples whose compensated output fits into the device ring: a ratio below one plays more frames than it
    // reads, and one frame covers the rounding or an inserted frame
    [[nodiscard]] static std::size_t transferableSamples(std::size_t nStaged, std::size_t deviceSpace, double ratio, std::size_t channelCount) {
        const std::size_t spaceFrames = deviceSpace / channelCount;
        const auto        fitting     = spaceFrames > 0UZ ? static_cast<std::size_t>(static_cast<double>(spaceFrames - 1UZ) * std::min(ratio, 1.0)) : 0UZ;
        return std::min(nStaged / channelCount, fitting) * channelCount;
    }

    // writes whole frames into the device ring, played at `ratio` input frames per device frame
    void transferToBackend(std::span<const T> chunk, double ratio, double nominalRate, std::size_t channelCount) {
        // The chunk may come back with more frames than it has: the resampler returns up to ceil(n / ratio) of them, and the
        // insert modes add one frame. A few frames more cover the rounding.
        const std::size_t nFrames           = chunk.size() / channelCount;
        const auto        framesOut         = static_cast<std::size_t>(std::ceil(static_cast<double>(nFrames) / std::max(ratio, 0.1)));
        const std::size_t nAdjustedCapacity = (std::max(framesOut, nFrames) + 4UZ) * channelCount;
        if (_driftAdjustedBuffer.size() < nAdjustedCapacity) {
            _driftAdjustedBuffer.resize(nAdjustedCapacity);
        }
        writeAdjusted(_driftCompensator.compensateSink(chunk, std::span<T>(_driftAdjustedBuffer.data(), nAdjustedCapacity), chunk.size(), nominalRate * ratio, nominalRate, channelCount), channelCount);
    }

    // writes the first samples of _driftAdjustedBuffer into the device ring
    void writeAdjusted(std::size_t nAdjusted, std::size_t channelCount) {
        const std::size_t nBackendWritten = _backendImpl._state.writeFromInput(std::span<const T>(_driftAdjustedBuffer.data(), nAdjusted), channelCount);
        _totalIoWrittenSamples += nBackendWritten;
        // the compensation changes the count, so what did not reach the backend is measured against its output
        reportDroppedSamples(nAdjusted - nBackendWritten);
    }

    // the I/O thread only counts; the setting and its active parameters belong to the scheduler thread
    void reportDroppedSamples(std::size_t nDropped) {
        if (nDropped == 0UZ) {
            return;
        }
        _ioDroppedSamples += nDropped;
        _uncollectedDropped.fetch_add(nDropped, std::memory_order_relaxed);
    }

    // returns the dropped count with what the I/O thread counted since the last call
    [[nodiscard]] gr::Size_t collectDroppedSamples() {
        const std::size_t nDropped = _uncollectedDropped.exchange(0U, std::memory_order_relaxed);
        if (nDropped == 0UZ) {
            return status.dropped_samples.value;
        }
        const gr::Size_t total = status.dropped_samples.value + static_cast<gr::Size_t>(nDropped);

        constexpr std::uint64_t kLogIntervalNs = 1'000'000'000ULL;
        const std::uint64_t     tNowNs         = detail::wallClockNs();
        if (tNowNs - _lastDropLogNs >= kLogIntervalNs) {
            _lastDropLogNs = tNowNs;
            std::println(stderr, "[AudioSink] dropped {} samples (total {}) — the device did not take them", nDropped, total);
        }
        return total;
    }

    void failUnlocked(std::string_view endpoint, gr::Error error) {
        this->emitErrorMessage(endpoint, error);
        _backendImpl.shutdown();
        gr::atomic_ref(_streamActive).store_release(false);
        std::unique_lock ringLock(_ringMutex);
        _failed = true;
    }

    // runs on the I/O thread between spans, so no span the I/O thread holds into the rings or the
    // stream being replaced is live; the producer is held off by the ring lock the replacement takes
    void applyPendingReconfigure() {
        std::lock_guard deviceLock(_deviceMutex);
        IoConfig        pending;
        {
            std::lock_guard configLock(_configMutex);
            pending = _pendingIoConfig;
        }
        if (!sameFormatAndDevice(pending.device, _activeConfig)) {
            if (auto result = initialiseBackendUnlocked(pending); !result) {
                failUnlocked("AudioSink::applyPendingReconfigure()", result.error());
            }
        }
        // the request stays up until the device is open, and processBulk() takes nothing before that. A request that came
        // in the meantime is applied next
        std::lock_guard configLock(_configMutex);
        if (sameFormatAndDevice(pending.device, _pendingIoConfig.device)) {
            gr::atomic_ref(_reconfigureRequested).store_release(false);
        }
    }

    [[nodiscard]] std::expected<void, gr::Error> initialiseBackendUnlocked(const IoConfig& requested) {
        auto result = _backendImpl.start(requested.device);
        if (!result) {
            return std::unexpected(result.error());
        }

        const auto& actual = *result;
        if (actual.sampleRate != requested.device.sampleRate && requested.device.sampleRate != 0U) {
            this->emitErrorMessage("AudioSink::start()", gr::Error(std::format("requested sample rate {} Hz, device negotiated {} Hz", requested.device.sampleRate, actual.sampleRate)));
        }

        _ioConfig              = requested;
        _lastReportedUnderruns = 0U;
        _queueServo.reset();
        // both rings are sized in samples of the requested channels, and the device may have opened with another count
        const std::size_t nRingSamples = requested.stagingCapacity + requested.device.bufferFrames * requested.device.numChannels;
        _ringCapacitySeconds           = static_cast<double>(nRingSamples) / static_cast<double>(std::max(1U, actual.numChannels)) / static_cast<double>(std::max(1U, actual.sampleRate));
        _driftCompensator.mode         = requested.driftCorrection;
        _driftCompensator.reset();

        const double expectedChunkRate  = static_cast<double>(actual.sampleRate) / static_cast<double>(std::max<std::size_t>(1U, requested.device.bufferFrames));
        const float  cutoffBefore       = _rateEstimator.filter_cutoff_hz;
        _rateEstimator.filter_cutoff_hz = requested.ppmEstimatorCutoff;
        if (std::expected<void, gr::Error> estimating = _rateEstimator.reset(static_cast<double>(actual.sampleRate), expectedChunkRate); !estimating) {
            _rateEstimator.filter_cutoff_hz = cutoffBefore;
            return std::unexpected(estimating.error());
        }

        // the producer holds spans into the staging ring, so the generation is replaced under the lock
        // that excludes it, and what the old ring still held is counted as lost
        {
            std::unique_lock ringLock(_ringMutex);
            if (!gr::atomic_ref(_ioThreadDone).load_acquire()) { // at a start the ring holds what the last stop discarded
                reportDroppedSamples(_stagingReader.available());
            }
            _stagingBuffer = StagingBuffer(requested.stagingCapacity);
            _stagingWriter = _stagingBuffer.new_writer();
            _stagingReader = _stagingBuffer.new_reader();
            _activeConfig  = {.sampleRate = actual.sampleRate, .numChannels = actual.numChannels, .bufferFrames = requested.device.bufferFrames, .device = requested.device.device, .backend = requested.device.backend};
            _failed        = false;

            std::lock_guard configLock(_configMutex);
            _negotiated = {.sampleRate = static_cast<float>(actual.sampleRate), .numChannels = static_cast<gr::Size_t>(actual.numChannels), .availableDevices = _backendImpl._availableDevices, .backendName = _backendImpl.activeBackendName(), .pending = true};
        }
        gr::atomic_ref(_streamActive).store_release(_backendImpl.isStreamActive());

        return {};
    }

    void shutdownDevice() {
        std::lock_guard deviceLock(_deviceMutex);
        _backendImpl.shutdown();
        gr::atomic_ref(_streamActive).store_release(false);
    }

    IoThreadGuard _ioGuard{*this};
};

static_assert(gr::BlockLike<AudioSink<float>>);

} // namespace gr::blocks::audio

#endif // GNURADIO_AUDIO_BLOCKS_HPP
