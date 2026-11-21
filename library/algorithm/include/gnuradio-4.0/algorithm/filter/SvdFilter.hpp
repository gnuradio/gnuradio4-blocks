#ifndef GNURADIO_SVD_FILTER_HPP
#define GNURADIO_SVD_FILTER_HPP

#include <algorithm>
#include <cmath>
#include <complex>
#include <expected>
#include <limits>
#include <numeric>
#include <source_location>
#include <span>
#include <vector>

#include <gnuradio-4.0/HistoryBuffer.hpp>
#include <gnuradio-4.0/Message.hpp>
#include <gnuradio-4.0/Tensor.hpp>
#include <gnuradio-4.0/algorithm/math/SVD.hpp>
#include <gnuradio-4.0/algorithm/math/TensorMath.hpp>
#include <gnuradio-4.0/meta/utils.hpp>

namespace gr::algorithm::svd_filter {

enum class BoundaryPolicy : std::uint8_t {
    default_value,   /// pre-fill history with config.defaultValue
    zero_order_hold, /// fill history with first sample (lazy)
    reflect,         /// streaming: same as zero_order_hold
    replicate        /// streaming: same as zero_order_hold
};

template<typename T>
struct Config {
    static_assert(std::floating_point<T>, "Config requires a floating-point type");

    std::size_t    maxRank           = std::numeric_limits<std::size_t>::max(); /// maximum singular values to keep
    T              relativeThreshold = std::numeric_limits<T>::epsilon();       /// minimum ratio σ_i/σ_0 to keep
    T              absoluteThreshold = std::numeric_limits<T>::epsilon();       /// minimum absolute σ_i to keep
    T              energyFraction    = static_cast<T>(0.95);                    /// fraction of total energy to retain (T{1} retains full rank, i.e. no denoising)
    T              hopFraction       = T{0.25};                                 /// SVD recomputation interval as fraction of windowSize
    BoundaryPolicy boundaryPolicy    = BoundaryPolicy::default_value;           /// initialization / boundary handling
    T              defaultValue      = T{0};                                    /// fill value for BoundaryPolicy::default_value
};

namespace detail {

template<typename T>
[[nodiscard]] std::size_t computeEffectiveRank(std::span<const T> singularValues, const Config<T>& config) {
    if (singularValues.empty()) {
        return 0UZ;
    }

    const T     sigma0       = singularValues[0];
    const T     totalEnergy  = std::transform_reduce(singularValues.begin(), singularValues.end(), T{0}, std::plus<>{}, [](T s) { return s * s; });
    const T     energyCutoff = config.energyFraction * totalEnergy;
    T           cumEnergy    = T{0};
    std::size_t rank         = 0UZ;

    for (const T sigma : singularValues) {
        if (rank >= config.maxRank || sigma / sigma0 < config.relativeThreshold || sigma < config.absoluteThreshold) {
            break;
        }
        cumEnergy += sigma * sigma;
        ++rank;
        if (cumEnergy >= energyCutoff) {
            break;
        }
    }
    return std::max(rank, 1UZ);
}

} // namespace detail

/**
 * @brief Low-rank approximation via truncated SVD: A ≈ U_k × diag(S_k) × V_k^H
 *
 * A tensor that is not two-dimensional, or a decomposition that does not converge, is an error.
 */
template<typename T>
[[nodiscard]] std::expected<Tensor<T>, gr::Error> lowRankApproximation(const Tensor<T>& A, const Config<gr::meta::fundamental_base_value_type_t<T>>& config = {}, std::source_location location = std::source_location::current()) {
    using RealT = gr::meta::fundamental_base_value_type_t<T>;

    if (A.rank() != 2) {
        return std::unexpected(gr::Error("Input must be a 2D tensor", location));
    }

    const std::size_t m = A.extent(0);
    const std::size_t n = A.extent(1);

    Tensor<T>     U, V;
    Tensor<RealT> S;
    if (auto status = gr::math::gesvd(U, S, V, A); status != gr::math::svd::Status::Success && status != gr::math::svd::Status::EarlyReturn) {
        return std::unexpected(gr::Error("SVD computation failed", location));
    }

    const std::size_t k = std::min(detail::computeEffectiveRank(std::span<const RealT>(S.data(), S.size()), config), std::min(m, n));

    // US = U[:,:k] × diag(S[:k])
    Tensor<T> US({m, k});
    for (std::size_t i = 0UZ; i < m; ++i) {
        for (std::size_t j = 0UZ; j < k; ++j) {
            US[i, j] = U[i, j] * static_cast<T>(S[j]);
        }
    }

    // VkH = V[:,:k]^H
    Tensor<T> VkH({k, n});
    for (std::size_t i = 0UZ; i < k; ++i) {
        for (std::size_t j = 0UZ; j < n; ++j) {
            if constexpr (gr::meta::complex_like<T>) {
                VkH[i, j] = std::conj(V[j, i]);
            } else {
                VkH[i, j] = V[j, i];
            }
        }
    }

    Tensor<T> result({m, n});
    result.fill(T{0});
    gr::math::gemm(result, US, VkH);
    return result;
}

/**
 * @brief Denoise signal window using Hankel-SVD method.
 *
 * A decomposition that does not converge is an error.
 */
template<typename T>
[[nodiscard]] std::expected<std::vector<T>, gr::Error> denoiseWindow(std::span<const T> signal, std::size_t hankelRows = 0UZ, const Config<gr::meta::fundamental_base_value_type_t<T>>& config = {}, std::source_location location = std::source_location::current()) {
    const std::size_t N = signal.size();
    if (N < 2UZ) {
        return std::vector<T>(signal.begin(), signal.end());
    }

    hankelRows = (hankelRows == 0UZ) ? N / 2UZ : std::clamp(hankelRows, 1UZ, N);

    auto H        = gr::math::hankel(signal, hankelRows).value(); // hankelRows is clamped to [1, N] above
    auto H_approx = lowRankApproximation(H, config, location);
    if (!H_approx) {
        return std::unexpected(H_approx.error());
    }
    return gr::math::hankelAverage(*H_approx).value(); // lowRankApproximation returns a 2D tensor of hankel's shape
}

/**
 * @brief Streaming SVD denoiser with overlap-save caching.
 *
 * Maintains a sliding window using HistoryBuffer and outputs denoised samples
 * one at a time. Group delay = (windowSize-1)/2 samples.
 *
 * SVD is recomputed every hopSize samples (default: windowSize/4) and results
 * are cached for efficiency.
 */
template<typename T>
class SvdDenoiser {
public:
    using value_type = T;
    using RealT      = gr::meta::fundamental_base_value_type_t<T>;

private:
    std::size_t          _windowSize;
    std::size_t          _hankelRows;
    std::size_t          _hopSize;
    Config<RealT>        _config;
    gr::HistoryBuffer<T> _history;
    std::vector<T>       _outputCache;
    std::size_t          _cacheIndex{0UZ};
    bool                 _initialized{false};

    [[nodiscard]] bool needsLazyInit() const noexcept { return _config.boundaryPolicy != BoundaryPolicy::default_value; }

    /// computeSvdAndCache reads hopSize samples out of a windowSize-long buffer, so the hop must stay
    /// inside the window; a NaN or negative fraction clamps to a single sample.
    [[nodiscard]] static std::size_t computeHopSize(std::size_t windowSize, RealT hopFraction) noexcept {
        const RealT hop = static_cast<RealT>(windowSize) * hopFraction;
        if (!(hop >= RealT{1})) {
            return 1UZ;
        }
        return std::min(static_cast<std::size_t>(hop), windowSize);
    }

    void fillHistory(T value) {
        for (std::size_t i = 0UZ; i < _windowSize; ++i) {
            (void)i;
            _history.push_back(value);
        }
    }

    [[nodiscard]] std::expected<void, gr::Error> computeSvdAndCache(std::source_location location) {
        auto historySpan = _history.get_span(0UZ, _windowSize);
        auto H           = gr::math::hankel(historySpan, _hankelRows);
        if (!H) {
            return std::unexpected(H.error());
        }
        auto H_approx = lowRankApproximation(*H, _config, location);
        if (!H_approx) {
            return std::unexpected(H_approx.error());
        }
        auto denoised = gr::math::hankelAverage(*H_approx).value();

        const std::size_t delay    = (_windowSize - 1UZ) / 2UZ;
        const std::size_t startIdx = (_windowSize > delay) ? (_windowSize - 1UZ - delay) : 0UZ;
        const std::size_t safeIdx  = std::min(startIdx, _windowSize > _hopSize ? _windowSize - _hopSize : 0UZ);

        _outputCache.assign(denoised.begin() + static_cast<std::ptrdiff_t>(safeIdx), denoised.begin() + static_cast<std::ptrdiff_t>(safeIdx + _hopSize));
        _cacheIndex = 0UZ;
        return {};
    }

public:
    explicit SvdDenoiser(std::size_t windowSize = 64UZ, std::size_t hankelRows = 0UZ, const Config<RealT>& config = {}) : _windowSize(std::max(windowSize, 2UZ)), _hankelRows(hankelRows == 0UZ ? _windowSize / 2UZ : hankelRows), _hopSize(computeHopSize(_windowSize, config.hopFraction)), _config(config), _history(_windowSize), _initialized(!needsLazyInit()) {
        _outputCache.reserve(_hopSize);
        if (_config.boundaryPolicy == BoundaryPolicy::default_value) {
            fillHistory(static_cast<T>(_config.defaultValue));
        }
    }

    /// @brief Pushes @p input and returns the denoised sample `delay()` samples behind it. A decomposition that does not converge is
    /// an error; the sample stays in the window and the next call decomposes again.
    [[nodiscard]] std::expected<T, gr::Error> processOne(T input, std::source_location location = std::source_location::current()) {
        if (!_initialized) {
            fillHistory(input);
            _initialized = true;
        }

        _history.push_back(input);

        if (_cacheIndex >= _outputCache.size()) {
            if (std::expected<void, gr::Error> computed = computeSvdAndCache(location); !computed) {
                return std::unexpected(computed.error());
            }
        }
        return _outputCache[_cacheIndex++];
    }

    void reset() {
        _history.reset();
        _outputCache.clear();
        _cacheIndex  = 0UZ;
        _initialized = !needsLazyInit();
        if (_config.boundaryPolicy == BoundaryPolicy::default_value) {
            fillHistory(static_cast<T>(_config.defaultValue));
        }
    }

    [[nodiscard]] std::size_t          windowSize() const noexcept { return _windowSize; }
    [[nodiscard]] std::size_t          hankelRows() const noexcept { return _hankelRows; }
    [[nodiscard]] std::size_t          hopSize() const noexcept { return _hopSize; }
    [[nodiscard]] std::size_t          delay() const noexcept { return (_windowSize - 1UZ) / 2UZ; }
    [[nodiscard]] const Config<RealT>& config() const noexcept { return _config; }
    [[nodiscard]] BoundaryPolicy       boundaryPolicy() const noexcept { return _config.boundaryPolicy; }

    void setParameters(std::size_t windowSize, std::size_t hankelRows = 0UZ, const Config<RealT>& config = {}) {
        _windowSize = std::max(windowSize, 2UZ);
        _hankelRows = hankelRows == 0UZ ? _windowSize / 2UZ : hankelRows;
        _hopSize    = computeHopSize(_windowSize, config.hopFraction);
        _config     = config;
        _history.resize(_windowSize);
        _outputCache.reserve(_hopSize);
        reset();
    }

    void setConfig(const Config<RealT>& config) {
        _config  = config;
        _hopSize = computeHopSize(_windowSize, _config.hopFraction);
        reset();
    }
};

} // namespace gr::algorithm::svd_filter

#endif // GNURADIO_SVD_FILTER_HPP
