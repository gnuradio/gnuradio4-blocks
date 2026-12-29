#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <concepts>
#include <format>
#include <limits>
#include <numbers>
#include <random>
#include <span>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gnuradio-4.0/algorithm/ImChart.hpp>
#include <gnuradio-4.0/algorithm/filter/SvdFilter.hpp>

// keeps the largest error of a loop, and turns a NaN, which std::max would skip, into infinity
template<std::floating_point R>
[[nodiscard]] R largerError(R worst, R error) {
    return std::isnan(error) ? std::numeric_limits<R>::infinity() : std::max(worst, error);
}

const boost::ut::suite<"SVD filter algorithm"> svdFilterTests = [] {
    using namespace boost::ut;
    using namespace gr::algorithm::svd_filter;

    "low-rank approximation"_test = [] {
        "rank-1 matrix"_test = [] {
            gr::Tensor<double> A({4UZ, 4UZ});
            for (std::size_t i = 0UZ; i < 4UZ; ++i) {
                for (std::size_t j = 0UZ; j < 4UZ; ++j) {
                    A[i, j] = static_cast<double>(i + 1) * static_cast<double>(j + 1);
                }
            }

            auto   A_approx = lowRankApproximation(A, Config<double>{.maxRank = 1UZ}).value();
            double maxError = 0.0;
            for (std::size_t i = 0UZ; i < 4UZ; ++i) {
                for (std::size_t j = 0UZ; j < 4UZ; ++j) {
                    maxError = largerError(maxError, std::abs(A[i, j] - A_approx[i, j]));
                }
            }
            expect(lt(maxError, 1e-10)) << "rank-1 approximation error: " << maxError;
        };
    };
};

const boost::ut::suite<"SVD edge cases"> svdEdgeCaseTests = [] {
    using namespace boost::ut;
    using namespace gr::algorithm::svd_filter;

    "errors are returned"_test = [] {
        const gr::Tensor<double> vector({4UZ});
        const auto               flat = lowRankApproximation(vector);
        expect(fatal(!flat.has_value())) << "a one-dimensional tensor";

        const std::vector<double> undefined(8UZ, std::numeric_limits<double>::quiet_NaN());
        const auto                window = denoiseWindow<double>(std::span<const double>(undefined), 4UZ);
        expect(fatal(!window.has_value())) << "a decomposition of NaN does not converge";

        SvdDenoiser<double> denoiser(8UZ, 4UZ);
        const auto          sample = denoiser.processOne(std::numeric_limits<double>::quiet_NaN());
        expect(fatal(!sample.has_value())) << "the streaming form returns the same error";

        SvdDenoiser<double> tall(8UZ, 16UZ);
        const auto          rows = tall.processOne(1.0);
        expect(fatal(!rows.has_value())) << "a Hankel matrix with more rows than the window";
    };

    "a pure tone passes unchanged through the window and the stream"_test = []<typename T>() {
        using R = gr::meta::fundamental_base_value_type_t<T>;
        std::vector<T> signal(64UZ);
        for (std::size_t i = 0UZ; i < signal.size(); ++i) {
            const R phase = R{2} * std::numbers::pi_v<R> * static_cast<R>(i) / R{8};
            if constexpr (std::floating_point<T>) {
                signal[i] = std::sin(phase);
            } else {
                signal[i] = T{std::cos(phase), std::sin(phase)};
            }
        }
        const R tolerance = std::is_same_v<R, float> ? static_cast<R>(1e-4) : static_cast<R>(1e-10);
        // a tone has rank 2 when real and 1 when complex: all energy kept, two ranks, and the defaults
        for (const Config<R>& config : {Config<R>{.energyFraction = R{1}}, Config<R>{.maxRank = 2UZ, .energyFraction = R{1}}, Config<R>{}}) {
            const auto denoised = denoiseWindow<T>(signal, 32UZ, config).value();
            expect(fatal(eq(denoised.size(), signal.size())));
            SvdDenoiser<T> denoiser(32UZ, 16UZ, config);
            R              window{0};
            R              stream{0};
            for (std::size_t i = 0UZ; i < signal.size(); ++i) {
                window         = largerError(window, std::abs(signal[i] - denoised[i]));
                const T output = denoiser.processOne(signal[i]).value();
                if (i >= denoiser.windowSize() + denoiser.hopSize()) { // the window that made this output holds the tone alone
                    stream = largerError(stream, std::abs(signal[i - denoiser.delay()] - output));
                }
            }
            expect(lt(window, tolerance)) << "denoiseWindow, max rank" << config.maxRank << "energy" << config.energyFraction;
            expect(lt(stream, tolerance)) << "processOne, max rank" << config.maxRank << "energy" << config.energyFraction;
        }
    } | std::tuple<float, double, std::complex<double>>{};

    "each rank limit keeps the strong tone and removes the weak one"_test = [] {
        constexpr std::size_t kSamples = 256UZ;
        const auto            tone     = [](std::size_t i, double period) { return std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / period); };
        std::vector<double>   signal(kSamples);
        for (std::size_t i = 0UZ; i < kSamples; ++i) {
            signal[i] = tone(i, 16.0) + 0.1 * tone(i, 4.0);
        }
        // the amplitudes of the strong and the weak tone in the output
        const auto amplitudes = [&](const Config<double>& config) {
            const auto denoised = denoiseWindow<double>(signal, 32UZ, config).value();
            expect(fatal(eq(denoised.size(), kSamples)));
            double strong = 0.0;
            double weak   = 0.0;
            for (std::size_t i = 0UZ; i < kSamples; ++i) {
                strong += denoised[i] * tone(i, 16.0) * 2.0 / static_cast<double>(kSamples);
                weak += denoised[i] * tone(i, 4.0) * 2.0 / static_cast<double>(kSamples);
            }
            return std::pair{strong, weak};
        };

        const std::array<std::pair<std::string_view, Config<double>>, 4> limits{{
            {"maxRank", {.maxRank = 2UZ, .energyFraction = 1.0}},
            {"relativeThreshold", {.relativeThreshold = 0.3, .energyFraction = 1.0}},
            {"absoluteThreshold", {.absoluteThreshold = 13.0, .energyFraction = 1.0}},
            {"energyFraction", {.energyFraction = 0.95}},
        }};
        for (const auto& [name, config] : limits) {
            const auto [strong, weak] = amplitudes(config);
            expect(approx(strong, 1.0, 0.05)) << name << "keeps the strong tone";
            expect(lt(std::abs(weak), 0.03)) << name << "removes the weak tone, which enters at 0.1";
        }

        // half of the strong tone is in the first of its two singular values
        expect(approx(amplitudes({.energyFraction = 0.0}).first, 0.5, 0.1)) << "no energy asked for keeps one rank";
        expect(approx(amplitudes({.absoluteThreshold = 100.0, .energyFraction = 1.0}).first, 0.5, 0.1)) << "a threshold above every singular value keeps one rank";
    };

    "streaming denoiser edge cases"_test = [] {
        "setParameters reconfigures"_test = [] {
            SvdDenoiser<double> denoiser(32UZ, 16UZ, Config<double>{});
            expect(eq(denoiser.windowSize(), 32UZ));

            denoiser.setParameters(64UZ, 32UZ, Config<double>{.hopFraction = 0.5});
            expect(eq(denoiser.windowSize(), 64UZ));
            expect(eq(denoiser.hankelRows(), 32UZ));
            expect(eq(denoiser.hopSize(), 32UZ));
            expect(eq(denoiser.delay(), 31UZ)) << "(64 - 1) / 2";
            denoiser.setConfig(Config<double>{.hopFraction = 0.25});
            expect(eq(denoiser.hopSize(), 16UZ));
            expect(eq(denoiser.windowSize(), 64UZ)) << "setConfig() leaves the window";
        };

        "the hop stays between one sample and the window size"_test = [] {
            SvdDenoiser<double> denoiser(32UZ, 16UZ, Config<double>{.maxRank = 2UZ, .hopFraction = 2.0});
            expect(eq(denoiser.hopSize(), 32UZ)) << "hopSize must not exceed windowSize";
            expect(eq(SvdDenoiser<double>(32UZ, 16UZ, Config<double>{.hopFraction = 0.001}).hopSize(), 1UZ)) << "a hop below one sample";

            std::vector<double> outputs;
            for (std::size_t i = 0UZ; i < 200UZ; ++i) {
                outputs.push_back(denoiser.processOne(std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 8.0)).value());
            }
            expect(std::ranges::all_of(outputs, [](double v) { return std::isfinite(v); })) << "no out-of-window reads";
        };

        "default configuration denoises"_test = [] {
            constexpr std::size_t            nSamples = 256UZ;
            std::mt19937                     rng{42U};
            std::normal_distribution<double> noise{0.0, 0.3};

            std::vector<double> clean(nSamples);
            std::vector<double> noisy(nSamples);
            for (std::size_t i = 0UZ; i < nSamples; ++i) {
                clean[i] = std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 16.0);
                noisy[i] = clean[i] + noise(rng);
            }

            SvdDenoiser<double> denoiser(32UZ); // two periods of the test tone; the default Config is what is under test
            std::vector<double> denoised(nSamples);
            std::ranges::transform(noisy, denoised.begin(), [&denoiser](double v) { return denoiser.processOne(v).value(); });

            const std::size_t settle      = 64UZ;
            const std::size_t delay       = denoiser.delay();
            double            noisyError  = 0.0;
            double            outputError = 0.0;
            for (std::size_t i = settle; i + delay < nSamples; ++i) {
                noisyError += (noisy[i] - clean[i]) * (noisy[i] - clean[i]);
                outputError += (denoised[i + delay] - clean[i]) * (denoised[i + delay] - clean[i]);
            }
            expect(lt(outputError, noisyError)) << std::format("default denoiser must reduce noise: {:.4f} vs {:.4f}", outputError, noisyError);

            // 256 samples end on a hop of 8; one more leaves outputs of the old stream in the cache
            std::ignore = denoiser.processOne(1.0).value();
            denoiser.reset();
            std::size_t apart = 0UZ;
            for (std::size_t i = 0UZ; i < nSamples; ++i) {
                apart += denoiser.processOne(noisy[i]).value() == denoised[i] ? 0UZ : 1UZ;
            }
            expect(eq(apart, 0UZ)) << "after reset() the same input gives the same output";
        };
    };
};

const boost::ut::suite<"mountain range visualisation"> mountainRangeTests = [] {
    using namespace boost::ut;
    using namespace gr::graphs;

    "basic mountain range"_test = [] {
        ImChart<180UZ, 30UZ> chart;

        constexpr std::size_t            nPoints = 1000;
        constexpr std::size_t            nTraces = 5;
        std::vector<double>              xValues(nPoints);
        std::vector<std::vector<double>> traces(nTraces);

        for (std::size_t i = 0; i < nPoints; ++i) {
            xValues[i] = static_cast<double>(i);
        }
        for (std::size_t t = 0; t < nTraces; ++t) {
            traces[t].resize(nPoints);
            double phase = static_cast<double>(t) * 0.5;
            for (std::size_t i = 0; i < nPoints; ++i) {
                traces[t][i] = std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 200.0 + phase);
            }
        }

        expect(chart.drawMountainRange(xValues, traces, "wave").has_value());
        expect(chart.draw().has_value());
    };
};

int main() { /* tests are automatically registered and run */ }
