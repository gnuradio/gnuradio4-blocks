#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <print>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include <gnuradio-4.0/Graph.hpp>
#include <gnuradio-4.0/Scheduler.hpp>

#include <gnuradio-4.0/algorithm/ImChart.hpp>
#include <gnuradio-4.0/algorithm/filter/FilterTool.hpp>
#include <gnuradio-4.0/filter/SavitzkyGolayFilter.hpp>
#include <gnuradio-4.0/filter/SvdDenoiser.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/TagMonitors.hpp>

#include "StreamEndSink.hpp"

/// @brief One sample through the `processBulk` of @p block.
template<typename TBlock, typename T>
[[nodiscard]] T filterOne(TBlock& block, T input) {
    T output{};
    std::ignore = block.processBulk(std::span<const T>(&input, 1UZ), std::span<T>(&output, 1UZ));
    return output;
}

const boost::ut::suite<"SavitzkyGolayFilter block"> sgFilterBlockTests = [] {
    using namespace boost::ut;
    using namespace gr::blocks::filter;

    "float default parameters"_test = [] {
        SavitzkyGolayFilter<float> filter;
        expect(eq(filter.settings.window_size.value, static_cast<gr::Size_t>(11)));
        expect(eq(filter.settings.poly_order.value, static_cast<gr::Size_t>(4)));
        expect(eq(filter.settings.deriv_order.value, static_cast<gr::Size_t>(0)));
    };

    "float processOne"_test = [] {
        SavitzkyGolayFilter<float> filter;
        filter.start();

        // With BoundaryPolicy::default_value, history is pre-filled with zeros
        // Process a few samples and verify we get finite output
        std::vector<float> outputs;
        for (int i = 0; i < 20; ++i) {
            outputs.push_back(filterOne(filter, static_cast<float>(i)));
        }
        expect(eq(outputs.size(), 20UZ));
        expect(std::isfinite(outputs.back())) << "output should be finite";
    };

    "double processOne"_test = [] {
        SavitzkyGolayFilter<double> filter;
        filter.start();

        std::vector<double> outputs;
        for (int i = 0; i < 20; ++i) {
            outputs.push_back(filterOne(filter, static_cast<double>(i)));
        }
        expect(eq(outputs.size(), 20UZ));
        expect(std::isfinite(outputs.back())) << "output should be finite";
    };

    "smoothing quality"_test = [] {
        constexpr std::size_t N = 300UZ;

        std::mt19937                     gen(42);
        std::normal_distribution<double> noise(0.0, 0.3);

        std::vector<double> clean(N), noisy(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            clean[i] = std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 50.0);
            noisy[i] = clean[i] + noise(gen);
        }

        SavitzkyGolayFilter<double> filter;
        expect(filter.set({{"window_size", 11U}, {"poly_order", 3U}, {"deriv_order", 0U}}).has_value());
        filter.start();

        std::vector<double> filtered(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            filtered[i] = filterOne(filter, noisy[i]);
        }

        constexpr std::size_t delay    = 5UZ; // (window_size - 1) / 2
        constexpr std::size_t skipN    = 20UZ;
        double                noisyRms = 0.0, filteredRms = 0.0;
        for (std::size_t i = skipN + delay; i < N - skipN; ++i) {
            noisyRms += std::pow(noisy[i - delay] - clean[i - delay], 2.0);
            filteredRms += std::pow(filtered[i] - clean[i - delay], 2.0);
        }
        noisyRms    = std::sqrt(noisyRms / static_cast<double>(N - 2UZ * skipN - delay));
        filteredRms = std::sqrt(filteredRms / static_cast<double>(N - 2UZ * skipN - delay));

        expect(lt(filteredRms, noisyRms)) << "filtering reduces noise";
    };

    "a settings change"_test = [] {
        SavitzkyGolayFilter<float> filter;
        expect(gr::testing::setAndApply(filter, {{"window_size", 21U}, {"poly_order", static_cast<gr::Size_t>(4)}, {"alignment", std::string("causal")}}).empty());

        expect(eq(filter.settings.window_size.value, static_cast<gr::Size_t>(21)));
        expect(eq(filter.settings.poly_order.value, static_cast<gr::Size_t>(4)));
    };

    "reset"_test = [] {
        SavitzkyGolayFilter<float> filter;
        filter.start();

        for (int i = 0; i < 50; ++i) {
            std::ignore = filterOne(filter, static_cast<float>(i));
        }
        filter.reset();

        // After reset, history is cleared and re-initialized
        float output = filterOne(filter, 1.0f);
        expect(std::isfinite(output)) << "output finite after reset";
    };
};

const boost::ut::suite<"SavitzkyGolayDataSetFilter block"> sgDataSetBlockTests = [] {
    using namespace boost::ut;
    using namespace gr::blocks::filter;

    "basic processing"_test = [] {
        constexpr std::size_t N = 100UZ;

        gr::DataSet<double> input;
        input.axis_names        = {"sample"};
        input.axis_units        = {""};
        input.axis_values       = {std::vector<double>(N)};
        input.signal_names      = {"test"};
        input.signal_quantities = {"amplitude"};
        input.signal_units      = {""};
        input.signal_values.resize(N);
        input.extents = {static_cast<std::int32_t>(N)};

        for (std::size_t i = 0UZ; i < N; ++i) {
            input.axis_values[0][i] = static_cast<double>(i);
            input.signal_values[i]  = static_cast<double>(i % 10);
        }

        SavitzkyGolayDataSetFilter<double> filter;
        expect(filter.set({{"window_size", 5U}, {"poly_order", 2U}}).has_value());
        filter.start();

        auto output = filter.processOne(input);
        expect(eq(output.signal_values.size(), N));
    };

    "signals filter independently"_test = [] {
        constexpr std::size_t N = 64UZ;

        // two constant signals: a zero-phase polynomial fit reproduces a constant exactly, so
        // any blend at the join is the window sliding across it
        gr::DataSet<double> input;
        input.signal_names      = {"low", "high"};
        input.signal_quantities = {"amplitude", "amplitude"};
        input.signal_units      = {"", ""};
        input.extents           = {static_cast<std::int32_t>(N)};
        input.signal_values.resize(2UZ * N);
        std::fill_n(input.signal_values.begin(), N, 1.0);
        std::fill_n(input.signal_values.begin() + static_cast<std::ptrdiff_t>(N), N, 100.0);
        input.signal_ranges.resize(2UZ);

        SavitzkyGolayDataSetFilter<double> filter;
        expect(filter.set({{"window_size", 9U}, {"poly_order", 2U}}).has_value());
        filter.start();

        const auto output = filter.processOne(input);
        for (std::size_t i = 0UZ; i < N; ++i) {
            expect(std::abs(output.signal_values[i] - 1.0) < 1e-6) << "the low signal blended across the join at index " << i;
            expect(std::abs(output.signal_values[N + i] - 100.0) < 1e-6) << "the high signal blended across the join at index " << i;
        }
        expect(eq(output.signal_ranges.size(), 2UZ));
        expect(std::abs(output.signal_ranges[0].max - 1.0) < 1e-6 && std::abs(output.signal_ranges[1].min - 100.0) < 1e-6) << "the ranges do not track the filtered values per signal";
    };

    "peak position preserved"_test = [] {
        constexpr std::size_t N      = 100UZ;
        constexpr std::size_t centre = 50UZ;

        gr::DataSet<double> input;
        input.axis_names        = {"sample"};
        input.axis_units        = {""};
        input.axis_values       = {std::vector<double>(N)};
        input.signal_names      = {"gaussian"};
        input.signal_quantities = {"amplitude"};
        input.signal_units      = {""};
        input.signal_values.resize(N);
        input.extents = {static_cast<std::int32_t>(N)};

        std::mt19937                     gen(123);
        std::normal_distribution<double> noise(0.0, 0.05);

        for (std::size_t i = 0UZ; i < N; ++i) {
            input.axis_values[0][i] = static_cast<double>(i);
            double x                = static_cast<double>(i) - static_cast<double>(centre);
            input.signal_values[i]  = std::exp(-x * x / 100.0) + noise(gen);
        }

        SavitzkyGolayDataSetFilter<double> filter;
        expect(filter.set({{"window_size", 11U}, {"poly_order", 3U}}).has_value());
        filter.start();

        auto output = filter.processOne(input);

        auto inMax  = std::max_element(input.signal_values.begin(), input.signal_values.end());
        auto outMax = std::max_element(output.signal_values.begin(), output.signal_values.end());

        std::ignore        = inMax; // peak position in noisy input varies
        std::size_t outIdx = static_cast<std::size_t>(std::distance(output.signal_values.begin(), outMax));

        expect(le(std::abs(static_cast<std::ptrdiff_t>(outIdx) - static_cast<std::ptrdiff_t>(centre)), 1)) << "zero-phase preserves peak";
    };

    "a settings change"_test = [] {
        SavitzkyGolayDataSetFilter<float> filter;
        expect(gr::testing::setAndApply(filter, {{"window_size", 15U}, {"boundary_policy", std::string("replicate")}}).empty());

        expect(eq(filter.settings.window_size.value, static_cast<gr::Size_t>(15)));
        expect(filter.settings.boundary_policy.value == gr::algorithm::savitzky_golay::BoundaryPolicy::replicate);
    };
};

const boost::ut::suite<"SavitzkyGolayFilter edge cases"> sgFilterEdgeCaseTests = [] {
    using namespace boost::ut;
    using namespace gr::blocks::filter;

    "sample_rate parameter"_test = [] {
        "sample_rate affects derivative scaling"_test = [] {
            SavitzkyGolayFilter<double> filter;
            expect(filter.set({{"window_size", 11U}, {"poly_order", 3U}, {"deriv_order", 1U}, {"sample_rate", 1000.0f}}).has_value()); // 1 kHz
            filter.start();

            std::vector<double> outputs;
            for (std::size_t i = 0UZ; i < 50UZ; ++i) {
                outputs.push_back(filterOne(filter, static_cast<double>(i)));
            }
            expect(std::isfinite(outputs.back()));
        };

        "sample_rate = 0 handled gracefully"_test = [] {
            SavitzkyGolayFilter<double> filter;
            expect(filter.set({{"window_size", 11U}, {"sample_rate", 0.0f}}).has_value()); // edge case
            filter.start();

            std::vector<double> outputs;
            for (std::size_t i = 0UZ; i < 20UZ; ++i) {
                outputs.push_back(filterOne(filter, static_cast<double>(i)));
            }
            // Should still produce finite output
            expect(std::isfinite(outputs.back()));
        };
    };

    "minimum window_size"_test = [] {
        SavitzkyGolayFilter<float> filter;
        expect(filter.set({{"window_size", 3U}, {"poly_order", 2U}}).has_value());
        filter.start();

        std::vector<float> outputs;
        for (int i = 0; i < 20; ++i) {
            outputs.push_back(filterOne(filter, static_cast<float>(i)));
        }
        expect(std::isfinite(outputs.back()));
    };

    "alignment modes"_test = [] {
        "Centred alignment"_test = [] {
            SavitzkyGolayFilter<double> filter;
            expect(filter.set({{"window_size", 11U}, {"alignment", "centered"}}).has_value());
            filter.start();

            std::vector<double> outputs;
            for (std::size_t i = 0UZ; i < 30UZ; ++i) {
                outputs.push_back(filterOne(filter, std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 10.0)));
            }
            expect(std::isfinite(outputs.back()));
        };

        "Causal alignment"_test = [] {
            SavitzkyGolayFilter<double> filter;
            expect(filter.set({{"window_size", 11U}, {"alignment", "causal"}}).has_value());
            filter.start();

            std::vector<double> outputs;
            for (std::size_t i = 0UZ; i < 30UZ; ++i) {
                outputs.push_back(filterOne(filter, std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 10.0)));
            }
            expect(std::isfinite(outputs.back()));
        };

        "an unknown alignment is refused"_test = [] {
            SavitzkyGolayFilter<double> filter;
            expect(!gr::testing::setAndApply(filter, {{"alignment", std::string("Invalid")}}).empty());
            expect(filter.settings.alignment.value == gr::algorithm::savitzky_golay::Alignment::centered);
        };
    };

    "derivative order"_test = [] {
        SavitzkyGolayFilter<double> filter;
        expect(filter.set({{"window_size", 11U}, {"poly_order", 4U}, {"deriv_order", 2U}, {"sample_rate", 100.0f}}).has_value()); // second derivative
        filter.start();

        std::vector<double> outputs;
        for (std::size_t i = 0UZ; i < 50UZ; ++i) {
            double x = static_cast<double>(i) * 0.01;
            outputs.push_back(filterOne(filter, x * x)); // f(x) = x^2
        }
        expect(std::isfinite(outputs.back()));
    };
};

const boost::ut::suite<"SavitzkyGolayDataSetFilter edge cases"> sgDataSetEdgeCaseTests = [] {
    using namespace boost::ut;
    using namespace gr::blocks::filter;

    "empty signal_values"_test = [] {
        gr::DataSet<double> input;
        input.axis_names        = {"sample"};
        input.axis_units        = {""};
        input.axis_values       = {std::vector<double>()};
        input.signal_names      = {"test"};
        input.signal_quantities = {"amplitude"};
        input.signal_units      = {""};
        input.signal_values     = {}; // empty
        input.extents           = {0};

        SavitzkyGolayDataSetFilter<double> filter;
        expect(filter.set({{"window_size", 5U}}).has_value());
        filter.start();

        auto output = filter.processOne(input);
        expect(eq(output.signal_values.size(), 0UZ)) << "empty input produces empty output";
    };

    "signal shorter than window_size"_test = [] {
        constexpr std::size_t N = 3UZ;

        gr::DataSet<double> input;
        input.axis_names        = {"sample"};
        input.axis_units        = {""};
        input.axis_values       = {std::vector<double>(N)};
        input.signal_names      = {"test"};
        input.signal_quantities = {"amplitude"};
        input.signal_units      = {""};
        input.signal_values.resize(N);
        input.extents = {static_cast<std::int32_t>(N)};

        for (std::size_t i = 0UZ; i < N; ++i) {
            input.axis_values[0][i] = static_cast<double>(i);
            input.signal_values[i]  = static_cast<double>(i);
        }

        SavitzkyGolayDataSetFilter<double> filter;
        expect(filter.set({{"window_size", 11U}}).has_value()); // larger than input
        filter.start();

        auto output = filter.processOne(input);
        expect(eq(output.signal_values.size(), N));
        for (const auto& val : output.signal_values) {
            expect(std::isfinite(val)) << "output should be finite";
        }
    };

    "derivative order > 0"_test = [] {
        constexpr std::size_t N = 50UZ;

        gr::DataSet<double> input;
        input.axis_names        = {"sample"};
        input.axis_units        = {""};
        input.axis_values       = {std::vector<double>(N)};
        input.signal_names      = {"quadratic"};
        input.signal_quantities = {"amplitude"};
        input.signal_units      = {""};
        input.signal_values.resize(N);
        input.extents = {static_cast<std::int32_t>(N)};

        for (std::size_t i = 0UZ; i < N; ++i) {
            double x                = static_cast<double>(i) * 0.1;
            input.axis_values[0][i] = x;
            input.signal_values[i]  = x * x; // f(x) = x^2
        }

        SavitzkyGolayDataSetFilter<double> filter;
        expect(filter.set({{"window_size", 11U}, {"poly_order", 3U}, {"deriv_order", 1U}}).has_value()); // first derivative
        filter.start();

        auto output = filter.processOne(input);
        expect(eq(output.signal_values.size(), N));

        // d/dx(x^2) = 2x, but with zero-phase the derivative should be approximately correct
        for (std::size_t i = 10UZ; i < N - 10UZ; ++i) {
            expect(std::isfinite(output.signal_values[i]));
        }
    };

    "boundary policy variations"_test = [] {
        constexpr std::size_t N = 20UZ;

        auto makeInput = [] {
            gr::DataSet<double> input;
            input.axis_names        = {"sample"};
            input.axis_units        = {""};
            input.axis_values       = {std::vector<double>(N)};
            input.signal_names      = {"test"};
            input.signal_quantities = {"amplitude"};
            input.signal_units      = {""};
            input.signal_values.resize(N);
            input.extents = {static_cast<std::int32_t>(N)};
            for (std::size_t i = 0UZ; i < N; ++i) {
                input.axis_values[0][i] = static_cast<double>(i);
                input.signal_values[i]  = std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 10.0);
            }
            return input;
        };

        "Reflect policy"_test = [&] {
            SavitzkyGolayDataSetFilter<double> filter;
            expect(filter.set({{"window_size", 7U}, {"boundary_policy", "reflect"}}).has_value());
            filter.start();

            auto output = filter.processOne(makeInput());
            expect(eq(output.signal_values.size(), N));
        };

        "Replicate policy"_test = [&] {
            SavitzkyGolayDataSetFilter<double> filter;
            expect(filter.set({{"window_size", 7U}, {"boundary_policy", "replicate"}}).has_value());
            filter.start();

            auto output = filter.processOne(makeInput());
            expect(eq(output.signal_values.size(), N));
        };
    };
};

namespace {
void printStats(std::string_view label, double noisyRms, double sgRms, double svdRms) { std::println(stderr, "[{}] noisy={:.4f}, SG={:.4f} ({:.1f}%), SVD={:.4f} ({:.1f}%)", label, noisyRms, sgRms, 100.0 * (1.0 - sgRms / noisyRms), svdRms, 100.0 * (1.0 - svdRms / noisyRms)); }

auto computeRms(const std::vector<double>& filtered, const std::vector<double>& clean, std::size_t skip, std::size_t delay) {
    double      rms   = 0.0;
    std::size_t count = 0UZ;
    for (std::size_t i = skip; i < filtered.size() - skip; ++i) {
        if (i >= delay) {
            rms += std::pow(filtered[i] - clean[i - delay], 2.0);
            ++count;
        }
    }
    return count > 0UZ ? std::sqrt(rms / static_cast<double>(count)) : 0.0;
}
} // namespace

const boost::ut::suite<"SG vs SVD comparison"> comparisonTests = [] {
    using namespace boost::ut;
    using namespace gr::graphs;
    using namespace gr::blocks::filter;

    constexpr std::size_t kChartWidth  = 160UZ;
    constexpr std::size_t kChartHeight = 50UZ;

    "sinusoid smoothing"_test = [] {
        constexpr std::size_t N = 400UZ;

        std::mt19937                     gen(42);
        std::normal_distribution<double> noise(0.0, 0.4);

        std::vector<double> xValues(N), clean(N), noisy(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            xValues[i] = static_cast<double>(i);
            clean[i]   = std::sin(2.0 * std::numbers::pi_v<double> * static_cast<double>(i) / 80.0);
            noisy[i]   = clean[i] + noise(gen);
        }

        SavitzkyGolayFilter<double> sgFilter;
        expect(sgFilter.set({{"window_size", 21U}, {"poly_order", 3U}}).has_value());
        sgFilter.start();

        SvdDenoiser<double> svdFilter;
        expect(svdFilter.set({{"window_size", 40U}, {"max_rank", 2U}, {"energy_fraction", 0.85}}).has_value());
        svdFilter.start();

        std::vector<double> sgFiltered(N), svdFiltered(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            sgFiltered[i]  = filterOne(sgFilter, noisy[i]);
            svdFiltered[i] = filterOne(svdFilter, noisy[i]);
        }

        constexpr std::size_t skipN    = 50UZ;
        double                noisyRms = computeRms(noisy, clean, skipN, 0UZ);
        double                sgRms    = computeRms(sgFiltered, clean, skipN, 10UZ);
        double                svdRms   = computeRms(svdFiltered, clean, skipN, 19UZ);

        printStats("sinusoid", noisyRms, sgRms, svdRms);

        ImChart<kChartWidth, kChartHeight> chart;
        expect(chart.draw(xValues, noisy, "noisy").has_value());
        expect(chart.draw(xValues, sgFiltered, "SG").has_value());
        expect(chart.draw(xValues, svdFiltered, "SVD").has_value());
        expect(chart.draw(xValues, clean, "clean").has_value());
        expect(chart.draw().has_value());

        expect(lt(sgRms, noisyRms)) << "SG reduces noise";
        expect(lt(svdRms, noisyRms)) << "SVD reduces noise";
    };

    "step response"_test = [] {
        constexpr std::size_t N = 200UZ;

        std::mt19937                     gen(123);
        std::normal_distribution<double> noise(0.0, 0.15);

        std::vector<double> xValues(N), clean(N), noisy(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            xValues[i] = static_cast<double>(i);
            clean[i]   = (i < N / 2UZ) ? 0.0 : 1.0;
            noisy[i]   = clean[i] + noise(gen);
        }

        SavitzkyGolayFilter<double> sgFilter;
        expect(sgFilter.set({{"window_size", 11U}, {"poly_order", 3U}}).has_value());
        sgFilter.start();

        SvdDenoiser<double> svdFilter;
        expect(svdFilter.set({{"window_size", 24U}, {"max_rank", 2U}, {"energy_fraction", 0.90}}).has_value());
        svdFilter.start();

        std::vector<double> sgFiltered(N), svdFiltered(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            sgFiltered[i]  = filterOne(sgFilter, noisy[i]);
            svdFiltered[i] = filterOne(svdFilter, noisy[i]);
        }

        ImChart<kChartWidth, kChartHeight> chart;
        expect(chart.draw(xValues, noisy, "noisy").has_value());
        expect(chart.draw(xValues, sgFiltered, "SG").has_value());
        expect(chart.draw(xValues, svdFiltered, "SVD").has_value());
        expect(chart.draw(xValues, clean, "clean").has_value());
        expect(chart.draw().has_value());
    };

    "Gaussian peak"_test = [] {
        constexpr std::size_t N      = 200UZ;
        constexpr std::size_t centre = 100UZ;
        constexpr double      sigma  = 15.0;

        std::mt19937                     gen(456);
        std::normal_distribution<double> noise(0.0, 0.15);

        std::vector<double> xValues(N), clean(N), noisy(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            xValues[i] = static_cast<double>(i);
            double x   = static_cast<double>(i) - static_cast<double>(centre);
            clean[i]   = std::exp(-x * x / (2.0 * sigma * sigma));
            noisy[i]   = clean[i] + noise(gen);
        }

        SavitzkyGolayFilter<double> sgFilter;
        expect(sgFilter.set({{"window_size", 15U}, {"poly_order", 3U}}).has_value());
        sgFilter.start();

        SvdDenoiser<double> svdFilter;
        expect(svdFilter.set({{"window_size", 32U}, {"max_rank", 3U}, {"energy_fraction", 0.95}}).has_value());
        svdFilter.start();

        std::vector<double> sgFiltered(N), svdFiltered(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            sgFiltered[i]  = filterOne(sgFilter, noisy[i]);
            svdFiltered[i] = filterOne(svdFilter, noisy[i]);
        }

        constexpr std::size_t skipN    = 40UZ;
        double                noisyRms = computeRms(noisy, clean, skipN, 0UZ);
        double                sgRms    = computeRms(sgFiltered, clean, skipN, 7UZ);
        double                svdRms   = computeRms(svdFiltered, clean, skipN, 15UZ);

        printStats("Gaussian", noisyRms, sgRms, svdRms);

        ImChart<kChartWidth, kChartHeight> chart;
        expect(chart.draw(xValues, noisy, "noisy").has_value());
        expect(chart.draw(xValues, sgFiltered, "SG").has_value());
        expect(chart.draw(xValues, svdFiltered, "SVD").has_value());
        expect(chart.draw(xValues, clean, "clean").has_value());
        expect(chart.draw().has_value());

        expect(lt(sgRms, noisyRms)) << "SG reduces noise";
        expect(lt(svdRms, noisyRms)) << "SVD reduces noise";
    };

    "chirp signal"_test = [] {
        constexpr std::size_t N    = 500UZ;
        constexpr double      fMin = 0.005;
        constexpr double      fMax = 0.05;

        std::mt19937                     gen(789);
        std::normal_distribution<double> noise(0.0, 0.3);

        std::vector<double> xValues(N), clean(N), noisy(N);
        double              phase = 0.0;
        for (std::size_t i = 0UZ; i < N; ++i) {
            xValues[i]  = static_cast<double>(i);
            double t    = static_cast<double>(i) / static_cast<double>(N);
            double freq = fMin + (fMax - fMin) * t * t;
            clean[i]    = std::sin(phase);
            noisy[i]    = clean[i] + noise(gen);
            phase += 2.0 * std::numbers::pi_v<double> * freq;
        }

        SavitzkyGolayFilter<double> sgFilter;
        expect(sgFilter.set({{"window_size", 15U}, {"poly_order", 4U}}).has_value());
        sgFilter.start();

        SvdDenoiser<double> svdFilter;
        expect(svdFilter.set({{"window_size", 48U}, {"max_rank", 3U}, {"energy_fraction", 0.85}}).has_value());
        svdFilter.start();

        std::vector<double> sgFiltered(N), svdFiltered(N);
        for (std::size_t i = 0UZ; i < N; ++i) {
            sgFiltered[i]  = filterOne(sgFilter, noisy[i]);
            svdFiltered[i] = filterOne(svdFilter, noisy[i]);
        }

        constexpr std::size_t skipN    = 60UZ;
        double                noisyRms = computeRms(noisy, clean, skipN, 0UZ);
        double                sgRms    = computeRms(sgFiltered, clean, skipN, 7UZ);
        double                svdRms   = computeRms(svdFiltered, clean, skipN, 23UZ);

        printStats("chirp", noisyRms, sgRms, svdRms);

        ImChart<kChartWidth, kChartHeight> chart;
        expect(chart.draw(xValues, noisy, "noisy").has_value());
        expect(chart.draw(xValues, sgFiltered, "SG").has_value());
        expect(chart.draw(xValues, svdFiltered, "SVD").has_value());
        expect(chart.draw(xValues, clean, "clean").has_value());
        expect(chart.draw().has_value());

        expect(lt(sgRms, noisyRms)) << "SG reduces noise";
        expect(lt(svdRms, noisyRms)) << "SVD reduces noise";
    };
};

const boost::ut::suite<"SavitzkyGolayFilter tag placement"> sgTagPlacementTests = [] {
    using namespace boost::ut;
    using namespace gr::blocks::filter;
    using namespace gr::blocks::testing;

    "a tag leaves on the output whose fit is evaluated at its input, an even window included"_test = [] {
        // The fit sits at index (W-1)/2 of the window, counted from the oldest sample. The output lags by W-1-(W-1)/2,
        // which is 5 for a window of 10 and for 11, and 0 in the causal alignment. The impulse the source puts under
        // the tag peaks there.
        constexpr gr::Size_t  kSamples = 200U;
        constexpr std::size_t kAt      = 50UZ;
        struct Case {
            gr::Size_t  window;
            bool        causal;
            std::size_t lag;
        };
        for (const Case& c : {Case{11U, false, 5UZ}, Case{10U, false, 5UZ}, Case{10U, true, 0UZ}}) {
            gr::Graph graph;
            auto&     source = graph.emplaceBlock<TagSource<float, ProcessFunction::USE_PROCESS_BULK>>({{"n_samples_max", kSamples}, {"mark_tag", true}});
            source._tags.emplace_back(kAt, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_NAME.key()}, std::string("impulse")}});
            source._tags.emplace_back(kSamples - 1UZ, gr::property_map{{gr::property_map::key_type{gr::tag::TRIGGER_META_INFO.key()}, std::string("last")}, {gr::property_map::key_type{gr::tag::TX_EOB.key()}, true}});
            gr::property_map settings{{"window_size", c.window}, {"poly_order", gr::Size_t{2}}};
            if (c.causal) {
                settings.insert_or_assign(gr::property_map::key_type{"alignment"}, std::string("causal"));
            }
            auto& block = graph.emplaceBlock<SavitzkyGolayFilter<float>>(std::move(settings));
            auto  sinks = gr::blocks::filter::testing::connectEndSinks<float>(graph, block);
            expect(graph.connect<"out", "in">(source, block).has_value());
            expect(fatal(sinks.has_value()));
            gr::scheduler::Simple<> scheduler;
            expect(scheduler.exchange(std::move(graph)).has_value());
            expect(scheduler.runAndWait().has_value());

            const std::string label = std::format("W = {} {}", c.window, c.causal ? "causal" : "centered");
            expect(that % (sinks->end.offsetsOf(gr::tag::TRIGGER_NAME.key()) == std::vector<std::size_t>{kAt + c.lag})) << label << ": the tag on the lagged output";
            const auto head = std::span<const float>(sinks->end._samples).first(2UZ * kAt);
            expect(eq(static_cast<std::size_t>(std::ranges::max_element(head) - head.begin()), kAt + c.lag)) << label << ": the impulse peaks on that output";
            if (c.lag == 0UZ) { // the causal fit makes an output for the last input, which carries its tags
                expect(eq(sinks->end._samples.size(), std::size_t{kSamples})) << label << ": every output, and none past the last input";
                expect(that % (sinks->end.offsetsOf(gr::tag::TRIGGER_META_INFO.key()) == std::vector<std::size_t>{kSamples - 1UZ})) << label << ": the tag on the last input on the last output";
                expect(that % (gr::blocks::filter::testing::offsetsOf(sinks->samples._tags, gr::tag::TX_EOB.key()) == std::vector<std::size_t>{kSamples - 1UZ})) << label << ": the burst end tag on the last sample, whatever keys the core forwards";
            } else {
                gr::blocks::filter::testing::expectAtStreamEnd(*sinks, kSamples, {gr::tag::TRIGGER_META_INFO.key(), gr::tag::TX_EOB.key()}, label);
            }
        }
    };
};

int main() { /* tests are automatically registered and run */ }
