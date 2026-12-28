#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <span>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gnuradio-4.0/channel/CarrierImpairments.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

namespace {

using C                 = std::complex<float>;
constexpr double kTwoPi = 2. * std::numbers::pi_v<double>;

template<typename Block>
[[nodiscard]] Block configured(gr::property_map settings) {
    Block block(std::move(settings));
    boost::ut::expect(block.check({}).has_value());
    return block;
}

[[nodiscard]] std::vector<C> tone(std::size_t n, double cyclesPerSample) {
    std::vector<C> x(n);
    for (std::size_t k = 0UZ; k < n; ++k) {
        const double phase = kTwoPi * cyclesPerSample * static_cast<double>(k);
        x[k]               = C(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    return x;
}

/// Mean frequency, in cycles per sample, from the average phase step across a span.
[[nodiscard]] double meanFrequency(std::span<const C> x) {
    std::complex<double> accumulated{0., 0.};
    for (std::size_t k = 1UZ; k < x.size(); ++k) {
        accumulated += std::complex<double>(x[k]) * std::conj(std::complex<double>(x[k - 1UZ]));
    }
    return std::arg(accumulated) / kTwoPi;
}

template<typename Block>
[[nodiscard]] std::vector<C> runChunked(Block& block, std::span<const C> input, std::size_t chunk) {
    std::vector<C> out(input.size());
    for (std::size_t i = 0UZ; i < input.size(); i += chunk) {
        const std::size_t n = std::min(chunk, input.size() - i);
        std::ignore         = block.processBulk(input.subspan(i, n), std::span<C>(out.data() + i, n));
    }
    return out;
}

} // namespace

const boost::ut::suite<"carrier impairments"> carrierTests = [] {
    using namespace boost::ut;
    using gr::blocks::channel::FrequencyOffset;
    using gr::blocks::channel::IqImbalance;
    using gr::blocks::channel::PhaseNoise;

    // the offset lands where it was asked to
    "a frequency offset moves the tone by exactly that much"_test = [] {
        constexpr std::size_t nSamples = 65536UZ;
        constexpr double      fs       = 1.0e6;
        const auto            input    = tone(nSamples, 0.01);

        for (const double offset : {-137000., 12345.}) {
            auto         block = configured<FrequencyOffset<C>>({{"sample_rate", static_cast<float>(fs)}, {"frequency_offset", offset}});
            const auto   out   = runChunked(block, std::span<const C>(input), nSamples);
            const double want  = 0.01 + offset / fs;
            expect(lt(std::abs(meanFrequency(out) - want), 1e-9)) << std::format("offset {} Hz: measured {:g} cyc/sample, wanted {:g}", offset, meanFrequency(out), want);
        }
    };

    // a settings change goes through the phasor's chirp-to-fixed handoff; the phase must run on from where the
    // sweep had put it, against the block's own schedule: the increment at stream sample m is
    // 2*pi*f0/fs + step*(m + 1/2) while drift is on, 2*pi*f0/fs while it is off
    "a settings change during a drift leaves the phase continuous"_test = [] {
        constexpr std::size_t kBefore = 600UZ;
        constexpr std::size_t kAfter  = 400UZ;
        constexpr double      fs      = 1.0e6;
        constexpr double      rate    = 5.0e6;
        constexpr double      f0      = 20000.;
        constexpr double      step    = kTwoPi * rate / (fs * fs);
        const std::vector<C>  input(kBefore + kAfter, C(1.f, 0.f));

        struct Change {
            const char*      name;
            gr::property_map settings;
            double           newOffset;
            double           newRate;
        };
        const std::vector<Change> changes{
            {"drift set to zero", {{"drift", 0.}}, f0, 0.},
            {"frequency_offset changed, drift kept", {{"frequency_offset", 45000.}}, 45000., rate},
        };
        for (const auto& change : changes) {
            auto           block = configured<FrequencyOffset<C>>({{"sample_rate", static_cast<float>(fs)}, {"frequency_offset", f0}, {"drift", rate}});
            std::vector<C> out(input.size());
            std::ignore = block.processBulk(std::span<const C>(input).first(kBefore), std::span<C>(out).first(kBefore));
            std::ignore = gr::testing::setAndApply(block, change.settings);
            std::ignore = block.processBulk(std::span<const C>(input).subspan(kBefore), std::span<C>(out).subspan(kBefore));

            double      phase   = 0.;
            double      worst   = 0.;
            std::size_t worstAt = 0UZ;
            for (std::size_t m = 0UZ; m < input.size(); ++m) {
                const double gap = std::abs(std::complex<double>(out[m]) - std::polar(1., phase));
                if (gap > worst) {
                    worst   = gap;
                    worstAt = m;
                }
                const bool   after = m >= kBefore;
                const double off   = after ? change.newOffset : f0;
                const double slope = after ? change.newRate : rate;
                phase += kTwoPi * off / fs + (slope == 0. ? 0. : step * (static_cast<double>(m) + 0.5));
            }
            expect(lt(worst, 5e-6)) << std::format("{}: the output is {:.3e} from the block's own schedule, worst at sample {}", change.name, worst, worstAt);
        }
    };

    "a frequency offset, phase offset or drift that is not finite is refused, naming that setting"_test = [] {
        auto block = configured<FrequencyOffset<C>>({{"sample_rate", 1.0e6f}, {"frequency_offset", 1.0e3}});
        for (const char* key : {"frequency_offset", "phase_offset", "drift"}) {
            const auto refused = block.set({{key, std::numeric_limits<double>::infinity()}});
            expect(fatal(!refused.has_value())) << key;
            expect(fatal(eq(refused.error().size(), 1UZ))) << key;
            expect(eq(refused.error()[0].key, std::string(key)));
        }
    };

    // The stated linewidth sets the variance of the walk's steps. The calls hold 4096 samples each, and a walk that
    // restarted at each call would add a jump per call to the variance.
    "phase noise walks with a step variance of 2 pi linewidth / fs across calls, and keeps the magnitude"_test = [] {
        constexpr std::size_t nSamples  = 100'000UZ;
        constexpr double      fs        = 1.0e6;
        constexpr double      linewidth = 1000.0;
        const std::vector<C>  input(nSamples, C(0.6f, -0.8f)); // of magnitude 1

        auto       block = configured<PhaseNoise<C>>({{"sample_rate", static_cast<float>(fs)}, {"linewidth", linewidth}, {"seed", std::uint64_t(5)}});
        const auto out   = runChunked(block, std::span<const C>(input), 4096UZ);

        // with a constant input the output phase IS the walk, so its increments are the steps
        double sumSquared = 0.;
        double worst      = 0.;
        for (std::size_t k = 1UZ; k < nSamples; ++k) {
            const auto step = std::complex<double>(out[k]) * std::conj(std::complex<double>(out[k - 1UZ]));
            sumSquared += std::arg(step) * std::arg(step);
            worst = std::max(worst, std::abs(static_cast<double>(std::norm(out[k])) - 1.));
        }
        const double measured = sumSquared / static_cast<double>(nSamples - 1UZ);
        const double expected = kTwoPi * linewidth / fs;
        expect(lt(std::abs(measured / expected - 1.), 0.03)) << std::format("measured {:g}, expected {:g}", measured, expected);
        expect(lt(worst, 1e-5)) << std::format("the rotation keeps the magnitude: {:g}", worst);

        auto off = configured<PhaseNoise<C>>({{"sample_rate", static_cast<float>(fs)}, {"linewidth", 0.0}});
        expect(runChunked(off, std::span<const C>(input), nSamples) == input) << "linewidth 0 copies the input";
    };

    // The gains on the signal and on its image are (1 + r)/2 and (1 - r)/2, with r = 10^(gain/20) * exp(j*phase).
    "the image power matches the closed-form image rejection"_test = [] {
        constexpr std::size_t nSamples = 65536UZ;
        constexpr double      cycles   = 0.05;
        const auto            input    = tone(nSamples, cycles);

        for (const auto& [gainDb, phase] : {std::pair{1.0, 0.05}, std::pair{-0.7, -0.03}}) {
            auto block = configured<IqImbalance<C>>({{"amplitude_imbalance_db", gainDb}, {"phase_imbalance", phase}});

            // measure the wanted and image lines by correlating against each
            std::complex<double> wanted{0., 0.}, image{0., 0.};
            for (std::size_t k = 0UZ; k < nSamples; ++k) {
                const std::complex<double> sample(block.processOne(input[k]));
                const double               angle = kTwoPi * cycles * static_cast<double>(k);
                wanted += sample * std::polar(1., -angle);
                image += sample * std::polar(1., angle);
            }
            const std::complex<double> ratio    = std::polar(std::pow(10., gainDb / 20.), phase);
            const double               expected = 10. * std::log10(std::norm(1. + ratio) / std::norm(1. - ratio));
            const double               measured = 10. * std::log10(std::norm(wanted) / std::norm(image));
            expect(lt(std::abs(measured - expected), 0.1)) << std::format("gain {} dB, phase {} rad: measured IRR {:.2f} dB, closed form {:.2f} dB", gainDb, phase, measured, expected);
            expect(lt(std::abs(block.imageRejectionDb() - expected), 0.1)) << std::format("gain {} dB, phase {} rad: the block reports {:.2f} dB, closed form {:.2f} dB", gainDb, phase, block.imageRejectionDb(), expected);
        }
    };
};

int main() { /* not needed for UT */ }
