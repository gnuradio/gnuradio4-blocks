#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <format>
#include <limits>
#include <numbers>
#include <print>
#include <span>
#include <string>
#include <tuple>
#include <vector>

#include <gnuradio-4.0/algorithm/rng/Xoshiro256pp.hpp>
#include <gnuradio-4.0/channel/Nonlinearity.hpp>
#include <gnuradio-4.0/channel/Quantizer.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>
#include <gnuradio-4.0/testing/NullSources.hpp>

#include "EstimateKeys.hpp"

namespace {

using C = std::complex<float>;

template<typename Block>
[[nodiscard]] Block configured(gr::property_map settings) {
    Block block(std::move(settings));
    boost::ut::expect(block.check({}).has_value());
    return block;
}

/// The block's samples for an input handed over in pieces of `chunk` samples, each piece one processBulk call.
template<typename Block, typename T>
[[nodiscard]] std::vector<T> processed(const Block& block, const std::vector<T>& input, std::size_t chunk) {
    std::vector<T> output(input.size());
    for (std::size_t first = 0UZ; first < input.size(); first += chunk) {
        const std::size_t count = std::min(chunk, input.size() - first);
        std::ignore             = block.processBulk(std::span<const T>(input).subspan(first, count), std::span<T>(output).subspan(first, count));
    }
    return output;
}

/// One sample through processBulk.
template<typename Block, typename T>
[[nodiscard]] T processed(const Block& block, T sample) {
    return processed(block, std::vector<T>{sample}, 1UZ).front();
}

/// The model's curve at one sample, computed in double from transferAt.
template<typename Block>
[[nodiscard]] std::complex<double> onCurve(const Block& block, C sample) {
    const std::complex<double> value(sample);
    const double               amplitude = std::abs(value);
    if (amplitude == 0.) {
        return {0., 0.};
    }
    const std::complex<double> response = block.transferAt(amplitude);
    return std::polar(response.real() / amplitude, response.imag()) * value;
}

} // namespace

const boost::ut::suite<"converter models"> converterTests = [] {
    using namespace boost::ut;
    using gr::blocks::channel::Nonlinearity;
    using gr::blocks::channel::Quantizer;

    // the closed form is the oracle, so the block is checked against the equation itself
    "Rapp reproduces its closed AM/AM curve and leaves phase alone"_test = [] {
        auto block = configured<Nonlinearity<C>>({{"model", "rapp"}, {"saturation", 1.0}, {"smoothness", 2.0}});

        for (const double amplitude : {0.01, 0.1, 0.5, 0.9, 1.0, 1.5, 4.0}) {
            constexpr double phase   = 0.7;
            const C          sample  = C(static_cast<float>(amplitude * std::cos(phase)), static_cast<float>(amplitude * std::sin(phase)));
            const C          got     = processed(block, sample);
            const double     ratio   = std::pow(amplitude / 1.0, 4.0); // (A/A_sat)^(2p), p = 2
            const double     wantAmp = amplitude / std::pow(1. + ratio, 0.25);

            expect(lt(std::abs(std::hypot(static_cast<double>(got.real()), static_cast<double>(got.imag())) - wantAmp), 1e-5)) //
                << std::format("Rapp amplitude at A={}", amplitude);
            expect(lt(std::abs(std::arg(std::complex<double>(got)) - phase), 1e-5)) //
                << std::format("Rapp must not rotate, A={}", amplitude);
        }
    };

    // well below saturation the amplifier is linear to the order the knee implies
    "Rapp is unity gain far below saturation"_test = [] {
        auto             block     = configured<Nonlinearity<C>>({{"model", "rapp"}, {"saturation", 1.0}, {"smoothness", 2.0}});
        constexpr double amplitude = 0.01;
        const C          got       = processed(block, C(static_cast<float>(amplitude), 0.f));
        // the leading error term is (A/A_sat)^(2p)/(2p) = 1e-8/4
        expect(lt(std::abs(static_cast<double>(got.real()) / amplitude - 1.), 1e-7)) << "Rapp must be linear far below saturation";
    };

    "Saleh reproduces both its AM/AM and AM/PM curves"_test = [] {
        constexpr double alphaA = 2.1587, betaA = 1.1517, alphaP = 4.0033, betaP = 9.1040;
        auto             block = configured<Nonlinearity<C>>({{"model", "saleh"}});

        for (const double amplitude : {0.05, 0.2, 0.5, 1.0, 2.0}) {
            const C      got      = processed(block, C(static_cast<float>(amplitude), 0.f));
            const double squared  = amplitude * amplitude;
            const double wantAmp  = alphaA * amplitude / (1. + betaA * squared);
            const double wantPhi  = alphaP * squared / (1. + betaP * squared);
            const auto   asDouble = std::complex<double>(got);

            expect(lt(std::abs(std::abs(asDouble) - wantAmp), 1e-5)) << std::format("Saleh AM/AM at A={}", amplitude);
            expect(lt(std::abs(std::arg(asDouble) - wantPhi), 1e-5)) << std::format("Saleh AM/PM at A={}", amplitude);
        }
    };

    "input backoff moves the operating point"_test = [] {
        // 20*log10(2), not the colloquial 6 dB: 6 dB is a factor of 0.50119, and asserting an exact halving
        // against it would be testing the rounding rather than the backoff
        const double halving  = 20. * std::log10(2.);
        auto         plain    = configured<Nonlinearity<C>>({{"model", "rapp"}, {"saturation", 1.0}});
        auto         backedIn = configured<Nonlinearity<C>>({{"model", "rapp"}, {"saturation", 1.0}, {"input_backoff_db", halving}});

        const C direct = processed(plain, C(0.5f, 0.f));
        const C backed = processed(backedIn, C(1.0f, 0.f));
        expect(lt(std::abs(static_cast<double>(direct.real()) - static_cast<double>(backed.real())), 1e-6)) << "backing the drive off by a factor of two must match driving at half the amplitude";
    };

    // The envelope runs over SIMD vectors a tile of 256 samples at a time. A stream that crosses a tile edge and ends
    // short of a whole vector gets the model's curve, computed in double, at every sample within a few float steps,
    // and a silent stretch stays silent.
    "the nonlinearity applies its curve to every sample, across a tile edge and in the tail"_test = [] {
        std::vector<C> input(515UZ); // two tiles and three samples
        for (std::size_t k = 0UZ; k < input.size(); ++k) {
            const double level = -40. + 50. * static_cast<double>(k) / static_cast<double>(input.size()); // dB re an amplitude of 1
            const double phase = 0.11 * static_cast<double>(k);
            input[k]           = std::polar(static_cast<float>(std::pow(10., level / 20.)), static_cast<float>(phase));
        }
        std::fill(input.begin() + 100, input.begin() + 120, C(0.f, 0.f)); // a pause in the signal
        for (const char* model : {"rapp", "saleh"}) {
            auto                 block  = configured<Nonlinearity<C>>({{"model", model}, {"input_backoff_db", 1.5}, {"saturation", 0.5}});
            const std::vector<C> output = processed(block, input, input.size());
            std::size_t          wrong  = 0UZ;
            for (std::size_t k = 0UZ; k < input.size(); ++k) {
                const std::complex<double> want  = onCurve(block, input[k]);
                const double               error = std::abs(std::complex<double>(output[k]) - want);
                wrong += !(error <= 4. * static_cast<double>(std::numeric_limits<float>::epsilon()) * std::abs(want));
            }
            expect(eq(wrong, 0UZ)) << std::format("{}: samples off the curve", model);
        }
    };

    // The output follows the curve computed in double far past saturation, at the ends of the float range, at a
    // smoothness of billions, and for a tiny sample driven by a million into a Saleh curve of beta_a 1e38.
    "the nonlinearity follows its curve from tiny samples up to the largest finite float"_test = [] {
        struct Point {
            gr::property_map settings;
            C                sample;
        };
        constexpr float          kMax   = std::numeric_limits<float>::max();
        const gr::property_map   steep  = {{"model", "saleh"}, {"input_backoff_db", -120.0}, {"saleh_alpha_a", 1.0}, {"saleh_beta_a", 1e38}, {"saleh_alpha_p", 0.0}, {"saleh_beta_p", 0.0}};
        const std::vector<Point> points = {Point{steep, C(1e-24f, 0.f)}, Point{{{"model", "saleh"}, {"saleh_beta_a", 0.0}}, C(7e18f, 0.f)}, Point{{{"model", "saleh"}, {"saleh_beta_a", 0.0}}, C(1e20f, 0.f)}, Point{{{"model", "rapp"}}, C(kMax, kMax)}, Point{{{"model", "rapp"}, {"smoothness", 5e9}}, C(std::nextafter(1.f, 2.f), 0.f)}};
        std::size_t              wrong  = 0UZ;
        std::string              off;
        for (const auto& [settings, sample] : points) {
            auto                       block = configured<Nonlinearity<C>>(settings);
            const C                    got   = processed(block, sample);
            const std::complex<double> want  = onCurve(block, sample);
            const double               error = std::abs(std::complex<double>(got) - want);
            if (!(error <= 4. * static_cast<double>(std::numeric_limits<float>::epsilon()) * std::abs(want))) {
                ++wrong;
                off += std::format(" ({}, {}) gives ({}, {}), the curve ({}, {});", sample.real(), sample.imag(), got.real(), got.imag(), want.real(), want.imag());
            }
        }
        expect(eq(wrong, 0UZ)) << "samples off the curve:" << off;
    };

    "nonlinearity refuses a non-positive saturation or smoothness"_test = [] {
        expect(gr::testing::initRefused<Nonlinearity<C>>({{"saturation", 0.0}}));
        expect(gr::testing::initRefused<Nonlinearity<C>>({{"smoothness", -1.0}}));
        expect(!gr::testing::initRefused<Nonlinearity<C>>({{"model", std::string("saleh")}, {"saleh_alpha_a", 2.0}, {"saleh_beta_a", 1.0}, {"saleh_alpha_p", 4.0}, {"saleh_beta_p", 9.0}})) << "the Saleh coefficients are taken";
    };

    // split in two because the textbook SQNR formula and the property it rests on are not the
    // same claim. The property is that the quantization error power is delta^2/12, which holds exactly, at
    // every word length, for an input that visits the codes evenly.
    "quantizer error power is delta squared over twelve"_test = [] {
        constexpr std::size_t nSamples = 500'000UZ;
        for (const gr::Size_t bits : {8U, 12U, 16U}) {
            auto                  block = configured<Quantizer<float>>({{"bits", bits}, {"full_scale", 1.0}});
            gr::rng::Xoshiro256pp rng(0x51F0u);

            std::vector<float> values(nSamples);
            for (float& value : values) {
                value = static_cast<float>(0.9 * rng.uniformM11<double>());
            }
            const std::vector<float> quantized = processed(block, values, nSamples);

            double errorPower = 0.;
            for (std::size_t k = 0UZ; k < nSamples; ++k) {
                const double error = static_cast<double>(quantized[k]) - static_cast<double>(values[k]);
                errorPower += error * error;
            }
            errorPower /= static_cast<double>(nSamples);

            const double delta    = std::pow(2., 1. - static_cast<double>(bits));
            const double expected = delta * delta / 12.;
            expect(lt(std::abs(errorPower / expected - 1.), 0.01)) << std::format("{} bits: error power {:g}, expected {:g}", bits, errorPower, expected);
        }
    };

    // The formula 6.02*B + 1.76 additionally assumes the error is uncorrelated with the signal, which a sine
    // satisfies only once it has plenty of codes to cross. A 0.9-of-full-scale sine sits within 0.15 dB of the
    // ideal at 12 and 16 bits, and 1.5 dB under it at 8, where 115 levels leave the error correlated with the
    // waveform and lift its power to 1.147 times delta^2/12. That is a property of quantizing a sine at this
    // depth, so each figure is pinned rather than derived, and a change in any of them is a real change.
    "quantizer SQNR on a sine, where the formula's assumptions hold and where they do not"_test = [] {
        constexpr std::size_t nSamples  = 200'000UZ;
        constexpr double      amplitude = 0.9;

        for (const auto& [bits, expectedDb, tolerance] : std::vector<std::tuple<gr::Size_t, double, double>>{{8U, 48.4, 0.2}, {12U, 73.09, 0.2}, {16U, 97.18, 0.2}}) {
            auto block = configured<Quantizer<float>>({{"bits", bits}, {"full_scale", 1.0}});

            std::vector<float> values(nSamples);
            for (std::size_t k = 0UZ; k < nSamples; ++k) {
                const double phase = 2. * std::numbers::pi_v<double> * 0.0123456789 * static_cast<double>(k);
                values[k]          = static_cast<float>(amplitude * std::sin(phase));
            }
            const std::vector<float> quantized = processed(block, values, nSamples);

            double signalPower = 0., errorPower = 0.;
            for (std::size_t k = 0UZ; k < nSamples; ++k) {
                const double error = static_cast<double>(quantized[k]) - static_cast<double>(values[k]);
                signalPower += static_cast<double>(values[k]) * static_cast<double>(values[k]);
                errorPower += error * error;
            }
            const double delta    = std::pow(2., 1. - static_cast<double>(bits));
            const double measured = 10. * std::log10(signalPower / errorPower);
            const double ideal    = 10. * std::log10((amplitude * amplitude / 2.) / (delta * delta / 12.));
            std::println("Quantizer {:2} bits: sine SQNR {:.2f} dB (delta^2/12 ideal {:.2f}, full-scale textbook {:.2f})", bits, measured, ideal, 6.02 * static_cast<double>(bits) + 1.76);
            expect(lt(std::abs(measured - expectedDb), tolerance)) << std::format("{} bits: measured {:.2f} dB, expected {:.2f}", bits, measured, expectedDb);
        }
    };

    // an already quantized value must land back on the same code
    "quantizing twice equals quantizing once"_test = [] {
        auto           block = configured<Quantizer<C>>({{"bits", gr::Size_t(10)}, {"full_scale", 1.0}});
        std::vector<C> values(1000UZ);
        for (std::size_t k = 0UZ; k < values.size(); ++k) {
            values[k] = C(static_cast<float>(std::sin(0.017 * static_cast<double>(k))), static_cast<float>(std::cos(0.013 * static_cast<double>(k))));
        }
        const std::vector<C> once = processed(block, values, values.size());
        expect(that % (processed(block, once, once.size()) == once)) << "quantizing the quantized values changes none";
    };

    // The code is the only right answer, so each part is compared exactly with the definition. The input is a finer
    // grid, as a 12-bit converter's samples requantized to 8 bits: it runs across the whole range and past both rails,
    // and every sixteenth value lies on a half step, where the rounding a half away from zero decides the code. One
    // call of 4801 samples runs the vector loop and the parts past the last whole vector.
    "every part lands on its code, inside the range, at the rails and beyond them"_test = [] {
        constexpr gr::Size_t kBits      = 8U;
        constexpr double     kFullScale = 1.0;
        constexpr double     kDelta     = kFullScale / 128.;
        std::vector<float>   parts;
        for (int k = -2400; k <= 2400; ++k) { // 150 codes either side of zero, in steps of a sixteenth of a code
            parts.push_back(static_cast<float>(static_cast<double>(k) * kDelta / 16.));
        }
        const auto code = [](float part) { return static_cast<float>(std::clamp(std::round(static_cast<double>(part) / kDelta), -128., 127.) * kDelta); };

        auto                     real = configured<Quantizer<float>>({{"bits", kBits}, {"full_scale", kFullScale}});
        const std::vector<float> got  = processed(real, parts, parts.size());
        std::vector<C>           pairs;
        for (std::size_t k = 0UZ; k < parts.size(); ++k) {
            pairs.emplace_back(parts[k], parts[parts.size() - 1UZ - k]);
        }
        auto                 complexBlock = configured<Quantizer<C>>({{"bits", kBits}, {"full_scale", kFullScale}});
        const std::vector<C> gotPairs     = processed(complexBlock, pairs, pairs.size());

        std::size_t wrong = 0UZ;
        for (std::size_t k = 0UZ; k < parts.size(); ++k) {
            wrong += got[k] != code(parts[k]);
            wrong += gotPairs[k].real() != code(pairs[k].real()) || gotPairs[k].imag() != code(pairs[k].imag());
        }
        expect(eq(wrong, 0UZ)) << "parts off their code";
    };

    "quantizer refuses an unusable word length or scale"_test = [] {
        expect(gr::testing::initRefused<Quantizer<float>>({{"bits", gr::Size_t(1)}}));
        expect(gr::testing::initRefused<Quantizer<float>>({{"bits", gr::Size_t(25)}}));
        expect(gr::testing::initRefused<Quantizer<float>>({{"full_scale", 0.0}}));
    };

    "the nonlinearity drops phase_est and forwards an unrelated key"_test = [] {
        using gr::blocks::channel::test::keysCrossing;
        using gr::blocks::channel::test::keysOtherThan;

        expect(keysCrossing<gr::blocks::testing::Copy<C>>() == keysOtherThan({})) << "every test key crosses a block that drops none";
        expect(keysCrossing<Nonlinearity<C>>({{"model", "saleh"}}) == keysOtherThan({"phase_est"}));
    };
};

int main() { /* not needed for UT */ }
