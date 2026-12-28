#include <boost/ut.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <format>
#include <limits>
#include <span>
#include <tuple>
#include <vector>

#include <gnuradio-4.0/algorithm/rng/Xoshiro256pp.hpp>
#include <gnuradio-4.0/channel/Nonlinearity.hpp>
#include <gnuradio-4.0/channel/Quantizer.hpp>

namespace {

using C = std::complex<float>;

template<typename Block>
[[nodiscard]] Block configured(gr::property_map settings) {
    Block block(std::move(settings));
    boost::ut::expect(block.check({}).has_value());
    return block;
}

template<typename Block, typename T>
[[nodiscard]] std::vector<T> processed(const Block& block, const std::vector<T>& input) {
    std::vector<T> output(input.size());
    std::ignore = block.processBulk(std::span<const T>(input), std::span<T>(output));
    return output;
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
            auto                 block  = configured<Nonlinearity<C>>({{"model", model}, {"input_backoff_db", 1.5}, {"saturation", 0.5}, {"smoothness", 3.0}});
            const std::vector<C> output = processed(block, input);
            std::size_t          wrong  = 0UZ;
            for (std::size_t k = 0UZ; k < input.size(); ++k) {
                const std::complex<double> want  = onCurve(block, input[k]);
                const double               error = std::abs(std::complex<double>(output[k]) - want);
                wrong += !(error <= 4. * static_cast<double>(std::numeric_limits<float>::epsilon()) * std::abs(want));
            }
            expect(eq(wrong, 0UZ)) << std::format("{}: samples off the curve", model);
        }
    };

    // The property the textbook SQNR rests on, for an input that visits the codes evenly. The bound is five standard
    // deviations of the estimate.
    "quantizer error power is delta squared over twelve"_test = [] {
        constexpr std::size_t nSamples = 100'000UZ;
        constexpr double      delta    = 1. / 128.; // 8 bits over a full scale of 1
        auto                  block    = configured<Quantizer<float>>({{"bits", gr::Size_t{8U}}, {"full_scale", 1.0}});
        gr::rng::Xoshiro256pp rng(0x51F0u);

        std::vector<float> values(nSamples);
        for (float& value : values) {
            value = static_cast<float>(0.9 * rng.uniformM11<double>());
        }
        const std::vector<float> quantized = processed(block, values);

        double errorPower = 0.;
        for (std::size_t k = 0UZ; k < nSamples; ++k) {
            const double error = static_cast<double>(quantized[k]) - static_cast<double>(values[k]);
            errorPower += error * error;
        }
        errorPower /= static_cast<double>(nSamples);
        expect(lt(std::abs(errorPower / (delta * delta / 12.) - 1.), 0.015)) << std::format("error power {:g}, expected {:g}", errorPower, delta * delta / 12.);
    };

    // The code is the only right answer, so each part is compared exactly with the definition. The input runs across
    // the whole range and past both rails in quarters of a code. Every fourth value lies on a half step, where the
    // rounding a half away from zero decides the code. The 1203 real parts run the vector loop and leave one part past
    // the last whole vector of two lanes, or three past one of four or eight lanes. The last part lies on a half step.
    "every part lands on its code, inside the range, at the rails and beyond them"_test = [] {
        constexpr double   kDelta = 1. / 128.; // 8 bits over a full scale of 1
        std::vector<float> parts;
        for (int k = -600; k <= 600; ++k) { // 150 codes either side of zero
            parts.push_back(static_cast<float>(static_cast<double>(k) * kDelta / 4.));
        }
        parts.push_back(0.f);
        parts.push_back(static_cast<float>(kDelta / 2.));
        std::vector<C> pairs;
        for (std::size_t k = 0UZ; k < parts.size(); ++k) {
            pairs.emplace_back(parts[k], parts[parts.size() - 1UZ - k]);
        }
        const auto           code  = [](float part) { return static_cast<float>(std::clamp(std::round(static_cast<double>(part) / kDelta), -128., 127.) * kDelta); };
        auto                 block = configured<Quantizer<C>>({{"bits", gr::Size_t{8U}}, {"full_scale", 1.0}});
        const std::vector<C> got   = processed(block, pairs);

        auto                     real    = configured<Quantizer<float>>({{"bits", gr::Size_t{8U}}, {"full_scale", 1.0}});
        const std::vector<float> gotReal = processed(real, parts);

        std::size_t wrong = 0UZ;
        for (std::size_t k = 0UZ; k < pairs.size(); ++k) {
            wrong += gotReal[k] != code(parts[k]);
            wrong += got[k].real() != code(pairs[k].real()) || got[k].imag() != code(pairs[k].imag());
        }
        expect(eq(wrong, 0UZ)) << "samples off their code";
    };
};

int main() { /* not needed for UT */ }
