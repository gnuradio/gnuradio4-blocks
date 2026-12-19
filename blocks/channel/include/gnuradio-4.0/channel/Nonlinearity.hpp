#ifndef GNURADIO_CHANNEL_NONLINEARITY_HPP
#define GNURADIO_CHANNEL_NONLINEARITY_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/BlockRegistry.hpp>
#include <gnuradio-4.0/Port.hpp>
#include <gnuradio-4.0/annotated.hpp>
#include <gnuradio-4.0/meta/simd.hpp>
#include <gnuradio-4.0/meta/simd_math.hpp>

namespace gr::blocks::channel {

enum class NonlinearityModel : int {
    rapp,  ///< solid-state amplifier: soft envelope limiting, no AM/PM
    saleh, ///< traveling-wave tube: envelope compression with an amplitude-dependent phase shift
};

GR_REGISTER_BLOCK(gr::blocks::channel::Nonlinearity, [T], [std::complex<float>])

/**
 * @brief Memoryless power-amplifier nonlinearity, Rapp or Saleh.
 *
 * Rapp (SSPA), phase untouched:
 *
 *     A_out = A / (1 + (A/A_sat)^(2p))^(1/(2p))
 *
 * Saleh (TWTA), which compresses the envelope and rotates by an amount that depends on it:
 *
 *     AM/AM = alpha_a*A / (1 + beta_a*A^2)      AM/PM = alpha_p*A^2 / (1 + beta_p*A^2)   [rad]
 *
 * Both are closed forms, so the equation is the oracle: QA checks the block against it at a table of
 * amplitudes. `input_backoff_db` pre-scales the input so an operating point states itself.
 *
 * The block drops the `phase_est` tag key. The Saleh AM/PM conversion rotates the carrier by an amount that depends on
 * the envelope.
 */
template<typename T>
requires std::is_same_v<T, std::complex<float>>
struct Nonlinearity : gr::Block<Nonlinearity<T>, gr::DroppedTagKeys<"phase_est">> {
    using Description = Doc<R""(
@brief Memoryless amplifier nonlinearity (Rapp SSPA or Saleh TWTA).

Acts on the envelope only, so it is stateless and chunk safe by construction. `saturation` is in the same
units as the input amplitude; `input_backoff_db` pre-scales so an operating point can be stated directly.

rapp models a solid-state amplifier and saleh a traveling-wave tube with AM/PM. A positive `input_backoff_db` backs the
drive off; a larger `smoothness` is a harder limit.
)"">;

    PortIn<T>  in;
    PortOut<T> out;

    struct Settings {
        Annotated<NonlinearityModel, Visible, Doc<"amplifier model">>                   model            = NonlinearityModel::rapp;
        Annotated<double, Visible, Unit<"dB">, Doc<"input backoff">>                    input_backoff_db = 0.0;
        Annotated<double, Visible, Doc<"Rapp saturation amplitude">, Limits<Over<0.0>>> saturation       = 1.0;
        Annotated<double, Visible, Doc<"Rapp knee sharpness">, Limits<Over<0.0>>>       smoothness       = 2.0;
        Annotated<double, Visible, Doc<"Saleh AM/AM numerator">>                        saleh_alpha_a    = 2.1587;
        Annotated<double, Visible, Doc<"Saleh AM/AM denominator">>                      saleh_beta_a     = 1.1517;
        Annotated<double, Visible, Unit<"rad">, Doc<"Saleh AM/PM numerator">>           saleh_alpha_p    = 4.0033;
        Annotated<double, Visible, Doc<"Saleh AM/PM denominator">>                      saleh_beta_p     = 9.1040;

        GR_MAKE_REFLECTABLE(Settings, model, input_backoff_db, saturation, smoothness, saleh_alpha_a, saleh_beta_a, saleh_alpha_p, saleh_beta_p);
    } settings;

    GR_MAKE_REFLECTABLE(Nonlinearity, in, out, settings);

    double _drive{};

    void applySettings(const Settings& s) { _drive = std::pow(10., -s.input_backoff_db / 20.); }

    /// The model's own equation, exposed so QA and consumers read the same curve the block runs.
    [[nodiscard]] std::complex<double> transferAt(double amplitude) const noexcept {
        const double driven = amplitude * _drive;
        if (driven == 0.) {
            return {0., 0.};
        }
        if (settings.model == NonlinearityModel::rapp) {
            const double ratio = std::pow(driven / settings.saturation, 2. * settings.smoothness);
            return {driven / std::pow(1. + ratio, 1. / (2. * settings.smoothness)), 0.};
        }
        const double squared = driven * driven;
        return {settings.saleh_alpha_a * driven / (1. + settings.saleh_beta_a * squared), settings.saleh_alpha_p * squared / (1. + settings.saleh_beta_p * squared)};
    }

    /// Applies the curve a tile of 256 samples at a time. The parts go into two float arrays, zero past the last
    /// sample, and each sample's gain and Saleh rotation are computed on `native_simd<float>` lanes. The gain is
    /// transferAt's curve divided by the envelope, with the envelope canceled in each expression. A lane outside the
    /// range where the float form holds to the double curve takes the double form, referenceSample(), and so does every
    /// sample of a call whose settings leave that range. Both of Rapp's powers take a base no larger than one.
    [[nodiscard]] work::Status processBulk(std::span<const T> input, std::span<T> output) const noexcept {
        const std::size_t nSamples = std::min(input.size(), output.size());
        const auto        drive    = static_cast<float>(_drive);
        // a drive within 2^-20 and 2^20 keeps every float product of the gain normal
        const bool driveInRange = _drive >= 0x1p-20 && _drive <= 0x1p20;
        if (settings.model == NonlinearityModel::rapp) {
            // With r = A * drive / A_sat, the gain on x is drive / (1 + r^(2p))^(1/(2p)). For r > 1 it is
            // drive / r / (1 + r^(-2p))^(1/(2p)): rec = 1 / max(r, 1) gives both forms, and min(r, rec) the base.
            const auto overSaturation = static_cast<float>(_drive / settings.saturation);
            const auto exponent       = static_cast<float>(2. * settings.smoothness);
            const auto root           = static_cast<float>(-1. / (2. * settings.smoothness));
            // Below a smoothness of 0.25 the float powers lose digits. The double curve's power overflows past
            // r = 2^(1000 / (2p)), and the float form holds r to 2^100; above a smoothness of 1e6 the float rounding
            // of that limit passes the overflow.
            const auto rLimit = static_cast<float>(std::min(0x1p100, std::exp2(1000. / (2. * settings.smoothness))));
            if (!(driveInRange && settings.smoothness >= 0.25 && settings.smoothness <= 1e6 && std::isnormal(overSaturation) && std::isfinite(exponent))) {
                referenceSamples(input, output, nSamples);
                return work::Status::OK;
            }
            applyTiles(input, output, nSamples, [=](Lanes& re, Lanes& im) {
                // hypot() of the unscaled parts of a subnormal sample is itself subnormal and loses digits
                const Lanes r    = gr::meta::hypot(re * overSaturation, im * overSaturation);
                const Lanes rec  = Lanes(1.f) / vir::stdx::max(r, Lanes(1.f));
                const Lanes knee = gr::meta::pow(vir::stdx::min(r, rec), Lanes(exponent));
                const Lanes gain = rec * (drive * gr::meta::pow(Lanes(1.f) + knee, Lanes(root)));
                re *= gain;
                im *= gain;
                return r <= rLimit;
            });
        } else {
            const auto alphaA = static_cast<float>(settings.saleh_alpha_a * _drive);
            const auto betaA  = static_cast<float>(settings.saleh_beta_a);
            const auto alphaP = static_cast<float>(settings.saleh_alpha_p);
            const auto betaP  = static_cast<float>(settings.saleh_beta_p);
            // a negative beta puts a pole on the curve, and near the pole the float form leaves the double curve
            if (!(driveInRange && std::isfinite(alphaA) && betaA >= 0.f && betaP >= 0.f && (alphaP == 0.f || std::isnormal(alphaP)) && (betaA == 0.f || std::isnormal(betaA)) && (betaP == 0.f || std::isnormal(betaP)))) {
                referenceSamples(input, output, nSamples);
                return work::Status::OK;
            }
            // The driven square is the sum of the squared driven parts. It is normal wherever the driven envelope is at
            // least 2^-63. Below that its subnormal rounding moves the curve by its coefficient times a few 2^-149,
            // under a float epsilon of the curve while no coefficient passes 2^100. With a larger coefficient such a
            // lane takes the double form.
            const float smallestSquare = std::max({betaA, alphaP, betaP}) <= 0x1p100f ? 0.f : std::numeric_limits<float>::min();
            applyTiles(input, output, nSamples, [=](Lanes& re, Lanes& im) {
                const Lanes drivenRe = re * drive;
                const Lanes drivenIm = im * drive;
                const Lanes squared  = drivenRe * drivenRe + drivenIm * drivenIm;
                const Lanes gain     = alphaA / (Lanes(1.f) + betaA * squared);
                const Lanes turnDen  = Lanes(1.f) + betaP * squared;
                const Lanes turn     = alphaP * squared / turnDen;
                const Lanes c        = gain * gr::meta::cos(turn);
                const Lanes s        = gain * gr::meta::sin(turn);
                const Lanes outRe    = re * c - im * s;
                im                   = re * s + im * c;
                re                   = outRe;
                // The float turn's rounding keeps the output within three float epsilons of the curve to 2 rad and
                // passes four between 2 and 4; half a radian leaves a margin. A gain below 2^-126 is subnormal and
                // loses digits, and 2^-100 leaves a margin there too.
                return vir::stdx::abs(turn) <= kTurnLimit && vir::stdx::abs(gain) >= 0x1p-100f && turnDen <= Lanes(std::numeric_limits<float>::max()) && squared >= smallestSquare;
            });
        }
        return work::Status::OK;
    }

private:
    using Lanes                             = vir::stdx::native_simd<float>;
    static constexpr std::size_t kTile      = 256UZ;
    static constexpr float       kTurnLimit = 0.5f;

    /// The curve for one sample in double, from transferAt.
    [[nodiscard]] T referenceSample(T sample) const noexcept {
        const double amplitude = std::hypot(static_cast<double>(sample.real()), static_cast<double>(sample.imag()));
        if (amplitude == 0.) {
            return T(0.f, 0.f); // a zero envelope has no phase to preserve, and passes through exactly
        }
        const std::complex<double> response = transferAt(amplitude);
        const double               gain     = response.real() / amplitude;
        if (response.imag() == 0.) {
            return T(static_cast<float>(static_cast<double>(sample.real()) * gain), static_cast<float>(static_cast<double>(sample.imag()) * gain));
        }
        const std::complex<double> rotated = std::polar(gain, response.imag()) * std::complex<double>(sample);
        return T(static_cast<float>(rotated.real()), static_cast<float>(rotated.imag()));
    }

    void referenceSamples(std::span<const T> input, std::span<T> output, std::size_t nSamples) const noexcept {
        for (std::size_t i = 0UZ; i < nSamples; ++i) {
            output[i] = referenceSample(input[i]);
        }
    }

    /// Runs apply over the lanes of each tile. apply returns the lanes its float form holds for; any other lane takes
    /// referenceSample(), and so does a lane with a non-finite output or a nonzero output below 2^-124 in both parts,
    /// whose subnormal products can pass four float epsilons.
    template<typename Apply>
    void applyTiles(std::span<const T> input, std::span<T> output, std::size_t nSamples, Apply apply) const noexcept {
        constexpr std::size_t kWidth = Lanes::size();
        static_assert(kTile % kWidth == 0UZ);
        alignas(64) std::array<float, kTile> re;
        alignas(64) std::array<float, kTile> im;
        for (std::size_t base = 0UZ; base < nSamples; base += kTile) {
            const std::size_t count  = std::min(kTile, nSamples - base);
            const std::size_t padded = (count + kWidth - 1UZ) / kWidth * kWidth;
            for (std::size_t i = 0UZ; i < count; ++i) {
                re[i] = input[base + i].real();
                im[i] = input[base + i].imag();
            }
            std::fill(re.begin() + static_cast<std::ptrdiff_t>(count), re.begin() + static_cast<std::ptrdiff_t>(padded), 0.f); // silence, valid for any settings
            std::fill(im.begin() + static_cast<std::ptrdiff_t>(count), im.begin() + static_cast<std::ptrdiff_t>(padded), 0.f);
            for (std::size_t i = 0UZ; i < padded; i += kWidth) {
                Lanes       x(re.data() + i, vir::stdx::element_aligned);
                Lanes       y(im.data() + i, vir::stdx::element_aligned);
                const auto  silent = x == Lanes(0.f) && y == Lanes(0.f);
                const auto  holds  = apply(x, y);
                const Lanes larger = vir::stdx::max(vir::stdx::abs(x), vir::stdx::abs(y));
                const auto  inForm = holds && larger <= Lanes(std::numeric_limits<float>::max()) && (larger >= Lanes(0x1p-124f) || silent);
                if (!vir::stdx::all_of(inForm)) {
                    for (std::size_t k = 0UZ; k < kWidth; ++k) {
                        if (!inForm[k]) {
                            const T sample = referenceSample(T(re[i + k], im[i + k]));
                            x[k]           = sample.real();
                            y[k]           = sample.imag();
                        }
                    }
                }
                x.copy_to(re.data() + i, vir::stdx::element_aligned);
                y.copy_to(im.data() + i, vir::stdx::element_aligned);
            }
            for (std::size_t i = 0UZ; i < count; ++i) {
                output[base + i] = T(re[i], im[i]);
            }
        }
    }
};

} // namespace gr::blocks::channel

#endif // GNURADIO_CHANNEL_NONLINEARITY_HPP
