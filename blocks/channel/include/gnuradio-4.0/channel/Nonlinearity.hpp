#ifndef GNURADIO_CHANNEL_NONLINEARITY_HPP
#define GNURADIO_CHANNEL_NONLINEARITY_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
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
    Rapp,  ///< solid-state amplifier: soft envelope limiting, no AM/PM
    Saleh, ///< traveling-wave tube: envelope compression with an amplitude-dependent phase shift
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
)"">;

    PortIn<T>  in;
    PortOut<T> out;

    Annotated<NonlinearityModel, "model", Visible, Doc<"rapp (SSPA, no AM/PM) or saleh (TWTA, with AM/PM)">>         model            = NonlinearityModel::Rapp;
    Annotated<double, "input_backoff_db", Visible, Unit<"dB">, Doc<"input pre-scale; positive backs the drive off">> input_backoff_db = 0.0;
    Annotated<double, "saturation", Visible, Doc<"Rapp saturation amplitude A_sat">>                                 saturation       = 1.0;
    Annotated<double, "smoothness", Visible, Doc<"Rapp knee sharpness p; larger is a harder limit">>                 smoothness       = 2.0;
    Annotated<double, "saleh_alpha_a", Visible, Doc<"Saleh AM/AM numerator">>                                        saleh_alpha_a    = 2.1587;
    Annotated<double, "saleh_beta_a", Visible, Doc<"Saleh AM/AM denominator">>                                       saleh_beta_a     = 1.1517;
    Annotated<double, "saleh_alpha_p", Visible, Unit<"rad">, Doc<"Saleh AM/PM numerator">>                           saleh_alpha_p    = 4.0033;
    Annotated<double, "saleh_beta_p", Visible, Doc<"Saleh AM/PM denominator">>                                       saleh_beta_p     = 9.1040;

    GR_MAKE_REFLECTABLE(Nonlinearity, in, out, model, input_backoff_db, saturation, smoothness, saleh_alpha_a, saleh_beta_a, saleh_alpha_p, saleh_beta_p);

    double _drive = std::pow(10., -input_backoff_db.value / 20.); // derived from the member, so a block never called back still drives at its declared backoff

    void settingsChanged(const property_map& /*oldSettings*/, const property_map& /*newSettings*/) {
        if (saturation <= 0.0) {
            throw gr::exception(std::format("Nonlinearity: 'saturation' must be positive, got {}", saturation.value));
        }
        if (smoothness <= 0.0) {
            throw gr::exception(std::format("Nonlinearity: 'smoothness' must be positive, got {}", smoothness.value));
        }
        _drive = std::pow(10., -input_backoff_db / 20.);
    }

    /// The model's own equation, exposed so QA and consumers read the same curve the block runs.
    [[nodiscard]] std::complex<double> transferAt(double amplitude) const noexcept {
        const double driven = amplitude * _drive;
        if (driven == 0.) {
            return {0., 0.};
        }
        if (model == NonlinearityModel::Rapp) {
            const double ratio = std::pow(driven / saturation, 2. * smoothness);
            return {driven / std::pow(1. + ratio, 1. / (2. * smoothness)), 0.};
        }
        const double squared = driven * driven;
        return {saleh_alpha_a * driven / (1. + saleh_beta_a * squared), saleh_alpha_p * squared / (1. + saleh_beta_p * squared)};
    }

    /// Applies the curve a tile of 256 samples at a time. The parts go into two float arrays, zero past the last
    /// sample, and each sample's gain and Saleh rotation are computed on `native_simd<float>` lanes. The gain is
    /// transferAt's curve divided by the envelope, with the envelope canceled in each expression. A silent sample takes
    /// the same arithmetic as any other and gives zero. Both of Rapp's powers take a base no larger than one and stay
    /// finite at any smoothness and level.
    [[nodiscard]] work::Status processBulk(std::span<const T> input, std::span<T> output) const noexcept {
        const std::size_t nSamples = std::min(input.size(), output.size());
        const auto        drive    = static_cast<float>(_drive);
        if (model == NonlinearityModel::Rapp) {
            // With r = A * drive / A_sat, the gain on x is drive / (1 + r^(2p))^(1/(2p)). For r > 1 it is
            // drive / r / (1 + r^(-2p))^(1/(2p)): rec = 1 / max(r, 1) gives both forms, and min(r, rec) the base.
            const auto overSaturation = static_cast<float>(_drive / saturation);
            const auto exponent       = static_cast<float>(2. * smoothness);
            const auto root           = static_cast<float>(-1. / (2. * smoothness));
            applyTiles(input, output, nSamples, [=](Lanes& re, Lanes& im) {
                const Lanes r    = gr::meta::hypot(re, im) * overSaturation;
                const Lanes rec  = Lanes(1.f) / vir::stdx::max(r, Lanes(1.f));
                const Lanes knee = gr::meta::pow(vir::stdx::min(r, rec), Lanes(exponent));
                const Lanes gain = drive * rec * gr::meta::pow(Lanes(1.f) + knee, Lanes(root));
                re *= gain;
                im *= gain;
            });
        } else {
            const auto alphaA = static_cast<float>(saleh_alpha_a * _drive);
            const auto betaA  = static_cast<float>(saleh_beta_a);
            const auto alphaP = static_cast<float>(saleh_alpha_p);
            const auto betaP  = static_cast<float>(saleh_beta_p);
            applyTiles(input, output, nSamples, [=](Lanes& re, Lanes& im) {
                const Lanes squared = (re * re + im * im) * (drive * drive);
                const Lanes gain    = alphaA / (Lanes(1.f) + betaA * squared);
                // the square overflows past an envelope of about 1.8e19, and the bound keeps the turn finite there.
                // For a beta_p of 2^-76 or more the turn has settled at alpha_p / beta_p by 2^100
                const Lanes bounded = vir::stdx::min(squared, Lanes(0x1p100f));
                const Lanes turn    = alphaP * bounded / (Lanes(1.f) + betaP * bounded);
                const Lanes c       = gain * gr::meta::cos(turn);
                const Lanes s       = gain * gr::meta::sin(turn);
                const Lanes outRe   = re * c - im * s;
                im                  = re * s + im * c;
                re                  = outRe;
            });
        }
        return work::Status::OK;
    }

private:
    using Lanes                        = vir::stdx::native_simd<float>;
    static constexpr std::size_t kTile = 256UZ;

    template<typename Apply>
    static void applyTiles(std::span<const T> input, std::span<T> output, std::size_t nSamples, Apply apply) noexcept {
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
                Lanes x(re.data() + i, vir::stdx::element_aligned);
                Lanes y(im.data() + i, vir::stdx::element_aligned);
                apply(x, y);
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
