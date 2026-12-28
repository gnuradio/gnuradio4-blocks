#include <boost/ut.hpp>

#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gnuradio-4.0/channel/DopplerShift.hpp>

namespace {

using gr::blocks::channel::DopplerShift;
using gr::blocks::channel::SchedulePosition;

using C                 = std::complex<float>;
constexpr double kTwoPi = 2. * std::numbers::pi_v<double>;

/// A checked and started block, held by pointer because a block carrying a measurement slot is pinned where it is built.
template<typename TBlock>
[[nodiscard]] std::unique_ptr<TBlock> configured(gr::property_map settings) {
    auto block = std::make_unique<TBlock>(std::move(settings));
    boost::ut::expect(block->check({}).has_value());
    block->start();
    return block;
}

/// @brief Instantaneous frequency in Hz over a window of @p width steps centered on sample @p center.
///
/// The window is symmetric. A linear frequency ramp puts its phase steps symmetrically about the center step. The
/// argument of the vector sum is then that center step exactly. The estimate therefore measures the phasor's own
/// error.
[[nodiscard]] double instantaneousFrequency(std::span<const C> x, std::size_t center, std::size_t width, double fs) {
    const std::size_t    first = center - width / 2UZ;
    std::complex<double> accumulated{0., 0.};
    for (std::size_t k = first; k < first + width; ++k) {
        accumulated += std::complex<double>(static_cast<double>(x[k + 1UZ].real()), static_cast<double>(x[k + 1UZ].imag())) * std::conj(std::complex<double>(static_cast<double>(x[k].real()), static_cast<double>(x[k].imag())));
    }
    return std::arg(accumulated) / kTwoPi * fs;
}

} // namespace

const boost::ut::suite<"doppler shift"> dopplerShiftTests = [] {
    using namespace boost::ut;

    // The ramp is answered at its knots, between them, and beyond its ends
    "a two-knot ramp reads the interpolant everywhere"_test = [] {
        constexpr double      fs       = 48'000.;
        constexpr std::size_t nSamples = 96'000UZ; // two seconds
        constexpr double      kStart   = 1'000.;
        constexpr double      kEnd     = 5'000.;

        const std::vector<std::int64_t> times{0LL, 1'000'000'000LL};
        const std::vector<double>       offsets{kStart, kEnd};

        auto                 block = configured<DopplerShift<C>>({{"sample_rate", static_cast<float>(fs)}, {"schedule_times_ns", times}, {"schedule_offsets_hz", offsets}, {"direction", std::string("apply")}});
        const std::vector<C> input(nSamples, C(1.f, 0.f));
        std::vector<C>       out(nSamples);
        std::ignore = block->processBulk(std::span<const C>(input), std::span<C>(out));

        constexpr std::size_t kWindow = 4096UZ;
        struct Probe {
            std::size_t center;
            double      wanted;
            const char* what;
        };
        const Probe probes[] = {
            {24'000UZ, 3'000., "the midpoint is the linear interpolant"},
            {12'000UZ, 2'000., "a quarter along"},
            {36'000UZ, 4'000., "three quarters along"},
            {72'000UZ, kEnd, "past the last knot the end value holds"},
        };

        for (const Probe& probe : probes) {
            const double measured = instantaneousFrequency(std::span<const C>(out), probe.center, kWindow, fs);
            expect(lt(std::abs(measured - probe.wanted), 1e-3)) << std::format("{}: measured {:.9f} Hz, wanted {:.9f}", probe.what, measured, probe.wanted);
        }

        // the knots themselves, read through the block's own observable and not the discriminator
        auto atStart = configured<DopplerShift<C>>({{"sample_rate", static_cast<float>(fs)}, {"schedule_times_ns", times}, {"schedule_offsets_hz", offsets}});
        expect(that % (atStart->currentOffsetHz() == kStart)) << "at the first knot the first value, exactly";
        expect(atStart->schedulePosition() == SchedulePosition::Inside);

        auto beforeStart = configured<DopplerShift<C>>({{"sample_rate", static_cast<float>(fs)}, {"schedule_times_ns", times}, {"schedule_offsets_hz", offsets}, {"anchor_ns", std::int64_t{-500'000'000}}});
        expect(beforeStart->schedulePosition() == SchedulePosition::Before);
        expect(that % (beforeStart->currentOffsetHz() == kStart)) << "before the table the first value holds, never an extrapolation";

        auto afterEnd = configured<DopplerShift<C>>({{"sample_rate", static_cast<float>(fs)}, {"schedule_times_ns", times}, {"schedule_offsets_hz", offsets}, {"anchor_ns", std::int64_t{2'000'000'000}}});
        expect(afterEnd->schedulePosition() == SchedulePosition::After);
        expect(that % (afterEnd->currentOffsetHz() == kEnd)) << "after the table the last value holds";
    };

    "a value the block cannot work on is refused, naming the setting"_test = [] {
        const auto refusedKeyOf = [](gr::property_map settings) {
            DopplerShift<C> block(std::move(settings));
            const auto      initialized = block.check({});
            return initialized.has_value() || initialized.error().empty() ? std::string{} : initialized.error().front().key;
        };
        const std::vector<std::int64_t> times{0LL, 1'000'000'000LL};
        expect(eq(refusedKeyOf({{"sample_rate", 48'000.f}, {"schedule_times_ns", times}, {"schedule_offsets_hz", std::vector<double>{0., 24'000.}}}), std::string("schedule_offsets_hz"))) << "a knot at half the rate";
        expect(eq(refusedKeyOf({{"sample_rate", 1.e30f}}), std::string("sample_rate")));
        expect(eq(refusedKeyOf({{"schedule_file", std::string("/nonexistent.gr4traj")}}), std::string("schedule_file")));

        // a file beside the lists names no setting, so the call is refused under its one key
        auto       block   = configured<DopplerShift<C>>({{"sample_rate", 48'000.f}, {"schedule_times_ns", times}, {"schedule_offsets_hz", std::vector<double>{0., 100.}}});
        const auto refused = block->set({{"schedule_file", std::string("/nonexistent.gr4traj")}});
        expect(!refused.has_value() >> fatal) << "refused at the call, not at its apply";
        expect(eq(refused.error().size(), 1UZ) >> fatal);
        expect(eq(refused.error().front().key, std::string("schedule_file")));
    };
};

int main() { /* not needed for UT */ }
