#include <boost/ut.hpp>

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/math/Math.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

#include "MathTestHelpers.hpp"

const boost::ut::suite<"constant math tests"> constantMath = [] {
    using namespace boost::ut;
    using namespace gr;
    using namespace gr::blocks::math;
    constexpr auto kArithmeticTypes = std::tuple<uint8_t, int16_t, int32_t, float, std::complex<float>>();

    "AddConst"_test = []<typename T>(const T&) {
        expect(eq(AddConst<T>().processOne(T(4)), T(4) + T(1))) << std::format("AddConst test for type {}\n", meta::type_name<T>());
        auto block = AddConst<T>(property_map{{"value", T(2)}});
        block.init(block.progress);
        expect(eq(block.processOne(T(4)), T(4) + T(2))) << std::format("AddConst(2) test for type {}\n", meta::type_name<T>());
    } | kArithmeticTypes;

    "SubtractConst"_test = []<typename T>(const T&) {
        expect(eq(SubtractConst<T>().processOne(T(4)), T(4) - T(1))) << std::format("SubtractConst test for type {}\n", meta::type_name<T>());
        auto block = SubtractConst<T>(property_map{{"value", T(2)}});
        block.init(block.progress);
        expect(eq(block.processOne(T(4)), T(4) - T(2))) << std::format("SubtractConst(2) test for type {}\n", meta::type_name<T>());
    } | kArithmeticTypes;

    "MultiplyConst"_test = []<typename T>(const T&) {
        expect(eq(MultiplyConst<T>().processOne(T(4)), T(4) * T(1))) << std::format("MultiplyConst test for type {}\n", meta::type_name<T>());
        auto block = MultiplyConst<T>(property_map{{"value", T(2)}});
        block.init(block.progress);
        expect(eq(block.processOne(T(4)), T(4) * T(2))) << std::format("MultiplyConst(2) test for type {}\n", meta::type_name<T>());
    } | kArithmeticTypes;

    "DivideConst"_test = []<typename T>(const T&) {
        expect(eq(processedOne(DivideConst<T>(), T(4)), T(4) / T(1))) << std::format("DivideConst test for type {}\n", meta::type_name<T>());
        auto block = DivideConst<T>(property_map{{"value", T(2)}});
        block.init(block.progress);
        expect(eq(processedOne(block, T(4)), T(4) / T(2))) << std::format("DivideConst(2) test for type {}\n", meta::type_name<T>());
    } | kArithmeticTypes;

    "DivideConst refuses a zero value"_test = []<typename T>(const T&) { expect(gr::testing::initRefused<DivideConst<T>>({{"value", T(0)}})) << std::format("DivideConst(0) for type {}\n", meta::type_name<T>()); } | std::tuple<int32_t>();

    "noncanonical header types smoke test"_test = [] {
        static_assert(BlockLike<Add<double>>);
        static_assert(BlockLike<Multiply<std::complex<double>>>);

        AddConst<double> add(property_map{{"value", 2.5}});
        add.init(add.progress);
        expect(eq(add.processOne(1.5), 4.0));

        MultiplyConst<std::complex<double>> multiply(property_map{{"value", std::complex<double>{2.0, 0.0}}});
        multiply.init(multiply.progress);
        expect(eq(multiply.processOne(std::complex<double>{1.0, 1.0}), std::complex<double>{2.0, 2.0}));
    };

    // The product by components is C's product wherever C does not recover an infinity from NaN parts, which it
    // never does for finite factors.
    "a complex MultiplyConst gives std::multiplies' product of finite values"_test = [] {
        using C                         = std::complex<float>;
        const std::vector<C> input      = finiteComplexInput();
        std::size_t          mismatches = 0UZ;
        for (std::size_t k = 0UZ; k < input.size(); k += 61UZ) {
            auto block = MultiplyConst<C>(property_map{{"value", input[k]}});
            block.init(block.progress);
            for (const C x : input) {
                mismatches += static_cast<std::size_t>(!sameParts(block.processOne(x), std::multiplies<C>{}(x, input[k])));
            }
        }
        expect(eq(mismatches, 0UZ)) << "products that differ from std::multiplies";
    };

    // The quotient in std::complex<double> stands for the exact quotient. Dividend and divisor lie between 2^-30 and
    // 2^30 in magnitude, where the float products and the divisor's squared magnitude stay in the float range.
    "a complex DivideConst is within 4 float epsilons of the quotient in double"_test = [] {
        using C = std::complex<float>;
        std::vector<C> input;
        for (const C x : finiteComplexInput()) {
            const double magnitude = std::abs(std::complex<double>(x));
            if (magnitude >= 0x1p-30 && magnitude <= 0x1p30) {
                input.push_back(x);
            }
        }
        std::size_t    outside = 0UZ;
        std::vector<C> quotients(input.size());
        for (std::size_t k = 0UZ; k < input.size(); k += 61UZ) {
            auto block = DivideConst<C>(property_map{{"value", input[k]}});
            block.init(block.progress);
            std::ignore = block.processBulk(std::span<const C>(input), std::span<C>(quotients));
            for (std::size_t i = 0UZ; i < input.size(); ++i) {
                const std::complex<double> reference = std::complex<double>(input[i]) / std::complex<double>(input[k]);
                const std::complex<double> error     = std::complex<double>(quotients[i]) - reference;
                const double               bound     = 4.0 * static_cast<double>(std::numeric_limits<float>::epsilon()) * std::abs(reference);
                outside += static_cast<std::size_t>(!(std::abs(error.real()) <= bound && std::abs(error.imag()) <= bound));
            }
        }
        expect(eq(outside, 0UZ)) << "quotients outside the bound";
    };

    // The first quotient lies just below the largest finite float; the second, of a divisor four float steps away, is
    // 2^128, past it.
    "a complex DivideConst near the largest float gives std::divides' quotient"_test = [] {
        using C = std::complex<float>;
        struct Pair {
            C dividend;
            C value;
        };
        const std::array<Pair, 2UZ> pairs{Pair{C(0x1.7473c6p+127f, 0.f), C(0x1.7473c8p-1f, 0.f)}, Pair{C(0x1.7473d0p+127f, 0.f), C(0x1.7473d0p-1f, 0.f)}};
        std::array<C, 2UZ>          quotients{};
        for (std::size_t k = 0UZ; k < pairs.size(); ++k) {
            auto block = DivideConst<C>(property_map{{"value", pairs[k].value}});
            block.init(block.progress);
            std::ignore = block.processBulk(std::span<const C>(&pairs[k].dividend, 1UZ), std::span<C>(&quotients[k], 1UZ));
        }
        std::size_t wrong = 0UZ;
        std::string off;
        for (std::size_t k = 0UZ; k < pairs.size(); ++k) {
            const C want = pairs[k].dividend / pairs[k].value;
            if (quotients[k] != want) {
                ++wrong;
                off += std::format(" ({}, {}) where std::divides gives ({}, {});", quotients[k].real(), quotients[k].imag(), want.real(), want.imag());
            }
        }
        expect(eq(wrong, 0UZ)) << "quotients:" << off;
    };

    "a complex constant factor drops phase_est, a real one and an offset forward it"_test = [] {
        using C = std::complex<float>;
        const std::vector<std::string_view> keys{"freq_est", "phase_est", "burst_id"};
        expect(keysCrossing<C, MultiplyConst<C>>(keys, {{"value", C(0.f, 1.f)}}, "in") == std::set<std::string, std::less<>>{"burst_id", "freq_est"}) << "MultiplyConst<complex>";
        expect(keysCrossing<C, DivideConst<C>>(keys, {{"value", C(0.f, 1.f)}}, "in") == std::set<std::string, std::less<>>{"burst_id", "freq_est"}) << "DivideConst<complex>";
        expect(keysCrossing<float, MultiplyConst<float>>(keys, {{"value", 2.f}}, "in") == std::set<std::string, std::less<>>{"burst_id", "freq_est", "phase_est"}) << "MultiplyConst<float>";
        expect(keysCrossing<C, AddConst<C>>(keys, {{"value", C(1.f, 1.f)}}, "in") == std::set<std::string, std::less<>>{"burst_id", "freq_est", "phase_est"}) << "AddConst<complex>";
    };
};

int main() { /* not needed for UT */ }
