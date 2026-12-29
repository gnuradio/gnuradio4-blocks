#include <boost/ut.hpp>

#include <gnuradio-4.0/Tensor.hpp>
#include <gnuradio-4.0/algorithm/math/TensorMath.hpp>

#include <algorithm>
#include <array>
#include <complex>
#include <limits>
#include <numeric>
#include <random>
#include <string_view>
#include <tuple>

template<gr::TensorLike Tensor>
void randomize(Tensor& tensor, typename Tensor::value_type min = typename Tensor::value_type{-1}, typename Tensor::value_type max = typename Tensor::value_type{1}) {
    using T = typename Tensor::value_type;
    static std::random_device rd;
    static std::mt19937       gen(rd());

    std::uniform_real_distribution<T> dis(min, max);
    for (auto& x : tensor) {
        x = dis(gen);
    }
}

template<gr::TensorLike TensorA, typename T = TensorA::value_type>
[[nodiscard]] bool tensors_approximately_equal(const TensorA& a, gr::TensorOf<T> auto const& b, T epsilon = static_cast<T>(1e-6f)) {
    if (a.size() != b.size()) {
        return false;
    }
    return std::equal(a.begin(), a.end(), b.begin(), [epsilon](auto x, auto y) -> auto { return boost::ut::approx(x, y, epsilon); });
}

const boost::ut::suite<"Level 0: Basic Operations"> _level1_basic = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using namespace gr::math;
    using gr::Tensor;
    using gr::TensorView;
    using gr::math::TensorOps;

    "'0.1 Tensor Creation and Access"_test = [] {
        "empty tensors"_test = [] {
            Tensor<int> empty;
            expect(throws([&] { std::ignore = TensorOps<int>::min(empty); })) << "min on empty tensor";
            expect(throws([&] { std::ignore = TensorOps<int>::max(empty); })) << "max on empty tensor";
        };
    };

    "'0.2 Element-wise Arithmetic"_test = [] {
        "division edge cases"_test = [] {
            Tensor<double, 2, 2> A{10.0, 20.0, 30.0, 40.0};

            auto one_div = A / 1.0;
            expect(tensors_approximately_equal(one_div, A)) << "division by 1 should result in the original tensor";

            auto neg_div = A / -1.0;
            expect(approx(neg_div[0], -10.0, 1e-6)) << "division by -1 should result in negated values";

            auto frac_div = A / 3.0;
            expect(approx(frac_div[0], 10.0 / 3.0, 1e-6)) << "division by 3 should result in fractions";

            expect(throws([&] { std::ignore = A / 0.0; })) << "division by zero should throw";

            const auto zero_div = TensorOps<double, 2, 2>::divide_scalar(A, 0.0);
            expect(fatal(!zero_div.has_value())) << "divide_scalar returns the division by zero";
            Tensor<double, 2, 2> unchanged = A;
            expect(!TensorOps<double, 2, 2>::divide_scalar_inplace(unchanged, 0.0).has_value());
            expect(tensors_approximately_equal(unchanged, A)) << "a refused division leaves the tensor unchanged";
        };
    };

    "'0.3 Special Value Handling"_test = [] {
        "NaN operations"_test = [] {
            Tensor<double> A({2UZ, 3UZ});
            A.fill(1.0);
            A[1] = std::numeric_limits<double>::quiet_NaN();

            expect(TensorOps<double>::contains_nan(A));

            TensorOps<double>::replace_nan(A, 0.0);
            expect(!TensorOps<double>::contains_nan(A)) << "replace_nan should remove NaNs";
            expect(eq(A[1], 0.0));
        };

        "infinity operations"_test = [] {
            Tensor<double> A({2UZ, 3UZ});
            A.fill(1.0);
            A[0] = std::numeric_limits<double>::infinity();
            A[2] = -std::numeric_limits<double>::infinity();

            expect(TensorOps<double>::contains_inf(A));
        };
    };
};

const boost::ut::suite<"Level 1: Reductions"> _level2_reductions = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using gr::math::TensorOps;
    using gr::extents_from;

    "1.1 Basic Reductions"_test = [] {
        "product"_test = [] {
            Tensor<int> values(extents_from, {5});
            values = {1, 2, 3, 4, 5};
            expect(eq(TensorOps<int>::product(values), 120));
        };

        "statistical measures"_test = [] {
            // mean of integers returns double
            Tensor<int> ints(extents_from, {5});
            ints      = {1, 2, 3, 4, 5};
            auto mean = TensorOps<int>::mean(ints);
            expect(eq(mean, 3.0));

            "variance and standard deviation"_test = [] {
                Tensor<double> data({6UZ});
                data     = {2, 4, 4, 4, 5, 5};
                auto var = TensorOps<double>::variance(data);
                auto std = TensorOps<double>::std_dev(data);
                expect(approx(var, 1.0, 1e-6));
                expect(approx(std, 1.0, 1e-6));
            };
        };
    };

    "1.2 Axis Reductions"_test = [] {
        "sum_axis and mean_axis of a 2x3 matrix"_test = [] {
            Tensor<int> M(gr::extents_from, {2, 3});
            std::iota(M.begin(), M.end(), 1);
            expect(std::ranges::equal(TensorOps<int>::sum_axis(M, 0), std::array{5, 7, 9})) << "over the rows";
            expect(std::ranges::equal(TensorOps<int>::sum_axis(M, 1), std::array{6, 15})) << "over the columns";
            Tensor<double> D({2UZ, 3UZ});
            std::iota(D.begin(), D.end(), 1.0);
            expect(std::ranges::equal(TensorOps<double>::mean_axis(D, 0).value(), std::array{2.5, 3.5, 4.5}));
        };
    };

    "1.3 Min/Max Operations"_test = [] {
        "argmin/argmax with duplicates"_test = [] {
            Tensor<int> with_dups(extents_from, {8});
            with_dups = {3, 1, 4, 1, 5, 9, 2, 1};

            auto min_idx = TensorOps<int>::argmin(with_dups);
            expect(eq(min_idx, 1UZ)) << "first occurrence of 1";

            auto max_idx = TensorOps<int>::argmax(with_dups);
            expect(eq(max_idx, 5UZ)) << "index of 9";

            expect(eq(TensorOps<int>::min(with_dups), 1));
            expect(eq(TensorOps<int>::max(with_dups), 9));
        };
    };
};

const boost::ut::suite<"Level 3: Matrix-Matrix (GEMM)"> _level4_gemm = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using namespace gr::math;

    "3.2 GEMM Edge Cases"_test = [] {
        "dimension mismatch errors"_test = [] {
            Tensor<double> A({3UZ, 4UZ});
            Tensor<double> B({5UZ, 6UZ}); // Cannot multiply 3x4 with 5x6
            Tensor<double> C({3UZ, 6UZ});

            expect(throws([&] { gemm(C, A, B); }));

            // Output dimension mismatch
            Tensor<double> D({4UZ, 2UZ});
            Tensor<double> E({3UZ, 3UZ}); // Wrong output size
            expect(throws([&] { gemm(E, A, D); }));

            Tensor<double> x({3UZ}); // A is 3 x 4 and takes four
            Tensor<double> y({3UZ});
            expect(throws([&] { gemv(y, A, x); }));
        };
    };
};

const boost::ut::suite<"Level E: Advanced Operations"> _level5_advanced = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using gr::math::TensorOps;
    using namespace gr::math;

    "E.1 Tensor Reshaping"_test = [] {
        "transpose operations"_test = [] {
            // Square matrix
            Tensor<int> A(gr::extents_from, {3, 3});
            std::iota(A.begin(), A.end(), 0);

            auto At = transpose(A);
            expect(eq(At.extent(0), 3UZ));
            expect(eq(At.extent(1), 3UZ));

            for (std::size_t i = 0; i < 3; ++i) {
                for (std::size_t j = 0; j < 3; ++j) {
                    expect(eq(At[i, j], A[j, i]));
                }
            }

            // Non-square matrix
            Tensor<double> B({2UZ, 5UZ});
            randomize(B);
            auto Bt = transpose(B);
            expect(eq(Bt.extent(0), 5UZ));
            expect(eq(Bt.extent(1), 2UZ));

            // Double transpose should equal original
            auto Btt = transpose(Bt);
            expect(tensors_approximately_equal(Btt, B));
        };

        "concatenation along the rows"_test = [] {
            Tensor<int> t1(gr::extents_from, {2, 3}), t2(gr::extents_from, {2, 3}), t3(gr::extents_from, {2, 3});
            t1.fill(1);
            t2.fill(2);
            t3.fill(3);

            auto concat = concatenate(0UZ, t1, t2, t3);
            expect(eq(concat.extent(0), 6UZ));
            expect(eq(concat.extent(1), 3UZ));

            // Verify values
            for (std::size_t i = 0UZ; i < 2UZ; ++i) {
                for (std::size_t j = 0UZ; j < 3UZ; ++j) {
                    expect(eq(concat[i, j], 1));
                    expect(eq(concat[i + 2, j], 2));
                    expect(eq(concat[i + 4, j], 3));
                }
            }
        };

        "split operations"_test = [] {
            // Split into many pieces
            Tensor<double> A({100UZ, 10UZ});
            randomize(A);

            auto splits = TensorOps<double>::split(A, 0, 10);
            expect(eq(splits.size(), 10UZ));

            for (const auto& split : splits) {
                expect(eq(split.extent(0), 10UZ));
                expect(eq(split.extent(1), 10UZ));
            }

            // Verify content preservation
            for (std::size_t s = 0; s < 10; ++s) {
                for (std::size_t i = 0; i < 10; ++i) {
                    for (std::size_t j = 0; j < 10; ++j) {
                        expect(approx(splits[s][i, j], A[s * 10 + i, j], 1e-6));
                    }
                }
            }
        };
    };

    "sum, difference and scaling by element"_test = []<typename T> {
        const auto value = [](double re, [[maybe_unused]] double im) {
            if constexpr (gr::meta::complex_like<T>) {
                return T{static_cast<typename T::value_type>(re), static_cast<typename T::value_type>(im)};
            } else {
                return static_cast<T>(re);
            }
        };
        Tensor<T> A({2UZ, 2UZ});
        Tensor<T> B({2UZ, 2UZ});
        A              = {value(1, 2), value(-3, 4), value(0, 0), value(7, -8)};
        B              = {value(8, 7), value(6, -5), value(4, 3), value(-2, 1)};
        const auto sum = A + B;
        const auto gap = A - B;
        const auto two = A * value(-2, 0);
        bool       all = sum.size() == A.size() && gap.size() == A.size() && two.size() == A.size();
        for (std::size_t i = 0UZ; i < A.size(); ++i) {
            all = all && sum.data()[i] == A.data()[i] + B.data()[i] && gap.data()[i] == A.data()[i] - B.data()[i] && two.data()[i] == -(A.data()[i] + A.data()[i]);
        }
        expect(all) << "A + B, A - B and A * -2";
        if constexpr (gr::meta::complex_like<T>) {
            const auto re = TensorOps<T>::real(A);
            const auto im = TensorOps<T>::imag(A);
            expect(re[0] == 1 && re[1] == -3 && re[2] == 0 && re[3] == 7);
            expect(im[0] == 2 && im[1] == 4 && im[2] == 0 && im[3] == -8);
        }
        A += B;
        expect(std::ranges::equal(A, sum)) << "+=";
        const auto doubled = sum * value(2, 0);
        A += A;
        expect(std::ranges::equal(A, doubled)) << "+= of the tensor itself";
    } | std::tuple<float, double, std::complex<double>>{};
};

const boost::ut::suite<"Level G: Helper Functions"> _level7_helpers = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using namespace gr::math;
    using Complex = std::complex<double>;

    "G.1 isFinite"_test = [] {
        "a NaN or an infinity in either component makes a tensor not finite"_test = [] {
            constexpr double kInf = std::numeric_limits<double>::infinity();
            constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

            Tensor<double> A({3UZ, 3UZ});
            A.fill(1.0);
            expect(isFinite(A)) << "all finite";
            for (const double value : {kNaN, kInf, -kInf}) {
                A[1, 1] = value;
                expect(!isFinite(A)) << value;
            }

            Tensor<Complex> Z({2UZ, 2UZ});
            Z.fill(Complex{1.0, 1.0});
            expect(isFinite(Z)) << "all finite, complex";
            for (const Complex& value : {Complex{kNaN, 1.0}, Complex{1.0, kInf}, Complex{1.0, -kInf}}) {
                Z[1, 1] = value;
                expect(!isFinite(Z)) << value.real() << value.imag();
            }

            Tensor<int> N(gr::extents_from, {3, 3});
            N.fill(42);
            expect(isFinite(N)) << "an integer tensor";
        };
    };

    "G.3 hypot"_test = [] {
        "large values of any sign avoid overflow, and two zeros give zero"_test = [] {
            expect(approx(gr::math::hypot(-3e200, 4e200) / 1e200, 5.0, 1e-10));
            expect(eq(gr::math::hypot(0.0, 0.0), 0.0));
        };
    };

    "G.4 conjTranspose"_test = [] {
        "the adjoint of a real and of a complex 3x4 matrix"_test = [] {
            Tensor<double>  A({3UZ, 4UZ});
            Tensor<Complex> Z({3UZ, 4UZ});
            for (std::size_t k = 0UZ; k < A.size(); ++k) {
                A.data()[k] = static_cast<double>(k);
                Z.data()[k] = Complex{static_cast<double>(k), static_cast<double>(k) + 1.0};
            }
            const auto At = conjTranspose(A);
            const auto Zh = conjTranspose(Z);
            expect(fatal(eq(At.extent(0), 4UZ) && eq(At.extent(1), 3UZ) && eq(Zh.extent(0), 4UZ) && eq(Zh.extent(1), 3UZ)));
            bool adjoined = true;
            for (std::size_t i = 0UZ; i < 3UZ; ++i) {
                for (std::size_t j = 0UZ; j < 4UZ; ++j) {
                    adjoined = adjoined && At[j, i] == A[i, j] && Zh[j, i] == std::conj(Z[i, j]);
                }
            }
            expect(adjoined) << "conjTranspose() transposes and conjugates";
        };

        "1D tensor throws"_test = [] {
            Tensor<double> v({5UZ});
            expect(throws([&] { std::ignore = conjTranspose(v); }));
        };
    };

    "G.5 norm2"_test = [] {
        "complex vector"_test = [] {
            Tensor<Complex> v({2UZ});
            v = {Complex{3, 4}, Complex{0, 12}};
            expect(approx(norm2(v), 13.0, 1e-10)) << "sqrt(9 + 16 + 144)";
        };
    };

    "G.6 normFrobenius"_test = [] {
        "complex matrix"_test = [] {
            Tensor<Complex> A({2UZ, 2UZ});
            A = {Complex{3, 4}, Complex{0, 0}, Complex{0, 0}, Complex{0, 12}};
            expect(approx(normFrobenius(A), 13.0, 1e-10)) << "sqrt(9 + 16 + 144)";
        };
    };

    "G.7 hankel"_test = [] {
        "hankel and hankelAverage refuse a shape they cannot use"_test = [] {
            const std::vector<double> signal = {1, 2, 3};
            expect(!hankel<double>(signal, 0).has_value()) << "no rows";
            expect(!hankel<double>(signal, 5).has_value()) << "more rows than samples";
            expect(!hankelAverage(Tensor<double>({5UZ})).has_value()) << "a tensor of one dimension";
        };
    };

    "G.8 hankelAverage"_test = [] {
        "perfect reconstruction"_test = [] {
            std::vector<double> original      = {1, 2, 3, 4, 5, 6, 7, 8};
            auto                H             = hankel<double>(original, 4).value();
            auto                reconstructed = hankelAverage(H).value();

            expect(eq(H.extent(0), 4UZ) && eq(H.extent(1), 5UZ));
            expect(eq(H[1, 2], 4.0) && eq(H[3, 4], 8.0)) << "H[i, j] is sample i + j";
            expect(eq(reconstructed.size(), original.size()));
            for (std::size_t i = 0; i < original.size(); ++i) {
                expect(approx(reconstructed[i], original[i], 1e-10)) << "mismatch at index " << i;
            }
        };
    };

    "G.9 givens"_test = [] {
        "eliminate second element"_test = [] {
            double a = 3.0, b = 4.0;
            double c, s, r;
            givens(a, b, c, s, r);

            // verify: c*a + s*b = r
            expect(approx(c * a + s * b, r, 1e-10));
            // verify: -s*a + c*b = 0
            expect(approx(-s * a + c * b, 0.0, 1e-10));
            // verify: c^2 + s^2 = 1
            expect(approx(c * c + s * s, 1.0, 1e-10));
            // verify: r = sqrt(a^2 + b^2)
            expect(approx(r, 5.0, 1e-10));

            givens(5.0, 0.0, c, s, r);
            expect(approx(c, 1.0, 1e-10) && approx(s, 0.0, 1e-10) && approx(r, 5.0, 1e-10)) << "nothing to eliminate";
            givens(0.0, 5.0, c, s, r);
            expect(approx(c, 0.0, 1e-10) && approx(std::abs(s), 1.0, 1e-10) && approx(r, 5.0, 1e-10)) << "a zero first element";
            givens(0.0, 0.0, c, s, r);
            expect(approx(c, 1.0, 1e-10) && approx(s, 0.0, 1e-10) && approx(r, 0.0, 1e-10)) << "both elements zero";
        };
    };

    "G.10 applyGivensLeft"_test = [] {
        "2x2 matrix"_test = [] {
            Tensor<double> A({2UZ, 2UZ});
            A = {3.0, 1.0, 4.0, 2.0};

            double c, s, r;
            givens(A[0, 0], A[1, 0], c, s, r);

            applyGivensLeft<double>(A, 0, 1, c, s, 0, 2);

            // first column should be [r, 0]
            expect(approx(A[0, 0], r, 1e-10));
            expect(approx(A[1, 0], 0.0, 1e-10));
        };

        "3x3 matrix partial columns"_test = [] {
            Tensor<double> A({3UZ, 3UZ});
            A = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0};

            double c, s, r;
            givens(A[0, 1], A[1, 1], c, s, r);

            // only apply to columns 1 and 2
            applyGivensLeft<double>(A, 0, 1, c, s, 1, 3);

            // column 0 should be unchanged
            expect(approx(A[0, 0], 1.0, 1e-10));
            expect(approx(A[1, 0], 4.0, 1e-10));

            // A[1,1] should be zeroed
            expect(approx(A[1, 1], 0.0, 1e-10));
        };
    };
};

template<gr::math::TransposeOp opA, gr::math::TransposeOp opB, typename T>
concept GemmAccepts = requires(gr::Tensor<T>& C, const gr::Tensor<T>& A, const gr::Tensor<T>& B) { gr::math::gemm<opA, opB>(C, A, B); };

template<gr::math::TransposeOp opA, typename T>
concept GemvAccepts = requires(gr::Tensor<T>& y, const gr::Tensor<T>& A, const gr::Tensor<T>& x) { gr::math::gemv<opA>(y, A, x); };

const boost::ut::suite<"Level 3b: refused transpose forms and element-wise functions"> _level4b_refused_forms = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using namespace gr::math;
    using enum TransposeOp;

    "Dynamic is refused at compile time"_test = [] {
        static_assert(GemmAccepts<NoTrans, ConjTrans, double>);
        static_assert(!GemmAccepts<Dynamic, NoTrans, double>);
        static_assert(!GemmAccepts<NoTrans, Dynamic, double>);
        static_assert(GemvAccepts<ConjTrans, double>);
        static_assert(!GemvAccepts<Dynamic, double>);
    };

    "sign, clip and the Hadamard members return their results"_test = [] {
        Tensor<float> a({4UZ});
        a = {-2.0f, 0.0f, 3.0f, 8.0f};
        Tensor<float> b({4UZ});
        b = {4.0f, 5.0f, 2.0f, -4.0f};

        const Tensor<float> aSign = TensorOps<float>::sign(a);
        expect(aSign[0] == -1.0f && aSign[1] == 0.0f && aSign[2] == 1.0f && aSign[3] == 1.0f);

        const Tensor<float> aClip = TensorOps<float>::clip(a, -1.0f, 4.0f);
        expect(aClip[0] == -1.0f && aClip[1] == 0.0f && aClip[2] == 3.0f && aClip[3] == 4.0f);

        const Tensor<float> hadamard = TensorOps<float>::multiply_elementwise(a, b);
        expect(hadamard[0] == -8.0f && hadamard[1] == 0.0f && hadamard[2] == 6.0f && hadamard[3] == -32.0f);

        const Tensor<float> quotient = TensorOps<float>::divide_elementwise(a, b);
        expect(quotient[0] == -0.5f && quotient[1] == 0.0f && quotient[2] == 1.5f && quotient[3] == -2.0f);

        const Tensor<float> magnitude = TensorOps<float>::abs(a);
        expect(magnitude[0] == 2.0f && magnitude[1] == 0.0f && magnitude[3] == 8.0f);
        Tensor<std::complex<double>> z({1UZ});
        z[0] = {3.0, 4.0};
        expect(TensorOps<std::complex<double>>::abs(z)[0] == std::complex<double>{5.0, 0.0});
    };
};

template<typename T>
[[nodiscard]] T conjugateOf(T value) {
    if constexpr (gr::meta::complex_like<T>) {
        return std::conj(value);
    } else {
        return value;
    }
}

/// C = alpha * op(A) * op(B) + beta * C by the definition.
template<gr::math::TransposeOp opA, gr::math::TransposeOp opB, typename T>
[[nodiscard]] gr::Tensor<T> gemmByDefinition(const gr::Tensor<T>& A, const gr::Tensor<T>& B, const gr::Tensor<T>& C, T alpha, T beta) {
    using enum gr::math::TransposeOp;
    const auto entry = []<gr::math::TransposeOp op>(const gr::Tensor<T>& M, std::size_t i, std::size_t j) {
        const T value = op == NoTrans ? M[i, j] : M[j, i];
        return op == ConjTrans ? conjugateOf(value) : value;
    };
    const std::size_t inner = opA == NoTrans ? A.extent(1) : A.extent(0);
    gr::Tensor<T>     result({C.extent(0), C.extent(1)});
    for (std::size_t i = 0UZ; i < C.extent(0); ++i) {
        for (std::size_t j = 0UZ; j < C.extent(1); ++j) {
            T sum{};
            for (std::size_t k = 0UZ; k < inner; ++k) {
                sum += entry.template operator()<opA>(A, i, k) * entry.template operator()<opB>(B, k, j);
            }
            result[i, j] = alpha * sum + beta * C[i, j];
        }
    }
    return result;
}

template<typename T>
[[nodiscard]] bool sameEntries(const gr::Tensor<T>& actual, const gr::Tensor<T>& expected) {
    using Real = decltype(std::abs(T{}));
    const Real tolerance{Real(1e-5)};
    return std::ranges::equal(actual.extents(), expected.extents()) && std::ranges::equal(actual, expected, [tolerance](T a, T b) { return std::abs(a - b) <= tolerance; });
}

const boost::ut::suite<"Level 3c: GEMM in each operand form"> _level4c_gemm_forms = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using namespace gr::math;
    using enum TransposeOp;

    "the product in each operand form matches the definition"_test = []<typename T> {
        using Real            = decltype(std::abs(T{}));
        const auto integersOf = [](std::size_t rows, std::size_t cols, std::size_t seed) {
            Tensor<T> M({rows, cols});
            for (std::size_t k = 0UZ; k < M.size(); ++k) {
                if constexpr (gr::meta::complex_like<T>) {
                    M.data()[k] = T{static_cast<Real>((k + seed) % 5) - Real{2}, static_cast<Real>((3 * k + seed) % 4) - Real{1}};
                } else {
                    M.data()[k] = static_cast<Real>((k + seed) % 5) - Real{2};
                }
            }
            return M;
        };
        // m, n and k: a small product, and one past 128, above which the real types run the cache-blocked kernel. 137
        // leaves a tail behind whole vectors. No column count is a multiple of 5, since integersOf() would then repeat
        // its rows.
        for (const auto& [m, n, k] : {std::array{3UZ, 4UZ, 2UZ}, std::array{3UZ, 137UZ, 141UZ}}) {
            const auto check = [&]<TransposeOp opA, TransposeOp opB>(std::string_view form) {
                const Tensor<T> A        = opA == NoTrans ? integersOf(m, k, 1UZ) : integersOf(k, m, 1UZ);
                const Tensor<T> B        = opB == NoTrans ? integersOf(k, n, 3UZ) : integersOf(n, k, 3UZ);
                Tensor<T>       C        = integersOf(m, n, 2UZ);
                const Tensor<T> expected = gemmByDefinition<opA, opB>(A, B, C, T{2}, T{3});
                gemm<opA, opB>(C, A, B, T{2}, T{3});
                expect(sameEntries(C, expected)) << form << m << "x" << n;
                gemm<opA, opB>(C, A, B);
                expect(sameEntries(C, gemmByDefinition<opA, opB>(A, B, C, T{1}, T{0}))) << form << m << "x" << n << "with the default factors";
            };
            check.template operator()<NoTrans, NoTrans>("A B");
            check.template operator()<Trans, NoTrans>("A^T B");
            check.template operator()<ConjTrans, NoTrans>("A^H B");
            check.template operator()<NoTrans, Trans>("A B^T");
            check.template operator()<NoTrans, ConjTrans>("A B^H");
            check.template operator()<Trans, Trans>("A^T B^T");
            check.template operator()<Trans, ConjTrans>("A^T B^H");
            check.template operator()<ConjTrans, Trans>("A^H B^T");
            check.template operator()<ConjTrans, ConjTrans>("A^H B^H");

            const Tensor<T> taller = integersOf(m + 1UZ, k, 1UZ);
            const Tensor<T> B      = integersOf(k, n, 3UZ);
            Tensor<T>       C({m, n});
            gemm(C, taller.slice({{0UZ, m}}), B);
            expect(sameEntries(C, gemmByDefinition<NoTrans, NoTrans>(integersOf(m, k, 1UZ), B, C, T{1}, T{0}))) << "the first rows of a const matrix" << m << "x" << n;
        }
    } | std::tuple<float, double, std::complex<float>, std::complex<double>>{};
};

/// y = alpha * op(A) * x + beta * y by the definition, with op(A) = A, A^T or A^H.
template<gr::math::TransposeOp op, typename T>
[[nodiscard]] gr::Tensor<T> gemvByDefinition(const gr::Tensor<T>& A, const gr::Tensor<T>& x, const gr::Tensor<T>& y, T alpha, T beta) {
    const bool    transposed = op != gr::math::TransposeOp::NoTrans;
    const bool    conjugated = op == gr::math::TransposeOp::ConjTrans;
    gr::Tensor<T> result({y.size()});
    for (std::size_t i = 0UZ; i < y.size(); ++i) {
        T sum{};
        for (std::size_t k = 0UZ; k < x.size(); ++k) {
            const T a = transposed ? A[k, i] : A[i, k];
            sum += (conjugated ? conjugateOf(a) : a) * x[k];
        }
        result[i] = alpha * sum + beta * y[i];
    }
    return result;
}

const boost::ut::suite<"Level 2b: GEMV in each transpose form"> _level3b_gemv_forms = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using namespace gr::math;
    using enum TransposeOp;

    "the product with a vector matches the definition in each transpose form"_test = []<typename T> {
        using Real       = decltype(std::abs(T{}));
        const auto value = [](double re, [[maybe_unused]] double im) {
            if constexpr (gr::meta::complex_like<T>) {
                return T{static_cast<Real>(re), static_cast<Real>(im)};
            } else {
                return static_cast<T>(re);
            }
        };
        const auto vectorOf = [&value](std::size_t n, std::size_t phase) {
            Tensor<T> v({n});
            for (std::size_t k = 0UZ; k < n; ++k) {
                v[k] = value(static_cast<double>((k + phase) % 4) - 1.5, static_cast<double>((2 * k + phase) % 3) - 1.0);
            }
            return v;
        };
        const T alpha = value(0.5, -1.0);
        const T beta  = value(2.0, 0.5);
        // the real kernels run their vector loops above 64 columns, and from 32 for a transposed A; 41 and 83 leave a tail
        for (const auto& [m, n] : {std::array{2UZ, 3UZ}, std::array{41UZ, 83UZ}, std::array{83UZ, 41UZ}}) {
            Tensor<T> A({m, n});
            for (std::size_t i = 0UZ; i < m; ++i) {
                for (std::size_t j = 0UZ; j < n; ++j) {
                    A[i, j] = value(static_cast<double>((i + 2 * j) % 7) - 3.0, static_cast<double>((3 * i + j) % 5) - 2.0);
                }
            }
            const auto check = [&]<TransposeOp op>(std::string_view form) {
                const Tensor<T> x        = vectorOf(op == NoTrans ? n : m, 0UZ);
                Tensor<T>       y        = vectorOf(op == NoTrans ? m : n, 1UZ);
                const Tensor<T> expected = gemvByDefinition<op>(A, x, y, alpha, beta);
                gemv<op>(y, A, x, alpha, beta);
                expect(sameEntries(y, expected)) << form << m << "x" << n;
                gemv<op>(y, A, x);
                expect(sameEntries(y, gemvByDefinition<op>(A, x, y, T{1}, T{0}))) << form << m << "x" << n << "with the default factors";
            };
            check.template operator()<NoTrans>("A x");
            check.template operator()<Trans>("A^T x");
            check.template operator()<ConjTrans>("A^H x");
        }
    } | std::tuple<float, double, std::complex<float>, std::complex<double>>{};
};

int main() { /* tests are automatically registered and executed */ return 0; }
