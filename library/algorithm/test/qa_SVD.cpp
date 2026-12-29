#include <boost/ut.hpp>

#include <gnuradio-4.0/Tensor.hpp>
#include <gnuradio-4.0/algorithm/math/SVD.hpp>
#include <gnuradio-4.0/algorithm/math/TensorMath.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <functional>
#include <limits>
#include <numbers>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace gr::math;

template<typename T, svd::Algorithm Algo>
struct SvdTestConfig {
    using value_type                          = T;
    static constexpr svd::Algorithm algorithm = Algo;

    static std::string name() {
        std::string typeName = gr::meta::complex_like<T> ? "complex" : (std::is_same_v<T, float> ? "float" : "double");
        std::string algoName = Algo == svd::Algorithm::Jacobi ? "Jacobi" : "GolubReinsch";
        return typeName + "/" + algoName;
    }
};

// gesvd's Auto takes Golub-Reinsch for a real element type and Jacobi for a complex one, for which Golub-Reinsch falls back to Jacobi.
using RealSvdConfigs = std::tuple<                       //
    SvdTestConfig<double, svd::Algorithm::Jacobi>,       //
    SvdTestConfig<double, svd::Algorithm::GolubReinsch>, //
    SvdTestConfig<float, svd::Algorithm::Jacobi>,        //
    SvdTestConfig<float, svd::Algorithm::GolubReinsch>>; //

using AllSvdConfigs = std::tuple<                                //
    SvdTestConfig<double, svd::Algorithm::Jacobi>,               //
    SvdTestConfig<double, svd::Algorithm::GolubReinsch>,         //
    SvdTestConfig<float, svd::Algorithm::Jacobi>,                //
    SvdTestConfig<float, svd::Algorithm::GolubReinsch>,          //
    SvdTestConfig<std::complex<double>, svd::Algorithm::Jacobi>, //
    SvdTestConfig<std::complex<float>, svd::Algorithm::Jacobi>>; //

// ============================================================================
// Test Helpers
// ============================================================================

template<gr::TensorLike Tensor>
void randomize(Tensor& tensor, typename Tensor::value_type min = typename Tensor::value_type{-1}, typename Tensor::value_type max = typename Tensor::value_type{1}, unsigned seed = 42) {
    using T = typename Tensor::value_type;
    std::mt19937 gen(seed);

    std::uniform_real_distribution<T> dis(min, max);
    for (auto& x : tensor) {
        x = dis(gen);
    }
}

template<typename T>
[[nodiscard]] bool approx_equal(T a, T b, gr::meta::fundamental_base_value_type_t<T> epsilon = static_cast<gr::meta::fundamental_base_value_type_t<T>>(1e-6)) {
    if constexpr (gr::meta::complex_like<T>) {
        return std::abs(a - b) <= epsilon;
    } else {
        return std::abs(a - b) <= epsilon * std::max(T{1}, std::max(std::abs(a), std::abs(b)));
    }
}

template<typename T>
[[nodiscard]] constexpr gr::meta::fundamental_base_value_type_t<T> defaultTolerance() {
    using RealT = gr::meta::fundamental_base_value_type_t<T>;
    return std::is_same_v<RealT, float> ? static_cast<RealT>(1e-4f) : static_cast<RealT>(1e-9f);
}

// The measured errors of one decomposition, each divided by max(m, n) * eps of the element type.
struct SvdRatios {
    svd::Status status = svd::Status::InvalidInput;
    std::size_t uRows  = 0;
    std::size_t uCols  = 0;
    std::size_t vRows  = 0;
    std::size_t vCols  = 0;
    std::size_t sSize  = 0;
    long double reconstruction{0}; // ||A - U diag(S) V^H||_F / ||A||_F over the first S.size() columns
    long double orthogonalityU{0}; // max |U^H U - I| over every column of U
    long double orthogonalityV{0}; // max |V^H V - I| over every column of V
    long double singularValues{0}; // max |S_l - expected_l| / expected_0
};

// The bound of each ratio in SvdRatios.
constexpr long double kRatioBound = 50.0L;

template<typename T>
[[nodiscard]] std::complex<long double> toLongDouble(T value) {
    if constexpr (gr::meta::complex_like<T>) {
        return {static_cast<long double>(value.real()), static_cast<long double>(value.imag())};
    } else {
        return {static_cast<long double>(value), 0.0L};
    }
}

// The larger of two errors, infinity for an error that is NaN: std::max(worst, NaN) returns worst.
[[nodiscard]] long double largerError(long double worst, long double error) { return std::isnan(error) ? std::numeric_limits<long double>::infinity() : std::max(worst, error); }

template<typename T>
[[nodiscard]] long double orthogonalityError(const gr::Tensor<T>& Q) {
    long double worst{0};
    for (std::size_t a = 0; a < Q.extent(1); ++a) {
        for (std::size_t b = 0; b < Q.extent(1); ++b) {
            std::complex<long double> sum{0};
            for (std::size_t r = 0; r < Q.extent(0); ++r) {
                sum += std::conj(toLongDouble(Q[r, a])) * toLongDouble(Q[r, b]);
            }
            if (a == b) {
                sum -= 1.0L;
            }
            worst = largerError(worst, std::abs(sum));
        }
    }
    return worst;
}

// The m x n matrix `scale * entries`, the entries row by row.
template<typename T>
[[nodiscard]] gr::Tensor<T> scaledMatrix(std::size_t m, std::size_t n, gr::meta::fundamental_base_value_type_t<T> scale, std::initializer_list<long double> entries) {
    using RealT = gr::meta::fundamental_base_value_type_t<T>;
    gr::Tensor<T> A({m, n});
    std::size_t   index = 0;
    for (long double entry : entries) {
        A.data()[index++] = T{scale * static_cast<RealT>(entry)};
    }
    return A;
}

template<typename T, typename RealT = gr::meta::fundamental_base_value_type_t<T>>
[[nodiscard]] SvdRatios ratiosOf(const gr::Tensor<T>& A, svd::Status status, const gr::Tensor<T>& U, const gr::Tensor<RealT>& S, const gr::Tensor<T>& V, const std::vector<long double>& expected) {
    const std::size_t m    = A.extent(0);
    const std::size_t n    = A.extent(1);
    const long double unit = static_cast<long double>(std::max(m, n)) * static_cast<long double>(std::numeric_limits<RealT>::epsilon());

    SvdRatios ratios;
    ratios.status = status;
    ratios.uRows  = U.extent(0);
    ratios.uCols  = U.extent(1);
    ratios.vRows  = V.extent(0);
    ratios.vCols  = V.extent(1);
    ratios.sSize  = S.size();
    if (U.extent(0) != m || V.extent(0) != n || U.extent(1) < S.size() || V.extent(1) < S.size()) {
        ratios.reconstruction = std::numeric_limits<long double>::infinity();
        return ratios;
    }

    // A and S enter the sums times 2^-shift, which brings the largest part of A into [1, 2). The squares then stay
    // in range where long double has the range of double.
    long double largestPart{0};
    for (const T& value : A) {
        const std::complex<long double> entry = toLongDouble(value);
        largestPart                           = std::max({largestPart, std::abs(entry.real()), std::abs(entry.imag())});
    }
    const int  shift   = largestPart > 0.0L && std::isfinite(largestPart) ? std::ilogb(largestPart) : 0;
    const auto shifted = [shift](std::complex<long double> z) { return std::complex<long double>{std::ldexp(z.real(), -shift), std::ldexp(z.imag(), -shift)}; };

    long double normA{0};
    long double normDiff{0};
    for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            std::complex<long double> sum{0};
            for (std::size_t l = 0; l < S.size(); ++l) {
                sum += toLongDouble(U[i, l]) * std::ldexp(static_cast<long double>(S[l]), -shift) * std::conj(toLongDouble(V[j, l]));
            }
            const std::complex<long double> entry = shifted(toLongDouble(A[i, j]));
            normA += std::norm(entry);
            normDiff += std::norm(entry - sum);
        }
    }
    ratios.reconstruction = (normA > 0.0L ? std::sqrt(normDiff / normA) : std::sqrt(normDiff)) / unit;
    ratios.orthogonalityU = orthogonalityError(U) / unit;
    ratios.orthogonalityV = orthogonalityError(V) / unit;
    const bool sortable   = std::ranges::none_of(S, [](RealT value) { return std::isnan(value); });
    if (expected.size() == S.size() && !expected.empty() && sortable) {
        std::vector<long double> sorted(S.size());
        for (std::size_t l = 0; l < S.size(); ++l) {
            sorted[l] = static_cast<long double>(S[l]);
        }
        std::ranges::sort(sorted, std::greater<>{});
        long double worst{0};
        for (std::size_t l = 0; l < S.size(); ++l) {
            worst = std::max(worst, std::abs(sorted[l] - expected[l]));
        }
        ratios.singularValues = worst / (expected[0] * unit);
    } else if (!expected.empty()) {
        ratios.singularValues = std::numeric_limits<long double>::infinity();
    }
    return ratios;
}

// The ratios of gesvd(U, S, V, A) with the given algorithm.
template<typename T>
[[nodiscard]] SvdRatios svdRatios(const gr::Tensor<T>& A, svd::Algorithm algorithm, const std::vector<long double>& expected) {
    using RealT = gr::meta::fundamental_base_value_type_t<T>;
    svd::Config<RealT> config;
    config.algorithm = algorithm;
    gr::Tensor<T>     U, V;
    gr::Tensor<RealT> S;
    const svd::Status status = gesvd(U, S, V, A, config);
    return ratiosOf(A, status, U, S, V, expected);
}

// The largest singular value error of gesvd(S, A), divided by max(m, n) eps expected[0].
template<typename T>
[[nodiscard]] long double valuesOnlyRatio(const gr::Tensor<T>& A, svd::Algorithm algorithm, const std::vector<long double>& expected) {
    using RealT = gr::meta::fundamental_base_value_type_t<T>;
    svd::Config<RealT> config;
    config.algorithm = algorithm;
    gr::Tensor<RealT> S;
    if (gesvd(S, A, config) != svd::Status::Success || S.size() != expected.size() || expected.empty()) {
        return std::numeric_limits<long double>::infinity();
    }
    const long double unit = static_cast<long double>(std::max(A.extent(0), A.extent(1))) * static_cast<long double>(std::numeric_limits<RealT>::epsilon());
    long double       worst{0};
    for (std::size_t l = 0; l < S.size(); ++l) {
        worst = largerError(worst, std::abs(static_cast<long double>(S[l]) - expected[l]));
    }
    return worst / (expected[0] * unit);
}

template<typename T>
[[nodiscard]] std::string typeLabel() {
    if constexpr (gr::meta::complex_like<T>) {
        return std::is_same_v<T, std::complex<float>> ? "complex<float>" : "complex<double>";
    } else {
        return std::is_same_v<T, float> ? "float" : "double";
    }
}

// Expects Success from gesvd and every ratio at most kRatioBound.
template<typename T>
void expectSvdHolds(const gr::Tensor<T>& A, svd::Algorithm algorithm, const std::vector<long double>& expected, const std::string& label) {
    using boost::ut::expect;
    using boost::ut::le;
    const SvdRatios ratios = svdRatios(A, algorithm, expected);
    const auto      name   = typeLabel<T>() + " " + label;
    expect(ratios.status == svd::Status::Success) << name << "status" << static_cast<int>(ratios.status);
    expect(le(ratios.reconstruction, kRatioBound)) << name << "reconstruction";
    expect(le(ratios.orthogonalityU, kRatioBound)) << name << "orthogonality of U";
    expect(le(ratios.orthogonalityV, kRatioBound)) << name << "orthogonality of V";
    expect(le(ratios.singularValues, kRatioBound)) << name << "singular values";
}

const boost::ut::suite<"SVD Special Matrices"> _svd_special = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;

    "zero matrix has all singular values = 0"_test = []<typename Config> {
        using T     = Config::value_type;
        using RealT = gr::meta::fundamental_base_value_type_t<T>;

        Tensor<T> Z({3UZ, 4UZ});
        Z.fill(T{0});

        svd::Config<RealT> config;
        config.algorithm = Config::algorithm;

        Tensor<T>     U, V;
        Tensor<RealT> S;
        gesvd(U, S, V, Z, config);

        for (const auto& s : S) {
            expect(approx_equal(s, RealT{0}, defaultTolerance<T>())) << Config::name();
        }
    } | AllSvdConfigs{};
};

const boost::ut::suite<"SVD Large Matrices"> _svd_large = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;

    "50x50 random matrix"_test = []<typename Config> {
        using T     = Config::value_type;
        using RealT = gr::meta::fundamental_base_value_type_t<T>;

        if constexpr (!gr::meta::complex_like<T>) {
            Tensor<T> A({50UZ, 50UZ});
            randomize(A, T{-10}, T{10});

            svd::Config<RealT> config;
            config.algorithm = Config::algorithm;

            Tensor<T>     U, V;
            Tensor<RealT> S;
            auto          status = gesvd(U, S, V, A, config);

            expect(status == svd::Status::Success) << Config::name();
            expect(eq(S.size(), 50UZ)) << Config::name();

            for (std::size_t i = 0; i + 1 < S.size(); ++i) {
                expect(ge(S[i], S[i + 1])) << Config::name();
            }

            expect(le(ratiosOf(A, status, U, S, V, {}).reconstruction, kRatioBound)) << Config::name() << "reconstruction";
        }
    } | RealSvdConfigs{};
};

// A = s [[2, 1], [0, 1]] has the singular values s (sqrt(5) + 1) / sqrt(2) and s (sqrt(5) - 1) / sqrt(2).
std::vector<long double> upperTriangularSingularValues(long double s) {
    const long double root5 = std::sqrt(5.0L);
    return {s * (root5 + 1.0L) / std::sqrt(2.0L), s * (root5 - 1.0L) / std::sqrt(2.0L)};
}

const boost::ut::suite<"SVD on scaled and rank-deficient inputs"> _svd_hard_inputs = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using AllTypes = std::tuple<float, double, std::complex<float>, std::complex<double>>;

    "gesvd holds where the squares of the entries overflow or underflow"_test = []<typename T> {
        using RealT = gr::meta::fundamental_base_value_type_t<T>;
        // the squares of the entries pass the largest finite value at the first scale and round to zero at the second
        const RealT hugeScale = RealT{4} * std::sqrt(std::numeric_limits<RealT>::max());
        const RealT tinyScale = std::sqrt(std::numeric_limits<RealT>::denorm_min()) / RealT{4};
        expectSvdHolds(scaledMatrix<T>(2UZ, 2UZ, hugeScale, {2, 1, 0, 1}), svd::Algorithm::Jacobi, upperTriangularSingularValues(static_cast<long double>(hugeScale)), "s = 4 sqrt(max)");
        expectSvdHolds(scaledMatrix<T>(2UZ, 2UZ, tinyScale, {2, 1, 0, 1}), svd::Algorithm::Jacobi, upperTriangularSingularValues(static_cast<long double>(tinyScale)), "s = sqrt(denorm_min) / 4");
        expect(le(valuesOnlyRatio(scaledMatrix<T>(2UZ, 2UZ, hugeScale, {2, 1, 0, 1}), svd::Algorithm::Jacobi, upperTriangularSingularValues(static_cast<long double>(hugeScale))), kRatioBound)) << "values only, s = 4 sqrt(max)";
        expect(le(valuesOnlyRatio(scaledMatrix<T>(2UZ, 2UZ, tinyScale, {2, 1, 0, 1}), svd::Algorithm::Jacobi, upperTriangularSingularValues(static_cast<long double>(tinyScale))), kRatioBound)) << "values only, s = sqrt(denorm_min) / 4";
    } | AllTypes{};

    "U and V are orthonormal for rank-deficient input in both algorithms"_test = []<typename T> {
        for (const auto& [algorithm, name] : {std::pair{svd::Algorithm::Jacobi, "Jacobi"}, std::pair{svd::Algorithm::GolubReinsch, "Golub-Reinsch"}}) {
            const std::string prefix = std::string(name) + " ";
            // a zero singular value, a rounding-level one, a zero one that reaches V through the transposed path, and a zero diagonal
            expectSvdHolds(scaledMatrix<T>(2UZ, 2UZ, 1, {1, 0, 0, 0}), algorithm, {1.0L, 0.0L}, prefix + "[[1, 0], [0, 0]]");
            expectSvdHolds(scaledMatrix<T>(2UZ, 2UZ, 1, {1, 1, 0, 0}), algorithm, {std::sqrt(2.0L), 0.0L}, prefix + "[[1, 1], [0, 0]]");
            expectSvdHolds(scaledMatrix<T>(2UZ, 3UZ, 1, {1, 0, 0, 0, 0, 0}), algorithm, {1.0L, 0.0L}, prefix + "[[1, 0, 0], [0, 0, 0]]");
            expectSvdHolds(scaledMatrix<T>(2UZ, 2UZ, 1, {0, 1, 0, 0}), algorithm, {1.0L, 0.0L}, prefix + "[[0, 1], [0, 0]]");
        }
    } | AllTypes{};
};

const boost::ut::suite<"SVD Golub-Reinsch on hard inputs"> _svd_golub_reinsch_hard = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;
    using RealTypes = std::tuple<float, double>;

    "Golub-Reinsch deflates a block of rounding residue"_test = [] {
        // the 32 x 33 Hankel matrix of 64 samples of a tone of period 10 has rank 2
        Tensor<float> A({32UZ, 33UZ});
        for (std::size_t i = 0UZ; i < 32UZ; ++i) {
            for (std::size_t j = 0UZ; j < 33UZ; ++j) {
                const double phase = 2.0 * std::numbers::pi * static_cast<double>(i + j) / 10.0 + 0.4;
                A[i, j]            = static_cast<float>(0.3 * std::sin(phase));
            }
        }
        expectSvdHolds(A, svd::Algorithm::GolubReinsch, {}, "Hankel of a tone of period 10");
    };

    "Golub-Reinsch keeps the relative accuracy of a block far below the largest entry"_test = []<typename T> {
        using RealT   = gr::meta::fundamental_base_value_type_t<T>;
        const RealT a = std::is_same_v<RealT, float> ? static_cast<RealT>(1e-9f) : static_cast<RealT>(1e-20);
        // A = [[1, 0, 0], [0, a, a], [0, 0, a]] with a below eps: the lower block has the singular values a (sqrt(5) +- 1) / 2
        const long double              al    = static_cast<long double>(a);
        const long double              root5 = std::sqrt(5.0L);
        const std::vector<long double> expected{1.0L, al * (root5 + 1.0L) / 2.0L, al * (root5 - 1.0L) / 2.0L};
        const Tensor<T>                A = scaledMatrix<T>(3UZ, 3UZ, 1, {1, 0, 0, 0, al, al, 0, 0, al});
        expectSvdHolds(A, svd::Algorithm::GolubReinsch, expected, "[[1, 0, 0], [0, a, a], [0, 0, a]]");

        svd::Config<RealT> config;
        config.algorithm = svd::Algorithm::GolubReinsch;
        Tensor<T>     U, V;
        Tensor<RealT> S;
        expect(gesvd(U, S, V, A, config) == svd::Status::Success);
        expect(eq(S.size(), expected.size()));
        // each small singular value within the bound relative to itself
        const long double unit = 3.0L * static_cast<long double>(std::numeric_limits<RealT>::epsilon());
        for (std::size_t l = 1UZ; l < std::min(S.size(), expected.size()); ++l) {
            expect(le(std::abs(static_cast<long double>(S[l]) - expected[l]) / (expected[l] * unit), kRatioBound)) << "relative error of singular value" << l;
        }
    } | RealTypes{};

    "Golub-Reinsch keeps a small singular value under a loose tolerance"_test = []<typename T> {
        using RealT           = gr::meta::fundamental_base_value_type_t<T>;
        const RealT tolerance = std::is_same_v<RealT, float> ? static_cast<RealT>(1e-2f) : static_cast<RealT>(1e-6);
        const RealT d         = tolerance / RealT{10};
        // A = [[1, 1], [0, d]]: sigma_1 sigma_2 = d and sigma_1^2 + sigma_2^2 = 2 + d^2
        const long double dl     = static_cast<long double>(d);
        const long double sumSq  = 2.0L + dl * dl;
        const long double sigma1 = std::sqrt((sumSq + std::sqrt(sumSq * sumSq - 4.0L * dl * dl)) / 2.0L);

        const Tensor<T>    A = scaledMatrix<T>(2UZ, 2UZ, 1, {1, 1, 0, static_cast<long double>(d)});
        svd::Config<RealT> config;
        config.algorithm = svd::Algorithm::GolubReinsch;
        config.tolerance = tolerance;
        Tensor<T>       U, V;
        Tensor<RealT>   S;
        const auto      status = gesvd(U, S, V, A, config);
        const SvdRatios ratios = ratiosOf(A, status, U, S, V, {sigma1, dl / sigma1});
        // the loose tolerance bounds the reconstruction error; sigma_2 keeps the bound of the default tolerance
        const long double unit = 2.0L * static_cast<long double>(std::numeric_limits<RealT>::epsilon());
        expect(ratios.status == svd::Status::Success);
        expect(le(ratios.reconstruction * unit, static_cast<long double>(tolerance))) << "reconstruction";
        expect(le(ratios.singularValues, kRatioBound)) << "singular values";
    } | RealTypes{};
};

const boost::ut::suite<"SVD Full Matrices"> _svd_full_matrices = [] {
    using namespace boost::ut;
    using namespace boost::ut::literals;
    using gr::Tensor;

    "a rank-2 matrix, its transpose, a row and a column factor in every configuration"_test = []<typename Config> {
        using T     = Config::value_type;
        using RealT = gr::meta::fundamental_base_value_type_t<T>;
        // sigma_1^2 + sigma_2^2 = 650, the sum of the squared entries, and (sigma_1 sigma_2)^2 = 1080, the sum of the squared 2 x 2 minors
        const long double              root  = std::sqrt(650.0L * 650.0L - 4.0L * 1080.0L);
        const long double              first = std::sqrt((650.0L + root) / 2.0L);
        const std::vector<long double> rankTwo{first, std::sqrt(1080.0L) / first, 0.0L};
        const std::vector<long double> rankOne{std::sqrt(55.0L)};
        const auto                     phased = [](Tensor<T> A) {
            if constexpr (gr::meta::complex_like<T>) {
                for (std::size_t i = 0UZ; i < A.extent(0); ++i) {
                    for (std::size_t j = 0UZ; j < A.extent(1); ++j) {
                        A[i, j] *= std::polar(RealT{1}, static_cast<RealT>(0.7 * static_cast<double>(i) - 1.1 * static_cast<double>(j)));
                    }
                }
            }
            return A;
        };
        const std::array<std::pair<Tensor<T>, std::vector<long double>>, 4> inputs{{
            {phased(scaledMatrix<T>(4UZ, 3UZ, 1, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12})), rankTwo},
            {phased(scaledMatrix<T>(3UZ, 4UZ, 1, {1, 4, 7, 10, 2, 5, 8, 11, 3, 6, 9, 12})), rankTwo},
            {phased(scaledMatrix<T>(1UZ, 5UZ, 1, {1, 2, 3, 4, 5})), rankOne},
            {phased(scaledMatrix<T>(5UZ, 1UZ, 1, {1, 2, 3, 4, 5})), rankOne},
        }};
        for (const auto& [A, expected] : inputs) {
            const std::size_t m = A.extent(0);
            const std::size_t n = A.extent(1);
            const std::size_t k = std::min(m, n);
            for (const bool full : {true, false}) {
                svd::Config<RealT> config;
                config.algorithm    = Config::algorithm;
                config.fullMatrices = full;
                Tensor<T>         U, V;
                Tensor<RealT>     S;
                const svd::Status status = gesvd(U, S, V, A, config);
                const SvdRatios   ratios = ratiosOf(A, status, U, S, V, expected);
                const auto        name   = Config::name() + " " + std::to_string(m) + "x" + std::to_string(n) + (full ? " full" : " thin");
                expect(ratios.status == svd::Status::Success) << name;
                expect(ratios.uRows == m && ratios.uCols == (full ? m : k) && ratios.vRows == n && ratios.vCols == (full ? n : k) && ratios.sSize == k) << name << "shapes";
                expect(std::ranges::is_sorted(S, std::greater<>{}) && S[k - 1UZ] >= RealT{0}) << name << "descending and not negative";
                expect(le(ratios.singularValues, kRatioBound)) << name << "singular values";
                expect(le(ratios.reconstruction, kRatioBound)) << name << "reconstruction";
                expect(le(ratios.orthogonalityU, kRatioBound)) << name << "orthogonality of U";
                expect(le(ratios.orthogonalityV, kRatioBound)) << name << "orthogonality of V";
            }
            expect(le(valuesOnlyRatio(A, Config::algorithm, expected), kRatioBound)) << Config::name() << "singular values alone, in descending order";

            Tensor<RealT>     alone;
            const long double tolerance = kRatioBound * static_cast<long double>(std::max(m, n)) * static_cast<long double>(std::numeric_limits<RealT>::epsilon()) * expected[0];
            expect(gesvd(alone, A) == svd::Status::Success);
            expect(std::ranges::equal(alone, expected, [tolerance](RealT value, long double known) { return std::abs(static_cast<long double>(value) - known) <= tolerance; })) << Config::name() << "singular values alone, with the default configuration";
        }
    } | AllSvdConfigs{};

    "k limits S, and U and V where they are thin"_test = [] {
        const Tensor<double> A = scaledMatrix<double>(4UZ, 3UZ, 1.0, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12});
        for (const bool full : {true, false}) {
            svd::Config<double> config;
            config.k            = 1;
            config.fullMatrices = full;
            Tensor<double> U, S, V;
            expect(gesvd(U, S, V, A, config) == svd::Status::EarlyReturn);
            expect(eq(S.size(), 1UZ));
            expect(eq(U.extent(1), full ? 4UZ : 1UZ));
            expect(eq(V.extent(1), full ? 3UZ : 1UZ));
            expect(le(orthogonalityError(U), kRatioBound * 4.0L * static_cast<long double>(std::numeric_limits<double>::epsilon())));
            expect(le(orthogonalityError(V), kRatioBound * 4.0L * static_cast<long double>(std::numeric_limits<double>::epsilon())));
        }
    };

    "full matrices of an empty input are identities"_test = [] {
        const Tensor<double> A({0UZ, 3UZ});
        svd::Config<double>  config;
        config.fullMatrices = true;
        Tensor<double> U, S, V;
        expect(gesvd(U, S, V, A, config) == svd::Status::Success);
        expect(eq(U.extent(0), 0UZ) && eq(U.extent(1), 0UZ));
        expect(eq(V.extent(0), 3UZ) && eq(V.extent(1), 3UZ));
        expect(eq(orthogonalityError(V), 0.0L));
    };
};

int main() { /* not needed for boost-ut */ return 0; }
