#include <gmock/gmock.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <exception>
#include <optional>
#include <ranges>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "mippp/solvers/highs/all.hpp"

using namespace mippp;

#include "test_suites/all.hpp"

MIPPP_API_VERSION_TEST(HiGHS_api, highs_api, "HIGHS")

struct highs_lp_test : public model_test<highs_api, highs_lp> {
    static void SetUpTestSuite() { construct_api("HIGHS"); }
};
INSTANTIATE_TEST(HiGHS_lp, LpModelTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, EnumerableEntitiesTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ReadableObjectiveTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ModifiableObjectiveTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ReadableVariablesBoundsTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ModifiableVariablesBoundsTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, NamedVariablesTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, NamedConstraintsTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, AddColumnTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, RemoveConstraintTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, RemoveVariableTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ReadableConstraintsTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ReadableConstraintBoundsTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ModifiableConstraintBoundsTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, IisByDeletionTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, DualSolutionTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ReducedCostsTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, LpStatusTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, CuttingStockTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, ColumnManagerTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, LpFuzzyTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, TimeLimitTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, IterationLimitTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, LpBasisTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, LpBasisWarmStartTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, VerbosityTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_lp, LpAlgorithmTest, highs_lp_test);

// HiGHS has a simplex of either side, and no interior point without
// crossover that MIP++ lists: it then reports a feasible LP as unknown where
// its dual point fails postsolve, and fails outright on an unbounded one.
// The selector is an LP member: a QP or a MIP has solvers of its own.
static_assert(has_lp_algorithm<highs_lp>);
static_assert(has_lp_algorithm<highs_lp, lp_algorithm::simplex>);
static_assert(has_lp_algorithm<highs_lp, lp_algorithm::primal_simplex>);
static_assert(has_lp_algorithm<highs_lp, lp_algorithm::dual_simplex>);
static_assert(has_lp_algorithm<highs_lp, lp_algorithm::interior_point>);
static_assert(!has_lp_algorithm<
              highs_lp, lp_algorithm::interior_point_without_crossover>);
static_assert(!has_lp_algorithm<highs_lp, lp_algorithm::other>);
static_assert(variant_with_alternative<model_lp_algorithm_t<highs_lp>,
                                       lp_algorithm::other>);
static_assert(!has_lp_algorithm<highs_qp>);
static_assert(!has_lp_algorithm<highs_milp>);

namespace {
int highs_info(highs_lp & model, const char * name) {
    highs::impl::v1::HighsInt value = -1;
    model.native_api()._check(
        model.native_api().getIntInfoValue(model.native_model(), name, &value));
    return static_cast<int>(value);
}
}  // namespace

// The shared suite cannot see which algorithm ran. HiGHS counts simplex and
// interior-point iterations apart, and names no simplex side: the two sides
// show as two different paths to the same optimum.
TEST_F(highs_lp_test, each_lp_algorithm_runs_the_one_it_names) {
    struct run {
        int simplex, interior;
    };
    const auto solved_under = [this](auto algorithm) {
        auto model = new_model();
        lp_algorithm_cases::build_dense_covering(model);
        model.set_lp_algorithm(algorithm);
        model.solve();
        EXPECT_TRUE(is_a<status::optimal>(model.get_status()));
        return run{highs_info(model, "simplex_iteration_count"),
                   highs_info(model, "ipm_iteration_count")};
    };
    const run primal = solved_under(lp_algorithm::primal_simplex{});
    const run dual = solved_under(lp_algorithm::dual_simplex{});
    const run either = solved_under(lp_algorithm::simplex{});
    const run interior = solved_under(lp_algorithm::interior_point{});
    const run automatic = solved_under(lp_algorithm::automatic{});
    EXPECT_GT(dual.simplex, 0);
    // from a dual feasible basis the dual simplex needs no first phase
    EXPECT_GT(primal.simplex, dual.simplex);
    EXPECT_GT(either.simplex, 0);
    EXPECT_LE(primal.interior, 0);
    EXPECT_LE(dual.interior, 0);
    EXPECT_LE(either.interior, 0);
    EXPECT_GT(interior.interior, 0);
    // HiGHS's own choice for an LP is its dual simplex
    EXPECT_EQ(automatic.simplex, dual.simplex);
    EXPECT_LE(automatic.interior, 0);
}

// A solver no tag names reads as other, and so does a simplex side or a
// crossover switch that is not the one a tag writes.
TEST_F(highs_lp_test, a_native_solver_option_reads_as_other) {
    auto model = new_model();
    const auto & native = model.native_api();
    const auto set = [&](const char * option, const char * value) {
        native._check(
            native.setStringOptionValue(model.native_model(), option, value));
    };
    set("solver", "pdlp");
    EXPECT_TRUE(is<lp_algorithm::other>(model.get_lp_algorithm()));
    set("solver", "ipm");
    EXPECT_TRUE(is<lp_algorithm::interior_point>(model.get_lp_algorithm()));
    set("run_crossover", "off");
    EXPECT_TRUE(is<lp_algorithm::other>(model.get_lp_algorithm()));
    set("run_crossover", "on");
    set("solver", "choose");
    EXPECT_TRUE(is<lp_algorithm::automatic>(model.get_lp_algorithm()));
    native._check(
        native.setIntOptionValue(model.native_model(), "simplex_strategy", 4));
    EXPECT_TRUE(is<lp_algorithm::other>(model.get_lp_algorithm()));
}

// A <= row given a finite lower side is ranged: its sides still read back,
// its sense and rhs no longer exist.
TEST_F(highs_lp_test, ranged_row_has_no_sense_or_rhs) {
    using namespace operators;
    auto model = new_model();
    auto x = model.add_variable();
    auto c = model.add_constraint(x <= 3.);
    model.set_constraint_lower_bound(c, 1.);
    EXPECT_EQ(model.get_constraint_lower_bound(c), 1.);
    EXPECT_EQ(model.get_constraint_upper_bound(c), 3.);
    EXPECT_THROW((void)model.get_constraint_sense(c), std::runtime_error);
    EXPECT_THROW((void)model.get_constraint_rhs(c), std::runtime_error);
    EXPECT_THROW((void)model.get_constraint(c), std::runtime_error);
    model.set_constraint_lower_bound(c, -model.infinity());
    EXPECT_EQ(model.get_constraint_sense(c), constraint_sense::less_equal);
    EXPECT_EQ(model.get_constraint_rhs(c), 3.);
}

struct highs_milp_test : public model_test<highs_api, highs_milp> {
    static void SetUpTestSuite() { construct_api("HIGHS"); }
};
INSTANTIATE_TEST(HiGHS_milp, LpModelTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, MilpModelTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, EnumerableEntitiesTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ReadableObjectiveTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ModifiableObjectiveTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ReadableVariablesBoundsTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ModifiableVariablesBoundsTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, NamedVariablesTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, NamedConstraintsTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, AddColumnTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, RemoveConstraintTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, RemoveVariableTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ReadableConstraintsTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ReadableConstraintBoundsTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ModifiableConstraintBoundsTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, IisByDeletionTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, SudokuTest, highs_milp_test);
// INSTANTIATE_TEST(HiGHS_milp, MipStartTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, TimeLimitTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, TimeLimitIncumbentTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, OptimalityToleranceTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, MipGapTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, DualBoundTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, NodeCountTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, IntegralityToleranceTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, VerbosityTest, highs_milp_test);
// HiGHS has no call to add a cut from a callback: a row added there never
// reaches the relaxation.
// INSTANTIATE_TEST(HiGHS_milp, NodeRelaxationCallbackTest, highs_milp_test);
// INSTANTIATE_TEST(HiGHS_milp, UserCutsTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ProgressCallbackTest, highs_milp_test);
INSTANTIATE_TEST(HiGHS_milp, ProgressCallbackNodeCountTest, highs_milp_test);
// no candidate solution callback
// INSTANTIATE_TEST(HiGHS_milp, ProgressCallbackSharingTest, highs_milp_test);

struct highs_qp_test : public model_test<highs_api, highs_qp> {
    static void SetUpTestSuite() { construct_api("HIGHS"); }
};
INSTANTIATE_TEST(HiGHS_qp, LpModelTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, QpModelTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, EnumerableEntitiesTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ReadableObjectiveTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ReadableQuadraticObjectiveTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ModifiableObjectiveTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ReadableVariablesBoundsTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ModifiableVariablesBoundsTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, NamedVariablesTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, NamedConstraintsTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, AddColumnTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, RemoveConstraintTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, RemoveVariableTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ReadableConstraintsTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ReadableConstraintBoundsTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ModifiableConstraintBoundsTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, IisByDeletionTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, DualSolutionTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, LpStatusTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, CuttingStockTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, ColumnManagerTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, TimeLimitTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, IterationLimitTest, highs_qp_test);
INSTANTIATE_TEST(HiGHS_qp, VerbosityTest, highs_qp_test);

namespace {
// Cost swings of many pivots each make the time spent in HiGHS dwarf the
// final re-solve, which the halved value turns into a few dual simplex
// pivots: where the limit bounds the model's cumulative solve time, that
// re-solve stops before its first pivot.
template <typename Fixture>
void check_time_limit_bounds_each_solve(typename Fixture::model_type model) {
    using seconds = std::chrono::duration<double>;
    TimeLimitTest<Fixture>::build_dense_lp(model, 300);
    const auto x0 = model.variables().front();
    const double cost = model.get_objective_coefficient(x0);
    seconds spent{0};
    for(const double c : {cost, 1e4, cost, 1e4, cost}) {
        model.set_objective_coefficient(x0, c);
        const auto start = std::chrono::steady_clock::now();
        model.solve();
        spent += std::chrono::steady_clock::now() - start;
        ASSERT_TRUE(is_a<status::optimal>(model.get_status()));
    }
    model.set_time_limit(spent / 2);
    const auto solution = model.get_solution();
    auto largest = x0;
    for(auto v : model.variables())
        if(solution[v] > solution[largest]) largest = v;
    model.set_variable_upper_bound(largest, solution[largest] / 2);
    model.solve();
    EXPECT_TRUE(is_a<status::optimal>(model.get_status()))
        << "under a limit of " << (spent / 2).count() << " s";
}
}  // namespace
TEST_F(highs_lp_test, get_basis_throws_after_presolve_proves_infeasibility) {
    auto model = new_model();
    lp_basis_cases::build_infeasible(model);
    model.solve();
    ASSERT_TRUE(is_a<status::infeasible_or_unbounded>(model.get_status()));
    ASSERT_THROW(model.get_basis(), solver_error);
}
namespace {
// A basis naming what highs_lp's own snapshot does not list: HiGHS reads a
// fixed column as a side and has no superbasic code.
struct basis_with_unlisted_tags {
    using status =
        std::variant<basis_status::nonbasic, basis_status::basic,
                     basis_status::nonbasic_at_lower_bound,
                     basis_status::nonbasic_at_upper_bound,
                     basis_status::nonbasic_fixed, basis_status::superbasic,
                     basis_status::nonbasic_free>;
    model_basis_t<highs_lp> own;
    model_variable_t<highs_lp> fixed_column, free_column;
    status get_status(model_variable_t<highs_lp> v) const {
        if(v == fixed_column) return basis_status::nonbasic_fixed{};
        if(v == free_column) return basis_status::superbasic{};
        return std::visit([](auto tag) -> status { return tag; },
                          own.get_status(v));
    }
    auto get_status(model_constraint_t<highs_lp> c) const {
        return own.get_status(c);
    }
};
}  // namespace
// Both write as bare nonbasic, whose code lets HiGHS place the column.
TEST_F(highs_lp_test, set_basis_writes_unlisted_tags_as_bare_nonbasic) {
    const auto build = [](highs_lp & model) {
        lp_basis_cases::build_dense(model);
        return std::pair{
            model.add_variable(lp_basis_cases::bounds<highs_lp>(1.0, 1.0)),
            model.add_variable(
                lp_basis_cases::bounds<highs_lp>(std::nullopt, std::nullopt))};
    };
    const auto iterations = [](highs_lp & model) {
        using namespace highs::impl::v1;
        HighsInt count = -1;
        EXPECT_EQ(api->getIntInfoValue(model.native_model(),
                                       "simplex_iteration_count", &count),
                  0);
        return count;
    };
    auto a = new_model();
    build(a);
    a.solve();
    ASSERT_TRUE(is_a<status::optimal>(a.get_status()));
    ASSERT_GT(iterations(a), 0);
    auto b = new_model();
    const auto [fixed_column, free_column] = build(b);
    b.set_basis(
        basis_with_unlisted_tags{a.get_basis(), fixed_column, free_column});
    {
        using namespace highs::impl::v1;
        std::vector<HighsInt> col_status(b.num_variables()),
            row_status(b.num_constraints());
        ASSERT_EQ(api->getBasis(b.native_model(), col_status.data(),
                                row_status.data()),
                  0);
        for(const auto v : {fixed_column, free_column})
            ASSERT_EQ(col_status[static_cast<std::size_t>(b.native_id(v))],
                      kHighsBasisStatusNonbasic);
    }
    b.solve();
    ASSERT_TRUE(is_a<status::optimal>(b.get_status()));
    ASSERT_EQ(iterations(b), 0);
    ASSERT_NEAR(b.get_solution_value(), a.get_solution_value(),
                lp_basis_cases::tolerance(a.get_solution_value()));
}
// solve() does not run HiGHS once every column is removed, so HiGHS holds no
// solution to read, and Highs_getSolution fails from 1.16.
template <typename Model>
void expect_zero_results_without_columns(Model model) {
    using namespace operators;
    auto x = model.add_variable({.obj_coef = 1, .upper_bound = 3});
    auto c = model.add_constraint(x <= 2);
    model.set_maximization();
    model.solve();
    model.remove_variable(x);
    model.solve();
    EXPECT_NO_THROW((void)model.get_solution());
    if constexpr(has_dual_solution<Model>) {
        EXPECT_EQ(model.get_dual_solution()[c], 0.0);
    }
    if constexpr(has_reduced_costs<Model>) {
        EXPECT_NO_THROW((void)model.get_reduced_costs());
    }
}
TEST_F(highs_lp_test, results_without_columns_are_zero) {
    expect_zero_results_without_columns(new_model());
}
TEST_F(highs_milp_test, results_without_columns_are_zero) {
    expect_zero_results_without_columns(new_model());
}
TEST_F(highs_qp_test, results_without_columns_are_zero) {
    expect_zero_results_without_columns(new_model());
}

TEST_F(highs_lp_test, time_limit_bounds_each_solve) {
    check_time_limit_bounds_each_solve<highs_lp_test>(new_model());
}
TEST_F(highs_milp_test, time_limit_bounds_each_solve) {
    check_time_limit_bounds_each_solve<highs_milp_test>(new_model());
}
TEST_F(highs_qp_test, time_limit_bounds_each_solve) {
    check_time_limit_bounds_each_solve<highs_qp_test>(new_model());
}

// The removal shifts the native ids the Hessian is written with, and the
// re-solve meets the quadratic optimum, which a lost Hessian would leave
// unbounded.
TEST_F(highs_qp_test, deletion_filter_keeps_the_quadratic_objective) {
    using namespace operators;
    auto model = new_model();
    auto removed = model.add_variable();
    auto x = model.add_variable({.lower_bound = 0., .upper_bound = 1.});
    auto v = model.add_variable();
    model.remove_variable(removed);
    model.add_constraint(x >= 2.);
    model.set_quadratic_objective(v * v - 2 * v + x);
    const auto iis = compute_iis_by_deletion(model);
    EXPECT_TRUE(outcome_is<iis_outcome::irreducible>(iis.get_outcome()));
    ASSERT_QUAD_EXPR(model.get_quadratic_objective(), {{v, v, 1.}},
                     {{x, 1.}, {v, -2.}}, 0.);
    model.set_variable_upper_bound(x, 3.);
    model.solve();
    ASSERT_TRUE(is_a<status::optimal>(model.get_status()));
    EXPECT_NEAR(model.get_solution_value(), 1., TEST_EPSILON);
}

static_assert(has_iis<highs_lp>);
static_assert(has_iis<highs_qp>);
// the routine names no stop but the time limit
static_assert(
    std::same_as<native_iis_outcome_t<highs_lp>,
                 std::variant<iis_outcome::incomplete, iis_outcome::irreducible,
                              iis_outcome::feasible, iis_outcome::time_limit>>);
static_assert(std::same_as<native_iis_outcome_t<highs_qp>,
                           native_iis_outcome_t<highs_lp>>);
// the routine explains the relaxation only
static_assert(!has_iis<highs_milp>);
static_assert(has_lp_basis_warm_start<highs_lp>);
// the QP solver reports no simplex basis and ignores one it is given
static_assert(!has_lp_basis<highs_qp>);
static_assert(!has_lp_basis<highs_milp>);
// The code set_basis writes for each tag the statuses list, pinned without a
// library: a tag that loses its line in the table writes as its nearest
// base, which still compiles.
struct highs_basis_codes : highs_lp {
    using column_status = model_variable_basis_status_t<highs_lp>;
    using row_status = model_constraint_basis_status_t<highs_lp>;
    template <typename Tag>
    static constexpr auto column() {
        return _basis_code(column_status(std::in_place_type<Tag>));
    }
    template <typename Tag>
    static constexpr auto row() {
        return _basis_code(row_status(std::in_place_type<Tag>));
    }
};
TEST(highs_lp_basis_codes, one_per_listed_tag) {
    using namespace highs::impl::v1;
    using namespace basis_status;
    using codes = highs_basis_codes;
    // clang-format off
    static_assert(std::variant_size_v<codes::column_status> == 5);
    static_assert(std::variant_size_v<codes::row_status>    == 5);
    static_assert(codes::column<basic>()                   == kHighsBasisStatusBasic);
    static_assert(codes::column<nonbasic_at_lower_bound>() == kHighsBasisStatusLower);
    static_assert(codes::column<nonbasic_at_upper_bound>() == kHighsBasisStatusUpper);
    static_assert(codes::column<nonbasic_free>()           == kHighsBasisStatusZero);
    static_assert(codes::column<nonbasic>()                == kHighsBasisStatusNonbasic);
    static_assert(codes::row<basic>()                   == kHighsBasisStatusBasic);
    static_assert(codes::row<nonbasic_at_lower_bound>() == kHighsBasisStatusLower);
    static_assert(codes::row<nonbasic_at_upper_bound>() == kHighsBasisStatusUpper);
    static_assert(codes::row<nonbasic_free>()           == kHighsBasisStatusZero);
    static_assert(codes::row<nonbasic>()                == kHighsBasisStatusNonbasic);
    // clang-format on
}
static_assert(iis_by_deletion_model<highs_lp>);
static_assert(iis_by_deletion_model<highs_milp>);
static_assert(iis_by_deletion_model<highs_qp>);
// HiGHS ranges a row through its row-bound setters, so the filter writes the
// sides, not the sense and the rhs
static_assert(!detail::iis_rows_as_sense_and_rhs<highs_lp>);
static_assert(!detail::iis_rows_as_sense_and_rhs<highs_milp>);

// The sides each IisBoundStatus code names, pinned without a library: no
// answer a test can produce lists Dropped (-1) or Null (0), and a code past
// Boxed (4) is one a later release would add.
struct highs_iis_decoding : highs_lp {
    using highs_base::_iis_bound_sides;
};
static_assert(highs_iis_decoding::_iis_bound_sides(2) ==
              iis_sides{.lower = true});
static_assert(highs_iis_decoding::_iis_bound_sides(3) ==
              iis_sides{.upper = true});
static_assert(highs_iis_decoding::_iis_bound_sides(4) ==
              iis_sides{.lower = true, .upper = true});
static_assert(std::ranges::all_of(std::array{-1, 0, 1, 5}, [](int code) {
    return highs_iis_decoding::_iis_bound_sides(code) == iis_sides{};
}));

// A library reporting no version is taken to be a development build, newer
// than any release, so it runs the suite.
template <typename Model>
struct highs_iis_test : public model_test<highs_api, Model> {
    static void SetUpTestSuite() {
        model_test<highs_api, Model>::construct_api("HIGHS");
    }
    void SetUp() override {
        model_test<highs_api, Model>::SetUp();
        if(::testing::Test::HasFatalFailure() || ::testing::Test::IsSkipped() ||
           this->api == nullptr)
            return;
        const auto loaded = this->api->library_version();
        if(loaded && *loaded < highs_api::native_iis_release)
            GTEST_SKIP() << release_lacks << "compute_iis() needs HiGHS "
                         << to_string(highs_api::native_iis_release)
                         << " or later, " << this->api->library_path() << " is "
                         << to_string(*loaded);
    }

    // x in [0, 1] against x >= 2: the row's lower side and the upper bound
    static auto add_bound_row_conflict(Model & model) {
        using namespace operators;
        auto x = model.add_variable({.lower_bound = 0., .upper_bound = 1.});
        model.add_constraint(x >= 2.);
        return x;
    }
    // Three depots of 8 t for three stores ordering 9 t each, the six rows
    // being the only IIS. The route capacities keep presolve from finding
    // the conflict, so a solve needs simplex iterations to prove it.
    static void add_depot_store_conflict(Model & model) {
        using namespace operators;
        const auto sites = std::views::iota(0, 3);
        auto ship =
            model.add_variables(9, [](int i, int j) { return 3 * i + j; });
        for(int i : sites)
            for(int j : sites)
                model.set_variable_upper_bound(ship(i, j), 3 + (i + 2 * j) % 4);
        for(int i : sites)
            model.add_constraint(
                xsum(sites, [&, i](int j) { return ship(i, j); }) <= 8.);
        for(int j : sites)
            model.add_constraint(
                xsum(sites, [&, j](int i) { return ship(i, j); }) >= 9.);
    }
    // HiGHS lifts its simplex iteration limit for the routine and restores
    // it, so a limit that stops a solve leaves the answer whole.
    static void expect_answer_under_zero_iteration_limit(Model & model) {
        const auto iis = model.compute_iis();
        EXPECT_TRUE(outcome_is<iis_outcome::irreducible>(iis.get_outcome()));
        EXPECT_EQ(iis.num_constraint_members(), 6u);
        EXPECT_EQ(iis.num_variable_members(), 0u);
        EXPECT_EQ(model.get_iteration_limit(), 0u);
    }
    static int read_iis_strategy(const Model & model) {
        int value = 0;
        model.native_api()._check(model.native_api().getIntOptionValue(
            model.native_model(), "iis_strategy", &value));
        return value;
    }
    static double read_iis_time_limit(const Model & model) {
        double value = 0.;
        model.native_api()._check(model.native_api().getDoubleOptionValue(
            model.native_model(), "iis_time_limit", &value));
        return value;
    }
};
using highs_lp_iis_test = highs_iis_test<highs_lp>;
using highs_qp_iis_test = highs_iis_test<highs_qp>;
INSTANTIATE_TEST(HiGHS_lp, IisTest, highs_lp_test);
INSTANTIATE_TEST(HiGHS_qp, IisTest, highs_qp_test);

TEST(HiGHS_lp, compute_iis_below_native_floor_throws) {
    // inline, as MIPPP_API_VERSION_TEST does: GTEST_SKIP returns void, so no
    // helper returning the api can skip
    const highs_api * api = nullptr;
    try {
        api = &highs_api::load();
    } catch(const std::exception & e) {
        if(is_required_solver("HIGHS")) FAIL() << e.what();
        GTEST_SKIP() << backend_unavailable << e.what();
    }
    const auto loaded = api->library_version();
    if(!loaded || *loaded >= highs_api::native_iis_release)
        GTEST_SKIP() << "the loaded HiGHS has the native routine";
    using namespace operators;
    highs_lp model(*api);
    auto x = model.add_variable({.lower_bound = 0., .upper_bound = 1.});
    model.add_constraint(x >= 2.);
    model.solve();
    // the message names the floor and the library, so a generic failure of
    // the same exception type is told apart
    try {
        [[maybe_unused]] const auto iis = model.compute_iis();
        ADD_FAILURE() << "compute_iis() returned below the native floor";
    } catch(const feature_unavailable_error & e) {
        EXPECT_THAT(e.what(), ::testing::HasSubstr("1.14"));
        EXPECT_THAT(e.what(),
                    ::testing::HasSubstr(api->library_path().string()));
    }
    // the status is reset before the version check, so a throw leaves it too
    EXPECT_TRUE(is<status::unknown>(model.get_status()));
}

// The routine reads its own options, filled from the model's limit for the
// call only: nothing the wrapper set for the call may outlive it. The limit
// differs from the default iis_time_limit, so a missed restore shows.
TEST_F(highs_lp_iis_test, compute_iis_restores_its_options) {
    auto model = this->new_model();
    const int strategy_before = read_iis_strategy(model);
    const double iis_time_limit_before = read_iis_time_limit(model);
    model.set_time_limit(std::chrono::seconds(3));
    add_bound_row_conflict(model);
    const auto iis = model.compute_iis();
    EXPECT_TRUE(outcome_is<iis_outcome::irreducible>(iis.get_outcome()));
    EXPECT_EQ(read_iis_strategy(model), strategy_before);
    EXPECT_EQ(read_iis_time_limit(model), iis_time_limit_before);
}

TEST_F(highs_lp_iis_test, iteration_limit_does_not_stop_compute_iis) {
    auto model = this->new_model();
    add_depot_store_conflict(model);
    model.set_iteration_limit(0);
    model.solve();
    EXPECT_TRUE(is_a<status::iteration_limit>(model.get_status()));
    expect_answer_under_zero_iteration_limit(model);
}

// With a Hessian, the QP solver's iteration limit, which set_iteration_limit
// also writes, must not stop the routine either.
TEST_F(highs_qp_iis_test, iteration_limit_does_not_stop_compute_iis) {
    using namespace operators;
    auto model = this->new_model();
    add_depot_store_conflict(model);
    auto v = model.add_variable();
    model.set_quadratic_objective(v * v);
    model.set_iteration_limit(0);
    expect_answer_under_zero_iteration_limit(model);
}

TEST_F(highs_qp_iis_test, compute_iis_keeps_the_quadratic_objective) {
    using namespace operators;
    auto model = this->new_model();
    auto x = add_bound_row_conflict(model);
    auto v = model.add_variable();
    model.set_quadratic_objective(v * v + x);
    const auto iis = model.compute_iis();
    EXPECT_TRUE(outcome_is<iis_outcome::irreducible>(iis.get_outcome()));
    ASSERT_QUAD_EXPR(model.get_quadratic_objective(), {{v, v, 1.}},
                     {{x, 1.}, {v, 0.}}, 0.);
}

// The row brings the first nonzero, so HiGHS holds the matrix row-wise, and
// its answer is that row alone. The sides are written through the native
// call, so that the case does not depend on the row-bound setters. Without
// the column-wise switch, a gcc build usually still passes: the read past the
// array shows only under valgrind, in a clang build (segfault) or on a HiGHS
// built with assertions.
TEST_F(highs_lp_iis_test, one_row_answer_on_a_row_wise_matrix) {
    using namespace operators;
    auto model = this->new_model();
    auto x = model.add_variable();
    auto y = model.add_variable({.lower_bound = 0., .upper_bound = 1.});
    auto c = model.add_constraint(x >= 1.);
    model.add_constraint(y <= 3.);
    model.native_api()._check(model.native_api().changeRowBounds(
        model.native_model(), model.native_id(c), 1., 0.));
    const auto iis = model.compute_iis();
    EXPECT_TRUE(outcome_is<iis_outcome::irreducible>(iis.get_outcome()));
    EXPECT_TRUE(is<iis_status::member_both>(iis.get_status(c)));
    EXPECT_EQ(iis.num_constraint_members(), 1u);
    EXPECT_EQ(iis.num_variable_members(), 0u);
}

// HiGHS reports any crossed row as boxed, while 0, the activity of a row
// without terms, violates only one of the two sides.
TEST_F(highs_lp_iis_test, crossed_row_without_terms_keeps_one_side) {
    using namespace operators;
    constexpr auto & no_terms =
        empty_linear_expression<model_variable_t<highs_lp>, double>;
    struct crossed_row {
        double lower;
        double upper;
        bool lower_side_expected;
    };
    for(const crossed_row & r :
        {crossed_row{1., 0., true}, crossed_row{0., -1., false},
         crossed_row{2., -1., true}}) {
        SCOPED_TRACE(std::to_string(r.lower) + " > " + std::to_string(r.upper));
        auto model = this->new_model();
        auto x = model.add_variable({.lower_bound = 0., .upper_bound = 1.});
        auto c = model.add_constraint(no_terms >= r.lower);
        model.add_constraint(x <= 3.);
        model.native_api()._check(model.native_api().changeRowBounds(
            model.native_model(), model.native_id(c), r.lower, r.upper));
        const auto iis = model.compute_iis();
        EXPECT_TRUE(outcome_is<iis_outcome::irreducible>(iis.get_outcome()));
        if(r.lower_side_expected)
            EXPECT_TRUE(is<iis_status::member_lower>(iis.get_status(c)));
        else
            EXPECT_TRUE(is<iis_status::member_upper>(iis.get_status(c)));
        EXPECT_EQ(iis.num_constraint_members(), 1u);
        EXPECT_EQ(iis.num_variable_members(), 0u);
    }
}
