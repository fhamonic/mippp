#pragma once

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <format>
#include <map>
#include <ranges>
#include <stdexcept>
#include <vector>

#include "mippp/linear_constraint.hpp"
#include "mippp/model_concepts.hpp"

#include "assert_helper.hpp"

namespace mippp {

template <typename T>
struct RemoveConstraintTest : public T {
    using typename T::model_type;
    static_assert(has_remove_constraint<model_type>);
    static_assert(has_enumerable_constraints<model_type>);
};
TYPED_TEST_SUITE_P(RemoveConstraintTest);
GTEST_ALLOW_UNINSTANTIATED_PARAMETERIZED_TEST(RemoveConstraintTest);

// min 5 x1 + 4 x2 + 3 x3 is 12 at (2, 0.5, 0) under r1, r2 and r3, with duals
// 4, 0 and -1. Without r1 it is 8 at (0, 2, 0): 12 would mean that r2 went,
// and 10 that r3 went. Every case but the tail ones removes a row that rows
// added after it follow, since removing the last rows keeps the identity
// between handles and native rows and would test nothing.
namespace remove_constraint_cases {
template <typename M>
struct three_rows {
    model_variable_t<M> x1, x2, x3;
    model_constraint_t<M> r1, r2, r3;
};
template <typename M>
three_rows<M> build_three_rows(M & model) {
    using namespace operators;
    auto x1 = model.add_variable();
    auto x2 = model.add_variable();
    auto x3 = model.add_variable();
    model.set_minimization();
    model.set_objective(5 * x1 + 4 * x2 + 3 * x3);
    auto r1 = model.add_constraint(2 * x1 + 2 * x2 - x3 >= 5);
    auto r2 = model.add_constraint(4 * x1 + x2 + 2 * x3 <= 11);
    auto r3 = model.add_constraint(3 * x1 + 4 * x2 + 2 * x3 == 8);
    return {x1, x2, x3, r1, r2, r3};
}
template <typename M>
void expect_without_r1(M & model, const three_rows<M> & m) {
    model.solve();
    ASSERT_NEAR(model.get_solution_value(), 8.0, TEST_EPSILON);
    auto solution = model.get_solution();
    EXPECT_NEAR(solution[m.x1], 0.0, TEST_EPSILON);
    EXPECT_NEAR(solution[m.x2], 2.0, TEST_EPSILON);
    EXPECT_NEAR(solution[m.x3], 0.0, TEST_EPSILON);
}
// r1 replaced by r4: x1 >= 1, which reuses r1's id. The optimum is 10 at
// (1, 1.25, 0), nondegenerate, so the duals are unique.
template <typename M>
void expect_r4_for_r1(M & model, const three_rows<M> & m,
                      model_constraint_t<M> r4) {
    ASSERT_EQ(model.num_constraints(), 3u);
    ASSERT_EQ(r4, m.r1);
    ASSERT_NE(model.native_id(r4), model.native_id(m.r2));
    ASSERT_NE(model.native_id(r4), model.native_id(m.r3));
    model.solve();
    ASSERT_NEAR(model.get_solution_value(), 10.0, TEST_EPSILON);
    auto solution = model.get_solution();
    EXPECT_NEAR(solution[m.x1], 1.0, TEST_EPSILON);
    EXPECT_NEAR(solution[m.x2], 1.25, TEST_EPSILON);
    EXPECT_NEAR(solution[m.x3], 0.0, TEST_EPSILON);
    if constexpr(has_dual_solution<M>) {
        auto duals = model.get_dual_solution();
        EXPECT_NEAR(duals[m.r2], 0.0, TEST_EPSILON);
        EXPECT_NEAR(duals[m.r3], 1.0, TEST_EPSILON);
        EXPECT_NEAR(duals[r4], 2.0, TEST_EPSILON);
    }
}
}  // namespace remove_constraint_cases

TYPED_TEST_P(RemoveConstraintTest, remove_solve) {
    this->SkipOnLicenseError([this]() {
        auto model = this->new_model();
        const auto m = remove_constraint_cases::build_three_rows(model);
        model.remove_constraint(m.r1);
        ASSERT_EQ(model.num_constraints(), 2u);
        remove_constraint_cases::expect_without_r1(model, m);
    });
}

TYPED_TEST_P(RemoveConstraintTest, solve_remove_solve) {
    this->SkipOnLicenseError([this]() {
        auto model = this->new_model();
        const auto m = remove_constraint_cases::build_three_rows(model);
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 12.0, TEST_EPSILON);
        model.remove_constraint(m.r1);
        ASSERT_EQ(model.num_constraints(), 2u);
        remove_constraint_cases::expect_without_r1(model, m);
    });
}

TYPED_TEST_P(RemoveConstraintTest, remove_addconstr_solve) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        auto model = this->new_model();
        const auto m = remove_constraint_cases::build_three_rows(model);
        model.remove_constraint(m.r1);
        const auto r4 = model.add_constraint(m.x1 >= 1);
        remove_constraint_cases::expect_r4_for_r1(model, m, r4);
    });
}

TYPED_TEST_P(RemoveConstraintTest, solve_remove_addconstr_solve) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        auto model = this->new_model();
        const auto m = remove_constraint_cases::build_three_rows(model);
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 12.0, TEST_EPSILON);
        model.remove_constraint(m.r1);
        const auto r4 = model.add_constraint(m.x1 >= 1);
        remove_constraint_cases::expect_r4_for_r1(model, m, r4);
    });
}

// Both entries name rows that follow the removed one, whose native indices
// have moved.
TYPED_TEST_P(RemoveConstraintTest, remove_addcol_solve) {
    using M = typename TestFixture::model_type;
    if constexpr(!has_column_generation<M>) {
        GTEST_SKIP() << "no add_column";
    } else {
        this->SkipOnLicenseError([this]() {
            using namespace operators;
            auto model = this->new_model();
            auto x1 = model.add_variable();
            auto x3 = model.add_variable();
            model.set_minimization();
            model.set_objective(5 * x1 + 3 * x3);
            auto r1 = model.add_constraint(2 * x1 - x3 >= 5);
            auto r2 = model.add_constraint(4 * x1 + 2 * x3 <= 11);
            auto r3 = model.add_constraint(3 * x1 + 2 * x3 == 8);
            model.remove_constraint(r1);
            auto x2 = model.add_column({{r2, 1.0}, {r3, 4.0}},
                                       {.obj_coef = 4, .lower_bound = 0});
            model.solve();
            ASSERT_NEAR(model.get_solution_value(), 8.0, TEST_EPSILON);
            auto solution = model.get_solution();
            EXPECT_NEAR(solution[x1], 0.0, TEST_EPSILON);
            EXPECT_NEAR(solution[x2], 2.0, TEST_EPSILON);
            EXPECT_NEAR(solution[x3], 0.0, TEST_EPSILON);
        });
    }
}

TYPED_TEST_P(RemoveConstraintTest, remove_addnamedconstr_solve) {
    using M = typename TestFixture::model_type;
    if constexpr(!has_named_constraints<M>) {
        GTEST_SKIP() << "no constraint names";
    } else {
        this->SkipOnLicenseError([this]() {
            using namespace operators;
            auto model = this->new_model();
            const auto m = remove_constraint_cases::build_three_rows(model);
            model.set_constraint_name(m.r1, "r1");
            model.set_constraint_name(m.r2, "r2");
            model.set_constraint_name(m.r3, "r3");
            model.remove_constraint(m.r1);
            const auto r4 = model.add_constraint(m.x1 >= 1);
            model.set_constraint_name(r4, "r4");
            EXPECT_EQ(model.get_constraint_name(m.r2), "r2");
            EXPECT_EQ(model.get_constraint_name(m.r3), "r3");
            EXPECT_EQ(model.get_constraint_name(r4), "r4");
            remove_constraint_cases::expect_r4_for_r1(model, m, r4);
            // keyed_entities names the rows through their handles
            auto rows = model.add_constraints(
                named(std::views::iota(0, 2),
                      [](int i) { return std::format("k{}", i); }),
                [&](int i) { return m.x3 >= -1.0 - i; });
            EXPECT_EQ(model.get_constraint_name(rows(0)), "k0");
            EXPECT_EQ(model.get_constraint_name(rows(1)), "k1");
            EXPECT_EQ(model.get_constraint_name(m.r3), "r3");
        });
    }
}

// Removing a cut between two MILP solves, the reason to remove rows at all.
TYPED_TEST_P(RemoveConstraintTest, remove_cut_resolve) {
    using M = typename TestFixture::model_type;
    if constexpr(!milp_model<M>) {
        GTEST_SKIP() << "not a MILP model";
    } else {
        this->SkipOnLicenseError([this]() {
            using namespace operators;
            auto model = this->new_model();
            auto x = model.add_integer_variable(
                {.lower_bound = 0, .upper_bound = 3});
            auto y = model.add_integer_variable(
                {.lower_bound = 0, .upper_bound = 3});
            model.set_maximization();
            model.set_objective(x + y);
            model.add_constraint(2 * x + 2 * y <= 9);
            auto cut = model.add_constraint(x + y <= 2);
            model.add_constraint(x <= 3);
            model.solve();
            ASSERT_NEAR(model.get_solution_value(), 2.0, TEST_EPSILON);
            model.remove_constraint(cut);
            model.solve();
            ASSERT_NEAR(model.get_solution_value(), 4.0, TEST_EPSILON);
        });
    }
}

TYPED_TEST_P(RemoveConstraintTest, enumeration_skips_removed_constraints) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        auto model = this->new_model();
        auto x = model.add_variable();
        std::vector<model_constraint_t<decltype(model)>> cs;
        for(int i = 0; i < 5; ++i) cs.push_back(model.add_constraint(x >= -i));
        model.remove_constraint(cs[4]);
        EXPECT_ENUMERATED_CONSTRAINTS(model,
                                      std::vector{cs[0], cs[1], cs[2], cs[3]});
        model.remove_constraint(cs[1]);
        EXPECT_ENUMERATED_CONSTRAINTS(model, std::vector{cs[0], cs[2], cs[3]});
        EXPECT_ENUMERATED_VARIABLES(model, std::vector{x});
    });
}

TYPED_TEST_P(RemoveConstraintTest, enumeration_lists_recycled_ids_in_order) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        auto model = this->new_model();
        auto x = model.add_variable();
        std::vector<model_constraint_t<decltype(model)>> cs;
        for(int i = 0; i < 4; ++i) cs.push_back(model.add_constraint(x >= -i));
        model.remove_constraint(cs[1]);
        auto d = model.add_constraint(x <= 10);
        EXPECT_EQ(d, cs[1]);
        auto es = model.add_constraints(std::views::iota(0, 2),
                                        [&](int i) { return x <= 20 + i; });
        EXPECT_ENUMERATED_CONSTRAINTS(
            model, std::vector{cs[0], d, cs[2], cs[3], es(0), es(1)});
    });
}

// Each live row binds its own variable, whose objective weight is then its
// dual: a dual read through the wrong row shows.
TYPED_TEST_P(RemoveConstraintTest, duals_read_every_enumerated_constraint) {
    using M = typename TestFixture::model_type;
    if constexpr(!has_dual_solution<M>) {
        GTEST_SKIP() << "no dual solution";
    } else {
        this->SkipOnLicenseError([this]() {
            using namespace operators;
            auto model = this->new_model();
            std::vector<model_variable_t<M>> xs;
            for(int i = 0; i < 6; ++i) xs.push_back(model.add_variable());
            std::vector<model_constraint_t<M>> cs;
            for(auto x : xs) cs.push_back(model.add_constraint(x >= 1));
            model.set_minimization();
            model.set_objective(xsum(std::views::iota(0, 6), [&](int i) {
                return (i + 1.0) * xs[static_cast<std::size_t>(i)];
            }));
            model.remove_constraint(cs[1]);
            model.remove_constraint(cs[3]);
            auto d = model.add_constraint(xs[1] >= 1);
            std::map<std::size_t, double> weight_of = {{cs[0].uid(), 1.0},
                                                       {cs[2].uid(), 3.0},
                                                       {cs[4].uid(), 5.0},
                                                       {cs[5].uid(), 6.0},
                                                       {d.uid(), 2.0}};
            model.solve();
            ASSERT_NEAR(model.get_solution_value(), 17.0, TEST_EPSILON);
            auto duals = model.get_dual_solution();
            const auto live = model.constraints();
            ASSERT_EQ(std::ranges::size(live), weight_of.size());
            for(auto c : live)
                EXPECT_NEAR(duals[c], weight_of.at(c.uid()), TEST_EPSILON);
        });
    }
}

TYPED_TEST_P(RemoveConstraintTest,
             removing_every_enumerated_constraint_empties_the_model) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        auto model = this->new_model();
        auto x = model.add_variable({.lower_bound = 0, .upper_bound = 1});
        auto y = model.add_variable({.lower_bound = 0, .upper_bound = 2});
        model.add_constraint(x + y <= 1);
        model.add_constraint(x <= 0.5);
        model.add_constraint(y <= 0.5);
        for(auto c : model.constraints()) model.remove_constraint(c);
        EXPECT_EQ(model.num_constraints(), 0u);
        EXPECT_TRUE(std::ranges::empty(model.constraints()));
        model.add_constraint(x + y <= 1);
        model.add_constraint(x <= 0.5);
        model.remove_constraints(model.constraints());
        EXPECT_EQ(model.num_constraints(), 0u);
        EXPECT_TRUE(std::ranges::empty(model.constraints()));
        model.set_maximization();
        model.set_objective(x + y);
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 3.0, TEST_EPSILON);
    });
}

// The first removal turns on the row remapping, so each snapshot is checked
// across a removal taken before it and one taken after.
TYPED_TEST_P(RemoveConstraintTest, dual_snapshots_survive_later_removals) {
    using M = typename TestFixture::model_type;
    if constexpr(!has_dual_solution<M>) {
        GTEST_SKIP() << "no dual solution";
    } else {
        this->SkipOnLicenseError([this]() {
            auto model = this->new_model();
            const auto m = remove_constraint_cases::build_three_rows(model);
            model.solve();
            const auto before_any = model.get_dual_solution();
            model.remove_constraint(m.r1);
            EXPECT_NEAR(before_any[m.r1], 4.0, TEST_EPSILON);
            EXPECT_NEAR(before_any[m.r2], 0.0, TEST_EPSILON);
            EXPECT_NEAR(before_any[m.r3], -1.0, TEST_EPSILON);
            model.solve();
            const auto remapped = model.get_dual_solution();
            model.remove_constraint(m.r2);
            EXPECT_NEAR(remapped[m.r2], 0.0, TEST_EPSILON);
            EXPECT_NEAR(remapped[m.r3], 1.0, TEST_EPSILON);
        });
    }
}

namespace remove_constraint_cases {
// x_i >= i + 1 on x_0..x_3, min sum x: each row holds its own variable up
template <typename M>
auto build_staircase(M & model) {
    using namespace operators;
    std::vector<model_variable_t<M>> xs;
    for(int i = 0; i < 4; ++i) xs.push_back(model.add_variable());
    std::vector<model_constraint_t<M>> cs;
    for(int i = 0; i < 4; ++i)
        cs.push_back(
            model.add_constraint(xs[static_cast<std::size_t>(i)] >= i + 1.0));
    model.set_minimization();
    model.set_objective(xsum(xs));
    return std::pair{xs, cs};
}
}  // namespace remove_constraint_cases

TYPED_TEST_P(RemoveConstraintTest, remove_constraints_takes_an_unsorted_set) {
    this->SkipOnLicenseError([this]() {
        auto model = this->new_model();
        const auto [xs, cs] = remove_constraint_cases::build_staircase(model);
        model.remove_constraints(std::vector{cs[3], cs[0]});
        EXPECT_ENUMERATED_CONSTRAINTS(model, std::vector{cs[1], cs[2]});
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 5.0, TEST_EPSILON);
        auto solution = model.get_solution();
        EXPECT_NEAR(solution[xs[1]], 2.0, TEST_EPSILON);
        EXPECT_NEAR(solution[xs[2]], 3.0, TEST_EPSILON);
        // the last native row and one before it
        model.remove_constraints(std::vector{cs[2], cs[1]});
        EXPECT_EQ(model.num_constraints(), 0u);
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 0.0, TEST_EPSILON);
    });
}

TYPED_TEST_P(RemoveConstraintTest, remove_constraints_takes_a_repeated_handle) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        auto model = this->new_model();
        const auto [xs, cs] = remove_constraint_cases::build_staircase(model);
        model.remove_constraints(std::vector{cs[1], cs[1]});
        EXPECT_ENUMERATED_CONSTRAINTS(model, std::vector{cs[0], cs[2], cs[3]});
        auto d = model.add_constraint(xs[1] >= 2);
        auto e = model.add_constraint(xs[1] >= 1);
        EXPECT_NE(d, e);
        EXPECT_ENUMERATED_CONSTRAINTS(model,
                                      std::vector{cs[0], cs[2], cs[3], d, e});
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 10.0, TEST_EPSILON);
    });
}

TYPED_TEST_P(RemoveConstraintTest, keyed_add_constraints_after_a_removal) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        using M = typename TestFixture::model_type;
        auto model = this->new_model();
        std::vector<model_variable_t<M>> xs;
        for(int i = 0; i < 3; ++i) xs.push_back(model.add_variable());
        auto r = model.add_constraint(xsum(xs) <= 10);
        auto s = model.add_constraint(xs[0] <= 5);
        model.remove_constraint(r);
        auto rows = model.add_constraints(std::views::iota(0, 3), [&](int k) {
            return xs[static_cast<std::size_t>(k)] >= k + 1.0;
        });
        EXPECT_NE(rows(0), s);
        EXPECT_NE(rows(0), rows(1));
        EXPECT_NE(rows(1), rows(2));
        EXPECT_ENUMERATED_CONSTRAINTS(
            model, std::vector{s, rows(0), rows(1), rows(2)});
        model.set_minimization();
        model.set_objective(xsum(xs));
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 6.0, TEST_EPSILON);
        if constexpr(has_dual_solution<M>) {
            auto duals = model.get_dual_solution();
            EXPECT_NEAR(duals[s], 0.0, TEST_EPSILON);
            for(int k = 0; k < 3; ++k)
                EXPECT_NEAR(duals[rows(k)], 1.0, TEST_EPSILON);
        }
        if constexpr(has_readable_constraint_rhs<M>) {
            for(int k = 0; k < 3; ++k)
                EXPECT_NEAR(model.get_constraint_rhs(rows(k)), k + 1.0,
                            TEST_EPSILON);
        }
    });
}

// The lhs of a survivor names its columns by handle, before and after a
// column removal that moves the native column indices too.
TYPED_TEST_P(RemoveConstraintTest, survivors_read_back_after_a_removal) {
    using M = typename TestFixture::model_type;
    if constexpr(!has_readable_constraints<M>) {
        GTEST_SKIP() << "no readable constraints";
    } else {
        this->SkipOnLicenseError([this]() {
            using namespace operators;
            auto model = this->new_model();
            auto x0 = model.add_variable();
            auto x1 = model.add_variable();
            auto x2 = model.add_variable();
            auto r0 = model.add_constraint(x0 + 2 * x1 <= 4);
            auto r1 = model.add_constraint(3 * x1 - x2 >= 1);
            auto r2 = model.add_constraint(x0 + x2 == 2);
            model.remove_constraint(r0);
            EXPECT_EQ(model.get_constraint_sense(r1),
                      constraint_sense::greater_equal);
            EXPECT_NEAR(model.get_constraint_rhs(r1), 1.0, TEST_EPSILON);
            ASSERT_LIN_TERMS(model.get_constraint_lhs(r1),
                             {{x1, 3.0}, {x2, -1.0}});
            EXPECT_EQ(model.get_constraint_sense(r2), constraint_sense::equal);
            EXPECT_NEAR(model.get_constraint_rhs(r2), 2.0, TEST_EPSILON);
            ASSERT_LIN_TERMS(model.get_constraint_lhs(r2),
                             {{x0, 1.0}, {x2, 1.0}});
            model.remove_variable(x0);
            ASSERT_LIN_TERMS(model.get_constraint_lhs(r1),
                             {{x1, 3.0}, {x2, -1.0}});
            ASSERT_LIN_TERMS(model.get_constraint_lhs(r2), {{x2, 1.0}});
        });
    }
}

TYPED_TEST_P(RemoveConstraintTest,
             survivors_take_their_setters_after_a_removal) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        using M = typename TestFixture::model_type;
        auto model = this->new_model();
        auto x = model.add_variable();
        auto y = model.add_variable();
        model.set_minimization();
        model.set_objective(x + y);
        auto a = model.add_constraint(x + y >= 10);
        auto b = model.add_constraint(x >= 1);
        auto c = model.add_constraint(y >= 2);
        model.remove_constraint(a);
        model.solve();
        ASSERT_NEAR(model.get_solution_value(), 3.0, TEST_EPSILON);
        if constexpr(has_modifiable_constraint_rhs<M>) {
            model.set_constraint_rhs(c, 5);
            model.solve();
            ASSERT_NEAR(model.get_solution_value(), 6.0, TEST_EPSILON);
        }
        if constexpr(has_modifiable_constraint_bounds<M>) {
            model.set_constraint_lower_bound(b, 4);
            model.solve();
            ASSERT_NEAR(model.get_solution_value(),
                        has_modifiable_constraint_rhs<M> ? 9.0 : 6.0,
                        TEST_EPSILON);
        }
    });
}

// A recycled column takes an entry in a remapped row, and a recycled row
// names a recycled column.
TYPED_TEST_P(RemoveConstraintTest, interleaved_column_and_row_removals) {
    using M = typename TestFixture::model_type;
    if constexpr(!has_column_generation<M>) {
        GTEST_SKIP() << "no add_column";
    } else {
        this->SkipOnLicenseError([this]() {
            using namespace operators;
            auto model = this->new_model();
            auto x1 = model.add_variable();
            auto x2 = model.add_variable();
            auto x3 = model.add_variable();
            model.set_minimization();
            model.set_objective(x1 + x2 + x3);
            auto r1 = model.add_constraint(x1 + x2 >= 2);
            auto r2 = model.add_constraint(x2 + x3 >= 3);
            auto r3 = model.add_constraint(x1 + x3 >= 4);
            model.remove_variable(x2);
            model.remove_constraint(r1);
            auto y = model.add_column({{r2, 1.0}},
                                      {.obj_coef = 1, .lower_bound = 0});
            ASSERT_EQ(y, x2);
            auto r = model.add_constraint(x1 + y >= 1);
            ASSERT_EQ(r, r1);
            EXPECT_ENUMERATED_VARIABLES(model, std::vector{x1, y, x3});
            EXPECT_ENUMERATED_CONSTRAINTS(model, std::vector{r, r2, r3});
            if constexpr(has_readable_constraints<M>) {
                ASSERT_LIN_TERMS(model.get_constraint_lhs(r2),
                                 {{y, 1.0}, {x3, 1.0}});
                ASSERT_LIN_TERMS(model.get_constraint_lhs(r),
                                 {{x1, 1.0}, {y, 1.0}});
            }
            // (r + r2 + r3) / 2 bounds the objective by 4, met at (1, 0, 3)
            model.solve();
            ASSERT_NEAR(model.get_solution_value(), 4.0, TEST_EPSILON);
        });
    }
}

TYPED_TEST_P(RemoveConstraintTest, a_moved_model_keeps_its_row_handles) {
    this->SkipOnLicenseError([this]() {
        auto model = this->new_model();
        const auto m = remove_constraint_cases::build_three_rows(model);
        model.remove_constraint(m.r1);
        auto moved = std::move(model);
        EXPECT_ENUMERATED_CONSTRAINTS(moved, std::vector{m.r2, m.r3});
        remove_constraint_cases::expect_without_r1(moved, m);
    });
}

// The rows are registered before the solver sees any, so a key whose lambda
// throws leaves the model as it was.
TYPED_TEST_P(RemoveConstraintTest,
             a_throwing_add_constraints_after_a_removal_adds_nothing) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        auto model = this->new_model();
        const auto m = remove_constraint_cases::build_three_rows(model);
        model.remove_constraint(m.r1);
        EXPECT_THROW(
            model.add_constraints(std::views::iota(0, 3),
                                  [&](int i) {
                                      if(i == 1)
                                          throw std::runtime_error("user code");
                                      return m.x1 >= 0;
                                  }),
            std::runtime_error);
        EXPECT_ENUMERATED_CONSTRAINTS(model, std::vector{m.r2, m.r3});
        const auto r4 = model.add_constraint(m.x1 >= 1);
        remove_constraint_cases::expect_r4_for_r1(model, m, r4);
    });
}

TYPED_TEST_P(RemoveConstraintTest, num_nonzeros_drops_the_removed_entries) {
    using M = typename TestFixture::model_type;
    if constexpr(!has_num_nonzeros<M>) {
        GTEST_SKIP() << "no num_nonzeros";
    } else {
        this->SkipOnLicenseError([this]() {
            using namespace operators;
            auto model = this->new_model();
            auto x = model.add_variable();
            auto y = model.add_variable();
            auto z = model.add_variable();
            auto r0 = model.add_constraint(x + y <= 1);
            model.add_constraint(x <= 1);
            model.add_constraint(x + y + z <= 3);
            ASSERT_EQ(model.num_nonzeros(), 6u);
            model.remove_constraint(r0);
            EXPECT_EQ(model.num_nonzeros(), 4u);
        });
    }
}

// Kelley's cutting planes on max 2x + y over the disk of radius 5, whose
// optimum is 5 sqrt(5): every round removes the cuts the last solve left
// slack, in the middle of the rows, and adds one, which reuses a removed id.
TYPED_TEST_P(RemoveConstraintTest, cutting_plane_loop_evicts_slack_cuts) {
    this->SkipOnLicenseError([this]() {
        using namespace operators;
        using M = typename TestFixture::model_type;
        auto model = this->new_model();
        auto x = model.add_variable({.lower_bound = -10, .upper_bound = 10});
        auto y = model.add_variable({.lower_bound = -10, .upper_bound = 10});
        model.set_maximization();
        model.set_objective(2 * x + y);
        struct cut {
            model_constraint_t<M> row;
            double a, b;
        };
        std::vector<cut> cuts;
        std::size_t evicted = 0;
        bool converged = false;
        double value = 0.0;
        for(int round = 0; round < 200 && !converged; ++round) {
            model.solve();
            ASSERT_TRUE(is_a<status::optimal>(model.get_status()));
            value = model.get_solution_value();
            auto solution = model.get_solution();
            const double sx = solution[x], sy = solution[y];
            std::vector<model_constraint_t<M>> slack;
            std::erase_if(cuts, [&](const cut & c) {
                if(c.a * sx + c.b * sy >= 5.0 - 1e-6) return false;
                slack.push_back(c.row);
                return true;
            });
            evicted += slack.size();
            model.remove_constraints(slack);
            // above the solvers' feasibility tolerances, within which the
            // vertex of the last cut repeats without moving inside the disk
            const double norm = std::hypot(sx, sy);
            converged = norm <= 5.0 + 1e-5;
            if(converged) break;
            const double a = sx / norm, b = sy / norm;
            cuts.push_back({model.add_constraint(a * x + b * y <= 5.0), a, b});
            EXPECT_EQ(model.num_constraints(), cuts.size());
        }
        ASSERT_TRUE(converged);
        EXPECT_GT(evicted, 0u);
        EXPECT_NEAR(value, 5.0 * std::sqrt(5.0), 1e-4);
    });
}

REGISTER_TYPED_TEST_SUITE_P(
    RemoveConstraintTest, remove_solve, solve_remove_solve,
    remove_addconstr_solve, solve_remove_addconstr_solve, remove_addcol_solve,
    remove_addnamedconstr_solve, remove_cut_resolve,
    enumeration_skips_removed_constraints,
    enumeration_lists_recycled_ids_in_order,
    duals_read_every_enumerated_constraint,
    removing_every_enumerated_constraint_empties_the_model,
    dual_snapshots_survive_later_removals,
    remove_constraints_takes_an_unsorted_set,
    remove_constraints_takes_a_repeated_handle,
    keyed_add_constraints_after_a_removal, survivors_read_back_after_a_removal,
    survivors_take_their_setters_after_a_removal,
    interleaved_column_and_row_removals, a_moved_model_keeps_its_row_handles,
    a_throwing_add_constraints_after_a_removal_adds_nothing,
    num_nonzeros_drops_the_removed_entries,
    cutting_plane_loop_evicts_slack_cuts);

}  // namespace mippp
