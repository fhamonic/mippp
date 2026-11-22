#pragma once

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

#include "mippp/detail/lp_algorithm_codec.hpp"
#include "mippp/detail/restore_guard.hpp"
#include "mippp/model_concepts.hpp"
#include "mippp/model_entities.hpp"
#include "mippp/utility/basis_snapshot.hpp"
#include "mippp/utility/solver_exceptions.hpp"
#include "mippp/utility/variant.hpp"

#include "mippp/solvers/cplex/impl/v1/cplex_base.hpp"

namespace mippp {
namespace cplex::impl::v1 {

class cplex_lp : public cplex_base {
public:
    [[nodiscard]] cplex_lp() : cplex_lp(cplex_api::load()) {}
    [[nodiscard]] explicit cplex_lp(const cplex_api & api) : cplex_base(api) {}

    ///////////////////////////////////////////////////////////////////////////
    ///////////////////////////////// Limits //////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    void set_iteration_limit(std::size_t count) {
        check(CPX->setintparam(env, CPXPARAM_Simplex_Limits_Iterations,
                               static_cast<int>(std::min<std::size_t>(
                                   count, std::numeric_limits<int>::max()))));
    }
    auto get_iteration_limit() {
        int count;
        check(
            CPX->getintparam(env, CPXPARAM_Simplex_Limits_Iterations, &count));
        return static_cast<std::size_t>(count);
    }
    ///////////////////////////////////////////////////////////////////////////
    ////////////////////////// Tolerance parameters ///////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    void set_optimality_tolerance(double tol) {
        check(
            CPX->setdblparam(env, CPXPARAM_Simplex_Tolerances_Optimality, tol));
    }
    double get_optimality_tolerance() {
        double tol;
        check(CPX->getdblparam(env, CPXPARAM_Simplex_Tolerances_Optimality,
                               &tol));
        return tol;
    }
    void set_feasibility_tolerance(double tol) {
        check(CPX->setdblparam(env, CPXPARAM_Simplex_Tolerances_Feasibility,
                               tol));
    }
    double get_feasibility_tolerance() {
        double tol;
        check(CPX->getdblparam(env, CPXPARAM_Simplex_Tolerances_Feasibility,
                               &tol));
        return tol;
    }
    ///////////////////////////////////////////////////////////////////////////
    ////////////////////////////// LP algorithm ///////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
private:
    using lp_algorithm_variant =
        std::variant<lp_algorithm::automatic, lp_algorithm::primal_simplex,
                     lp_algorithm::dual_simplex, lp_algorithm::interior_point,
                     lp_algorithm::interior_point_without_crossover,
                     lp_algorithm::other>;

protected:
    struct lp_algorithm_knobs {
        int method, solution_type;
        bool operator==(const lp_algorithm_knobs &) const = default;
    };
    // CPLEX's crossover parameter picks a crossover and cannot turn it off
    // (22.1 refuses -1): asking for a nonbasic solution is what makes the
    // barrier skip it.
    template <typename A>
    static constexpr lp_algorithm_knobs _lp_algorithm_knobs(A) noexcept {
        using namespace lp_algorithm;
        if constexpr(std::same_as<A, automatic>)
            return {CPX_ALG_AUTOMATIC, CPX_AUTO_SOLN};
        else if constexpr(std::same_as<A, primal_simplex>)
            return {CPX_ALG_PRIMAL, CPX_AUTO_SOLN};
        else if constexpr(std::same_as<A, dual_simplex>)
            return {CPX_ALG_DUAL, CPX_AUTO_SOLN};
        else if constexpr(std::same_as<A, interior_point>)
            return {CPX_ALG_BARRIER, CPX_AUTO_SOLN};
        else if constexpr(std::same_as<A, interior_point_without_crossover>)
            return {CPX_ALG_BARRIER, CPX_NONBASIC_SOLN};
        else
            static_assert(std::same_as<A, void>, "a listed tag has no row");
    }

public:
    // Both parameters at every call: a solution type left at nonbasic would
    // make the next interior_point skip its crossover too.
    template <detail::settable_lp_algorithm<lp_algorithm_variant> A>
    void set_lp_algorithm(A algorithm) {
        const lp_algorithm_knobs knobs = _lp_algorithm_knobs(algorithm);
        check(CPX->setintparam(env, CPXPARAM_LPMethod, knobs.method));
        check(
            CPX->setintparam(env, CPXPARAM_SolutionType, knobs.solution_type));
    }
    lp_algorithm_variant get_lp_algorithm() {
        lp_algorithm_knobs knobs;
        check(CPX->getintparam(env, CPXPARAM_LPMethod, &knobs.method));
        check(
            CPX->getintparam(env, CPXPARAM_SolutionType, &knobs.solution_type));
        return detail::decode_lp_algorithm(
            lp_algorithm_variant{lp_algorithm::other{}}, knobs,
            [](auto algorithm) { return _lp_algorithm_knobs(algorithm); });
    }
    ///////////////////////////////////////////////////////////////////////////
    ////////////////////////////// Solve status ///////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    // clang-format off
private:
    using status_variant = std::variant<
            status::unknown,
            status::optimal,
            status::optimal_face_unbounded,
            status::optimal_infeasible_unscaled,
            status::infeasible_or_unbounded,
            status::infeasible,
            status::unbounded,
            status::limit_reached,
            status::time_limit,
            status::iteration_limit,
            status::numerical_failure,
            status::interrupted>;

    status_variant _status = status::unknown{};
    
    status_variant _get_status() {
        using namespace status;
        switch(CPX->getstat(env, lp)) {
            case CPX_STAT_OPTIMAL:        return optimal{};
            case CPX_STAT_OPTIMAL_FACE_UNBOUNDED: return optimal_face_unbounded{};
            case CPX_STAT_OPTIMAL_INFEAS: return optimal_infeasible_unscaled{};
            case CPX_STAT_INForUNBD:      return infeasible_or_unbounded{};
            case CPX_STAT_INFEASIBLE:     return infeasible{};
            case CPX_STAT_UNBOUNDED:      return unbounded{};
            case CPX_STAT_ABORT_TIME_LIM: return time_limit{};
            case CPX_STAT_ABORT_IT_LIM:   return iteration_limit{};
            case CPX_STAT_NUM_BEST:       return numerical_failure{true};
            case CPX_STAT_ABORT_USER:     return interrupted{};
            // no dedicated status type: these collapse into limit_reached
            case CPX_STAT_ABORT_OBJ_LIM:      return limit_reached{true};
            case CPX_STAT_ABORT_PRIM_OBJ_LIM: return limit_reached{};
            case CPX_STAT_ABORT_DUAL_OBJ_LIM: return limit_reached{};
            case CPX_STAT_ABORT_DETTIME_LIM:  return limit_reached{};
            case CPX_STAT_UNKNOWN:
            default:
                return unknown{};
        }
    }
    // clang-format on
public:
    const status_variant & get_status() const {
        return _results_valid ? _status
                              : detail::unknown_status<status_variant>;
    }
    void reset_status() noexcept {
        _status = status::unknown{};
        _invalidate_results();
    }
    ///////////////////////////////////////////////////////////////////////////
    ////////////////////////////////// Solve //////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    // CPXlpopt is the routine that reads LPMethod: CPXprimopt and CPXdualopt
    // run their simplex whatever the model's algorithm is set to.
    void solve() {
        reset_status();  // a solve that throws reports unknown
        check(CPX->lpopt(env, lp));
        _status = _get_status();
        _mark_results_valid();
    }
    // By the primal simplex whatever the model's algorithm: a barrier
    // without crossover may leave the LP undecided again.
    void refine_lp_status() {
        if(!is<status::infeasible_or_unbounded>(get_status())) return;
        int advance, reduce;
        check(CPX->getintparam(env, CPXPARAM_Advance, &advance));
        check(CPX->getintparam(env, CPXPARAM_Preprocessing_Reduce, &reduce));
        // armed before the writes: a failed second write needs the first
        // one written back too
        detail::restore_guard guard([&] {
            const int advance_status =
                CPX->setintparam(env, CPXPARAM_Advance, advance);
            const int reduce_status =
                CPX->setintparam(env, CPXPARAM_Preprocessing_Reduce, reduce);
            check(advance_status);
            check(reduce_status);
        });
        check(CPX->setintparam(env, CPXPARAM_Advance, 0));
        check(CPX->setintparam(env, CPXPARAM_Preprocessing_Reduce,
                               CPX_PREREDUCE_NOPRIMALORDUAL));
        check(CPX->primopt(env, lp));
        _status = _get_status();
        guard.restore();
        if(is<status::infeasible_or_unbounded>(_status))
            throw std::runtime_error("Failed to refine LP status.");
    }
    // The refiner replaces CPXgetstat with its own statuses, which do not
    // describe the held solution: the reported status is reset before the
    // native call, throw or return.
    auto compute_iis() {
        reset_status();
        return _compute_iis();
    }
    double get_solution_value() {
        _require_valid_results();
        double val;
        check(CPX->solution(env, lp, nullptr, &val, nullptr, nullptr, nullptr,
                            nullptr));
        return val;
    }
    auto get_solution() {
        _require_valid_results();
        auto solution =
            std::make_unique_for_overwrite<double[]>(num_variables());
        check(CPX->solution(env, lp, nullptr, nullptr, solution.get(), nullptr,
                            nullptr, nullptr));
        return variable_mapping(
            [native_id = _frozen_native_id(),
             solution = std::move(solution)](const variable & v) {
                return *(solution.get() + native_id(v));
            });
    }
    auto get_dual_solution() {
        _require_valid_results();
        auto dual_solution =
            std::make_unique_for_overwrite<double[]>(num_constraints());
        check(CPX->solution(env, lp, nullptr, nullptr, nullptr,
                            dual_solution.get(), nullptr, nullptr));
        return constraint_mapping(
            [native_id = _frozen_native_row_id(),
             dual_solution = std::move(dual_solution)](const constraint & c) {
                return *(dual_solution.get() + native_id(c));
            });
    }
    auto get_reduced_costs() {
        _require_valid_results();
        auto reduced_costs =
            std::make_unique_for_overwrite<double[]>(num_variables());
        check(CPX->solution(env, lp, nullptr, nullptr, nullptr, nullptr,
                            nullptr, reduced_costs.get()));
        return variable_mapping(
            [native_id = _frozen_native_id(),
             reduced_costs = std::move(reduced_costs)](const variable & v) {
                return *(reduced_costs.get() + native_id(v));
            });
    }
    ///////////////////////////////////////////////////////////////////////////
    ////////////////////////////////// Basis //////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
private:
    // CPLEX names no fixed column, a fixed one reads the side of its reduced
    // cost, and one code covers free and superbasic columns
    using basis_variable_status =
        std::variant<basis_status::nonbasic, basis_status::basic,
                     basis_status::nonbasic_at_lower_bound,
                     basis_status::nonbasic_at_upper_bound,
                     basis_status::superbasic>;
    using basis_constraint_status =
        std::variant<basis_status::basic, basis_status::nonbasic,
                     basis_status::nonbasic_at_lower_bound,
                     basis_status::nonbasic_at_upper_bound,
                     basis_status::nonbasic_fixed>;
    using basis_type =
        basis_snapshot<variable, constraint, basis_variable_status,
                       basis_constraint_status>;

    // clang-format off
    static basis_variable_status _column_basis_status(int code) noexcept {
        using namespace basis_status;
        switch(code) {
            case CPX_BASIC:      return basic{};
            case CPX_AT_LOWER:   return nonbasic_at_lower_bound{};
            case CPX_AT_UPPER:   return nonbasic_at_upper_bound{};
            case CPX_FREE_SUPER: return superbasic{};
            default:
                                 return nonbasic{};
        }
    }
    // A row code names the side of CPLEX's slack s >= 0, a.x + s = rhs on an
    // 'L' row and a.x - s = rhs on a 'G' or 'R' row: at lower, the activity
    // of an 'L' row is at its upper side.
    static basis_constraint_status _row_basis_status(
        int code, char sense) noexcept {
        using namespace basis_status;
        if(code == CPX_BASIC) return basic{};
        if(code == CPX_AT_LOWER) {
            switch(sense) {
                case 'L':     return nonbasic_at_upper_bound{};
                case 'E':     return nonbasic_fixed{};
                case 'G':
                case 'R':     return nonbasic_at_lower_bound{};
            }
        }
        if(code == CPX_AT_UPPER && sense == 'R')
                              return nonbasic_at_upper_bound{};
        return nonbasic{};
    }

protected:
    // CPLEX snaps a side the bounds do not have at the next solve.
    template <typename Status>
    static constexpr int _column_basis_code(const Status & status) noexcept {
        using namespace basis_status;
        return std::visit<int>(detail::overloaded{
            [](basic)                   { return CPX_BASIC; },
            [](nonbasic_at_lower_bound) { return CPX_AT_LOWER; },
            [](nonbasic_at_upper_bound) { return CPX_AT_UPPER; },
            [](superbasic)              { return CPX_FREE_SUPER; },
            [](nonbasic)                { return CPX_AT_LOWER; }},
            status);
    }
    // clang-format on
    // only the slack of an 'R' row has two distinct bounds
    static constexpr int _row_basis_code(const basis_constraint_status & status,
                                         char sense) noexcept {
        if(is<basis_status::basic>(status)) return CPX_BASIC;
        if(is<basis_status::nonbasic_at_upper_bound>(status) && sense == 'R')
            return CPX_AT_UPPER;
        return CPX_AT_LOWER;
    }

private:
    std::vector<char> _row_senses(std::size_t num_row) {
        std::vector<char> senses(num_row);
        if(num_row > 0)
            check(CPX->getsense(env, lp, senses.data(), 0,
                                static_cast<int>(num_row) - 1));
        return senses;
    }

public:
    // CPLEX keeps and adjusts its basis through changes of the model, and
    // reads a written one back verbatim until the next solve.
    auto get_basis() {
        _require_valid_results();
        if(num_variables() == 0u) return basis_type{};
        const std::size_t num_col = _num_var_native_ids();
        const std::size_t num_row = num_constraints();
        std::vector<int> col_status(num_col), row_status(num_row);
        const int base_status =
            CPX->getbase(env, lp, col_status.data(), row_status.data());
        if(base_status == CPXERR_NO_BASIS)
            throw solver_error(
                "mippp: get_basis() found no basis, CPLEX holds none from "
                "its last solve");
        check(base_status);
        const std::vector<char> senses = _row_senses(num_row);
        detail::handle_status_table<basis_variable_status> columns(
            _handle_id_bound(num_col));
        for(std::size_t j = 0; j < num_col; ++j)
            columns.set(_var_handle(static_cast<int>(j)).uid(),
                        _column_basis_status(col_status[j]));
        detail::handle_status_table<basis_constraint_status> rows(
            _row_handle_id_bound(num_row));
        for(std::size_t i = 0; i < num_row; ++i)
            rows.set(_constr_handle(static_cast<int>(i)).uid(),
                     _row_basis_status(row_status[i], senses[i]));
        return basis_type(std::move(columns), std::move(rows));
    }
    // CPXcopybase refuses a null array, even for an empty dimension.
    template <detail::lp_basis_over<variable, constraint> B>
    void set_basis(const B & basis) {
        _invalidate_results();
        const std::size_t num_col = _num_var_native_ids();
        const std::size_t num_row = num_constraints();
        const std::vector<char> senses = _row_senses(num_row);
        std::vector<int> col_status(std::max<std::size_t>(num_col, 1)),
            row_status(std::max<std::size_t>(num_row, 1));
        for(std::size_t j = 0; j < num_col; ++j)
            col_status[j] = _column_basis_code(
                detail::basis_status_as<basis_variable_status>(
                    basis.get_status(_var_handle(static_cast<int>(j)))));
        for(std::size_t i = 0; i < num_row; ++i)
            row_status[i] = _row_basis_code(
                detail::basis_status_as<basis_constraint_status>(
                    basis.get_status(_constr_handle(static_cast<int>(i)))),
                senses[i]);
        check(CPX->copybase(env, lp, col_status.data(), row_status.data()));
    }
};

}  // namespace cplex::impl::v1
}  // namespace mippp
