#pragma once

// dumb_lp: a trivially correct but inefficient LP model implementation.
//
// It stores the whole model in plain, obvious data structures (one struct per
// column, one std::map per row) so that every setter/getter of the common
// model concepts of "mippp/model_concepts.hpp" is implemented in the most
// straightforward way possible. It is meant to be used as a reference
// implementation to cross-check the solver-specific implementations in fuzzy
// tests, not to be fast.
//
// solve() rebuilds the whole problem from scratch, loads it into Clp with
// loadProblem, solves it with primal and caches the solution
// (primalColumnSolution), the dual solution and the status.

#include <algorithm>
#include <iterator>
#include <map>
#include <ranges>
#include <string>
#include <utility>
#include <vector>

#include "mippp/detail/invoke_key.hpp"
#include "mippp/linear_constraint.hpp"
#include "mippp/linear_expression.hpp"
#include "mippp/model_concepts.hpp"
#include "mippp/model_entities.hpp"

#include "mippp/solvers/clp/impl/v1/clp_api.hpp"
#include "mippp/solvers/model_base.hpp"

namespace mippp {
// nested in clp::impl::v1 so that CoinBigIndex resolves whether the real Clp
// headers are included or the declarations of clp_api.hpp are used
namespace clp::impl::v1 {

class dumb_lp : protected model_base<int, double> {
protected:
    using variable_id = int;
    using constraint_id = int;
    template <typename Map>
    struct variable_mapping : entity_mapping<variable, Map> {
        variable_mapping(Map && t)
            : entity_mapping<variable, Map>(std::move(t)) {}
    };
    template <typename Map>
    struct constraint_mapping : entity_mapping<constraint, Map> {
        constraint_mapping(Map && t)
            : entity_mapping<constraint, Map>(std::move(t)) {}
    };

public:
    static constexpr scalar _infinity = std::numeric_limits<double>::max();

private:
    struct column_data {
        scalar obj_coef = 0.0;
        scalar lower_bound = -_infinity;
        scalar upper_bound = _infinity;
        std::string name;
        bool removed = false;
    };
    struct row_data {
        std::map<variable_id, scalar> coefs;
        constraint_sense sense = constraint_sense::equal;
        scalar rhs = 0.0;
        std::string name;
        bool removed = false;
    };

    using status_variant = std::variant<status::unknown, status::optimal,
                                        status::infeasible, status::unbounded>;

    const clp_api & Clp;

    bool _maximize = false;
    scalar _obj_offset = 0.0;
    std::vector<column_data> _cols;
    std::vector<row_data> _rows;
    std::vector<variable_id> _free_variable_ids;
    std::vector<constraint_id> _free_constraint_ids;
    scalar _feasibility_tolerance = 1e-7;
    bool _verbose = false;

    status_variant _status = status::unknown{};
    scalar _solution_value = 0.0;
    std::vector<scalar> _primal_solution;
    std::vector<scalar> _dual_solution;

public:
    // the anchor model_variable_params_t deduces from
    using model_base<int, double>::default_variable_params;
    double infinity() const noexcept { return _infinity; }
    using model_base<int, double>::is_infinite;

    [[nodiscard]] dumb_lp() : dumb_lp(clp_api::load()) {}
    [[nodiscard]] explicit dumb_lp(const clp_api & api)
        : model_base<int, double>(), Clp(api) {}

    const clp_api & native_api() const noexcept { return Clp; }
    // no persistent solver object: a Clp model is built per solve
    std::nullptr_t native_model() const noexcept { return nullptr; }
    int native_id(variable v) const noexcept { return v.id(); }
    int native_id(constraint c) const noexcept { return c.id(); }

    std::size_t num_variables() {
        return _cols.size() - _free_variable_ids.size();
    }
    std::size_t num_constraints() {
        return _rows.size() - _free_constraint_ids.size();
    }
    std::vector<variable> variables() {
        std::vector<variable> live;
        for(std::size_t i = 0; i < _cols.size(); ++i)
            if(!_cols[i].removed)
                live.emplace_back(static_cast<variable_id>(i));
        return live;
    }
    std::vector<constraint> constraints() {
        std::vector<constraint> live;
        for(std::size_t i = 0; i < _rows.size(); ++i)
            if(!_rows[i].removed)
                live.emplace_back(static_cast<constraint_id>(i));
        return live;
    }
    std::size_t num_nonzeros() {
        std::size_t count = 0;
        for(const row_data & row : _rows)
            for(const auto & [var_id, coef] : row.coefs)
                if(coef != 0.0) ++count;
        return count;
    }

    void set_maximization() {
        _invalidate_results();
        _maximize = true;
    }
    void set_minimization() {
        _invalidate_results();
        _maximize = false;
    }

    ////////////////////////////////////////////////////////////////////////////
    // Objective
    ////////////////////////////////////////////////////////////////////////////

    void set_objective_offset(scalar constant) {
        _invalidate_results();
        _obj_offset = constant;
    }
    scalar get_objective_offset() { return _obj_offset; }

    void set_objective(linear_expression auto && le) {
        _invalidate_results();
        for(column_data & col : _cols) col.obj_coef = 0.0;
        add_to_objective(le);
        set_objective_offset(le.constant());
    }
    template <linear_expression LE>
    void set_objective(distinct_variables_t, LE && le) {
        _invalidate_results();
        set_objective(std::forward<LE>(le));
    }
    void add_to_objective(linear_expression auto && le) {
        _invalidate_results();
        for(auto && [var, coef] : le.linear_terms())
            _cols[var.uid()].obj_coef += coef;
        set_objective_offset(get_objective_offset() + le.constant());
    }
    template <linear_expression LE>
    void add_to_objective(distinct_variables_t, LE && le) {
        _invalidate_results();
        add_to_objective(std::forward<LE>(le));
    }
    void set_objective_coefficient(variable v, scalar c) {
        _invalidate_results();
        _cols[v.uid()].obj_coef = c;
    }
    scalar get_objective_coefficient(variable v) {
        return _cols[v.uid()].obj_coef;
    }
    auto get_objective() {
        return linear_expression_view(
            std::views::transform(
                std::views::filter(
                    std::views::iota(variable_id{0},
                                     static_cast<variable_id>(_cols.size())),
                    [this](variable_id i) {
                        return !_cols[static_cast<std::size_t>(i)].removed;
                    }),
                [this](variable_id i) {
                    return std::make_pair(
                        variable(i),
                        _cols[static_cast<std::size_t>(i)].obj_coef);
                }),
            get_objective_offset());
    }

    ////////////////////////////////////////////////////////////////////////////
    // Variables
    ////////////////////////////////////////////////////////////////////////////

private:
    variable _new_variable(const variable_params & params,
                           const std::string & name) {
        column_data col{.obj_coef = params.obj_coef,
                        .lower_bound = params.lower_bound.value_or(-_infinity),
                        .upper_bound = params.upper_bound.value_or(_infinity),
                        .name = name,
                        .removed = false};
        if(!_free_variable_ids.empty()) {
            const variable_id var_id = _free_variable_ids.back();
            _free_variable_ids.pop_back();
            _cols[static_cast<std::size_t>(var_id)] = std::move(col);
            return variable(var_id);
        }
        _cols.emplace_back(std::move(col));
        return variable(static_cast<variable_id>(_cols.size() - 1));
    }
    std::size_t _append_variables(std::size_t count,
                                  const variable_params & params) {
        const std::size_t offset = _cols.size();
        for(std::size_t i = 0; i < count; ++i)
            _cols.emplace_back(column_data{
                .obj_coef = params.obj_coef,
                .lower_bound = params.lower_bound.value_or(-_infinity),
                .upper_bound = params.upper_bound.value_or(_infinity),
                .name = {},
                .removed = false});
        return offset;
    }

public:
    friend model_base<int, double>;
    using model_base<int, double>::add_variable;
    using model_base<int, double>::add_variables;
    using model_base<int, double>::add_named_variable;
    using model_base<int, double>::add_named_variables;

private:
    variable _new_variable(const variable_params & params, variable_kind) {
        return _new_variable(params, "");
    }
    std::size_t _new_variables(std::size_t count,
                               const variable_params & params, variable_kind) {
        return _append_variables(count, params);
    }

private:
    template <typename ER>
    variable _add_column(ER && entries, const variable_params & params) {
        const variable v = _new_variable(params, "");
        for(auto && [constr, coef] : entries)
            _rows[constr.uid()].coefs[v.id()] += static_cast<scalar>(coef);
        return v;
    }

public:
    template <std::ranges::range ER>
    variable add_column(
        ER && entries, const variable_params params = default_variable_params) {
        _invalidate_results();
        return _add_column(entries, params);
    }
    variable add_column(
        std::initializer_list<std::pair<constraint, scalar>> entries,
        const variable_params params = default_variable_params) {
        _invalidate_results();
        return _add_column(entries, params);
    }

    void remove_variable(variable v) {
        _invalidate_results();
        _cols[v.uid()] = column_data{.obj_coef = 0.0,
                                     .lower_bound = 0.0,
                                     .upper_bound = 0.0,
                                     .name = {},
                                     .removed = true};
        for(row_data & row : _rows) row.coefs.erase(v.id());
        _free_variable_ids.emplace_back(v.id());
    }
    template <std::ranges::range VR>
    void remove_variables(VR && variables) {
        _invalidate_results();
        for(auto && v : variables) remove_variable(v);
    }

    void set_variable_lower_bound(variable v, scalar lb) {
        _invalidate_results();
        _cols[v.uid()].lower_bound = lb;
    }
    void set_variable_upper_bound(variable v, scalar ub) {
        _invalidate_results();
        _cols[v.uid()].upper_bound = ub;
    }
    scalar get_variable_lower_bound(variable v) {
        return _cols[v.uid()].lower_bound;
    }
    scalar get_variable_upper_bound(variable v) {
        return _cols[v.uid()].upper_bound;
    }
    void set_variable_name(variable v, const std::string & name) {
        _invalidate_results();
        _cols[v.uid()].name = name;
    }
    std::string get_variable_name(variable v) { return _cols[v.uid()].name; }

    ////////////////////////////////////////////////////////////////////////////
    // Constraints
    ////////////////////////////////////////////////////////////////////////////

private:
    // the map merges a repeat for free; asserted anyway, as the backends do
    template <bool distinct>
    row_data _make_row(linear_constraint auto && lc) {
        row_data row;
        if constexpr(distinct) _begin_distinct_check();
        for(auto && [var, coef] : lc.linear_terms()) {
            if constexpr(distinct) _check_distinct(var.id());
            row.coefs[var.id()] += coef;
        }
        row.sense = lc.sense();
        row.rhs = lc.rhs();
        return row;
    }
    // a single addition reuses the last removed id, as the backends do
    template <bool distinct>
    constraint _add_constraint(linear_constraint auto && lc) {
        row_data row = _make_row<distinct>(lc);
        if(!_free_constraint_ids.empty()) {
            const constraint_id constr_id = _free_constraint_ids.back();
            _free_constraint_ids.pop_back();
            _rows[static_cast<std::size_t>(constr_id)] = std::move(row);
            return constraint(constr_id);
        }
        _rows.emplace_back(std::move(row));
        return constraint(static_cast<constraint_id>(_rows.size() - 1));
    }

public:
    constraint add_constraint(linear_constraint auto && lc) {
        _invalidate_results();
        return _add_constraint<false>(lc);
    }
    template <linear_constraint LC>
    constraint add_constraint(distinct_variables_t, LC && lc) {
        _invalidate_results();
        return _add_constraint<true>(std::forward<LC>(lc));
    }

private:
    template <bool distinct, typename Key, typename LastConstrLambda>
        requires linear_constraint<
            detail::key_invoke_result_t<LastConstrLambda &, const Key &>>
    row_data _first_valued_row(const Key & key,
                               const LastConstrLambda & lc_lambda) {
        return _make_row<distinct>(detail::invoke_key(lc_lambda, key));
    }
    template <bool distinct, typename Key, typename OptConstrLambda,
              typename... Tail>
        requires detail::optional_type<detail::key_invoke_result_t<
                     OptConstrLambda &, const Key &>> &&
                 linear_constraint<
                     detail::optional_type_value_t<detail::key_invoke_result_t<
                         OptConstrLambda &, const Key &>>>
    row_data _first_valued_row(const Key & key,
                               const OptConstrLambda & opt_lc_lambda,
                               const Tail &... tail) {
        if(const auto & opt_lc = detail::invoke_key(opt_lc_lambda, key))
            return _make_row<distinct>(opt_lc.value());
        return _first_valued_row<distinct>(key, tail...);
    }
    // Every row is built before any is stored, so a lambda that throws adds
    // none, and the ids are fresh and contiguous: an entity_range is an iota.
    template <bool distinct, std::ranges::range IR, typename... CL>
    auto _add_constraints(IR && keys, const CL &... constraint_lambdas) {
        std::vector<row_data> rows;
        for(auto && key : keys)
            rows.push_back(
                _first_valued_row<distinct>(key, constraint_lambdas...));
        const constraint_id offset = static_cast<constraint_id>(_rows.size());
        const std::size_t count = rows.size();
        std::ranges::move(rows, std::back_inserter(_rows));
        return detail::keyed_entities(*this, keys, detail::set_constraint_name,
                                      entity_range(constraint{offset}, count));
    }

public:
    template <std::ranges::range IR, typename... CL>
    auto add_constraints(IR && keys, CL... constraint_lambdas) {
        _invalidate_results();
        return _add_constraints<false>(std::forward<IR>(keys),
                                       constraint_lambdas...);
    }
    template <std::ranges::range IR, typename... CL>
    auto add_constraints(distinct_variables_t, IR && keys,
                         CL... constraint_lambdas) {
        _invalidate_results();
        return _add_constraints<true>(std::forward<IR>(keys),
                                      constraint_lambdas...);
    }

    void remove_constraint(constraint c) {
        remove_constraints(std::views::single(c));
    }
    // a handle listed twice is removed once, as the backends do
    template <std::ranges::range CR>
    void remove_constraints(CR && rows) {
        _invalidate_results();
        std::vector<constraint_id> ids;
        for(auto && c : rows) ids.push_back(c.id());
        std::ranges::sort(ids);
        const auto repeats = std::ranges::unique(ids);
        ids.erase(repeats.begin(), repeats.end());
        for(const constraint_id id : ids) {
            row_data & row = _rows[static_cast<std::size_t>(id)];
            row = row_data{};
            row.removed = true;
            _free_constraint_ids.push_back(id);
        }
    }

    template <std::ranges::range ER>
    void set_constraint_lhs(constraint c, ER && entries) {
        auto & coefs = _rows[c.uid()].coefs;
        coefs.clear();
        for(auto && [var, coef] : entries) coefs[var.id()] += coef;
    }
    void set_constraint_lhs(
        constraint c,
        std::initializer_list<std::pair<variable, scalar>> entries) {
        set_constraint_lhs(c, std::views::all(entries));
    }
    void set_constraint_sense(constraint c, constraint_sense s) {
        _invalidate_results();
        _rows[c.uid()].sense = s;
    }
    void set_constraint_rhs(constraint c, scalar rhs) {
        _invalidate_results();
        _rows[c.uid()].rhs = rhs;
    }
    auto get_constraint_lhs(constraint c) {
        return std::views::transform(
            std::views::filter(
                _rows[c.uid()].coefs,
                [](const auto & entry) { return entry.second != 0.0; }),
            [](const auto & entry) {
                return std::make_pair(variable(entry.first), entry.second);
            });
    }
    constraint_sense get_constraint_sense(constraint c) {
        return _rows[c.uid()].sense;
    }
    scalar get_constraint_rhs(constraint c) { return _rows[c.uid()].rhs; }
    scalar get_constraint_lower_bound(constraint c) {
        const row_data & row = _rows[c.uid()];
        if(row.sense == constraint_sense::less_equal) return -_infinity;
        return row.rhs;
    }
    scalar get_constraint_upper_bound(constraint c) {
        const row_data & row = _rows[c.uid()];
        if(row.sense == constraint_sense::greater_equal) return _infinity;
        return row.rhs;
    }
    auto get_constraint(constraint c) {
        return linear_constraint_view(
            linear_expression_view(get_constraint_lhs(c),
                                   -get_constraint_rhs(c)),
            get_constraint_sense(c));
    }
    void set_constraint_name(constraint c, const std::string & name) {
        _invalidate_results();
        _rows[c.uid()].name = name;
    }
    std::string get_constraint_name(constraint c) {
        return _rows[c.uid()].name;
    }

    ////////////////////////////////////////////////////////////////////////////
    // Parameters
    ////////////////////////////////////////////////////////////////////////////

    void set_feasibility_tolerance(scalar tol) { _feasibility_tolerance = tol; }
    scalar get_feasibility_tolerance() { return _feasibility_tolerance; }
    void set_verbose(bool verbose) { _verbose = verbose; }
    bool is_verbose() { return _verbose; }

    ////////////////////////////////////////////////////////////////////////////
    // Solve
    ////////////////////////////////////////////////////////////////////////////

private:
    static bool _violated_by_zero_lhs(const row_data & row) {
        switch(row.sense) {
            case constraint_sense::equal:
                return row.rhs != 0.0;
            case constraint_sense::less_equal:
                return row.rhs < 0.0;
            case constraint_sense::greater_equal:
                return row.rhs > 0.0;
        }
        return false;
    }

public:
    const status_variant & get_status() const {
        return _results_valid ? _status
                              : detail::unknown_status<status_variant>;
    }
    void reset_status() noexcept {
        _status = status::unknown{};
        _invalidate_results();
        _solution_value = 0.0;
        _primal_solution.clear();
        _dual_solution.clear();
    }
    void solve() {
        _invalidate_results();  // until this solve returns
        const std::size_t num_cols = _cols.size();
        // left out of the LP rather than kept as zero rows, on which the
        // released Clp 1.17.x mis-solves an all-zero matrix
        std::vector<std::size_t> live_rows;
        for(std::size_t i = 0; i < _rows.size(); ++i)
            if(!_rows[i].removed) live_rows.push_back(i);
        const std::size_t num_rows = live_rows.size();
        _primal_solution.assign(num_cols, 0.0);
        _dual_solution.assign(_rows.size(), 0.0);
        _solution_value = _obj_offset;
        if(num_cols == 0u) {
            // no column was ever created, so every row lhs evaluates to 0
            _status.emplace<status::optimal>();
            for(const std::size_t i : live_rows) {
                if(_violated_by_zero_lhs(_rows[i])) {
                    _status.emplace<status::infeasible>();
                    break;
                }
            }
            _mark_results_valid();
            return;
        }
        // column-major matrix
        std::vector<CoinBigIndex> col_starts;
        std::vector<int> row_indices;
        std::vector<scalar> values;
        for(std::size_t j = 0; j < num_cols; ++j) {
            col_starts.emplace_back(
                static_cast<CoinBigIndex>(row_indices.size()));
            for(std::size_t k = 0; k < num_rows; ++k) {
                const auto & coefs = _rows[live_rows[k]].coefs;
                const auto it = coefs.find(static_cast<variable_id>(j));
                if(it == coefs.end() || it->second == 0.0) continue;
                row_indices.emplace_back(static_cast<int>(k));
                values.emplace_back(it->second);
            }
        }
        col_starts.emplace_back(static_cast<CoinBigIndex>(row_indices.size()));
        // column bounds and objective
        std::vector<scalar> col_lb, col_ub, obj;
        for(const column_data & col : _cols) {
            col_lb.emplace_back(col.lower_bound);
            col_ub.emplace_back(col.upper_bound);
            obj.emplace_back(col.obj_coef);
        }
        // row bounds
        std::vector<scalar> row_lb, row_ub;
        for(const std::size_t i : live_rows) {
            const row_data & row = _rows[i];
            row_lb.emplace_back(row.sense == constraint_sense::less_equal
                                    ? -_infinity
                                    : row.rhs);
            row_ub.emplace_back(row.sense == constraint_sense::greater_equal
                                    ? _infinity
                                    : row.rhs);
        }
        auto * model = Clp.newModel();
        Clp.loadProblem(
            model, static_cast<int>(num_cols), static_cast<int>(num_rows),
            col_starts.data(), row_indices.data(), values.data(), col_lb.data(),
            col_ub.data(), obj.data(), row_lb.data(), row_ub.data());
        Clp.setObjSense(model, _maximize ? -1 : 1);
        Clp.setPrimalTolerance(model, _feasibility_tolerance);
        Clp.setLogLevel(model, _verbose ? 1 : 0);
        Clp.primal(model, 0);
        switch(Clp.status(model)) {
            case 0:
                _status.emplace<status::optimal>();
                break;
            case 1:
                _status.emplace<status::infeasible>();
                break;
            case 2:
                _status.emplace<status::unbounded>();
                break;
            default:
                _status.emplace<status::unknown>();
        }
        const scalar * primal = Clp.primalColumnSolution(model);
        std::copy(primal, primal + num_cols, _primal_solution.begin());
        const scalar * dual = Clp.dualRowSolution(model);
        for(std::size_t k = 0; k < num_rows; ++k)
            _dual_solution[live_rows[k]] = dual[k];
        for(std::size_t j = 0; j < num_cols; ++j)
            _solution_value += _cols[j].obj_coef * _primal_solution[j];
        Clp.deleteModel(model);
        _mark_results_valid();
    }

    scalar get_solution_value() {
        _require_valid_results();
        return _solution_value;
    }

    auto get_solution() {
        _require_valid_results();
        return variable_mapping(std::vector<scalar>(_primal_solution));
    }
    auto get_dual_solution() {
        _require_valid_results();
        return constraint_mapping(std::vector<scalar>(_dual_solution));
    }
};

}  // namespace clp::impl::v1

using clp_api = clp::impl::v1::clp_api;
using dumb_lp = clp::impl::v1::dumb_lp;

static_assert(lp_model<dumb_lp>);
static_assert(has_num_nonzeros<dumb_lp>);
static_assert(has_enumerable_variables<dumb_lp>);
static_assert(has_enumerable_constraints<dumb_lp>);
static_assert(has_lp_status<dumb_lp>);
static_assert(has_status_reset<dumb_lp>);
static_assert(has_dual_solution<dumb_lp>);
static_assert(has_named_variables<dumb_lp>);
static_assert(has_named_constraints<dumb_lp>);
static_assert(has_readable_objective<dumb_lp>);
static_assert(has_modifiable_objective<dumb_lp>);
static_assert(has_readable_variable_bounds<dumb_lp>);
static_assert(has_modifiable_variable_bounds<dumb_lp>);
static_assert(has_readable_constraints<dumb_lp>);
static_assert(has_readable_constraint_bounds<dumb_lp>);
static_assert(has_modifiable_constraint_lhs<dumb_lp>);
static_assert(has_modifiable_constraint_sense<dumb_lp>);
static_assert(has_modifiable_constraint_rhs<dumb_lp>);
static_assert(has_column_generation<dumb_lp>);
static_assert(has_remove_constraint<dumb_lp>);
static_assert(has_remove_variable<dumb_lp>);
static_assert(has_feasibility_tolerance<dumb_lp>);
static_assert(has_verbosity<dumb_lp>);

}  // namespace mippp
