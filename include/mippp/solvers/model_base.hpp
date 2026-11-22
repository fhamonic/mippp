#pragma once

#include <cassert>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <optional>
#include <ranges>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "mippp/linear_constraint.hpp"
#include "mippp/linear_expression.hpp"
#include "mippp/mapping.hpp"
#include "mippp/model_concepts.hpp"
#include "mippp/model_entities.hpp"
#include "mippp/utility/solver_exceptions.hpp"

namespace mippp {

namespace detail {
// A solver reports a value it does not have yet as a number at or past its own
// threshold (1e30, 1e40, 1e75, 1e100, DBL_MAX). Passed on as such, a gap
// computed from it reads as a huge finite number, a different one on every
// solver.
template <std::floating_point Scalar>
[[nodiscard]] constexpr Scalar as_infinity(const Scalar value,
                                           const Scalar threshold) noexcept {
    if(value >= threshold) return std::numeric_limits<Scalar>::infinity();
    if(value <= -threshold) return -std::numeric_limits<Scalar>::infinity();
    return value;
}
// What add_solution reads a point through: a value for any variable, of a type
// the solver's scalar is built from. Weaker than input_mapping_of, so that a
// rounding heuristic can hand over integers.
template <typename Point, typename Variable, typename Scalar>
concept point_of = input_mapping<Point, Variable> &&
                   std::convertible_to<mapped_value_t<Point, Variable>, Scalar>;
}  // namespace detail

// Backends derive from this class (and from remapping_model_base) with
// protected inheritance: it is an implementation detail, not a common base a
// user may name, so nothing here is frozen by the public API. The one
// member the concepts need, default_variable_params, is re-exposed by each
// backend with a public using-declaration.
template <std::integral Index, std::floating_point Scalar>
class model_base {
protected:
    using index = Index;
    using scalar = Scalar;
    using variable = model_variable<Index, Scalar>;
    using constraint = model_constraint<Index>;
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

    struct variable_params {
        Scalar obj_coef = Scalar{0};
        std::optional<Scalar> lower_bound = std::nullopt;
        std::optional<Scalar> upper_bound = std::nullopt;
    };

public:
    // the anchor model_variable_params_t deduces from
    static constexpr variable_params default_variable_params = {
        .obj_coef = 0, .lower_bound = 0, .upper_bound = std::nullopt};

    // Bounds read back exactly as the solver holds them, and every solver
    // has its own threshold past which a value means "no bound" (1e20, 1e30,
    // 1e100, DBL_MAX, inf); `infinity()` returns it. Not `== infinity()`: a
    // solver may store what it was given and treat anything beyond the
    // threshold as infinite, so the one portable test is the magnitude.
    [[nodiscard]] bool is_infinite(this const auto & self,
                                   Scalar value) noexcept {
        return std::abs(value) >= self.infinity();
    }

    // Ids are [0, count) only where nothing is ever removed. The
    // requires-clauses keep the concepts false on a callback handle, whose
    // missing counters would otherwise be a hard error under Clang.
    template <typename Self>
        requires requires(Self & model) { model.num_variables(); }
    [[nodiscard]] auto variables(this Self & self) {
        static_assert(!has_remove_variable<std::remove_cv_t<Self>>,
                      "a backend that removes variables overrides variables()");
        return entity_range(variable(Index{0}), self.num_variables());
    }
    template <typename Self>
        requires requires(Self & model) { model.num_constraints(); }
    [[nodiscard]] auto constraints(this Self & self) {
        static_assert(
            !has_remove_constraint<std::remove_cv_t<Self>>,
            "a backend that removes constraints overrides constraints()");
        return entity_range(constraint(Index{0}), self.num_constraints());
    }

protected:
    std::vector<std::pair<unsigned int, unsigned int>> tmp_entry_index_cache;
    std::vector<Index> tmp_indices;
    std::vector<Scalar> tmp_scalars;
    unsigned int register_count;

    // Whether the solver still holds the results of a solve() of the model
    // as it is. A public mutator that does not clear it lets the result
    // getters read a solver that dropped its solution: SCIP then crashes,
    // HiGHS, Xpress and MOSEK return stale or zero values, and the others
    // throw their own errors. Parameter, verbosity and callback setters keep
    // the results and leave it alone.
    bool _results_valid = false;

    void _invalidate_results() noexcept { _results_valid = false; }
    void _mark_results_valid() noexcept { _results_valid = true; }
    void _require_valid_results() const {
        if(!_results_valid)
            throw solve_required_error(
                "mippp: no solve() since the model was created or last "
                "changed; read the solution, duals, reduced costs and basis "
                "right after solve()");
    }

    [[nodiscard]] explicit model_base() : register_count(0) {}

    constexpr model_base(const model_base &) = default;
    constexpr model_base(model_base &&) = default;

    constexpr model_base & operator=(const model_base &) = default;
    constexpr model_base & operator=(model_base && other) = default;

    template <typename KeyIndex = detail::positional_index>
    auto _variables_range(std::size_t offset, std::size_t count,
                          KeyIndex idx = {}) const {
        return entity_range(variable(static_cast<Index>(offset)), count,
                            std::move(idx));
    }
    template <typename IL, typename NL, typename M>
    auto _lazily_named_variables_range(std::size_t offset, std::size_t count,
                                       IL && id_lambda, NL && name_lambda,
                                       M * model) const {
        const variable front(static_cast<Index>(offset));
        return entity_range(
            front, count,
            detail::lazily_named_index(std::forward<IL>(id_lambda),
                                       std::forward<NL>(name_lambda), model,
                                       front, count));
    }

    ///////////////////////////////////////////////////////////////////////////
    ///////////////////////////// Variable creation ///////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    // Backends provide one hook,
    //     std::size_t _new_variables(std::size_t count,
    //                                const variable_params & params,
    //                                variable_kind kind);
    // returning the first handle id, declare `friend model_base<...>` for it
    // and re-expose the kinds they support with using-declarations. A
    // backend whose single additions differ, by recycling removed ids, also
    // provides
    //     variable _new_variable(const variable_params & params,
    //                            variable_kind kind);

public:
    enum class variable_kind { continuous, integer, binary };

protected:
    static constexpr variable_params binary_variable_params = {
        .obj_coef = 0, .lower_bound = 0, .upper_bound = 1};

    template <variable_kind Kind, typename KeyIndex = detail::positional_index>
    auto _add(this auto & self, std::size_t count,
              const variable_params & params, KeyIndex idx = {}) {
        self._invalidate_results();
        return self._variables_range(self._new_variables(count, params, Kind),
                                     count, std::move(idx));
    }
    template <variable_kind Kind>
    variable _add_one(this auto & self, const variable_params & params) {
        self._invalidate_results();
        if constexpr(requires { self._new_variable(params, Kind); })
            return self._new_variable(params, Kind);
        else
            return self.template _add<Kind>(1, params).front();
    }
    template <variable_kind Kind, typename KR>
    auto _add_keyed(this auto & self, KR & keys,
                    const variable_params & params) {
        return detail::keyed_entities(
            self, keys, detail::set_variable_name,
            self.template _add<Kind>(
                static_cast<std::size_t>(std::ranges::distance(keys)), params));
    }

public:
    variable add_variable(this auto & self,
                          variable_params params = default_variable_params) {
        return self.template _add_one<variable_kind::continuous>(params);
    }
    auto add_variables(this auto & self, std::size_t count,
                       variable_params params = default_variable_params) {
        return self.template _add<variable_kind::continuous>(count, params);
    }
    template <typename IL>
        requires(!std::convertible_to<IL, variable_params>)
    auto add_variables(this auto & self, std::size_t count, IL && id_lambda,
                       variable_params params = default_variable_params) {
        return self.template _add<variable_kind::continuous>(
            count, params, detail::lambda_index{std::forward<IL>(id_lambda)});
    }
    template <std::ranges::forward_range KR>
    auto add_variables(this auto & self, KR && keys,
                       variable_params params = default_variable_params) {
        return self.template _add_keyed<variable_kind::continuous>(keys,
                                                                   params);
    }

    variable add_integer_variable(
        this auto & self, variable_params params = default_variable_params) {
        return self.template _add_one<variable_kind::integer>(params);
    }
    auto add_integer_variables(
        this auto & self, std::size_t count,
        variable_params params = default_variable_params) {
        return self.template _add<variable_kind::integer>(count, params);
    }
    template <typename IL>
        requires(!std::convertible_to<IL, variable_params>)
    auto add_integer_variables(
        this auto & self, std::size_t count, IL && id_lambda,
        variable_params params = default_variable_params) {
        return self.template _add<variable_kind::integer>(
            count, params, detail::lambda_index{std::forward<IL>(id_lambda)});
    }
    template <std::ranges::forward_range KR>
    auto add_integer_variables(
        this auto & self, KR && keys,
        variable_params params = default_variable_params) {
        return self.template _add_keyed<variable_kind::integer>(keys, params);
    }

    variable add_binary_variable(this auto & self) {
        return self.template _add_one<variable_kind::binary>(
            binary_variable_params);
    }
    auto add_binary_variables(this auto & self, std::size_t count) {
        return self.template _add<variable_kind::binary>(
            count, binary_variable_params);
    }
    template <typename IL>
        requires(!std::convertible_to<IL, variable_params>)
    auto add_binary_variables(this auto & self, std::size_t count,
                              IL && id_lambda) {
        return self.template _add<variable_kind::binary>(
            count, binary_variable_params,
            detail::lambda_index{std::forward<IL>(id_lambda)});
    }
    template <std::ranges::forward_range KR>
    auto add_binary_variables(this auto & self, KR && keys) {
        return self.template _add_keyed<variable_kind::binary>(
            keys, binary_variable_params);
    }

    variable add_named_variable(
        this auto & self, const std::string & name,
        variable_params params = default_variable_params) {
        const variable v = self.add_variable(params);
        self.set_variable_name(v, name);
        return v;
    }
    template <typename IL, typename NL>
    auto add_named_variables(this auto & self, std::size_t count,
                             IL && id_lambda, NL && name_lambda,
                             variable_params params = default_variable_params) {
        // the names come later, when a key is first read, so the addition
        // itself must reset the results
        self._invalidate_results();
        const std::size_t offset =
            self._new_variables(count, params, variable_kind::continuous);
        return self._lazily_named_variables_range(
            offset, count, std::forward<IL>(id_lambda),
            std::forward<NL>(name_lambda), &self);
    }

protected:
    struct EntityId {
        template <typename E>
            requires std::derived_from<
                std::decay_t<E>, model_entity_base<std::decay_t<E>, Index>>
        Index operator()(E && entity) {
            return entity.id();
        }
    };

    // ids_end = max_id + 1 ; for contiguous ids (ids_end = num_ids)
    void _prepare_coalescing(const std::size_t ids_end) {
        tmp_entry_index_cache.resize(ids_end);
    }
    void _reset_cache() {
        tmp_indices.resize(0);
        tmp_scalars.resize(0);
    }

    // A raw entry list (distinct_variables terms, add_column entries, a MIP
    // start) must name each entity once, and a repeat is not portable:
    // HiGHS, Xpress and MOSEK reject the row, GLPK aborts, CPLEX keeps the
    // first coefficient and corrupts its heap in solve(), COPT keeps the
    // last. Stamps the entry cache as coalescing does, grown on demand since
    // the raw paths skip _prepare_coalescing.
    void _begin_distinct_check() {
#ifndef NDEBUG
        ++register_count;
#endif
    }
    void _check_distinct([[maybe_unused]] const Index entity_id) {
#ifndef NDEBUG
        const auto i = static_cast<std::size_t>(entity_id);
        if(i >= tmp_entry_index_cache.size())
            tmp_entry_index_cache.resize(i + 1);
        auto & stamp = tmp_entry_index_cache[i].first;
        assert(stamp != register_count &&
               "an entity appears twice in an entry list that must be "
               "distinct (distinct_variables, add_column, add_mip_start)");
        stamp = register_count;
#endif
    }

    template <std::ranges::range Entries, typename IdProj = EntityId>
        requires linear_term<std::ranges::range_value_t<Entries>> &&
                 std::is_invocable_r_v<Index, IdProj,
                                       linear_term_variable_t<
                                           std::ranges::range_value_t<Entries>>>
    void _register_raw_entries(Entries && entries, IdProj proj = {}) {
        _begin_distinct_check();
        for(auto && [entity, coef] : entries) {
            const Index entity_id = proj(entity);
            _check_distinct(entity_id);
            tmp_indices.emplace_back(entity_id);
            tmp_scalars.emplace_back(static_cast<Scalar>(coef));
        }
    }
    template <std::ranges::range Entries, typename IdProj = EntityId>
        requires linear_term<std::ranges::range_value_t<Entries>> &&
                 std::is_invocable_r_v<Index, IdProj,
                                       linear_term_variable_t<
                                           std::ranges::range_value_t<Entries>>>
    void _register_coalescing_entries(Entries && entries, IdProj proj = {}) {
        ++register_count;
        for(auto && [entity, coef] : entries) {
            const Index entity_id = proj(entity);
            auto & p = *(tmp_entry_index_cache.data() +
                         static_cast<std::ptrdiff_t>(entity_id));
            if(p.first == register_count) {
                tmp_scalars[p.second] += static_cast<Scalar>(coef);
                continue;
            }
            p = {register_count, static_cast<unsigned int>(tmp_indices.size())};
            tmp_indices.emplace_back(entity_id);
            tmp_scalars.emplace_back(static_cast<Scalar>(coef));
        }
    }

    template <bool raw, std::ranges::range Entries>
        requires linear_term<std::ranges::range_value_t<Entries>> &&
                 std::same_as<linear_term_variable_t<
                                  std::ranges::range_value_t<Entries>>,
                              variable>
    void _register_variables_entries(Entries && entries) {
        if constexpr(raw) {
            _register_raw_entries(std::forward<Entries>(entries));
        } else {
            _register_coalescing_entries(std::forward<Entries>(entries));
        }
    }

    // tmp_scalars becomes the point in the solver's column order.
    // handle_of(native_id) is the variable a column belongs to.
    template <typename Point, typename HandleOf>
        requires detail::point_of<Point, variable, Scalar> &&
                 std::is_invocable_r_v<variable, HandleOf, Index>
    void _register_point(Point && point, const std::size_t num_columns,
                         HandleOf && handle_of) {
        tmp_scalars.resize(num_columns);
        for(std::size_t i = 0; i < num_columns; ++i)
            tmp_scalars[i] =
                static_cast<Scalar>(point[handle_of(static_cast<Index>(i))]);
    }

    template <bool raw, std::ranges::range Entries>
        requires linear_term<std::ranges::range_value_t<Entries>> &&
                 std::same_as<linear_term_variable_t<
                                  std::ranges::range_value_t<Entries>>,
                              constraint>
    void _register_constraints_entries(Entries && entries) {
        if constexpr(raw) {
            _register_raw_entries(std::forward<Entries>(entries));
        } else {
            _register_coalescing_entries(std::forward<Entries>(entries));
        }
    }
};

}  // namespace mippp
