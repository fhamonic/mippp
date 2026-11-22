#pragma once

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <ranges>
#include <utility>
#include <vector>

#include "mippp/detail/id_remapper.hpp"
#include "mippp/solvers/model_base.hpp"

namespace mippp {

// The base of the backends that delete columns and rows natively. A model
// starts with handle ids equal to native indices and pays for a translation
// only once a removal perforates the numbering, for columns and rows apart
// (detail::id_remapper).
template <std::integral Index, std::floating_point Scalar>
class remapping_model_base : protected model_base<Index, Scalar> {
protected:
    using typename model_base<Index, Scalar>::variable;
    using typename model_base<Index, Scalar>::constraint;
    using model_base<Index, Scalar>::tmp_indices;
    using model_base<Index, Scalar>::_register_raw_entries;
    using model_base<Index, Scalar>::_register_coalescing_entries;

    detail::id_remapper<variable, Index> _column_ids;
    detail::id_remapper<constraint, Index> _row_ids;

    [[nodiscard]] explicit remapping_model_base()
        : model_base<Index, Scalar>() {}

    constexpr remapping_model_base(const remapping_model_base &) = default;
    constexpr remapping_model_base(remapping_model_base &&) = default;

    constexpr remapping_model_base & operator=(const remapping_model_base &) =
        default;
    constexpr remapping_model_base & operator=(remapping_model_base && other) =
        default;

    Index _native_id(const variable v) const noexcept {
        return _column_ids.native(v);
    }
    variable _var_handle(const Index native_id) const noexcept {
        return _column_ids.handle(native_id);
    }
    auto _frozen_native_id() const { return _column_ids.frozen(); }
    // For the views that pair the coefficients they copied with handles:
    // resolved when iterated, the handles would be those of the columns a
    // later removal moved to the copied positions.
    auto _frozen_var_handle() const { return _column_ids.frozen_handles(); }
    // native column indices turned into handle ids, in place
    void _to_var_handle_ids(Index * const ids, const std::size_t count) const {
        if(!_column_ids.remapped()) return;
        for(std::size_t i = 0; i < count; ++i)
            ids[i] = _column_ids.handle(ids[i]).id();
    }
    std::vector<variable> _live_variables(
        const std::size_t num_native_ids) const {
        return _column_ids.live(num_native_ids);
    }
    std::size_t _handle_id_bound(
        const std::size_t num_native_ids) const noexcept {
        return _column_ids.id_bound(num_native_ids);
    }
    // after the native addition, see detail::id_remapper
    variable _new_var_handle(const Index new_native_id) {
        return _column_ids.issue_one(new_native_id);
    }
    std::size_t _new_var_handle_range(const std::size_t num_native_ids,
                                      const std::size_t count) {
        return _column_ids.issue_range(num_native_ids, count);
    }

    Index _native_id(const constraint c) const noexcept {
        return _row_ids.native(c);
    }
    constraint _constr_handle(const Index native_id) const noexcept {
        return _row_ids.handle(native_id);
    }
    auto _frozen_native_row_id() const { return _row_ids.frozen(); }
    std::vector<constraint> _live_constraints(
        const std::size_t num_native_ids) const {
        return _row_ids.live(num_native_ids);
    }
    std::size_t _row_handle_id_bound(
        const std::size_t num_native_ids) const noexcept {
        return _row_ids.id_bound(num_native_ids);
    }
    constraint _new_constr_handle(const Index new_native_id) {
        return _row_ids.issue_one(new_native_id);
    }
    std::size_t _new_constr_handle_range(const std::size_t num_native_ids,
                                         const std::size_t count) {
        return _row_ids.issue_range(num_native_ids, count);
    }

    // tmp_indices becomes the sorted native indices of `entities`, each once:
    // a repeat makes HiGHS reject the whole set, while Gurobi deletes one
    // entity for it and the tables would drop two.
    template <typename Remapper, std::ranges::range R>
    void _sorted_native_ids(const Remapper & ids, R && entities) {
        tmp_indices.resize(0);
        for(auto && e : entities) tmp_indices.emplace_back(ids.native(e));
        std::ranges::sort(tmp_indices);
        const auto repeats = std::ranges::unique(tmp_indices);
        tmp_indices.erase(repeats.begin(), repeats.end());
    }

private:
    template <bool raw, typename Remapper, typename Entries>
    void _register_remapped_entries(const Remapper & ids, Entries && entries) {
        const Index * const native_ids = ids.native_table();
        const auto native_id = [native_ids](auto && e) {
            return *(native_ids + static_cast<std::ptrdiff_t>(e.id()));
        };
        if constexpr(raw) {
            if(native_ids == nullptr)
                _register_raw_entries(std::forward<Entries>(entries));
            else
                _register_raw_entries(std::forward<Entries>(entries),
                                      native_id);
        } else {
            if(native_ids == nullptr)
                _register_coalescing_entries(std::forward<Entries>(entries));
            else
                _register_coalescing_entries(std::forward<Entries>(entries),
                                             native_id);
        }
    }

protected:
    template <bool raw, std::ranges::range Entries>
        requires linear_term<std::ranges::range_value_t<Entries>> &&
                 std::same_as<linear_term_variable_t<
                                  std::ranges::range_value_t<Entries>>,
                              variable>
    void _register_variables_entries(Entries && entries) {
        _register_remapped_entries<raw>(_column_ids,
                                        std::forward<Entries>(entries));
    }
    // hides model_base's, which writes handle ids as native rows
    template <bool raw, std::ranges::range Entries>
        requires linear_term<std::ranges::range_value_t<Entries>> &&
                 std::same_as<linear_term_variable_t<
                                  std::ranges::range_value_t<Entries>>,
                              constraint>
    void _register_constraints_entries(Entries && entries) {
        _register_remapped_entries<raw>(_row_ids,
                                        std::forward<Entries>(entries));
    }
};

}  // namespace mippp
