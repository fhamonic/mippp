#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <ranges>
#include <string>
#include <utility>
#include <variant>

#include "mippp/detail/restore_guard.hpp"
#include "mippp/linear_constraint.hpp"
#include "mippp/linear_expression.hpp"
#include "mippp/model_concepts.hpp"
#include "mippp/model_entities.hpp"

#include "mippp/solvers/highs/impl/v1/highs_base.hpp"

namespace mippp {
namespace highs::impl::v1 {

class highs_milp : public highs_base {
public:
    [[nodiscard]] highs_milp() : highs_milp(highs_api::load()) {}
    [[nodiscard]] explicit highs_milp(const highs_api & api)
        : highs_base(api) {}

    using model_base<int, double>::add_integer_variable;
    using model_base<int, double>::add_integer_variables;
    using model_base<int, double>::add_binary_variable;
    using model_base<int, double>::add_binary_variables;
    void set_continuous(variable v) {
        _invalidate_results();
        check(Highs->changeColIntegrality(model, _native_id(v),
                                          kHighsVarTypeContinuous));
    }
    void set_integer(variable v) {
        _invalidate_results();
        check(Highs->changeColIntegrality(model, _native_id(v),
                                          kHighsVarTypeInteger));
    }
    void set_binary(variable v) {
        _invalidate_results();
        _set_variable_bounds(v, 0.0, 1.0);
        check(Highs->changeColIntegrality(model, _native_id(v),
                                          kHighsVarTypeInteger));
    }
    ///////////////////////////////////////////////////////////////////////////
    //////////////////////////////// MIP start ////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
private:
    template <typename ER>
    inline void _add_mip_start(ER && entries) {
        if(!Highs->setSparseSolution) {
            const auto loaded = Highs->library_version();
            throw feature_unavailable_error(
                detail::concat_str(
                    "mippp: add_mip_start() needs Highs_setSparseSolution, "
                    "which the loaded library '",
                    Highs->library_path().string(), "' (reporting ",
                    loaded ? to_string(*loaded) : std::string("no version"),
                    ") does not export")
                    .c_str());
        }
        _reset_cache();
        _register_variables_entries<true>(entries);
        check(Highs->setSparseSolution(model,
                                       static_cast<int>(tmp_indices.size()),
                                       tmp_indices.data(), tmp_scalars.data()));
    }

public:
    template <std::ranges::range ER>
    void add_mip_start(ER && entries) {
        _invalidate_results();
        _add_mip_start(entries);
    }
    void add_mip_start(
        std::initializer_list<std::pair<variable, scalar>> entries) {
        _invalidate_results();
        _add_mip_start(entries);
    }
    ///////////////////////////////////////////////////////////////////////////
    ////////////////////////// Tolerance parameters ///////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    void set_optimality_tolerance(double tol) {
        check(Highs->setDoubleOptionValue(model, "mip_rel_gap", tol));
    }
    double get_optimality_tolerance() {
        double tol;
        check(Highs->getDoubleOptionValue(model, "mip_rel_gap", &tol));
        return tol;
    }
    // HiGHS has no integrality tolerance of its own: this one also bounds the
    // row and bound violations its MIP solver accepts.
    void set_integrality_tolerance(double tol) {
        check(Highs->setDoubleOptionValue(model, "mip_feasibility_tolerance",
                                          tol));
    }
    double get_integrality_tolerance() {
        double tol;
        check(Highs->getDoubleOptionValue(model, "mip_feasibility_tolerance",
                                          &tol));
        return tol;
    }
    ///////////////////////////////////////////////////////////////////////////
    //////////////////////////////// Callbacks ////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    class progress_callback_handle {
    private:
        friend highs_milp;
        const highs_api * Highs;
        const HighsCallbackDataOut * data;
        bool interrupt_requested = false;

        progress_callback_handle(const highs_api * api,
                                 const HighsCallbackDataOut * data_)
            : Highs(api), data(data_) {}

        template <typename Item>
        Item _read(const char * name) const {
            return *static_cast<const Item *>(
                Highs->getCallbackDataOutItem(data, name));
        }

    public:
        double get_solution_value() {
            return _read<double>("mip_primal_bound");
        }
        double get_dual_bound() { return _read<double>("mip_dual_bound"); }
        std::size_t get_node_count() {
            return static_cast<std::size_t>(_read<int64_t>("mip_node_count"));
        }
        void interrupt() { interrupt_requested = true; }
    };

private:
    std::function<void(progress_callback_handle &)> progress_callback;

    static void progress_callback_func(int, const char *,
                                       const HighsCallbackDataOut * data_out,
                                       HighsCallbackDataIn * data_in,
                                       void * user_data) {
        auto * model = static_cast<highs_milp *>(user_data);
        progress_callback_handle handle(model->Highs, data_out);
        model->progress_callback(handle);
        data_in->user_interrupt = handle.interrupt_requested ? 1 : 0;
    }
    // MipInterrupt and not MipLogging, which never fires under output_flag
    // false, the quiet default: printDisplayLine returns before reaching it.
    // For the duration of a solve only, Highs_setCallback included. The user
    // data is this: registered by a setter, it dangles once the model moves and
    // the next solve crashes. And registered once, HiGHS would keep the
    // interrupt flag of a stopped solve and stop the next one at its first
    // check.
    [[nodiscard]] auto _attached_callbacks() {
        const bool attach = static_cast<bool>(progress_callback);
        if(attach) {
            check(Highs->setCallback(model, progress_callback_func, this));
            check(Highs->startCallback(model, kHighsCallbackMipInterrupt));
        }
        return detail::restore_guard([this, attach] {
            if(attach)
                check(Highs->stopCallback(model, kHighsCallbackMipInterrupt));
        });
    }

public:
    template <typename F>
    void set_progress_callback(F && f) {
        progress_callback = std::forward<F>(f);
    }
    ///////////////////////////////////////////////////////////////////////////
    ////////////////////////////// Solve status ///////////////////////////////
    ///////////////////////////////////////////////////////////////////////////
    // clang-format off
private:
    using status_variant = std::variant<
            status::unknown,
            status::optimal,
            status::infeasible_or_unbounded,
            status::infeasible,
            status::unbounded,
            status::limit_reached,
            status::time_limit,
            status::iteration_limit,
            status::solution_limit,
            status::failed,
            status::out_of_memory,
            status::interrupted>;

    status_variant _status = status::unknown{};

    status_variant _get_status() {
        using namespace status;
        const int status_ = Highs->getModelStatus(model);
        switch (status_) {         
            case kHighsModelStatusOptimal:        return optimal{};
            case kHighsModelStatusUnboundedOrInfeasible: 
                                                  return infeasible_or_unbounded{};
            case kHighsModelStatusInfeasible:     return infeasible{};
            case kHighsModelStatusUnbounded:      return unbounded{};
        }
        // HiGHS leaves it unwritten whenever its info is invalid, and returns
        // a warning that check() lets through
        int psolstatus = kHighsSolutionStatusNone;
        check(Highs->getIntInfoValue(model, "primal_solution_status", &psolstatus));
        const bool has_sol = (psolstatus == kHighsSolutionStatusFeasible);
        switch (status_) { 
            case _model_status_highs_interrupt:
            case kHighsModelStatusInterrupt:      return interrupted{has_sol};
            case _model_status_memory_limit:   return out_of_memory{has_sol};
            case kHighsModelStatusLoadError:
            case kHighsModelStatusModelError:
            case kHighsModelStatusPresolveError:
            case kHighsModelStatusSolveError:
            case kHighsModelStatusPostsolveError: return failed{has_sol};
            case kHighsModelStatusObjectiveBound:
            case kHighsModelStatusObjectiveTarget: return limit_reached{has_sol};
            case kHighsModelStatusTimeLimit:      return time_limit{has_sol};
            case kHighsModelStatusSolutionLimit:  return solution_limit{has_sol};
            case kHighsModelStatusModelEmpty:
            case kHighsModelStatusNotset:
            case kHighsModelStatusUnknown:        return unknown{has_sol};        
            default:
                return unknown{has_sol};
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
    void solve() {
        reset_status();  // a solve that throws reports unknown
        if(num_variables() == 0u) {
            _mark_results_valid();
            return;
        }
        const auto detach = _attached_callbacks();
        _run();
        _status = _get_status();
        _mark_results_valid();
    }
    double get_solution_value() {
        _require_valid_results();
        return Highs->getObjectiveValue(model);
    }
    auto get_solution() {
        _require_valid_results();
        auto num_vars = num_variables();
        auto solution = std::make_unique_for_overwrite<double[]>(num_vars);
        _get_solution(solution.get(), nullptr, nullptr, nullptr);
        return variable_mapping(
            [native_id = _frozen_native_id(),
             solution = std::move(solution)](const variable & v) {
                return *(solution.get() + native_id(v));
            });
    }

private:
    // the MIP info keeps its reset value, -1, when HiGHS solved an LP
    int64_t _mip_node_count() {
        int64_t count = -1;
        check(Highs->getInt64InfoValue(model, "mip_node_count", &count));
        return count;
    }

public:
    double get_dual_bound() {
        _require_valid_results();
        if(_mip_node_count() < 0) return get_solution_value();
        double bound = 0.0;
        check(Highs->getDoubleInfoValue(model, "mip_dual_bound", &bound));
        return bound;
    }
    std::size_t get_node_count() {
        _require_valid_results();
        const int64_t count = _mip_node_count();
        return count < 0 ? 0u : static_cast<std::size_t>(count);
    }
};

}  // namespace highs::impl::v1
}  // namespace mippp
