# Re-solving and model updates

Most research code solves the same model many times: a parameter sweep, a branching or diving heuristic, a Lagrangian loop, a master problem that grows. MIP++ models are live solver objects, so all of that is done by **modifying in place and calling `solve()` again** — never by rebuilding from scratch.

This page collects the modification operations and the guarantees around handles.

## What stays valid across a solve

- **Variable and constraint handles.** They identify entities of the model, not of a solve, and remain valid until the entity is removed.
- **Limits, tolerances and the sense** set on the model.
- **Solution objects are snapshots** and are *not* refreshed — fetch them again after each solve ([Solutions](solutions.md)).

What does not stay valid is reading results from the model: after any change, `get_status()` reports `unknown` and the result getters throw `mippp::solve_required_error` until the next `solve()`. Fetch the solution, the duals and the basis right after `solve()`, before changing the model ([When results can be read](solutions.md#when-results-can-be-read)).

## Bounds

```cpp
model.set_variable_lower_bound(x, lb);   // has_modifiable_variable_bounds
model.set_variable_upper_bound(x, ub);

double lb0 = model.get_variable_lower_bound(x);   // has_readable_variable_bounds
model.set_variable_upper_bound(x, model.infinity());   // drop a side; see is_infinite()
```

Changing bounds is the cheapest possible model update — the matrix is untouched — which makes it the right tool for:

- **fixing variables** in a diving or rounding heuristic (`lb = ub = value`), then restoring;
- **manual branching**, one child per bound tightening;
- **scenario loops** where only capacities change.

## Objective

`set_objective` replaces the objective, `add_to_objective` increments it, and `set_objective_coefficient` edits a single column — see [Objectives](../modeling/objectives.md#incremental-changes). Switching the sense (`set_maximization` / `set_minimization`) needs no other change.

## Constraint rows

On backends satisfying the corresponding concepts, a row can be edited in place:

```cpp
model.set_constraint_rhs(row, new_b);                  // has_modifiable_constraint_rhs
model.set_constraint_sense(row, constraint_sense::greater_equal);
model.set_constraint_lhs(row, entries);                // range of (variable, coefficient)
```

and read back:

```cpp
auto c    = model.get_constraint(row);        // a linear_constraint
auto lhs  = model.get_constraint_lhs(row);    // range of (variable, coefficient)
auto sens = model.get_constraint_sense(row);
double b  = model.get_constraint_rhs(row);
```

Right-hand-side updates are the standard way to run an **ε-constraint** or **budget sweep**: build the row once, then move `b` across the loop.

A row is also a pair of sides, `l ≤ a·x ≤ u`. Every backend reads both sides back (`has_readable_constraint_bounds`), a missing side as `-infinity()` or `infinity()`, and backends satisfying `has_modifiable_constraint_bounds` set each side directly, on any row, [ranged](../modeling/special-constraints.md#ranged-constraints) ones included:

```cpp
model.set_constraint_lower_bound(row, l);   // has_modifiable_constraint_bounds
model.set_constraint_upper_bound(row, u);
model.set_constraint_upper_bound(row, model.infinity());   // drop a side

double l0 = model.get_constraint_lower_bound(row);   // has_readable_constraint_bounds
```

Either side can be dropped to infinity and restored later, even on a ranged row, where sense and right-hand side cannot name one side. A row left with two distinct finite sides, such as a `<=` row given a finite lower side or an `==` row with one side moved, is ranged: `get_constraint_sense` and `get_constraint_rhs` are then undefined until one side is infinite again or both are equal, so read such a row back through the bounds. Backends: every one but Gurobi, that is Cbc, Clp, COPT, CPLEX, GLPK, HiGHS, MOSEK, SCIP, SoPlex and Xpress; on CPLEX and Xpress, a side that would cross the other throws `std::invalid_argument`.

## Adding and removing entities

New variables and constraints can be added to a solved model at any time; that is what makes cutting-plane and column-generation loops possible.

- `add_constraint` / `add_constraints` — add rows (a cut, a lazy constraint added outside a callback, a new period).
- `add_column(entries, params)` — add a *column* from `(constraint, coefficient)` pairs, the transpose of `add_constraint`. See [Column generation](../algorithms/column-generation.md).
- `remove_variable(v)` / `remove_variables(range)` — on backends satisfying `has_remove_variable` (Clp, CPLEX, Gurobi, HiGHS).
- `remove_constraint(c)` / `remove_constraints(range)` — on backends satisfying `has_remove_constraint` (CPLEX, Gurobi, HiGHS): drop the cuts a cutting-plane loop no longer needs. It removes linear rows; indicator and SOS constraints have no handle.

Each removal call deletes natively at once, and on Gurobi and CPLEX its cost grows with the size of the model rather than with the number of entities removed: one call removing a hundred rows costs about as much as one removing a single row, so a loop of single removals pays that cost each time. Collect what a round purges and pass it to `remove_constraints(range)` / `remove_variables(range)` in one call. On CPLEX, Gurobi and HiGHS, a handle listed twice in one call is removed once.

Remove rows whose slack is basic at the last optimum, the cuts that no longer bind: the solver's basis then stays optimal, and the next solve starts where the last one ended, except on HiGHS before 1.10, which loses its warm start after any row deletion and solves from scratch; `set_basis(get_basis())` taken before the removal restores it there. Removing binding rows leaves a basis with one basic entity too many, which the next solve repairs at a cost that can exceed a cold start (CPLEX), or discards (Gurobi drops it silently and solves from scratch). On `cplex_lp`, `CPXpivotin` on the native model pivots a row's slack into the basis before you remove it, the remedy CPLEX documents for this case.

!!! warning "Handles after a removal"
    Handles of the **surviving** entities stay valid across `remove_variable` and `remove_constraint` — MIP++ keeps its own handle-to-column and handle-to-row mappings, so you do not renumber anything, and the ranges `add_variables` and `add_constraints` returned keep naming the same entities. The handle of a **removed** variable or constraint, on the other hand, is dead and may be recycled by a later addition: drop it from your own containers at the moment you remove it, a keyed family's `rows(k)` included. Using a dead handle is undefined behavior. `model.variables()` and `model.constraints()` never list a removed entity, so they rebuild the lists of live entities after any sequence of removals and recycled additions ([Enumerating the model](../modeling/variables.md#enumerating-the-model)).

!!! note "That guarantee is free until you use it"
    The mapping is **not** maintained eagerly. A model starts in *identity* mode: a variable handle's id **is** the solver's column index, `add_constraint` writes `handle.id()` straight into the index buffer handed to the C API, and neither id map is allocated. Rows have a mapping of their own, switched on by a row removal alone, so removing cuts leaves the column numbering free, and the reverse.

    The maps are built — and the indirection switched on — only by a removal that perforates the numbering. Deleting the *tail* (the entities added most recently) does not even do that: the identity mapping survives it. Clp goes further and never remaps at all, zeroing the column in place and recycling its id.

    So a model that never removes a variable — which is most models, including every cutting-plane and most column-generation codes — pays **nothing** for handle stability: no indirection per term, no vector, no branch beyond one predictable flag test. After the first perforating removal, each handle→column access costs a single array lookup, and the model stays in that mode for the rest of its life. The mechanics are in [`id_remapper.hpp`](https://github.com/fhamonic/mippp/blob/main/include/mippp/detail/id_remapper.hpp).

`native_id(v)` and `native_id(c)` return the solver's current index, which a later removal moves: re-read it after any removal before passing it to the native API.

## Giving the solver a starting point

On backends satisfying `has_mip_start`, a known feasible (or partially assigned) solution can be handed to the solver from `(variable, value)` pairs:

```cpp
model.add_mip_start({{x1, 1.0}, {x2, 0.0}});

model.add_mip_start(std::views::transform(items, [&](int i) {
    return std::pair{X(i), double(heuristic_selection[i])};
}));
```

Backends: Cbc, COPT, CPLEX, Gurobi, HiGHS, MOSEK, Xpress. Give the start after the last change of the model: on `highs_milp`, adding or removing a row drops a start given before it. This is the usual way to feed a constructive heuristic's solution into an exact run, and to make a "warm" second solve of a perturbed instance cheap.

For LPs, a re-solve of the model changed in place usually starts from the basis the solver kept, and `set_basis(b)`, on every LP model but `soplex_lp`, starts it from a basis of your choice, another model's or an earlier one, see [Bases and warm starts](basis.md).

## A benchmark loop

Putting the pieces together: one model, many parameter values, one row of results each.

```cpp
auto model = milp_type(api);
build(model, instance);                       // once
if constexpr(has_time_limit<milp_type>) model.set_time_limit(600s);

for(double budget : budgets) {
    model.set_constraint_rhs(budget_row, budget);
    model.solve();
    auto rec = run_status(model);          // see Status, limits and tolerances
    if(rec.has_solution)
        report(budget, model.get_solution_value(), model.get_solution());
}
```

Every iteration reuses the solver's internal state; only the numbers that actually changed are pushed. Because model construction is not repeated, the measured time is the *solve* time — which is what the experiment is about.

## Next

[Branch-and-cut with lazy constraints](../algorithms/branch-and-cut.md) — modifying the model from inside the search.
