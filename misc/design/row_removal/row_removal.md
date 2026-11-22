# Row removal: rulings and implementation

The plan, as written before the rulings, is kept in
[row_removal_plan.md](row_removal_plan.md). The survey behind it is summarised
in [survey/RECORD.md](survey/RECORD.md), with the releases probed; its probes
and raw outputs were not kept. This note records what the maintainer ruled on
2026-11-22 and what the implementation settled.

## Rulings

| Question | Ruling |
|---|---|
| Q1, Clp's strategy | Clp is left aside: no row removal on `clp_lp`, and its own defects (P3, P4) stay. Row removal is for HiGHS, Gurobi and CPLEX. |
| Q2, duplicate handles | A dead handle is the user's business. A handle listed twice in one call is not that case, and its fix is free, so it falls under the rule for bugs: an easy fix with no performance cost is made. |
| Q3, recycling | Reuse row ids as variable ids are reused. |
| Q4, the shared remapper | Factor what can be factored. |
| Q4b, the CPLEX tail rule | CPLEX gets the same rule as HiGHS and Gurobi. |
| Q5, the lazy views | Same behaviour as the snapshots. See below for the mechanism. |
| Q6, `CPXpivotin` | Asked what it was for; the answer is below. |
| Defects | Fix those with an easy fix and no performance cost; leave the Clp ones. |

## Q5: why not `std::deque` or a `std::unique_ptr`

The maintainer asked whether a `std::deque`, or a table held through a
`std::unique_ptr`, would keep the views valid, and at what cost.

- **Neither fixes the defect.** A view copies its coefficients by native
  position and looked handles up in the native-to-handle table only when
  iterated. A removal changes that table's contents, not its address: the
  same positions then hold other handles, and the table shrinks.
- **What does fix it.** The views resolve their handles when they are taken:
  - `get_constraint_lhs` turns its copied column indices into handle ids in
    place, at no extra cost;
  - `get_objective` copies the column-to-handle table, once a removal has
    remapped it, as `get_solution` copies the other one.
- **Cost of a `std::deque` against a `std::vector`.** Measured at -O2 with GCC
  15 (the program is in this session's scratchpad, not kept):
  - random access 1.6-3.5x slower;
  - sequential index loops 2.4x slower;
  - no `data()`, which the per-term projection of `add_constraint` uses.

## Q6: what `CPXpivotin` is for

`CPXpivotin` is never needed for correctness. It matters only for the warm
start of `cplex_lp` after removing binding rows.

- **The problem.** Removing a row whose slack is nonbasic leaves CPLEX a basis
  with one basic entity too many, which it repairs at the next solve. That can
  cost more than a cold solve: on 400 x 900, all 139 tight rows took 2312
  iterations against 656 cold (CPLEX C4).
- **What it does.** Pivoting the slack in first keeps the basis square: 24
  iterations instead of 232 for one row.
- **Why it stays out of the wrapper:**
  - it fails on a MILP;
  - removing slack rows, the usual purge, costs 0 iterations without it;
  - it is reachable through `native_model()`.

  The docs name it.

## What the implementation settled

Commits on `feat/row-removal`, in order:

1. `refactor(models)`: `detail::id_remapper` holds the handle tables of one
   kind of entity.
   - `remapping_model_base` keeps its member names as forwarders.
   - The `_var_handles_to_delete` queue is gone.
   - Handles are issued after the native addition.
   - CPLEX gets the tail rule (Q4b).
   - The ids a removal of several entities frees are reused from the highest
     native index down.
2. `fix(models)`: removal lists are deduplicated after the sort that already
   ran (Q2, P1). Clp's `remove_variables` is untouched (Q1).
3. `fix(gurobi)`: the row counter is bumped after `GRBaddconstr` (P2).
4. `fix(models)`: `add_named_variables` resets the results (P6).
5. `fix(models)`: the lazy views resolve their handles at the call (P5).
6. `feat(models)`, then one commit per backend: `has_remove_constraint`,
   `RemoveConstraintTest`, row removal on HiGHS, Gurobi and CPLEX, the row
   variants of the IIS, basis and invalidation tests, and the fuzz event.
   `dumb_lp`, the reference, removes rows too, and builds a batch of rows
   before storing any.
7. `docs`.

Departures from the plan:

- **The variable duplicate test.** The dedup has no test in
  `RemoveVariableTest`: there it would also run on Clp, whose
  `remove_variables` frees a repeated id twice. `RemoveConstraintTest`
  covers the routine, which rows and columns share.
- **P7.** The HiGHS MIP-start order is documented, not changed.
- **Recycling by batches.** The plan says a batch never recycles. That holds
  once ids are remapped. While they are still native indices, removing the
  newest entities hands their ids back to the next addition, single or batch.
- **Gurobi's first update.** The update before `GRBdelvars` /
  `GRBdelconstrs` stays (G1 found it unnecessary). Dropping it saves time only
  when changes are pending, and Gurobi 10.x, where it was not measured, is
  supported.
