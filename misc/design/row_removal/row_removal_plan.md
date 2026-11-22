> The plan as written before the rulings, kept so that the evidence behind
> each question stays readable. [row_removal.md](row_removal.md) records the
> rulings of 2026-11-22 and what the implementation settled: Clp was left
> aside, and the views are resolved at the call. The survey files it cites,
> by name or by question id, were not kept once the rulings were made;
> [survey/RECORD.md](survey/RECORD.md) summarises the survey.

# Row removal: assessment and plan

On 2026-11-22 the maintainer asked how to implement row removal on the
backends that already have `remove_variable` (Clp, CPLEX, Gurobi, HiGHS). The
proposed mechanism was the one variables use: an alias table created lazily
on the first removal. This note answers. Nothing is implemented or ruled.

**Method.**
- Six readers mapped every place where a constraint handle meets a native row:
  one per backend, one for the generic layers, one for the tests and docs.
- A probe per backend then measured the native deletion on every release
  installed here. The library behind each claim is in
  [survey/RECORD.md](survey/RECORD.md).
- A second pass then tried to refute each claim against the raw outputs and
  the code, and hunted for sites the note missed. Its corrections are folded
  in.
- One last probe (`survey/probe_clp_churn.cpp`, not kept) measured the
  question the review left open for Clp: what empty tombstoned rows cost a
  solve.
- Labels: *measured* means a probe ran it, *documented* that a vendor header or
  source says it, *inferred* a reading of either.
- Line numbers are on `feat/lp-algorithm` at `b011937`.

## Recommendation in short

- **The alias table is the right mechanism, on all four backends.** All four
  solvers delete rows the way they delete columns:
  - the surviving rows keep their order, as `new = old - (rows deleted before
    it)`;
  - new rows append at the end;
  - names, sides and coefficients move with their rows.

  This was measured on every installed release, with 0 mismatches over
  hundreds of random delete/add cycles per backend. The column renumbering
  loop is therefore correct for rows unchanged.
- **Factor the table instead of copying it.**
  - Turn `remapping_model_base` into two instances of one per-entity remapper:
    one for columns, one for rows.
  - Each instance keeps its own identity flag. A row removal then never
    switches columns into remapped mode, and the reverse.
  - The three copies of `_lazily_remove_variables` (HiGHS, Gurobi, CPLEX)
    become one renumbering routine. A fourth copy for rows on four backends is
    what to avoid.
- **Removal stays eager, with no queue.**
  - `_var_handles_to_delete` is filled and flushed in the same call
    (`highs_base.hpp:358-373`, `gurobi_base.hpp:412-427`,
    `cplex_base.hpp:362-377`).
  - It is only left filled when the native call is rejected, because the flush
    clears it as its last statement (`highs_base.hpp:260`,
    `gurobi_base.hpp:180`, `cplex_base.hpp:255`). That leftover is what makes
    `num_variables()` under-report in P1 below.
  - Rows need no queue. One native call per `remove_constraints` batch is
    cheap on all four backends (table below), and a deferred design would need
    a flush in every row getter and setter.
- **Clp should delete for real.** `Clp_deleteRows` plus the alias table, not a
  tombstone like its columns. This is question Q1. Two conditions are
  attached:
  - pad Clp's name vectors whenever a non-empty name is about to be set while
    `lengthNames()` is 0. `Clp_deleteRows` crashes on partial names (measured,
    every library).
  - deduplicate the removal list. A repeat drops every matrix element when the
    list length, repeats counted, equals the row count (measured).

  The case against a tombstone is measured (Clp churn, master and 1.17.11).
  - When cuts are added with `add_constraints`, each purged batch stays in
    the LP as empty free rows. After 50 rounds of 100 cuts the LP holds 6500
    rows instead of 1500, and the whole loop runs 10-11 % slower, more with
    each round.
  - Single adds would reuse the tombstones instead, at 7 to 10 times the cost
    of an append.
  - It is a close call, not a failure: the tombstone needs no map, its removal
    is cheaper, and its re-solves take fewer iterations.
- **Fix the variable code first.**
  - Duplicate handles in `remove_variables` corrupt memory on HiGHS, corrupt
    the maps on CPLEX, and desynchronise Gurobi's counter (measured through
    the wrapper).
  - A shared routine that already sorts can deduplicate for free. This is
    question Q2.
  - Six other pre-existing defects turned up; they are listed below and in
    question Q5.
- **Contract: the same as variables.**
  - Survivor handles stay valid. A removed handle is dead and may be recycled
    by the next single `add_constraint`, while `add_constraints` takes fresh
    contiguous ids (question Q3).
  - `constraints()` becomes a `std::vector` of live handles on the four
    backends, as `variables()` already is. Enumeration is new in the
    unreleased 1.1.0, so nothing shipped breaks.
  - Duals, basis and IIS snapshots stay keyed by handle id.
- **Concept.** `has_remove_constraint`, with `remove_constraint(c)` and
  `remove_constraints(range)`, on every `*_lp`, `*_milp` and `*_qp` class of
  the four backends. It covers linear rows only; indicator constraints have no
  handle.
- **Size.** About 1500 lines, two thirds of them tests (inferred).

## What the survey found

### Native row deletion

| | HiGHS | Gurobi | CPLEX | Clp |
|---|---|---|---|---|
| Routine (none bound today) | `Highs_deleteRowsBySet`, in all 11 releases from 1.7.2 to 1.16.0 (`nm`, measured) | `GRBdelconstrs` (11.0.3-14.0.0 headers) | `CPXdelsetrows`: write 1 to delete; the array comes back as new index or -1 (C2: only exactly 1 deletes) | `Clp_deleteRows` (1.17.4-1.17.11 headers) |
| Survivors in order, append at the end | ✓ H1. Fuzz: 600 drawn steps, of which 565 ran and were checked (35 removals hit an empty model), × 12 builds, 0 mismatches | ✓ G3, X1 (40 cycles; the swap-with-last control fails 37) | ✓ C1, 400 cycles, 0 mismatches in 5363 checks | ✓ C1 and X-cycles-delete (300 cycles), 9 libraries |
| Names move with their rows | ✓ (H1) | ✓ (G9) | ✓ (C6; MIP++ has no CPLEX row names) | ✓ only once the name vectors are full; otherwise **crash** (Clp C4) |
| Duplicate indices | whole call rejected, model unchanged (H9) | collapsed silently (G5) | idempotent by construction: the mask gets 1 twice in one slot. Inferred for rows; measured for columns (V1), where only the wrapper's maps go wrong | **every matrix element dropped** when the list length, repeats counted, equals the row count; harmless otherwise (X-dup) |
| Out-of-range index | whole call rejected | whole call rejected, 10006 | cannot be expressed in `CPXdelsetrows`, a mask over the current rows. `CPXdelrows` past the end returns 1200 and changes nothing (R3). In other calls a stale index segfaults, corrupts the heap or leaves a phantom entry under `DataCheck` 0, the default, which MIP++ never changes (R1) | not probed (UB) |
| Empty set | `BySet(0, nullptr)` keeps the status; `ByMask` all-zero resets it on ≤ 1.9.0 and skips the write-back on ≥ 1.10 (X1) | returns 0, rows unchanged (G5); its effect on a solved model's results was not probed | `nullptr` gives 1004; **any** successful call, even all-zero, drops the solution and costs O(m) (C3, C8) | no-op, status kept |
| Pending updates | none | queued until `GRBupdatemodel`. Before the update every access, including `GRBdelconstrs` itself, uses the pre-update numbering (G1, G2, G6). Queued rows can be deleted (G1) | none | none |
| Lazy rows and user cuts | no such callbacks | `GRBcblazy`/`GRBcbcut` rows are not model rows (G11) | lazy rows are not model rows (measured indirectly: the C14 row dump never shows them); user cuts not probed | no callbacks |
| Results after a deletion | model status 0, `getSolution` stale and uncompacted on ≤ 1.15.1, -1 on 1.16.0 (H10) | readable until the update, then Status 1 and 10005 (G7) | solution dropped, 1217 (C3) | `Clp_status` -1 |

CPLEX's empty-set behaviour decides one detail: an all-zero `CPXdelsetrows`
drops the solution and costs O(m). So `remove_constraints` returns before the
native call on an empty range. It still invalidates the results, as
`remove_variables({})` does, which keeps the rule that every modifier resets
them.

On Gurobi, `_lazily_remove_variables` calls `update_gurobi_model()` before and
after `GRBdelvars` (`gurobi_base.hpp:133`, `:141`).

- The update before is unnecessary: Gurobi accepts indices of queued entities,
  counted after the committed ones (G1, rows and columns).
- The update after is required. The wrapper renumbers its maps at once, and
  until the update every write still lands on the pre-deletion numbering (G6).
- An update with nothing pending is free (G12). Dropping the first one
  therefore only saves time when changes are pending: additions, or the
  attribute and coefficient writes the setters leave queued (inferred).

### Cost of a removal call

| Backend | One row, one call | One batch | Source |
|---|---|---|---|
| HiGHS | 0.016-0.022 ms (600 × 4000, solved) | 200 rows 0.035-0.046 ms. A 10-round cut loop spends 0.33-0.40 % of its time deleting, even one row at a time (8.5-8.9 ms against 2.2-2.7 s of re-solves, 5 builds) | H7 |
| Gurobi | 0.32 ms per eager call at 1e5 rows (O(m), two updates) | 100 rows 0.43-0.47 ms | G12 |
| CPLEX | 1.38 ms at 1e5 rows on a solved model, 1.58-1.61 ms unsolved (O(m); the basis adds nothing) | 20 rows cost the same as 1 | C8 |
| Clp | 1.87-1.96 ms at 1e6 nonzeros; 0.26 ms at 1e5 nonzeros | flat up to 1000 rows; 2.47-2.61 ms for 10000 | Clp C8 |

Eager removal is cheap. The docs should still steer purges to
`remove_constraints(range)`: on Gurobi, CPLEX and Clp a loop of single
removals costs O(k·m).

### Warm start after a removal

These are facts for the docs, not for the code.

| Backend | Slack (basic) rows removed | Binding rows removed | `set_basis(old snapshot)` afterwards |
|---|---|---|---|
| HiGHS ≥ 1.11 | 0 iterations | 10 rows: 134 against 208 cold; 1 row: 15 against 177 | `Highs_setBasis` returns 0 for 300 basic entries on 290 rows when the snapshot is read through each survivor's handle; 0/134/15 iterations on every release (H6). The alien-basis repair is inferred from the source. Today's `set_basis`, reading row i as old row i, costs 219/213/224 |
| HiGHS 1.10.0 | 0 | 10 rows: 291 against 208 cold; 1 row: 20 against 177 | as above |
| HiGHS ≤ 1.9.0 | warm start **lost** (192 against 203; presolve runs again) | lost | **restores it**: 0/134/15 |
| Gurobi | 0 under simplex; barrier re-solves like cold either way | kept basis **dropped silently**: the cold count (G7) | non-square basis **discarded** with a log warning only (G8) |
| CPLEX | 0 | repaired, and it can lose to cold: 400 × 900, 1 row 232 against 1411 cold, all 139 tight rows 2312 against 656. Under primal simplex, one row: 1375 against 901. `CPXpivotin` before the deletion wins at small k (C4) | accepted (`CPXcopybase` returns 0 for 900 basics on 899 to 761 rows), with statuses equal to the basis CPLEX keeps (C5). Under automatic and primal the re-solve is identical; under dual it differs (k=1: 232 against 226 kept; k=139: 2312 against 4123), so CPLEX keeps state beyond the statuses |
| Clp | 0 | between better than cold and worse (A k=5: 70 against 62 cold) (Clp C2) | accepted; squared at the next solve (Clp C3) |

On every backend except HiGHS ≤ 1.9.0, removing rows whose slack is basic
keeps the simplex warm start at 0 iterations. Removing binding rows may cost
about as much as a cold solve, or more.

The deletion filter's design notes already rejected row removal for the
filter (`misc/design/iis/iis.md:757-761`). That stays: the filter keeps
relaxing rows.

`CPXpivotin` before a deletion is a speed-up the solver offers, not a defect
fix. Two facts argue against putting it in the wrapper:

- it is LP-only: it returns 1017 on a MILP (R2);
- it pivots equality rows in, which `pivotin.html` says it ignores (R2).

The recommendation is to document it as native-only (question Q6).

MIP starts:

- **`highs_milp`:** a row addition or a non-empty row deletion drops a MIP
  start set before it (H4, from 1.8.1 to the local build). On 1.7.2
  `add_mip_start` throws, since `Highs_setSparseSolution` is missing. An empty
  deletion call drops the start on 1.8.1 and 1.9.0 and keeps it from 1.10.0.
  `add_constraint` already drops it today.
- **Gurobi:** a user Start survives a deletion (G15).
- **CPLEX:** the MIP starts CPLEX stored from earlier solves survive a
  deletion by count. `CPXgetnummipstarts` is 3 before and after a deletion
  plus an added row (C14). A user `add_mip_start` across a deletion was not
  tested.

### Pre-existing defects

None of these is about rows, but the row code would share or copy each one.

| # | Defect | Evidence |
|---|---|---|
| P1 | **Duplicate handles in `remove_variables`.** The docs say nothing about duplicates: `updates.md:77` only calls a removed handle dead, and its second copy is a dead handle when it is processed. On HiGHS, `Highs_deleteColsBySet` rejects the set and throws before the queue is cleared, so `num_variables()` under-reports. `get_solution()` then allocates too little and HiGHS writes past it (valgrind: "Invalid write of size 8 at Highs_getSolution"). On Gurobi, `GRBdelvars` collapses the repeat while the wrapper subtracts 2: the counter check throws from then on, and two `add_variable()` return the same handle. On CPLEX, `_handle_ids_map` alone shrinks by 2 (`cplex_base.hpp:247`) while one column goes, and the next `variables()` aborts under `_GLIBCXX_ASSERTIONS`. Without assertions the next two adds both return handle 1, mapped to native 4, and `_new_var_handle` writes past the map (read from the code). On Clp the id is freed twice | measured: `out_highs_remove_variable*.txt`, `out_gurobi_defects_*.txt` D1/D1b, `out_cplex_varbugs*.txt` V1, `out_clp_core.txt` vardef (not kept) |
| P2 | **Gurobi's row counter is bumped before `GRBaddconstr`** (`gurobi_base.hpp:488`). A term lambda that throws, which is legitimate user code, leaves `_lazy_num_constraints` one ahead. `num_constraints()` then throws, and the next row's handle names the wrong native row | measured: D5 |
| P3 | **Clp after every variable is removed**: `solve()` returns early (`clp_lp.hpp:649-652`), so Clp keeps the previous solution of the tombstoned columns. `get_status()` reports `unknown`, but the results are marked valid: `get_solution_value()` and `get_dual_solution()` return the previous optimum (8) and dual (2) without throwing | measured on all 9 libraries (vardef) |
| P4 | **Clp name getters crash.** Naming x0 and then reading x1's name crashes on the two libraries tried, devel and 1.17.11. Reading a row's name once only a column is named, or another row's name once one row is named, aborts or segfaults on all 9. `Clp_rowName` and `Clp_columnName` index the name vectors unchecked, and the setters size them to i+1 only (read in the devel sources). The guard at `clp_lp.hpp:346-349` and `:562-565` covers `lengthNames() == 0` only | measured: `survey_stage/clp_wrapper/wrapper_names.txt`, `out_clp_names.txt` getter:*:none (the latter not kept) |
| P5 | **The lazy views `get_objective()` and `get_constraint_lhs()`** copy the coefficients at the call but resolve column handles when iterated (HiGHS `highs_base.hpp:189-195` and `:572-577`, Gurobi `:301`, `:607`, CPLEX `:202`, `:648`). Iterated after a later perforating removal, they pair coefficients with the wrong handles (measured on all three) and read past `_handle_ids_map`. The read past the map aborts under `_GLIBCXX_ASSERTIONS`, measured on Gurobi and CPLEX. `docs/algorithms/deletion-filter.md:136` calls `get_objective()` a view over live coefficients on several backends; no doc says when a view expires | measured: HiGHS B3, Gurobi D3/D4, CPLEX V2/V3 |
| P6 | **`add_named_variables` skips `_invalidate_results()`** (`model_base.hpp:276-284` calls `_new_variables` directly). The results stay marked valid until a key's name is first written through `set_variable_name` | read |
| P7 | **`highs_milp`: a row added after `add_mip_start` drops the start.** The required order of calls is not documented | measured: H4 |

Misuse, documented UB under the ruling, recorded but not proposed for a fix:

- removing a handle twice:
  - on HiGHS it deletes another live column and frees the id twice (B2);
  - on CPLEX it deletes another live column (V5; the double free is read from
    the code);
  - on Clp it frees the id twice (vardef);
  - on Gurobi the second removal throws and stays queued, so every later
    removal throws (D2);
- a removed tail handle passed to a CPLEX setter segfaults (V7, `DataCheck`
  0). A dead handle whose stale id is still in range addresses another column
  instead.

## Design

### The shared remapper

The new file `include/mippp/detail/id_remapper.hpp` holds today's
`remapping_model_base.hpp:23-141`, made generic over the entity:

```cpp
template <typename Entity, std::integral Index>
class id_remapper {
    std::vector<Entity> _free;      // _free_var_handles
    std::vector<Index> _native_of;  // _native_ids_map: handle id -> native
    std::vector<Index> _handle_of;  // _handle_ids_map: native -> handle id
    bool _remapped = false;         // _remap_ids
public:
    bool remapped() const noexcept;
    Index native(Entity) const;                          // _native_id
    Entity handle(Index native) const;                   // _var_handle
    auto frozen() const;                                 // _frozen_native_id
    std::size_t id_bound(std::size_t num_native) const;  // _handle_id_bound
    std::vector<Entity> live(std::size_t num_native) const;
    // both called after the native add succeeded
    Entity issue_one(Index new_native);                  // recycles, LIFO
    std::size_t issue_range(std::size_t num_native, std::size_t count);  // fresh
    // after the solver deleted `removed` (sorted, distinct) and compacted the
    // rest in order
    void renumber(std::span<const Index> removed, std::size_t old_num_native);
    template <typename Proj> auto projection() const;    // for _register_*
};
```

The pieces around it:

- **The base.** `remapping_model_base` holds `_column_ids` and `_row_ids`.
  - It keeps today's member functions as one-line forwarders, so the
    callbacks' and getters' call sites do not change: `gurobi_milp.hpp:137`,
    `:172`, `:185`, `:220`, `:262`, `:274`; `cplex_milp.hpp:173`, `:215`,
    `:262`, `:326`, `:373`.
  - Eight add-path sites read the data member `_remap_ids` and call
    `_extend_handle_ids_map` before the native add: `highs_base.hpp:205`,
    `:266`, `gurobi_base.hpp:127`, `:312`, `cplex_base.hpp:211`, `:261`,
    `gurobi_milp.hpp:42`, `cplex_milp.hpp:42`. These do change: they fold into
    `issue_one` and `issue_range`, called after the native add.
  - It adds the row names: an overload `_native_id(constraint)`,
    `_row_handle`, `_frozen_native_row_id`, `_row_handle_id_bound` and
    `_live_constraints`.
  - It adds a remapping `_register_constraints_entries`, for `add_column`
    (`model_base.hpp:390-401` has no projection).
- **The renumbering routine.** `renumber` is the common core of
  `highs_base.hpp:209-261`, `gurobi_base.hpp:131-181` and
  `cplex_base.hpp:217-256`:
  1. a tail-only deletion keeps identity;
  2. on the first perforation, both tables are filled with iota;
  3. one ascending pass computes `new = old - offset`;
  4. `_handle_of` shrinks by the number removed, and the removed handles go to
     the free list. `_native_of` keeps one entry per handle id ever issued,
     which `id_bound` relies on (`remapping_model_base.hpp:98-103`).

  CPLEX's `delstat` gives the same map. To keep the refactor free of
  behaviour changes, `renumber` takes a flag that keeps CPLEX remapping on any
  deletion, as it does today (`cplex_base.hpp:228-234`).

  Giving CPLEX the tail-only identity that HiGHS and Gurobi have is a separate
  choice (Q4b). It would change three things:
  - one sentence of `docs/solving/updates.md:82`;
  - the comment at `test/test_suites/remove_variable.hpp:454-455`;
  - the ids CPLEX issues after a tail-only removal: a batch starts at the
    native count, not at `_native_ids_map.size()`, and a single add takes the
    native count, not the last freed handle (`remapping_model_base.hpp:74-75`,
    `:107-108`). No doc promises those ids, but `id()` shows them. No test
    asserts them: the only tail removal, at `remove_variable.hpp:461`,
    compares handles.
- **Each backend's remove routine** is about ten lines:
  1. map the handles to native ids;
  2. sort, unique (Q2);
  3. return if empty;
  4. reserve the tables;
  5. make the native call. On Gurobi that is update, `GRBdelconstrs`, update,
     as for columns today. The first update can go (G1), but it saves time
     only when changes are pending, so it is optional;
  6. `renumber`.

  It uses a local buffer. The member queue goes, for columns too, together
  with the subtraction in `num_variables()` and Gurobi's flushes
  (`gurobi_lp.hpp:311`, `:348`, `gurobi_base.hpp:806`).
  - On a sorted, distinct set the native call applies whole or rejects whole:
    HiGHS H9 on all 12 builds, Gurobi G5 on 11.0.3-13.0.2, and CPLEX's failing
    calls in `out_cplex_renumber_*.txt:37-39` (not kept) and C3.
  - The tables change only after it succeeds, which closes P1's stale-queue
    path.
- **Exception safety** (rules for the new code, inferred from the add and
  delete paths):
  - Handles are issued only after the native add succeeds. Today
    `_new_var_native_id()` grows `_handle_ids_map` first. In `_add_constraints`,
    user lambdas that may throw run between reading the offset and the native
    add (`highs_base.hpp:515-526`, `gurobi_base.hpp:550-560`,
    `cplex_base.hpp:518-529`, `clp_lp.hpp:430-440`).
  - `renumber` must not allocate after the native deletion. Reserve before it,
    so that a `bad_alloc` cannot leave the solver and the tables apart.
  - On Gurobi, an update failing after a successful `GRBdelconstrs` still
    leaves the two apart. That is accepted as for columns today.
- **Clp.** `clp_lp` derives from `model_base` only (`clp_lp.hpp:33`) and keeps
  its column tombstones. Under Q1 (b), three things follow:
  - It embeds a single `id_remapper<constraint, int>`.
  - The base's remapping `_register_constraints_entries` does not reach it.
    `_add_column` must project through the embedded remapper, both at
    `clp_lp.hpp:266` and in the recycle loop, which calls
    `modifyCoefficient(model, constr.id(), ...)` directly (`:258-260`).
  - Its move constructor lists every member by hand (`clp_lp.hpp:62-73`), so
    the remapper must join that list.
- **Move constructors.** The base state moves through
  `remapping_model_base(std::move(other))` on HiGHS, Gurobi and CPLEX. Gurobi
  also moves `_lazy_num_constraints` by hand (`gurobi_base.hpp:112`).
- **Portability** (from the existing code):
  - keep the `__cpp_lib_containers_ranges` gate around `append_range`, with
    `<version>` included first;
  - keep the lambda projection in `live()`'s sort, not `&variable::id`, which
    trips GCC's `-Warray-bounds` at -O3 (`remapping_model_base.hpp:91-95`);
  - iterate `remove_constraints`' argument with `std::ranges::begin`/`end`.
    The column fallback uses `cbegin()` (`cplex_base.hpp:373-374`), which
    `entity_range` lacks.

### Sites, by backend

The per-site lists with lines were in `survey/survey_json/<backend>_survey.json`, which was not kept.

| Site kind | What changes | Lines |
|---|---|---|
| Handle to native: row getters and setters, names, `native_id(c)` | `c.id()` becomes `_native_id(c)` | about ten members per backend, through shared helpers |
| Id issuance: `add_constraint`, `add_constraints`, ranged | `issue_one` / `issue_range` after the native add; the batch range must be fresh and contiguous (`entity_range.hpp:418-424`). `keyed_entities` names a batch eagerly through `set_constraint_name` (`entity_range.hpp:541`), so the range must be issued before it runs | HiGHS `highs_base.hpp:441`, `:515`; Gurobi `gurobi_base.hpp:488`, `:564`; CPLEX `cplex_base.hpp:454-464`, `:518-532`; Clp `clp_lp.hpp:361`, `:430`, `:509` |
| `add_column` entries | the remapping `_register_constraints_entries` (Clp: its own projection) | `highs_base.hpp:334`, `gurobi_base.hpp:389`, `cplex_base.hpp:339`, `clp_lp.hpp:256-266` |
| **Native to handle**: basis rows, IIS rows, the IIS bound helper | `constraint(i)` / `rows.set(i, ...)` become `_row_handle(i)` | `highs_base.hpp:735`, `:886-889`, `highs_lp.hpp:299-301`, `:314-317`; `gurobi_base.hpp:886`, `gurobi_lp.hpp:335-337`, `:358-360`; `cplex_base.hpp:846`, `cplex_lp.hpp:365-367`, `:384-387`; `clp_lp.hpp:768`, `:789-804` |
| Tables sized by the row count: basis, IIS answer | `_row_handle_id_bound(num_row)` | `highs_base.hpp:793`, `highs_lp.hpp:299`; `gurobi_base.hpp:811`, `gurobi_lp.hpp:335`; `cplex_base.hpp:767`, `cplex_lp.hpp:365`; Clp `get_basis` |
| Dual snapshot | freeze the row map, as `get_solution` freezes the column map | `highs_lp.hpp:209-216`, `highs_qp.hpp:293`, `gurobi_lp.hpp:214-222`, `cplex_lp.hpp:239-246`, `clp_lp.hpp:692-698` |
| Listing | `constraints()` returns `_live_constraints(...)`; `model_base::constraints` gets the twin of the `static_assert` at `model_base.hpp:94-95` | `highs_base.hpp:54`, `gurobi_base.hpp:68-70`, `cplex_base.hpp:78`, `clp_lp.hpp:97` |
| Counter | Gurobi decrements `_lazy_num_constraints` after the update | `gurobi_base.hpp:54`, `:194-204` |
| Api table | add the deletion symbol and its fallback prototype | `highs_api.hpp:53`, `:274`; `gurobi_api.hpp:40`, `:268`; `cplex_api.hpp:53`, `:371`; `clp_api.hpp` |

The api symbol can go on the required list.

- It exists on every release whose header or library was read: HiGHS 1.7.2 to
  1.16.0, Gurobi 11.0.3 to 14.0.0, CPLEX 22.1.1 and 22.1.2, Clp 1.17.4 to
  1.17.11.
- These routines predate every supported release (inferred).
- Under the two-tier ruling, the optional list, which leads to
  `feature_unavailable_error`, is the fallback if Gurobi 10.x or CPLEX 22.1.0
  or 22.2.0 turn out to lack them.

Under eager removal, `num_constraints()` stays the native count on all four
backends, which keeps every native-sized array correct:

- `highs_lp.hpp:291`, `:308`, `highs_qp.hpp:128`, `highs_base.hpp:831-834`;
- `gurobi_lp.hpp:216`, `:314`, `:351`, `gurobi_base.hpp:809`, `:843`;
- `cplex_lp.hpp:242`, `:350`, `:375`, `cplex_base.hpp:765-781`.

Those arrays must stay sized by the native count, not by the id bound.

The four kinds that fail silently or late are where the tests must aim:

- **Native to handle.** These sites keep compiling and read another row once
  the map is on.
  - Measured on HiGHS: a missed IIS decode reported a member row as absent
    (H8).
  - A missed `set_basis` row read was accepted silently and cost 213-224
    iterations instead of 0/134/15 (H6).
- **Tables sized by the native count.** `handle_status_table::set` uses
  `.at()` (`handle_status_table.hpp:33-35`). A row table left at the native
  count throws `std::out_of_range`, but only after the first perforating
  removal.
- **Dual snapshots.** `entity_mapping` reads `_map[e.uid()]` unchecked
  (`model_entities.hpp:130-137`), so an unfrozen dual array is read past its
  end once row ids exceed the native count. A snapshot needs the frozen map
  only when it is taken in remapped mode; in identity mode the array is
  already keyed by handle id.
- **The coalescing cache.** It is indexed by raw id, unchecked
  (`model_base.hpp:352-354`). ASan shows an overflow as soon as an id at or
  above the size reaches it (Clp C7). Projecting before indexing, as the column
  path does, keeps it safe.

### Contract

The variable contract, extended to rows:

- **Survivors.** Their handles, and the ranges `add_constraints` returned,
  stay valid. `constraints()` lists live rows in increasing id order. A
  snapshot taken earlier still lists a removed row, with a dead handle
  (`model_concepts.hpp:262-264`, extended).
  - It is a fresh vector per call, sorted in remapped mode, so it costs
    O(m log m). The docs should say so, for cut loops.
- **Dead handles.** A removed handle is dead, and so is the matching element
  of a keyed family's `rows(k)`. Using one is documented UB.
  - A dead entry in the table is not poisoned. A write through a dead handle
    reaches whichever row the stale entry names.
  - On CPLEX, under `DataCheck` 0, such a write can corrupt the heap (R1).
  - This is the same as for columns.
- **Recycling (Q3).** A batch never recycles. The next single
  `add_constraint` reuses a removed id:
  - in remapped mode, the last one pushed on the free list (LIFO, in the order
    the removal listed them);
  - after a tail-only removal in identity mode (HiGHS and Gurobi, and CPLEX
    under Q4b), the native count, which is the lowest removed id.

  A basis or IIS snapshot taken before then reads the removed row's entry for
  the new row, as `basis.md:91` and `infeasibility.md:304` already say for
  columns.
  - Bulk adds never recycle, so a purge-and-add cut loop grows the id space,
    not the LP. The probe fuzz issued 240 row ids for at most 26 live rows.
  - Every table sized by the id bound grows with it: basis, IIS and the frozen
    dual map. These are vectors of ints, and the same holds for columns today.
- **Removing from inside a callback** is calling the model from a callback,
  the same UB as for columns. Callbacks attach inside `solve()` only.
- **`column_manager`** stores only variable handles. A user `add_column`
  callback that still names a removed row is UB, and
  `docs/algorithms/column-generation.md` needs a sentence saying so.

### Clp: two strategies (Q1)

| | (a) tombstone: free sides, zeroed coefficients, recycled id | (b) `Clp_deleteRows` and the alias table |
|---|---|---|
| Correctness | measured on 9 libraries with probe-local code: C6 (no stored zero after 400 cycles), C9 (a tombstone reads basic with dual 0), C10 (same IIS as a cold model), C11 (a recycled row solves correctly in the shapes tested) | Clp's renumbering measured on 9 libraries (the alias table itself not exercised): C1, C5 (valgrind clean on 9, ASan on 2), C7, C10, X-cycles-delete |
| Removal cost | 0.44-0.46 ms per row, 0.56-0.59 ms for 100 rows: one column-major scan per batch | 1.87-1.96 ms per call, flat up to 1000 rows |
| Adding afterwards | recycling a 20-entry row costs 7.0-11.6 ms, against 0.92-1.20 ms to append. A batch never recycles, so with `add_constraints` the purged rows stay in the LP as empty free rows. The measured cost is below the table | appending stays cheap, and the LP stays at its live size |
| Warm start | the zeroed tombstone beats (b) in 4 of 6 binding cases and loses 2. The free-sides-only variant is erratic: 2.1-2.6x cold on family A, the best of all on B k=1 | see the warm-start table |
| Names | no `Clp_deleteRows` call. P4 stays unless the same padding is added; the padding works under (a) too | `Clp_deleteRows` crashes on partial name vectors (Clp C4). Padding both vectors right before a non-empty name is set while `lengthNames()` is 0 fixes it on every library, and fixes P4's getter cases (measured on one 3 × 2 model per trigger) |
| Duplicates | natively idempotent, but a free list that mirrors the columns stores the id twice. Two later adds then share a handle (measured for columns: vardef), so it must deduplicate too | must deduplicate (X-dup) |
| Code | the free list mirrors the columns; `num_constraints()` becomes a live count, and its five internal callers (`clp_lp.hpp:264`, `361`, `430`, `509`, `694`) move to a native count (silent breakage if one is missed) | the same sites as the other three, plus the embedded remapper and the padding hook |

The padding hook must fire only when `lengthNames()` turns non-zero. The
wrapper writes empty names itself: `set_variable_name(v, "")` runs on every
recycled column (`clp_lp.hpp:204`), and an empty name leaves `lengthNames()`
at 0. Padding at that point and adding rows afterwards still crashes
(`pad_early`, every library).

**What empty tombstoned rows cost** (`out_clp_churn.txt`, not kept; measured on master
75ebf2f5 and on 1.17.11). The base is a 1500 × 1000 set-cover relaxation.

- **Static.** Empty free rows slow a cold solve:

  | Empty free rows | master | 1.17.11 |
  |---|---|---|
  | 0 | 459 ms | 414 ms |
  | 5000 | 526 ms (+15 %) | 529 ms (+28 %) |
  | 20000 | 648 ms (+41 %) | 561 ms (+36 %) |

  The iteration counts barely move (3168-3466).
- **Churn.** 50 rounds: add 100 cuts with `add_constraints`, solve, purge
  them, solve. Under (a) the LP grows to 6500 rows; under (b) it stays at 1500.

  | | (a) solves after adding | (b) | (a) solves after purging | (b) |
  |---|---|---|---|---|
  | master | 27.7 s | 23.6 s | 20.5 s, 136744 iterations | 20.0 s, 156750 |
  | 1.17.11 | 26.5 s | 22.9 s | 19.1 s | 18.6 s |

  - In rounds 26-50, a solve after adding costs 20-23 % more under (a).
  - The whole loop is 10-11 % slower, and the gap grows with the rounds.
  - Removal itself is negligible under both: about 2 ms in total.
  - Every purge re-solve returns to the base objective.

  One instance, one run per library.

**Recommendation: (b).** The request reads both ways on Clp: "an alias table"
points to (b), "the same mechanism as variables" to (a), since Clp's columns
are tombstoned. What decides is what the churn measured: under (a) the LP
grows with every batch a cut loop adds, and the solves slow down with it.
Under (b) it stays at its live size, and Clp behaves like the other three
backends.

The case is not overwhelming. (a) needs no map, removes rows more cheaply, and
its re-solves take 13 % fewer iterations.

Clp's columns stay tombstoned, as ruled on 2026-10-30. Moving them to
`Clp_deleteColumns` would be the symmetric change, but nothing asks for it.

The padding is not a repair of a wrong answer. It is the wrapper keeping a
precondition of `ClpModel::deleteRows` and `rowName`: full name vectors.
Today's guard only checks one case of that precondition, `lengthNames() == 0`.

## Tests

The placement and fixture rules of `test/test_suites/enumerable_entities.hpp:16`
hold:

- a case that needs only core getters goes into the new suite;
- a case that needs a feature's fixtures goes into that feature's suite,
  behind `if constexpr(has_remove_constraint<M>)`.

Every case removes a **non-tail** row once later rows exist, because a tail
removal tests nothing on HiGHS and Gurobi. The order of work follows the
conformance skill: Dumb first, then one full backend, then the rest. The
expected values below are hand-computed and must be checked on Dumb before
they are pinned.

- **`test/test_suites/remove_constraint.hpp`, `RemoveConstraintTest`.** It
  mirrors `remove_variable.hpp` case by case, on the model of
  `dual_solution.hpp:66-89`: min 5x1+4x2+3x3, optimum 12, duals 4/0/-1.
  Removing r1 gives 8; 12 would mean r2 went, 10 that r3 went. The cases:
  - remove and solve, solve then remove, add a row afterwards, `add_column`
    onto remapped rows, names, the Clp three-entry packing case, a dropped cut
    re-solved on `*_milp`, lazy constraints after a decoy row is removed;
  - enumeration skips removed rows and lists recycled ids in order;
  - the duals of every enumerated row, with distinct weights;
  - removing every row, then solving at the bounds (the released Clp 1.17.x
    zero-matrix trap);
  - dual snapshots survive later removals, in identity and in remapped mode;
  - tail-only removal, an unsorted mixed set, a duplicate (if Q2 rules
    deduplication);
  - keyed and `named(keys)` `add_constraints` after a removal;
  - survivors read back, survivors take their setters (each behind its
    concept), interleaved column and row removals, `num_nonzeros` drops the
    entries;
  - a model moved after a perforating removal;
  - an `add_constraints` lambda that throws after a perforating removal, after
    which the tables must still agree with the solver;
  - on Clp: recycle a column, name it, then remove a row;
  - a cutting-plane loop that evicts slack cuts.

  It is wired next to `RemoveVariableTest`: `highs.cpp:37`, `:169`, `:207`,
  `gurobi.cpp:47`, `:112`, `cplex.cpp:91`, `:128`, `clp.cpp:197` and
  `dumb.cpp:20`.
- **Variants in existing suites.**
  - `LpBasisWarmStartTest`: survives the removal of a slack row; follows
    constraint handles across a row removal; never reads a removed constraint
    (`live_only_basis` at `lp_basis.hpp:160-177` gains rows).
  - `LpBasisTest`: one basic entity per row after a removal.
  - `iis_cases.hpp`: a removed row is skipped, ids beyond the count, the
    answer survives a later row removal. These run under `IisTest` and
    `IisByDeletionTest`.
  - `LpModelTest.model_changes_invalidate_results` gains `remove_constraint`,
    with concrete parameter types (MSVC, `lp_model.hpp:825-827`).
  - The Gurobi-specific test `removed_constraint_before_an_indicator_conflict`.
- **Fuzz.**
  - `dumb_lp` gains row removal, with live-only `constraints()`, recycling,
    and removed rows left out of `loadProblem`. Zero rows there would hit the
    released Clp all-zero defect.
  - `lp_fuzzy_tests.hpp` gains a `remove constraint` event next to `:650-662`.
  - The fuzz compares no duals, basis, row names or row bounds today
    (`:793-930`). Three checks would close that:
    - names and bounds, under their concepts;
    - complementary slackness under `has_dual_solution`, since duals are not
      unique under degeneracy.
- **Fuzz seeds.** The new event re-rolls every seed on HiGHS, Gurobi, CPLEX,
  Clp and Dumb.
  - Seed 1 of `lp_algorithm.hpp:408` was chosen against a 1-in-1500 simplex
    misreport. It must be re-checked under every listed algorithm, or chosen
    again.
  - The compat seed (`compat_matrix.py:600-601`) draws anew at the next
    regeneration.

## Docs

The edits were listed with lines in `survey/survey_json/testdoc.json`, not kept. The
main ones:

- `docs/solving/updates.md:74-82`:
  - the bullet for `remove_constraint(s)`;
  - the handle warning for rows, with keyed families;
  - the lazy row map;
  - batch purges;
  - remove slack rows, not binding ones;
  - `constraints()` costs O(m log m) per call;
  - Clp's strategy.
- `docs/reference/concepts.md:91` and `:186`.
- `docs/modeling/variables.md:161`: `constraints()` is a `std::vector` on
  these four backends.
- `docs/solving/basis.md:81` and `:91`: rows, squareness, and Gurobi
  discarding a non-square basis.
- `docs/solving/solutions.md:85`: dual snapshots.
- `docs/solving/infeasibility.md:304`: row ids recycled.
- `docs/solvers/index.md:112` and `:149`.
- `docs/algorithms/branch-and-cut.md:188`: dropping slack cuts.
- `docs/algorithms/column-generation.md`: the UB sentence.
- `docs/modeling/special-constraints.md:122` already says a ranged row "can be
  removed", which is false today.
- `README.md:73` and `:134`, the CHANGELOG 1.1.0 entry, and the features table
  (`tested_features_table.py:65`, then `make features_tables`).

## Order of work

1. `refactor(models)`: the shared remapper alone, with no change in
   behaviour.
   - CPLEX keeps remapping on any deletion.
   - The callback and getter call sites keep their names through the
     forwarders.
   - The eight add-path sites move to `issue_one` / `issue_range`.
   - The existing suites must pass unchanged.
2. Separate commits, each with its tests:
   - `fix`: deduplicate removal lists (Q2, P1), with new duplicate-handle
     cases;
   - `refactor`: the queue removed;
   - the CPLEX tail rule, if ruled (Q4b);
   - P2, P3, P4 and P6, one commit each, if ruled (Q5).
3. `feat(models)`: `has_remove_constraint`, the suite, `dumb_lp` and the fuzz
   event, proved on Dumb.
4. One `feat(<backend>)` per backend: HiGHS first (it has no queued updates),
   then CPLEX, Gurobi, Clp.
5. Docs, the CHANGELOG, the features tables; the compat regeneration is the
   maintainer's call.

One build at a time, at `-c tools.build:jobs=4`.

## Questions for the maintainer

- **Q1. Clp's strategy for rows.**
  - **(b)**, recommended: `Clp_deleteRows` plus the alias table, with the name
    vectors padded. In the measured churn, (a) made the loop 10-11 % slower,
    more with each round.
  - (a): a tombstone like Clp's columns. No map, cheaper removal, fewer
    re-solve iterations.
  - Either way: is padding Clp's name vectors acceptable under the
    backend-defect ruling, as the wrapper honouring Clp's API precondition? It
    fixes P4 under both strategies, and (b) needs it. Or should names be
    documented as unsafe on Clp, in which case (b) must refuse to remove rows
    from a named model?
- **Q2. Duplicate handles in `remove_variables` / `remove_constraints`.**
  - **Deduplicate** in the shared routine, recommended. It costs one `unique`
    after the sort that already runs, and the measured consequences are
    severe: a heap write on HiGHS, corrupted maps on CPLEX, a desynchronised
    Gurobi counter, and on Clp an emptied matrix or an id freed twice.
  - Or document them as UB. The docs say nothing about duplicates today.
- **Q3. Row id recycling.**
  - **Mirror the columns**, recommended: a single add recycles, a batch takes
    fresh contiguous ids.
  - Or never recycle row ids: a dead handle then never aliases a new row, but
    single adds grow the id space too.
- **Q4. The shared remapper.**
  - **Factor** `remapping_model_base` into two `id_remapper` instances, with
    no change in behaviour, recommended.
  - Or add row twins of the five members and keep three copies of the loop.
  - **Q4b.** Separately: give CPLEX the tail-only identity HiGHS and Gurobi
    have, for columns and rows? It changes the ids CPLEX issues after a tail
    removal, which no doc or test pins. Recommended for uniformity, but not
    needed.
- **Q5. The pre-existing defects.** Fix P2 (Gurobi counter), P3 (Clp empty
  model) and P6 (`add_named_variables`) first, each in its own commit,
  recommended. P5 and P7 are open choices:
  - P5, the lazy views: freeze the column map at the call, or document them as
    valid until the next model change?
  - P7, the HiGHS MIP start: document the order of calls, or leave it?
- **Q6. Pivoting before a deletion on CPLEX.**
  - **Document it as native-only**, recommended. It is LP-only and pivots
    equality rows against its own documentation.
  - Or have `cplex_lp::remove_constraints` pivot the tight rows' slacks in
    first.

## Not verified

- **The wrapper half of every row claim.** No `remove_constraint` exists, and
  `include/` was off limits. Each probe's alias table checks the native rule,
  not MIP++.
- **Releases not installed or not licensed:** Gurobi 10.x and 14.0.0, CPLEX
  22.1.0 and 22.2.0, Clp 1.17.7 and 1.17.9.
- **The abort on the assert-enabled Ubuntu HiGHS 1.12.0.** A duplicate row
  name after a deletion should trip `HighsNameHash::update`; that is read from
  the source, not run (H5). CI now runs an upstream release.
- **Measurement scope.**
  - Warm-start counts come from one or two instances per backend.
  - CPLEX's solved-model costs come from 22.1.1 only: the Community build caps
    solves at 1000 rows.
  - Clp's removal costs come from one never-solved model, and its churn cost
    from one instance, one run per library.
- **Untested native cases:** a CPLEX user cut, and an empty Gurobi deletion on
  a solved model.
- **The test cases' expected values** are hand-computed.
