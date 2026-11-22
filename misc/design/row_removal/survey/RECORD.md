# Row removal survey: record (2026-11-22)

The probes behind [../row_removal_plan.md](../row_removal_plan.md) ran on
`feat/lp-algorithm` at `b011937`, with `include/` unmodified. No probe added
`remove_constraint` to MIP++. Each one:
- built rows through the MIP++ model;
- deleted them through `native_api()` / `native_model()`, resolving a symbol
  the api table lacked with `dlsym` on `dlopen(library_path(), RTLD_NOLOAD)`;
- checked its own alias table, a twin of `_lazily_remove_variables`, against
  the solver.

Every claim about the wrapper's future `remove_constraint` was inferred from
those tables.

Once row removal shipped on HiGHS, Gurobi and CPLEX and Clp was ruled out,
none of the probe sources, run scripts, raw outputs or survey-agent returns
was kept. The plan cites results by question id (H1-H13 HiGHS, G1-G16 Gurobi,
CPLEX C1-C14 and R1-R3, Clp C1-C12 and X-*); those ids were defined in the
agent returns.

## What is kept

- `survey_stage/highs_c/nm_deleterows.txt` and `out_cplex_symbols.txt`: the
  row-deletion symbols, now required at load, on HiGHS 1.7.2 to 1.16.0 and
  on CPLEX 22.1.1 and 22.1.2.
- `survey_stage/clp_wrapper/probe_wrapper_names.cpp` and its output
  `wrapper_names.txt`: the crash of `clp_lp`'s name getters, P4 of the plan.
  It is a Clp defect the rulings leave in place, measured on 1.17.11 and on a
  Clp master build.

## Releases probed

| Backend | Libraries | Not probed |
|---|---|---|
| HiGHS | conda builds 1.7.2, 1.8.1, 1.9.0, 1.10.0, 1.11.0, 1.12.0 (release, not the assert-enabled Ubuntu build), 1.13.0, 1.13.1, 1.14.0, 1.15.1, 1.16.0 from `.compat-cache`; local build v1.15.1-7-g73cac48c53 | 1.16.0 has no source here: its differences were measured, not explained |
| Gurobi | 11.0.3, 12.0.1, 13.0.2 | 14.0.0 refuses the version-13 licence; 10.x is not installed |
| CPLEX | 22.1.2 Community (solves capped at 1000 x 1000), 22.1.1 (no cap) | 22.1.0 and 22.2.0 are not installed |
| Clp | conda 1.17.4, 1.17.6, 1.17.8, 1.17.10, 1.17.11; Ubuntu 1.17.5; coinbrew stable/1.17 4cfa8c5c; master 75ebf2f5 and c537deba; each paired with its own CoinUtils | 1.17.7 and 1.17.9 are not cached |

## Findings the plan does not carry

- **HiGHS 1.7.2 to 1.9.0 lose the warm start after any row deletion**, slack
  rows included (H2). The re-solve runs presolve again and costs about a cold
  solve. Passing the compacted pre-deletion basis back restores it (measured
  natively). `docs/solving/updates.md` states the exception.
- **Gurobi 13.0.2 leaves `GRBgeterrormsg` stale** (X3). After a solve, a row
  deletion and an update, consecutive failing `GRBgetdblattrarray` reads
  (10005) keep the first message:
  - the `Pi` and `RC` failures then report "Unable to retrieve attribute 'X'";
  - an `X` failure after an `RHS` index error (10006) reports the `RHS`
    message.

  11.0.3 and 12.0.1 name the right attribute each time. MIP++'s `check()`
  throws that message, so on 13.0.2 an exception can name the wrong
  attribute. Not reported to Gurobi; 14.0.0 was not probed.

## Lessons for the next survey

- **Sequence every call before its read.** A count printed in the same
  `std::println` call as the deletion that should change it is sometimes read
  first, since the order in which arguments are evaluated is unspecified.
- **Serialise compiles and solves.** One shared `flock` held every compile
  and every run, so only one ran at a time. Every run was under
  `timeout -k`.
- **Prepend `LD_LIBRARY_PATH`, never replace it.** The session's path carries
  GCC 15's `libstdc++` (`GLIBCXX_3.4.31`). Conda Clp releases were staged
  with their own CoinUtils and RPATH `$ORIGIN`, from the packages under
  `.compat-cache/extracted/`.
