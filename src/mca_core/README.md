# mca_modular - modular version of the Motion Cueing Algorithm (from Motion Interface 1.9)

A refactoring, **not** a re-design: the numbers it produces are identical to the original program
(see "How it was verified"). The 780-line `Motion Interface.cpp` is split so that the algorithm,
the data source, the data destination, the configuration and the logging are separate pieces.

Original (unchanged copy): `..\MCA_MotionInterface_v1.9_copy.cpp`
Known problems of the original: `..\Code_Flaws_MCA_v1.9.txt`

## Data flow

```
 InputSource ──Inputs(7 values)──►  Mca::step()  ──Outputs(roll,pitch,yaw)──►  OutputSink(s)
 sine | record | scaner | (CARLA)   filters + KKT optimisation                 shm | csv | (serial/ROS)
                                    + adaptive washout        ▲
                                                              └── Params  (config file)
```

## Layout

| Path | Role | Replaces in the original |
|---|---|---|
| `include/mca/types.h` | `Inputs` (7 values + `valid`), `Outputs`, `AngleState`, `Stats` | globals, `Optimization`, `OutputVariablesStruct` |
| `include/mca/params.h` | every tunable constant in one struct | ~60 global variables |
| `include/mca/filter.h`, `src/filter.cpp` | first-order high/low-pass, no MATLAB needed | `Filters.cpp/.h` (Simulink Coder) |
| `include/mca/optimizer.h`, `src/optimizer.cpp` | KKT cases 1/2/3, boundary smoothing, adaptive filters; pure functions | `K1 K4 case2 case3 ExtraMultiplier Optimization_RollPitch Yaw_optimization Adaptive_*` |
| `include/mca/mca.h`, `src/mca.cpp` | the algorithm object: `Outputs step(const Inputs&)` | the body of the loop in `main()` |
| `include/mca/config.h`, `src/config.cpp` | reads the legacy 39-line config, with validation | `getMotionCueingConstants()` |
| `include/mca/io.h`, `src/io/sources.cpp` | `InputSource` interface; sine and record sources | the SCANeR read block / harness code |
| `src/io/scaner_source.cpp` | live SCANeR source (build option, **untested here**) | SCANeR calls in `main()` |
| `src/io/sinks.cpp` | `OutputSink`; shared memory `SRSMotionInterface`, CSV | `CreateFileMapping/memcpy`, `Record*.txt` |
| `apps/motion_interface.cpp` | command line program that wires the pieces together | `main()` |
| `config/` | `mca_config_final_optimization.txt` (thesis final parameters), `mca_config_from_v1.9_folder.txt` (older tuning, found in the 1.9 folder) | |
| `tests/` | unit tests + equivalence test against the original | |

The core (`mca.*`, `filter.*`, `optimizer.*`, `params.h`, `types.h`) uses only the C++ standard library:
no files, no console output, no Windows, no global state. Two `Mca` objects are independent.

## Build and run (Windows, Visual Studio 2022 Build Tools)

```
build.bat                  -> build\motion_interface.exe  and  build\Motion Interface.exe
tests\run_tests.bat        -> builds and runs all tests
```

`build\Motion Interface.exe` is the same program under the name the SimTools plugin looks for.

```
:: sine test signal, 100 s, results to a file
motion_interface --config config\mca_config_final_optimization.txt --input sine --steps 5000 --out csv:out.tsv

:: replay of recorded SCANeR data
motion_interface --config config\mca_config_final_optimization.txt --input record ^
   --record "..\..\Yang test step function\step_sinfuncinput\RecordFromExperimentwithPitchandRollAngle.txt" --out csv:out.tsv

:: stream continuously at 50 Hz into the shared memory the SimTools plugin reads (no SCANeR needed)
"Motion Interface" --config config\mca_config_final_optimization.txt --input sine --steps 0 --realtime --out shm
```

`--steps 0` = endless. `--dt` sets the time step T (default 0.02 s). `--zero-on-exit` writes 0,0,0 when
finished. `--legacy-numbers` converts the config numbers exactly like 1.9 did. `--help` lists everything.

Live SCANeR: `build.bat scaner` (needs `C:\OKTAL\SCANeRstudio_1.9\APIs`), then `--input scaner`.
**This path has not been compiled or run** - SCANeR is not installed on the PC where this was written.

## How it was verified

`tests\run_tests.bat` (all pass on this PC, 2026-12):

1. **Original algorithm as reference.** `Motion Interface.cpp` 1.9 is built unchanged except that the SCANeR API is
   replaced by a stub that feeds deterministic signals, together with the original Simulink-generated
   `Filters.cpp` and MATLAB's own headers. The stub reads the result back from the shared memory
   block, i.e. the very values the plugin would see.
2. **Modular core vs. original: 26 scenarios x 3001 cycles, bit-identical** (max difference 0). Scenarios: the final
   configuration, the 1.9-folder configuration, integrator input mode, boundary smoothing off with low
   software bounds; signal amplitudes from 0.05 to 200; with and without "SCANeR not running" cycles.
3. **Filter vs. generated code:** bit-identical, high-pass and low-pass, 3 cut-offs, 5000 samples each.
4. **Unit tests** of the building blocks and of the configuration loader (including the cases that
   crashed or silently misbehaved in the original).

Covered branches: KKT case 1 and 3 for roll/pitch, cases 1/2/3 for yaw, yaw washout block, adaptive yaw filter,
adaptive roll/pitch filter, both input modes. **Not reached by any scenario:** KKT case 2 for roll and pitch
(with the boundary smoothing on it appears unreachable; with it off, the rate limit takes over first).
Those lines are ported by reading, not by observation.

## What is identical to 1.9 on purpose

* All numerics, including the one-cycle-old reference angle (flaw 7; switch `Params::one_sample_angle_lag`).
* The filter output being evaluated at the second ODE3 stage (a property of the generated code; see `filter.h`).
* Behaviour when the data is "not valid": filters are not stepped, the optimisation still runs.
* The time step is 0.02 s unless `--dt` says otherwise. **Still to be confirmed** (flaw 3).
* The `T/20` integrator reset speed of the 1.9 folder.

## What is different

* Configuration errors stop the program (missing file, not exactly 39 numeric lines, impossible values)
  instead of silently running on defaults or reading outside an array.
* No log files are written inside the algorithm. Output goes through sinks; add one if needed.
* `epsilon` in the config is ignored and recomputed as `2*T*yaw_indifference`, as the original did.
* Optional `--realtime` pacing, which the original harness lacked.

## Not done yet (to discuss in the workflow)

Fixes of the flaws listed in `..\Code_Flaws_MCA_v1.9.txt` (safe stop, output clamp, NaN guard, T from config
or measured rate, ...) are **not applied**; this version deliberately reproduces 1.9. Each fix can now be made
in one place and checked against the reference. Further steps: a CARLA `InputSource`, a serial/UDP or ROS 2
`OutputSink`, a CMake build (`CMakeLists.txt` is a sketch, untested).

## Requirements of the tests

Visual Studio 2022 Build Tools (C++), MATLAB headers (`rtw_continuous.h`, `rtw_solver.h`; default path
`C:\Program Files\MATLAB\R2026a\simulink\include`, override with `set MATLAB_INC=...`). The app itself needs neither.
`tests\legacy\generated\` holds unmodified copies of the original generated filter files, used only by the tests.
