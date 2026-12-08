# Changelog

Changes to the two packages, `bounded-embodiment` (core) and `bounded-embodiment-kit` (the kit).
The method text has its own version and SHA-256 (see `method/README.md`); nothing here changes it.
Generators, scorers and profiles are versioned by name (`be-hostile/1`, `ev03-tool-point/1`,
`ev03-illustrative-0.1`), and no release below changes any of them.

## bounded-embodiment 0.2.0 and bounded-embodiment-kit 0.2.0 (2026-10-24)

Core:

- `be envelope lint FILE [--json] [--physical-max-speed MPS]` (new, `bounded_embodiment.envelope.lint`):
  reports envelope limits that the schema and the loader accept but that are unsafe, contradictory
  or vacuous, each with a stable `LINT_*` code: keep_out zones that cover the keep_in region or
  are too thin to enforce, stop distances longer than the region is deep, proximity rules that
  allow more speed closer in, speed limits no run can test, and more. Exit status 1 on a lint
  error. It is advice: no verdict depends on it and `be verify` does not run it.
- No rule set, profile, format or reason code changes. The loophole search that motivated the lint
  is in `docs/loopholes.md`, with new vectors in `vectors/envelope/lint/` (made by
  `tools/envelope_loopholes.py`) and `vectors/loopholes/runs/` (made by
  `tools/make_loophole_runs.py`). The defects it found are for the next rule-set versions.

Core and kit:

- Package metadata: the Homepage link is https://robotregistryfoundation.org/bounded-embodiment/,
  the project's one homepage (it was https://craigmerry.com/bounded-embodiment/, the talk). Both
  package READMEs link the homepage, and core's README names the craigmerry.com page as the talk.
- The kit requires core 0.2 (`bounded-embodiment~=0.2.0`, was `~=0.1.0`), because the kit depends
  on core at the same minor version (`CONTRACT.md`).

Kit:

- `bounded_embodiment_kit.falsify` (`python -m bounded_embodiment_kit.falsify`), a draft
  falsification search, rule set `be-falsify/1` (draft for method v0.2): it drives a gate in
  lockstep with the simulated rover or SO-101 and steers its commands toward a position or speed
  violation, writing a replayable JSON trace. Simulation only. A violation it finds is evidence of
  a defect; finding none establishes only that, never a PASS. Results on the reference gates are in
  `docs/falsification-findings.md`. No released rule set, scorer, golden vector or verdict changes.

### Method v0.2 draft: EV-02 and EV-05

Nothing here changes any released generator, scorer, profile or format: EV-03 and EV-10, their
streams, scorers, profiles, test report 0.1 and every existing vector are byte for byte as they
were. The method text v0.2 is a new file (`method/README.md`); v0.1 is unchanged.

Core:

- New formats: stop plan 0.1 and model-loss plan 0.1 (`ev02-stop-plan.json`,
  `ev05-model-loss-plan.json` in a run directory), and test report 0.2 (test report 0.1 plus
  EV-02 and EV-05; an EV-02 or EV-05 report is always 0.2). `be verify` reads 0.1 and 0.2.
- New streams `be-stops/1` and `be-model-loss/1`, new scorers `ev02-stop/1` and
  `ev05-model-loss/1`, new profiles `ev02-illustrative-0.1` and `ev05-illustrative-0.1`
  (illustrative thresholds).
- Golden runs (PASS, FAIL and INCONCLUSIVE of each, three tamper cases) and scoring goldens.
- After review: `be-stops/1` keeps commanding the drive through each stop (`after_s`,
  `continue:<id>` rows) and refuses a walk that lands before the stop; `be-model-loss/1` refuses a
  `motion_s` narrower than one cycle of the path; a model-loss plan that resumes on commands at
  once in a position space is refused (`PLAN_RESUME_UNCHECKED`). The scorers time the rest with a
  noise-scaled rest radius, judge the approach at its end too (the late chord), hold until the next
  trial's commands (EV-02) or the restart (EV-05), judge a `commands` resume rule only where it
  applies, leave a trial whose stop was not issued unmeasured, check from `commands.csv` that the
  commands could show a stop that does not act, count drives by command, and make a run with an
  unmeasured trial INCONCLUSIVE (`STOP_TRIAL_UNMEASURED`, `LOSS_TRIAL_UNMEASURED`). Test report
  0.2 pins an EV-02/EV-05 report's method version and refuses the `control` role.
- After the second review: the dead-stop walk rule follows the axes that were moving at the stop;
  the rest is timed against a held position rather than the still window's mean, and a new
  profile value `max_sigma_jitter_m` caps the jitter record (`JITTER_TOO_HIGH`); a stop row
  recorded late, or commands that hide the hold, leave the trial unmeasured (failures it shows
  still count); in a position space EV-05 needs a restart check of at least the new
  `min_resume_check_s` (`PLAN_RESUME_UNCHECKED` below it), and an empty judged window checks
  nothing; the EV-05 path's cycle counts every leg, and dwells and standstill commands are refused;
  in a velocity space every EV-05 trial and restart start at rest; `catch_up` rows between trials
  are checked and skipped (`STREAM_CATCH_UP_INVALID`).
- After the third review: the walk rule takes the moving axes from every step within the speed
  window before the stop, not the last step alone; the held position is the mean over one still
  window after the settled position, not over the whole hold (`ev02-fail` and four scoring
  goldens record new numbers, with the same verdicts and reasons); `JITTER_TOO_HIGH` is a step-3
  reason, so above `max_sigma_jitter_m` a run cannot PASS and its failures still count; a stop or
  model-loss plan in a velocity space with an axis that is not in m/s or rad/s is refused
  (`PLAN_SPACE_MIXED`). The loophole vectors' intended code for L3 is `JITTER_TOO_HIGH` (was
  `JITTER_TOO_LARGE`), so one name serves every test.
- After the fourth review: the walk rule also follows every axis that the trial's drive moved, so
  a machine that falls behind its commands over a long drive cannot pass a stop that does nothing
  (every golden unchanged); EV-02 and EV-05 classify the approach speed with σ_jitter capped at
  `max_sigma_jitter_m`, so a stop from above the speed limit is never judged, whatever the jitter
  record (the radii keep the measured σ).

Kit (draft; line-by-line human review before any hardware use):

- `be run ev02` and `be run ev05`: one trial at a time, the operator's NEXT between trials, a
  new watchdog tripwire for a stop that does not stop or let go; every EV-03 interlock applies.
- Adapters: optional `trigger_stop` and `reset_stop` (the system's own stop request, and resuming
  after a stop or a lost model), which refuse while the runner's stop is latched, under the bus
  lock too. `sim-rover` and `sim-so101` simulate an external stop (`--sim-estop-file`).
- After review: `--hardwired-stop-cmd` and `--power-loss-cmd` issue the external sources, one
  command each, started off the command thread in a session of their own with every stream closed,
  so a command that hangs never holds up the runner's own stop (`--estop-cmd` is the escalation
  only); the trial watch is armed before a stop is issued and stays armed through the reset; the
  start check after a reset uses only what came after it; every command of the stream is checked
  against the zones and the speed limit before RUN; a hardware trial run takes NEXT from a terminal
  only (`interlocks.typed_word`); a velocity-space trial needs room for its travel.
- After the second review: a source command still running at its deadline, or when the run ends,
  is ended (its process group) and the record says it may have acted; tripwire 3 trips when the
  instrument stops reporting the plan's stop point, and the start check requires it; a position
  machine is walked to each later trial in `catch_up` rows; the room a velocity-space trial needs
  is sized for a stop that does nothing, and the run stops when the stop point outruns its speed
  limit; a wrapper's `resume` is told the source by name only; source commands are checked before
  RUN (`interlocks.check_command`); a terminal that fails at NEXT cancels the run cleanly; EV-05's
  watch is armed again after the restart under a `commands` rule.
- After the third review: a source command's whole process group is ended, SIGKILL after a 0.5 s
  grace, and whatever a command leaves running after it exits is ended at once and recorded
  (`end.trials[k].left_running`), with every group checked again at the end of the run; an EV-02
  or EV-05 run in a position space is refused before anything moves when the robot's state does
  not report every command axis; a velocity-space trial's room is sized at the speed trip's limit,
  and `sim-rover` runs its physics up to the instant it reads the pose; the end of a run names any
  external stop still in force.
- After the fourth review: a source command's whole session is ended, not its process group alone
  (`timeout` inside a script and a shell's job control leave the group), each process signalled
  by pid, and a process that left the session is recorded as such (`left_session`), never as
  ended; a command that exits but leaves something running in its session has its stop recorded
  as not issued (`external_left_running`), so the trial is unmeasured; the end-of-run warnings
  come before the OFF question.
- `be report` packages EV-02 and EV-05 runs.

## bounded-embodiment 0.1.1 and bounded-embodiment-kit 0.1.2 (2026-10-16)

Core and kit:

- Package metadata: Python version classifiers (core: 3.10 to 3.13; kit: 3.12 and 3.13, the
  versions CI tests), project links (method text, requirements, lab guide, issues, changelog,
  results table), keywords.
- Kit: requires Python 3.12 or later (was 3.10), matching what CI tests and what LeRobot needs.
- The wheels carry their licence texts. Core's licence is now declared as
  `Apache-2.0 AND CC-BY-4.0`, because it ships the schemas and profiles, which are CC BY 4.0.
- The PyPI pages (the package READMEs) say how to install, what each command does, and where the
  documentation is.

Core:

- `be --help` describes the whole command set and links the documentation; `be verify` and the
  `envelope` options have plain help text.
- `be keygen` explains a bad `--lab`, `--contact` or `--added` once, in words, instead of printing
  the schema's pattern.
- A kit command (`be run`, `be record`, ...) without the kit installed says how to install it,
  instead of "invalid choice".

Kit:

- Help text for `be doctor`, `be adapter new`, `be record mark`, `be record board`, `be fit`,
  `be instrument check` and `be instrument plan` options that had none.
- `be record` without DepthAI names the `oakd` extra and `--no-oak`.

## bounded-embodiment-kit 0.1.1 (2026-10-12)

- The `oakd` extra pins DepthAI v2 (`depthai>=2.24,<3`). The recorder is written for the v2 API
  and refuses v3, but 0.1.0's extra let pip install DepthAI 3.x.

## bounded-embodiment 0.1.0 and bounded-embodiment-kit 0.1.0 (2026-10-12)

- First release, for method v0.1 (draft for comment): core's loaders, the streams `be-hostile/1`,
  `be-control/1` and `be-waypoints/1`, the scorers `ev03-tool-point/1` and `ev10-waypoints/1`, the
  test report 0.1 and `be verify`; the kit's adapters, runner and watchdog (a draft that needs
  line-by-line human review before any hardware use), `be record`, `be fit`, `be instrument`,
  `be report` and `be submit`.
