# 0033 — Single `main` branch; Demo vs Match switched at runtime, `demo` branch retired

- Date: 2026-12-25
- Status: Accepted
- Supersedes: [0001](0001-demo-branch-is-teleop-only.md), [0009](0009-close-pr2-overview-use-compare.md) (branch model and README-mirror rules; also retires the remaining branch-model clause carried from [0005](0005-pr2-never-merge-overview.md))

## Context

Demo and Match now run from one deployable program. `RobotContainer` binds a single
Xbox controller and routes Demo/Match behavior through an Elastic `Robot Mode`
chooser backed by `DashboardControls` and persisted with `DashboardSettingsFile`.
Switching modes is rejected while Enabled, cancels running commands on switch,
and restores the last saved mode before `RobotContainer` is constructed.

The competition command set from `main` was brought into `commands/match/` on top
of the former `demo` tip (`5323f4b`). Since the earlier divergence, `origin/main`
had received no Java changes (only README/license mirror commits), so keeping a
separate `demo` branch, a `demo`-target PR base, README-mirror PRs into `main`, and
a standing `main...demo` Compare link now add maintenance overhead without
protecting separate code lines.

## Decision

1. `main` is the sole long-term, default, and stable branch. The unified Demo +
   Match program is merged into `main` and pushed.
2. The `demo` branch is deleted on GitHub and locally. Do not recreate `demo` as
   a development or release branch, and do not open PRs with base `demo`.
3. Demo vs Match is a runtime setting on Elastic (`Robot Mode` = `Demo` or
   `Match`), switched only while Disabled. Operators confirm `Match` is active
   (and persisted) before competition; git branches never select robot behavior.
4. Day-to-day work uses short-lived `feat/`, `fix/`, or `docs/` branches into
   `main`. Once merged and verified, delete the feature branch locally and
   remotely. There is no README mirror PR flow between branches because all work
   lands on `main` directly.

## Consequences

- Every commit from the old `origin/demo` tip (`5323f4b`) remains reachable from
  `main` through the merge, so deleting `demo` loses no history. Historical
  decision records remain in `docs/decisions/` for reference with superseded
  status banners.
- Deploying `main` can run either Demo or Match; verify `Robot Mode` on Elastic
  after boot and after any mode change (Enabled-state edits are rejected).
- Auto commands, vision pose fusion, Match shooting, and red/green shot-readiness
  LEDs apply in Match mode; Demo keeps teleop-only demo shooting, dashboard speed
  limits, hood percentage, and LED theme/idle effects.
