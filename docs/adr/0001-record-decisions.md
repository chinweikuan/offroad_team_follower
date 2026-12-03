# 0001. Record design decisions as ADRs

Status: Accepted
Date: 2026-12-03

## Context

Phase 0 checked feasibility: the container, rendering, the speed of a large map and the
training toolchain. Each check has a document in `docs/verification/`. From phase 0.6 on,
the project makes design decisions, such as the sensor set and the policy's observation
and action format. These decisions have several reasonable options, and the reasons for
a choice are not visible in the code.

## Options

### Write the reasons in pull request descriptions

No extra files. But the reasons are spread over many pull requests, and a later change
to the same decision is hard to connect to the first one.

### One design document that is kept up to date

Everything in one place. But editing it overwrites the earlier reasoning, so the history
of a decision is lost.

### One ADR per decision

A short file per decision, numbered in order and not rewritten after it is accepted. A
changed decision gets a new ADR that supersedes the old one.

## Decision

Use one ADR per decision in `docs/adr/`, from the template `0000-template.md`. The
reasoning of each decision stays readable on its own, and the history stays intact.

## Consequences

- Each design decision costs a short document, written before or with the change.
- The pull request template asks whether a change makes a decision.
- The first design ADR will be the observation and action format (phase 0.7), including
  the lidar specification left open in docs/verification/large_map_rtf.md.
