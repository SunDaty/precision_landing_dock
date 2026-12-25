# AGENTS.md --- Project-wide rules

## Project context

This repository builds a SolidWorks STEP-to-Gazebo Harmonic simulation
of a tricopter and a landing dock. The initial goal is a validated
rigid-body and collision model for later landing-feasibility
experiments.

## Non-negotiable rules

1.  Read `README.md`, `docs/TEAM_WORKFLOW.md` and
    `docs/COORDINATE_CONVENTION.md` before modifying model files.
2.  Never modify original files in `cad/source/`.
3.  Never invent dimensions, units, mass, center of mass, inertia,
    friction, camera intrinsics or component transforms.
4.  Mark missing values as `unknown` or `provisional` and explain what
    evidence is required.
5.  Keep visual geometry separate from collision geometry.
6.  Use simplified collision geometry where it preserves the relevant
    physical envelope.
7.  Keep all units and coordinate frames consistent with the project
    convention.
8.  Do not change shared frame names, model names or coordinate
    conventions without review from both team members.
9.  Do not modify the other owner's model directory.
10. Do not claim a validation passed unless the command was run and its
    result observed.
11. Do not install packages, change OS configuration or overwrite
    generated/source files without approval.
12. Avoid ROS 2 for the initial milestone; use native Gazebo
    Harmonic/SDF workflows unless a requirement justifies ROS 2.

## Required workflow

Inspect → report → propose conversion → obtain approval for broad
changes → convert → build SDF → validate → document handoff.

## Definition of done

A model must load in the target Gazebo Harmonic installation, have
independently checked visual and collision geometry, documented frames
and dimensions, and a completed model report. Mesh conversion alone is
not sufficient.
