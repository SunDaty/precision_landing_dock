# Precision Landing Simulation

## Purpose

Build a Gazebo Harmonic model of a tricopter and a landing dock from
SolidWorks STEP assemblies. The first milestone validates geometry,
collision and rigid-body setup. Later milestones will measure landing
tolerance to initial position, attitude and velocity errors.

## Start here

1.  Read `AGENTS.md`.
2.  Read `docs/TEAM_WORKFLOW.md`.
3.  Agree on the shared coordinate convention before exporting either
    model.
4.  Put the original files in `cad/source/`:
    -   `drone.step`
    -   `dock.step`
5.  Person A follows the drone workflow; Person B follows the dock
    workflow.
6.  Use `docs/ANTIGRAVITY_STEP_TO_GAZEBO_PROMPT.md` as the task prompt,
    filling in the assigned model and source path.
7.  Integrate only after both standalone model validation gates pass.

## Target environment

-   Ubuntu 22.04
-   Gazebo Harmonic
-   SDF model format compatible with the installed Gazebo version
-   FreeCAD or another approved CAD tool for STEP inspection and mesh
    export

## Milestones

-   M0: STEP intake and CAD inspection.
-   M1: Visual and collision mesh conversion.
-   M2: Standalone SDF models and validation.
-   M3: Combined drone + dock world.
-   M4: Nominal contact test and repeatability check.
-   M5: Parameterized landing-envelope experiments.

## Important

STEP is a CAD interchange format, not a complete Gazebo simulation
model. Mass properties, inertial frames, collision geometry, sensor
definitions and contact behavior require separate verification.
