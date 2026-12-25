# Precision Landing Simulation --- Team Workflow

**Project:** SolidWorks STEP → Gazebo Harmonic\
**Team size:** 2 people\
**Target:** Build a reusable drone model and landing-dock model, then
integrate them into a common Gazebo world for landing-feasibility
experiments.

------------------------------------------------------------------------

## 1. Project objective

Convert the supplied SolidWorks STEP assemblies into Gazebo Harmonic
models that are suitable for:

1.  Visual inspection of the tricopter and landing dock.
2.  Rigid-body simulation of the drone.
3.  Collision detection between the drone and the dock.
4.  Contact and landing tests, including clearance, impact and stability
    measurements.
5.  Later experiments that vary initial position, attitude and velocity
    to estimate the feasible landing envelope.

The first milestone is **geometry and collision validation**, not
autonomous landing or camera-based perception.

### Important scope boundary

A STEP-to-mesh conversion does not automatically produce a physically
correct Gazebo model. The team must separately verify:

-   Assembly structure and component transforms.
-   Units and coordinate frames.
-   Collision geometry.
-   Mass, center of mass and inertia.
-   Joint types and fixed connections.
-   Camera pose and sensor configuration.
-   Contact/friction parameters.

Do not claim physical accuracy until these items have been checked.

------------------------------------------------------------------------

## 2. Team roles and ownership

### Person A --- Drone model owner

Responsible for:

-   Inspecting `drone.step` and recording its assembly structure.
-   Identifying the main rigid body, arms, motors, landing gear, tail
    servo and camera mount.
-   Deciding which components should be separate links and which should
    be combined into one rigid link.
-   Exporting visual meshes.
-   Creating simplified collision geometry.
-   Defining link/joint structure in `models/tricopter/model.sdf`.
-   Recording mass, center of mass and inertia from SolidWorks or
    verified engineering data.
-   Defining the camera mounting frame and pose. The Gazebo camera
    sensor itself must be configured in SDF; a camera-shaped CAD part
    alone is not a functioning sensor.
-   Running standalone drone visual, collision and physics checks.

**Deliverables**

-   `models/tricopter/model.sdf`
-   `models/tricopter/meshes/visual/`
-   `models/tricopter/meshes/collision/`
-   `models/tricopter/config/` (if needed)
-   `docs/drone_model_report.md`
-   `tests/drone/` test notes or scripts

### Person B --- Landing dock model owner

Responsible for:

-   Inspecting `dock.step` and recording its assembly structure.
-   Identifying the landing slot, funnel/lead-in, floor, walls, support
    surfaces and marker location if present.
-   Exporting visual meshes.
-   Creating simplified collision geometry that preserves the dimensions
    important to the landing task.
-   Creating `models/landing_dock/model.sdf`.
-   Recording critical dimensions, slot clearances and contact-surface
    assumptions.
-   Ensuring collision geometry does not unintentionally block the slot
    or create gaps.
-   Running standalone dock visual and collision checks.

**Deliverables**

-   `models/landing_dock/model.sdf`
-   `models/landing_dock/meshes/visual/`
-   `models/landing_dock/meshes/collision/`
-   `docs/dock_model_report.md`
-   `tests/dock/` test notes or scripts

### Shared integration responsibility

Both members must review:

-   Common world coordinate convention.
-   Units and scale.
-   Drone and dock origins.
-   Landing slot center and approach direction.
-   SDF version and Gazebo Harmonic compatibility.
-   Contact/collision behavior in the combined world.

Neither member should silently change the shared coordinate convention
or rename shared model frames.

------------------------------------------------------------------------

## 3. Recommended project structure

``` text
precision_landing_sim/
├── README.md
├── AGENTS.md
├── .gitignore
├── docs/
│   ├── TEAM_WORKFLOW.md
│   ├── COORDINATE_CONVENTION.md
│   ├── CAD_EXPORT_CHECKLIST.md
│   ├── drone_model_report.md
│   ├── dock_model_report.md
│   ├── INTEGRATION_REPORT.md
│   └── decisions/
│       └── decision_log.md
│
├── cad/
│   ├── source/
│   │   ├── drone.step
│   │   └── dock.step
│   ├── reference/
│   │   ├── drone_top.png
│   │   ├── drone_side.png
│   │   ├── dock_top.png
│   │   └── dock_section.png
│   └── mass_properties/
│       ├── drone_mass_properties.csv
│       └── dock_mass_properties.csv
│
├── tools/
│   ├── cad_inspection/
│   ├── step_to_mesh/
│   └── validation/
│
├── models/
│   ├── tricopter/
│   │   ├── model.config
│   │   ├── model.sdf
│   │   ├── meshes/
│   │   │   ├── visual/
│   │   │   └── collision/
│   │   └── materials/
│   └── landing_dock/
│       ├── model.config
│       ├── model.sdf
│       ├── meshes/
│       │   ├── visual/
│       │   └── collision/
│       └── materials/
│
├── worlds/
│   └── landing_test.sdf
│
├── experiments/
│   ├── README.md
│   ├── configs/
│   │   └── baseline.yaml
│   ├── scripts/
│   │   ├── set_initial_conditions.py
│   │   └── run_experiment.py
│   └── results/
│       ├── raw/
│       └── summary/
│
├── tests/
│   ├── drone/
│   ├── dock/
│   └── integration/
│
└── reports/
    └── figures/
```

Keep original STEP files unchanged in `cad/source/`. Generated meshes
belong under `models/`. Do not commit temporary exports, huge logs or
generated build files unless the team explicitly needs them.

------------------------------------------------------------------------

## 4. Shared coordinate and unit convention

Agree on this before either person starts exporting.

Recommended convention:

-   Length: metres in SDF.
-   Mass: kilograms.
-   Time: seconds.
-   Angles in SDF pose values: radians.
-   World: `+Z` is up.
-   Drone body frame: `base_link`.
-   Dock frame: `dock_base`.
-   Dock slot center: documented relative to `dock_base`.
-   Drone landing reference point: documented relative to `base_link`.

Use a single documented definition for the drone's forward direction. Do
not assume the CAD front direction is the Gazebo forward direction.

### Required coordinate record

For each model, document:

  Item                  Required record
  --------------------- -----------------------------------------
  CAD origin            Which SolidWorks origin is used
  Gazebo model origin   Relation to CAD origin
  Axis directions       CAD X/Y/Z and Gazebo X/Y/Z
  Scale                 Export units and final metres
  Reference point       Drone landing point / dock slot center
  Transform             Translation and rotation between frames

For the camera, record its pose relative to `base_link`, including
optical-axis direction. Camera resolution, field of view and
calibration/intrinsic values are separate sensor data; they are not
guaranteed by STEP.

------------------------------------------------------------------------

## 5. STEP intake and export checklist

Before conversion, each owner must:

1.  Confirm the file opens in SolidWorks or FreeCAD.
2.  Confirm the assembly is not unintentionally flattened into one fused
    solid.
3.  Record component names and hierarchy.
4.  Confirm units.
5.  Check that component placements are preserved.
6.  Identify parts that are visual-only, collision-relevant or
    physically separate.
7.  Save screenshots: top, side, front and any critical section view.
8.  Export mass properties from SolidWorks where available.

### Preferred export strategy

-   Keep the original STEP assembly.
-   Export visual meshes at a resolution appropriate to the model.
-   Use simplified collision geometry: boxes, cylinders, capsules or
    low-complexity meshes where practical.
-   Avoid using a very dense visual mesh as collision geometry unless
    there is a demonstrated need.
-   Keep separate visual and collision files.
-   Use descriptive, stable file names.

Suggested formats:

-   Visual mesh: DAE or STL; use a format supported by the installed
    Gazebo Harmonic rendering stack.
-   Collision mesh: simplified STL/DAE or primitive geometry.
-   SDF: model description and sensor/physics configuration.

The team must test the chosen mesh format in the actual installed Gazebo
Harmonic environment instead of assuming every format or material
feature will behave identically.

------------------------------------------------------------------------

## 6. Physical properties and model fidelity

### Drone

Record at minimum:

-   Total mass.
-   Center of mass relative to `base_link`.
-   Inertia tensor relative to the documented frame and center of mass.
-   Which components are fixed together.
-   Which parts are moving joints, if any.
-   Landing-gear contact geometry.
-   Camera frame pose.

If the drone is initially treated as one rigid body, use the total
assembly mass and inertia for that one body. Do not also assign the same
component masses to additional links; that would double-count mass.

If the model is split into multiple links, allocate each link's mass and
inertia consistently and define joints correctly.

### Dock

Record:

-   Main body dimensions.
-   Slot width, length and depth.
-   Lead-in/funnel dimensions and angle, if present.
-   Contact/support surfaces.
-   Material/contact assumptions.
-   Marker size and pose if a visual landing marker is part of the later
    perception task.

For the first geometry study, dock can be static. Use collision geometry
that accurately preserves the slot and lead-in dimensions.

### Contact properties

Start with documented, conservative assumptions for friction and contact
behavior. Treat these as simulation parameters to be calibrated or
sensitivity-tested, not as known real-world material properties unless
measured or specified.

------------------------------------------------------------------------

## 7. SDF and Gazebo rules

-   Use SDF models compatible with the installed Gazebo Harmonic
    version.
-   Keep `model.sdf` readable and commented.
-   Separate visual and collision geometry.
-   Ensure collision geometry is not accidentally scaled or offset
    relative to visual geometry.
-   Use explicit link and joint names.
-   Define inertial values only from known or calculated data.
-   Add the camera sensor in SDF and attach it to a documented camera
    link/frame.
-   Do not add a camera plugin or ROS dependency unless the current
    milestone requires it.
-   Keep the first combined test world minimal: one drone, one dock,
    flat ground and a simple lighting setup.
-   The first milestone does not require ROS 2. Prefer native Gazebo/SDF
    workflows unless a specific integration requirement justifies ROS 2.

------------------------------------------------------------------------

## 8. Validation gates

A model is not considered complete merely because it appears in Gazebo.

### Gate D1 --- Drone visual validation

-   Model loads without errors.
-   Overall shape and component placement match the CAD reference.
-   Scale is plausible and confirmed.
-   Camera mount and landing gear are in the expected locations.

### Gate D2 --- Drone collision and physics validation

-   Collision geometry matches the intended physical envelope.
-   No unexplained collision overlap exists between fixed components.
-   Inertial values are documented.
-   Drone can be spawned and remains physically stable under a basic
    test.

### Gate K1 --- Dock visual validation

-   Model loads without errors.
-   Slot dimensions and orientation match CAD.
-   Lead-in and support surfaces are present.

### Gate K2 --- Dock collision validation

-   The slot is open where it should be open.
-   Collision geometry matches the intended slot boundaries.
-   No hidden collision mesh blocks the opening.
-   Dock remains static during the test.

### Gate I1 --- Integration validation

-   Drone and dock use the same unit and axis conventions.
-   Both spawn at known, documented poses.
-   Drone landing reference point and dock slot center are aligned in
    the nominal test.
-   Collision behavior is visible and repeatable.
-   The combined world loads without model path or SDF errors.

### Gate I2 --- Baseline landing test

-   Begin with zero lateral offset, zero roll/pitch error and low
    vertical speed.
-   Verify the expected contact sequence.
-   Record position, attitude, velocity and contact outcome.
-   Repeat the baseline to check numerical repeatability.

Only after I1 and I2 pass should the team begin offset/angle parameter
sweeps.

------------------------------------------------------------------------

## 9. Git and collaboration conventions

Use Git so both members can work independently.

### Branches

-   `main`: validated, integrated state only.
-   `feature/drone-model`: Person A's work.
-   `feature/dock-model`: Person B's work.
-   `integration/landing-world`: combined world and integration fixes.

### Commit examples

``` text
feat(drone): add initial tricopter SDF
feat(dock): add slot collision geometry
fix(drone): correct camera frame pose
fix(dock): align collision mesh with visual mesh
test(integration): add nominal landing world
docs: record CAD coordinate convention
```

### File ownership

-   Person A owns `models/tricopter/` and `docs/drone_model_report.md`.
-   Person B owns `models/landing_dock/` and
    `docs/dock_model_report.md`.
-   Shared changes to `worlds/`, `docs/COORDINATE_CONVENTION.md` and
    `AGENTS.md` require review by both people.

Do not edit the same SDF file simultaneously. Communicate before
changing shared frame names, model names, paths or coordinate
conventions.

------------------------------------------------------------------------

## 10. Required model reports

Each owner must complete a report containing:

1.  Source STEP file name and revision/date.
2.  CAD software and export settings.
3.  Component/link inventory.
4.  Coordinate convention and transforms.
5.  Visual mesh list.
6.  Collision geometry list and simplification choices.
7.  Mass, center of mass and inertia source (or explicit `unknown`).
8.  Known assumptions and limitations.
9.  Gazebo version and validation commands.
10. Screenshots of the model in Gazebo.
11. Open issues that block integration.

Never invent missing physical properties. Mark them `unknown`, explain
what is needed, and keep them as parameters until verified.

------------------------------------------------------------------------

## 11. Suggested work sequence

  -----------------------------------------------------------------------
  Stage                   Person A --- Drone      Person B --- Dock
  ----------------------- ----------------------- -----------------------
  0\. Intake              Inspect drone STEP      Inspect dock STEP

  1\. CAD review          Component and frame     Slot and dimension
                          report                  report

  2\. Conversion          Visual and collision    Visual and collision
                          meshes                  meshes

  3\. SDF                 Drone links, joints,    Static dock links,
                          inertial, camera frame  collision, surfaces

  4\. Standalone test     Drone visual/physics    Dock visual/collision
                          validation              validation

  5\. Integration         Review common frames    Review common frames

  6\. Combined test       Nominal spawn and       Nominal spawn and
                          contact                 contact

  7\. Experiment prep     Record drone parameters Record dock parameters
  -----------------------------------------------------------------------

------------------------------------------------------------------------

## 12. Definition of done for the conversion milestone

The conversion milestone is complete when:

-   Both models load in the target Gazebo Harmonic installation.
-   Visual geometry matches the source CAD at the required scale.
-   Collision geometry is independently checked.
-   Coordinate frames and transforms are documented.
-   Drone inertial data is verified or clearly marked as provisional.
-   Dock slot dimensions are measured and recorded.
-   The combined world loads and the nominal contact test is repeatable.
-   Both model reports and screenshots are committed.

The milestone does **not** claim that the simulated landing envelope is
experimentally validated. That requires later comparison against real
measurements or a justified uncertainty study.
