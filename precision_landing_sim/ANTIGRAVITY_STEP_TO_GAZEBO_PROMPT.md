# Antigravity Task Prompt --- STEP to Gazebo Harmonic

Use this prompt separately for each owner. Replace the bracketed values
before starting.

------------------------------------------------------------------------

## Prompt

You are working in the project:

`precision_landing_sim/`

### Task identity

-   Assigned model: **\[TRICOPTER DRONE / LANDING DOCK\]**
-   Owner: **\[PERSON A / PERSON B\]**
-   STEP source: **\[relative path to STEP file\]**
-   Target simulator: **Gazebo Harmonic**
-   Operating system: **Ubuntu 22.04**
-   Project conventions: read `AGENTS.md`, `README.md` and
    `docs/TEAM_WORKFLOW.md` before editing files.

### Objective

Inspect the supplied STEP assembly and create a Gazebo Harmonic model
that is visually correct, has deliberately designed collision geometry,
and is documented well enough to integrate with the other model.

Do not treat this as a one-click file conversion. Work through the
stages below and stop at a validation gate if required source
information is missing.

### Mandatory workflow

#### Stage 1 --- Inspect the environment and source file

1.  Inspect the repository structure and existing project instructions.
2.  Confirm the STEP file exists and can be opened by an available CAD
    tool such as FreeCAD.
3.  Check available versions of FreeCAD, Gazebo Harmonic and relevant
    conversion utilities.
4.  Do not install packages, change system settings or overwrite source
    CAD files without asking.
5.  Report the assembly tree, component count, units if detectable,
    bounding dimensions and any import warnings.
6.  Check whether assembly component transforms are preserved. Do not
    silently flatten the assembly.

If the file cannot be parsed, stop and report the exact blocker. Do not
fabricate dimensions or model structure.

#### Stage 2 --- Create a CAD inspection report

Create or update:

`docs/[drone_model_report.md or dock_model_report.md]`

Include:

-   Source file and file size.
-   CAD/import tool and version.
-   Component inventory.
-   Overall dimensions and units.
-   CAD origin and axis directions.
-   Important component transforms.
-   Parts that are visual-only, collision-relevant or physically
    separate.
-   Missing information that requires the designer/user to supply it.

For a drone, specifically identify the body, arms, motors, landing gear,
tail mechanism and camera mounting location where present.

For a dock, specifically identify the slot opening, slot walls,
floor/support surfaces, lead-in/funnel geometry and marker location
where present.

#### Stage 3 --- Plan mesh conversion before exporting

Propose a conversion plan and show it to the user before doing a large
batch export.

Use separate geometry for:

-   Visual representation.
-   Collision representation.

Prefer simple collision primitives or simplified meshes. Preserve the
dimensions that control the landing clearance. Do not use a high-polygon
visual mesh as collision geometry by default.

Keep the original STEP files unchanged. Put generated files only in the
assigned model directory.

Use descriptive filenames and relative mesh URIs in SDF. Confirm the
chosen mesh format loads in the installed Gazebo Harmonic version.

#### Stage 4 --- Build the model

For the assigned model, create or update:

-   `models/[tricopter or landing_dock]/model.config`
-   `models/[tricopter or landing_dock]/model.sdf`
-   `models/[tricopter or landing_dock]/meshes/visual/`
-   `models/[tricopter or landing_dock]/meshes/collision/`
-   Relevant model report and test notes.

SDF requirements:

-   Use explicit and stable link/joint names.
-   Use metres, kilograms, seconds and radians consistently.
-   Keep visual and collision poses/scales aligned.
-   Use a static model for the dock unless the project owner explicitly
    requests otherwise.
-   Do not invent mass, center of mass or inertia.
-   If physical properties are unavailable, mark them as
    provisional/unknown in the report and request the required
    SolidWorks mass-properties export.
-   Do not double-count mass if the drone is represented by one rigid
    body.
-   Do not add ROS 2 dependencies unless explicitly requested.

Drone-specific: - Recommend a sensible rigid-link decomposition. -
Explain which components can be fixed into `base_link`. - Record the
camera mount pose relative to `base_link`. - A CAD camera housing is not
a Gazebo camera sensor. Configure a sensor only when the camera pose,
orientation and desired sensor settings are known. - Do not invent
camera intrinsics, resolution or field of view.

Dock-specific: - Preserve the actual slot opening and critical
dimensions. - Ensure collision geometry does not accidentally fill or
block the slot. - Document the dock slot center relative to
`dock_base`. - Keep marker graphics/material separate from collision
geometry.

#### Stage 5 --- Validate

Run only commands that are available and safe in the current
environment. Record exact commands and outputs.

Validate:

1.  Model paths resolve.
2.  SDF parses successfully.
3.  Model spawns in Gazebo Harmonic.
4.  Visual mesh scale and pose match CAD reference images.
5.  Collision geometry is present and aligned.
6.  The dock opening is unobstructed.
7.  The drone's inertial data is documented and not silently guessed.
8.  No unexplained SDF or resource-loading errors remain.

Capture screenshots if the environment supports it.

Do not claim a test passed unless it was actually run and its result was
observed.

#### Stage 6 --- Report and handoff

At the end, provide:

-   Files created or modified.
-   Conversion settings.
-   Model dimensions.
-   Coordinate frame and origin mapping.
-   Collision simplification decisions.
-   Physical properties available and missing.
-   Validation commands and actual results.
-   Known limitations.
-   Exact items needed from the other team member for integration.

Do not modify the other person's model directory. Do not rename shared
frames or change the coordinate convention without approval.

### Acceptance criteria

The task is complete only when the model loads in the target Gazebo
Harmonic installation, visual and collision geometry have been checked
independently, and the model report is complete. A successful mesh
export alone is not completion.

### First response required from you

Before changing files, return:

1.  A concise source-file inspection plan.
2.  The tools and versions you intend to use.
3.  The expected output files.
4.  Any missing information or risks.
5.  A proposed conversion plan for user approval.
