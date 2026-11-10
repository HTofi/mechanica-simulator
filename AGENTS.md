# Physics Sandbox — Development Handoff

## Goal and scope

Build an original, user-friendly, performant native 2D physics sandbox for Manjaro Linux, inspired by Algodoo's core rigid-body workflow. The first release includes shape creation/editing, play/pause/step/reset, direct dragging, materials, axles/motors, springs, undo/redo, examples, and versioned scene save/load.

Deferred: fluids, optics/lasers, scripting, online sharing, mobile support, ropes/chains, cutting, tracers, and plotting.

## Approved architecture

- Stable Rust/Cargo; native `eframe`/`egui` UI; `rapier2d` physics; Serde JSON scene documents; `rfd` native file dialogs.
- Wayland is the primary Linux backend and test target. Keep X11 only as a fallback; do not remove Wayland support or force X11.
- Y-up world coordinates in meters/kilograms/seconds, isolated from screen coordinates by `camera.rs`.
- Fixed 120 Hz outer physics steps with bounded catch-up and interpolated rendering. Scenes select 1–16 internal substeps, 1–64 Rapier solver iterations, and a positive finite `length_unit`, serialized with defaults of 1, 4, and 1.0 for older files. `length_unit` only scales Rapier tolerances; it does not convert coordinates, gravity, or rendering. Rendering frame rate is independent of simulation speed.
- `model.rs` owns stable-ID scene data. `physics.rs` owns Rapier handles and runtime state. Do not serialize Rapier internals.
- The first Play or Step preserves an immutable original pre-simulation scene. Structural and property edits while paused or running rebuild physics without replacing that original. Running edits first synchronize the latest Rapier poses/velocities and preserve playback state and the clock. Save and Recovery use the current scene in both states. Position, rotation, linear velocity, and angular velocity fields are paused-only; Freeze zeroes linear/angular motion in either state. Undo/redo remains paused-only.
- `commands.rs` provides bounded snapshot-based undo/redo for edits and paused simulation states. Record the current scene before every Play and Step. Reset records the current state when different, restores the original without consuming it, stops playback, and resets the clock; the restored original remains editable.
- Scene files are validated, versioned, and written atomically. Recovery data belongs in the user's XDG state directory. Scenes have an optional 300 m default kill radius; culled bodies and attached constraints are removed from both Rapier and scene data without rebuilding the world. Sky top/bottom RGBA colors are serialized with the scene and default to the original blue gradient in older files. Optional `CameraState` serializes center and pixels-per-meter zoom with saved/recovered scenes; older files default to `None`. Only scenes without a saved camera use the responsive 6 m default view, while restored cameras disable automatic fitting.
- Camera travel is unrestricted. Pan only with right drag; Space is exclusively Play/Pause. Zoom-in reaches 5000 px/m. With a kill radius, zoom-out is limited so its circle fits within 85% of the viewport's smaller dimension; without one, the old 5 px/m minimum remains. A permanent right-edge button hides/shows the inspector, and its left divider adjusts width independently of font size. The floating Settings window retains inspector visibility, 12–24 px fonts (16 px default), an object-style RGBA button color picker (default `[40, 65, 52, 255]`), and scene cleanup. The font slider and color picker edit draft values and apply them after the release frame has been processed, preventing the resized slider from remapping the pointer and avoiding continuous style rebuilds. Font size, button color, grid/snap state, preferred solver iterations/substeps/length unit, inspector width, normal window content size, and maximized state are validated and persisted atomically in `preferences.json` under the XDG state directory. Grid/snap and preferred physics accuracy are saved when toggled/changed, width when divider dragging stops, and window state on close. Wayland provides content size through `Context::content_rect()` but not native window rectangles. Track only non-maximized size so maximizing does not overwrite the restore size, and apply both size and maximized state through `ViewportBuilder` at startup. Older preference files use defaults for missing fields. Other UI preferences are session-local while the kill radius is serialized with the scene.

## Source map

- `src/main.rs`: native entry point
- `src/app.rs`: application state, interaction dispatch, simulation lifecycle
- `src/model.rs`: bodies, shapes, joints, scene validation
- `src/commands.rs`: undo/redo history
- `src/physics.rs`: Rapier synchronization, springs, mouse forces, fixed-step clock
- `src/plotting.rs`: scheduled object samples, derivatives, energy, bounded history, CSV output
- `src/camera.rs`: pan/zoom and world/screen transforms
- `src/renderer.rs`: grid, bodies, joints, tool previews
- `src/tools.rs`: tool state and geometry helpers
- `src/scene_io.rs`: scene loading, validation, atomic saving, recovery, persistent UI preferences
- `src/ui/`: toolbar, inspector, simulation controls, examples/help

## Standard verification

Run from the repository root with Rust loaded (`source "$HOME/.cargo/env"` when needed):

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test
cargo build --release
./target/release/physics-sandbox --benchmark
```

Always run the 500-body stress benchmark after changes and report its measured ms/step; the expected result is around 0.1 ms/step on the current development machine.

Run the actual app with native Wayland for the primary GUI verification:

```sh
WINIT_UNIX_BACKEND=wayland cargo run --release
```

Verify the complete workflow: create every shape, play/pause/step/reset, edit after pausing and after Reset, resume, drag at runtime, create an axle/motor and spring, edit materials, save/reopen, and load examples. Undo/redo must traverse edits, single steps, and successive paused states; Reset must always restore the first pre-simulation setup without destroying later paused history. Exercise right-drag panning (and confirm middle drag and Space+drag do not pan), the right-edge inspector toggle, divider resizing (which must survive an app restart), font sizes and button color (which must retain the values captured at slider release and survive an app restart), and enabled/disabled kill-radius cleanup. Verify both sky color pickers and their save/reload and undo/redo behavior, the metric scale at zoom limits, and spring proportions at several zoom levels. Resize the normal window, maximize/unmaximize it, close, and restart to verify both window state and normal restore size. Profile repeatable stress scenes and report measured performance rather than assumed limits.

## Progress

- [x] Plan approved; Rust stable 1.99.1 installed user-locally with rustup.
- [x] Wayland and X11 availability checked; Wayland selected as primary.
- [x] Cargo project and dependencies initialized.
- [x] Scene model, camera transforms, history, and Rapier wrapper implemented.
- [x] Native application shell and interactive canvas.
- [x] Complete shape editing and play/pause/step/reset lifecycle.
- [x] Inspector, axles/motors, springs, and six built-in examples.
- [x] Validated JSON persistence, XDG recovery, and unsaved-change handling.
- [x] Usability update: discoverable panning, paused editing, optional kill radius, inspector toggle, and adjustable fonts.
- [x] Original-state Reset, undo/redo for paused simulation states, right-only panning, and a sliding/resizable inspector with a permanent right-edge toggle.
- [x] Font resizing applied after the slider release frame; font size, inspector width, normal window size, and maximized state persist between restarts.
- [x] Fixed persistent off-center-force torque by clearing Rapier torques every step; regression test covers mouse release.
- [x] Stabilized mouse dragging with mass/inertia-aware spring coefficients; regression test covers an off-center grab in the 500-body stress scene, and the user confirmed the fix.
- [x] Visual refresh: customizable-color controls, colorful icons, random body colors, circle markers, animated inspector, configurable two-color sky, metric scale indicator, and zoom-scaled outlined springs.
- [x] Forty-two unit tests, warning-free Clippy, optimized release, and Linux launcher.
- [x] User-configurable solver iterations and physics substeps with spring-energy convergence coverage.
- [x] Live per-object floating plots with compatible multi-series quantities and CSV export.
- [x] Live shape/constraint creation, duplication, deletion, and property editing during playback, plus immediate Freeze.
- [x] Per-scene camera position/zoom persistence and compact below-row Freeze buttons.
- [x] Simple concave polygons with exact convex-part physics, triangulated rendering, and notch-aware hit testing.
- [x] Brighter giant ground across grounded examples, a responsive 6 m-wide default/reset camera view, and an initially swinging pendulum.
- [x] Grid and snap-to-grid preferences persist between restarts.
- [x] Native Wayland startup and visual layout check.
- [x] User confirmed normal window resize persists between restarts and the floating-window color picker works.
- [ ] Complete manual pointer-workflow pass (automated input injection is unavailable); maximized-state restoration and the visual refresh also remain unconfirmed.

## Current implementation notes

The project is tracked in Git. Use Git to save future verified changes in focused commits; keep build artifacts and verification screenshots under the ignored `target/` directory. `Cargo.lock` pins the dependency graph. Rapier 0.36's high-level `PhysicsWorld` handles contacts and revolute constraints; motors use the force-based model with bounded torque, while springs and mouse dragging apply forces at their attachment points. Rapier's `add_force_at_point` accumulates both user force and torque, and neither clears automatically: call both `reset_forces(false)` and `reset_torques(false)` before applying each step's forces. Omitting the torque reset caused thrown bodies to spin up after release.

`Physics::step` applies the scene's solver-iteration count and `length_unit`, and divides the outer `FIXED_DT` by its substep count. Gravity, spring forces, mouse forces, contacts, constraints, and integration run per substep, including force/torque resets. Previous/current rendering poses are captured once per outer step and kill-radius culling occurs after the outer step. The simulation clock and plot schedule remain on the outer 120 Hz timeline; plotted acceleration uses previous/current outer velocities over `FIXED_DT`.

Solver iterations, substeps, and `length_unit` are both scene values and user preferences. Editing them in Settings updates the scene and saved preference immediately; `Reset physics defaults` restores 4 iterations, 1 substep, and length unit 1.0. Preferences apply to ordinary startup and File → New, while opened and recovered scenes retain their serialized values for reproducibility. The app tracks preferred values separately from the active scene so opening a file does not silently replace preferences.

Mouse dragging uses a critically damped spring with a natural frequency of 15 rad/s, with coefficients derived from the effective mass at the grabbed point. The inverse effective mass combines the body's inverse mass with the squared anchor offset times its inverse angular inertia. Fixed stiffness and damping coefficients were unstable for lightweight bodies grabbed off-center: in the stress scene they drove a dragged ball to about 52.5 m/s and -94.2 rad/s. Do not restore mass-independent mouse-force coefficients; spring-joint forces are a separate model. Select/Drag creates selection and the drag anchor on the initial primary-button press using `is_pointer_button_down_on` plus `button_pressed`, rather than waiting for egui's movement-based drag start or release-based click. Release clears the drag even when a stationary click never became an egui drag.

Axle and Glue use one-click creation through `create_joint_at`: the topmost clicked body connects to the topmost other body at the same point via `hit_test_excluding`, or to the background. Springs remain two-click. Glue is `JointKind::Fixed`; Rapier fixed joints disable contacts between the pair and use local frames with inverse body rotations to preserve initial relative position and orientation. Glue renders as a colored link with square markers and has inspector color editing/removal. Inspector units are N/m for spring stiffness, N·s/m for damping, and N·m for axle torque. The pendulum example is a dynamic rod attached to the background by an axle, with a circle glued to its opposite end, so users can reproduce it with the same tools.

All bodies use Rapier's standard contact settings and collision dominance; no small-scale length, solver, or dominance overrides remain. Small-object overlap under large relative-mass loads is a known, currently accepted limitation. Low-height bounces also lose energy despite restitution 1: a 5 cm circle dropped from 20 cm progressively settles, while a 2 m drop remains stable. Rapier 0.36.1 has no restitution-velocity threshold, and measured incoming/outgoing impact speeds are equal; the error involves fixed-step/contact-position behavior and also affects other restitution values. The restitution-specific correction added in `419ee09` was reverted in `bf06c9e` because it masked rather than solved the general problem; a general midpoint experiment was also rejected for causing energy gain. No bounce workaround is retained. Previous rigid-contact/corrective-speed experiments caused sustained bouncing, and size-based dominance made tiny boxes behave like heavy obstacles that tipped larger boxes, so that treatment was reverted at the user's request. Do not reintroduce mass-altering contact workarounds without preserving density and energy behavior. Grid lines are single white line primitives (alpha 110, axes 190), with no shadow or mesh batching. The original grid loops started at the right/top edges and exited immediately; `grid_coordinates` now starts at the left/bottom world bounds, and its regression test checks multiple ordered positions in both directions. The user confirmed the lines are visible.

The canvas background is only a vertical gradient mesh between the scene's serialized `sky_top` and `sky_bottom` RGBA colors; stars and kill-radius dimming were removed. Scene inspectors expose both colors through pickers. The lower-right metric indicator targets roughly 100 px using 1/2/5 powers-of-ten lengths, displays meters or centimeters, and chooses a contrasting foreground from the bottom sky color. `nice_length` is shared with grid spacing. Springs use zoom-scaled wire thickness (4 px minimum), 0.16 m coil amplitude before projection (6–16 px range), and zoom-scaled coil spacing, with short-spring limits, bounded coil counts, a dark under-stroke, bright inner wire, and attachment rings. `Joint::color` is serialized and editable for springs; older scenes default to teal, while new constraints randomly select an unused palette color through the same helper as bodies.

The Ground tool and its shortcut were removed; static boxes remain available through BodyType. File → New uses `examples::blank()` with one static green 500 m square centered at `(0, -250)`, inside the 300 m kill radius. Box/circle creation and validation support 1 cm side/diameter limits, and polygon minimum area is correspondingly `0.0001` m². All newly drawn interactive bodies, including static ground segments, randomly select an unused color from a 12-color palette through `fastrand`; examples keep their authored colors. Circles show rotation with a white dot at local `(0.8 * radius, 0)`, with radius equal to 12% of the displayed disk radius and only small-disk safeguards. Shape/tool icons use colored bundled-font Unicode symbols; toolbar labels use multi-colored `LayoutJob`s so icon colors are not overwritten by button text color. Button states derive from a persisted RGBA base color chosen through the same color picker as bodies. The inactive fill is the exact chosen color; hover/open/active/border/selection states use HSV value multipliers capped at 1.0, so a dark choice stays dark. Text colors use egui's defaults: do not override widget `fg_stroke`, selection text, checkbox labels, object names, or tool-name colors. In multi-colored toolbar `LayoutJob`s, only icons have explicit colors; ordinary text uses `Color32::PLACEHOLDER` so the widget resolves it. The canvas hint uses its original neutral gray. Legacy `button_hue` preference fields are ignored and missing `button_color` uses the dark green default. Settings is a floating `egui::Window`, not a menu, so opening and using the color picker cannot trigger menu auto-close behavior; the user confirmed it works. Settings and Shortcuts open screen-centered. Window titles are explicitly white as a targeted exception to default text coloring. The simulation canvas has square corners and a direct subtle border, with no inset, outer frame, or rounded-corner masking. The earlier masks allowed a ground-colored sliver at the bottom corners and were removed at the user's request.

Inspector visibility animates over 200 ms using `Context::animate_bool_with_time`. Animate only its displayed width and the canvas edge; `inspector_width` remains the persistent target width. Contents use a clipped, fixed-width child UI and are disabled until fully open. The divider has no visible stroke and its full 6 px gap is filled with `panel_color` to avoid exposing the dark central-panel background; it retains its drag area and horizontal-resize cursor. Divider dragging and preference saving are restricted to the fully open state so animation cannot corrupt the saved width.

Polygon outlines may be convex or concave but must remain simple: self-intersections, touching non-adjacent edges, straight corners, and duplicate edges are rejected. `model.rs` provides ear-clipping triangulation in either winding order, even-odd point containment with boundary handling, and area-weighted centroids. New polygons use their area centroid as body position. Physics builds a Parry `TriMesh` from the shared triangle indices and uses `Compound::decompose_trimesh` for exact convex parts on one rigid body; it does not use the approximate voxel-based decomposition API. Rendering fills those triangles and strokes only the original outline, without internal seams. The serialized `Shape::Polygon` representation and scene version are unchanged.

File → New and every grounded example use the same static 500 m green square with RGBA `[93, 206, 82, 255]`, centered at `(0, -250)`. For new/camera-less scenes, the default and Reset camera views fit the actual canvas width to 6 m and place the ground at 90% of the canvas height; `fit_default_view` adapts while the view remains default, and the first pan or zoom disables automatic fitting. Saving and Recovery clone the scene and add `CameraState` rather than mutating history snapshots. Opening and startup recovery restore that state through `Camera::from`, so saved scenes keep their camera position and zoom instead of being reframed. The pendulum starts with angular velocity 0.8 rad/s and matched rod/ball linear velocities, so it swings immediately without an initial joint correction.

`rebuild_after_edit` synchronizes with interpolation 1.0 before rebuilding only while running, then leaves playback and the clock intact. All inspector properties except position, rotation, linear velocity, and angular velocity remain editable during playback; those four fields are paused-only. Each motion editor uses `add_enabled` individually so every attribute retains its own inspector Grid row; wrapping multiple rows in `add_enabled_ui` incorrectly collapsed them onto one line. Each Freeze button has a separate row directly below its corresponding velocity editor to conserve horizontal space. Freeze records an edit, zeroes both scene and Rapier velocities through `Physics::freeze_body`, and rebuilds so synchronization cannot restore old motion. Shape and constraint tools, duplication, deletion, and kill-radius editing work in either state. Deletion clears attached joints and any drag or unfinished constraint referencing the removed body. Undo/redo is still paused-only.

Plotting is session-local and opens per-object floating windows from the inspector's `Plot` button. `plotting.rs` samples actual non-interpolated Rapier state on a schedule (25 points/s default, 1–120 adjustable) and caches linear/angular acceleration from previous/current fixed-step velocities. Samples include position, velocity, acceleration, unwrapped rotation, angular velocity/acceleration, and translational/rotational kinetic energy using Rapier mass/effective inertia, including concave compounds. History defaults to 60 seconds but is user-adjustable from 1 second to 24 hours without a fixed sample-count cap. More than 50,000 total samples across open plots triggers a memory warning. Live rebuilds preserve sessions; Reset clears and recaptures, scene replacement closes all, and deletion/culling closes the affected session. `ui/plot.rs` renders custom egui axes/grid/legend and permits only same-unit series together, including vector components/magnitude and both energy terms. Plot height responds to vertical window resizing; tick/time labels use 14 px and the quantity title 16 px. CSV uses the existing native dialog and exports all retained attributes with units; initial unavailable derivatives are blank.

Latest verification: `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, all 42 tests, and `cargo build --release` pass after adding the scene/persistent-preference `length_unit` control. Tests cover legacy defaults, invalid values, scene/preference round-trips, and Rapier receiving length unit 100.0. The Settings tooltip and handoff clarify that it scales tolerances only and does not convert units or resize objects. Reset restores length unit 1.0 along with 4 iterations and 1 substep. Native Wayland startup passes; visual Settings behavior still needs manual confirmation. The default 500-body benchmark measured 0.101 ms/step (60.56 ms for 600 steps). This is physics-only cost, not a GUI frame-rate measurement; timing variation remains machine/load dependent.

Run the release directly with `WINIT_UNIX_BACKEND=wayland ./target/release/physics-sandbox`, or measure the same stress scene with `./target/release/physics-sandbox --benchmark`. Full GUI pointer interactions still require a manual pass; do not describe that as covered by the headless tests.
