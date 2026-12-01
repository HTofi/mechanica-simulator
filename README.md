[![Build AppImage](https://github.com/HTofi/mechanica-simulator/actions/workflows/build-appimage.yml/badge.svg)](https://github.com/HTofi/mechanica-simulator/actions/workflows/build-appimage.yml)

<img src="logo/Mechanica_Logo.png" alt="Mechanica logo" width="128">

# Mechanica

Mechanica is an interactive 2D physics sandbox for Linux, inspired by Algodoo's interactive physics workflow and designed for classroom demonstrations, experiments, and play. Create a scene, press Play, and immediately manipulate the objects to explore how they respond.

Mechanica is written in Rust and uses **egui/eframe** for the native interface, **Rapier** for rigid-body physics, **Salva** for particle liquids, and **geo** for Boolean geometry.

## Main features

- **Shape creation and editing:** boxes, disks, and convex or concave polygons; move, rotate, resize, duplicate, and drag objects.
- **Boolean carving:** subtract one shape from other overlapping shapes while preserving the cutter. Carving supports concave results, holes, and disconnected pieces.
- **Collision filtering:** assign objects to eight collision layers and choose which layers each object collides with. Both objects must permit each other's layer.
- **Materials:** adjust mass, density, friction, restitution, and continuous collision detection for fast objects.
- **Mechanisms:** connect objects with axles, motors, glue joints, and springs.
- **Newtonian attraction:** enable pairwise attraction between bodies and between bodies and liquids, with a configurable sandbox-scaled gravitational constant.
- **Liquids:** create rectangular particle-liquid regions and explore two-way coupling with rigid bodies.
- **Visualization and measurement:** attach fading trajectory tracers and open live plots for position, velocity, acceleration, rotation, angular motion, and kinetic energy. Export plot data to CSV.
- **Simulation controls:** play, pause, single-step, reset, change simulation speed, and edit many properties while the simulation is running.
- **Editing safeguards:** undo and redo edits and paused simulation states. New scenes include several built-in examples.
- **Scene persistence:** save and reopen validated JSON scenes. Unsaved work is automatically recovered after restarting the application.

## Installation with AppImage

Mechanica does not require installation or desktop registration. The AppImage can be run from any folder.

1. Download `Mechanica-x86_64.AppImage` from the project's Releases page.
2. Make the file executable:

   ```sh
   chmod +x Mechanica-x86_64.AppImage
   ```

3. Run it:

   ```sh
   ./Mechanica-x86_64.AppImage
   ```

You can also make the file executable through your file manager's permissions dialog and then double-click it.

### Optional: integrate with Gear Lever

For an application-menu launcher and icon, install **Gear Lever** from your distribution's package manager. On Manjaro, Gear Lever is available in the official repositories. Open the AppImage with Gear Lever and follow its integration steps.

On other distributions with Flatpak and Flathub configured, you can install it with:

```sh
flatpak install flathub it.mijorus.gearlever
```

The AppImage contains the application, desktop entry, and official icons. Moving or renaming the AppImage does not prevent it from running. No administrator privileges are required.

**System requirements:** x86_64 Linux with a working OpenGL or Vulkan graphics stack. Wayland is the primary supported backend; X11 remains available as a fallback. The release AppImage is built on Ubuntu 24.04 and requires glibc 2.39 or newer, so older distributions may need to build Mechanica from source instead.

## Physics accuracy and limitations

Mechanica is intended for interactive education and exploration, not engineering-grade numerical analysis. Real-time simulation involves approximations:

- **Vertical collisions dissipate energy.** Objects bouncing vertically under gravity can lose energy even with restitution set to 1. Increasing **solver iterations** and **physics substeps** in Settings reduces this effect but may not eliminate it.
- **Small objects can overlap under heavy loads.** Very small objects, or objects with large mass ratios, may penetrate each other or the ground under strong contact forces. Higher solver accuracy can improve the result but does not guarantee separation.
- **Fast motion can be approximate.** The simulation uses fixed outer steps at 120 Hz, with configurable internal substeps. Increasing substeps and enabling CCD on fast bodies reduces tunneling, but extreme speeds and small sizes remain challenging.
- **Spring and constraint accuracy is configuration-dependent.** Springs use custom forces, and spring-connected bodies default to one Rapier solver iteration per physics substep to avoid injecting energy. Bodies in contact- or joint-connected islands can receive more iterations, so results can vary between configurations. Increasing physics substeps generally improves spring stability.
- **Carved curves are polygonal.** Disks used in carving operations are approximated with 128 segments. Uncarved disks retain their exact circular collision shape.
- **Liquids are particle approximations.** Liquid behavior is not a computational-fluid-dynamics solution. Small or light rigid bodies can receive strong impulses from liquid particles, and the visible liquid boundary has a small kernel-related offset from solid surfaces. Liquid regions are rectangular.
- **Attraction acts at centers of mass.** Pairwise gravitational forces are applied at object centers of mass rather than independently at each point in an object, so the model does not simulate tidal forces or gravity gradients across an object's shape.
- **Attraction is sandbox-scaled.** The configurable attraction constant is intended for demonstrations and is not the real-world gravitational constant.

These limitations are most noticeable when pushing the numerical settings or creating extreme scale, mass, or speed ratios. Ordinary classroom scenes are the primary target.

## Scene files and recovery

Scene documents are saved as JSON and include bodies, constraints, tracers, liquids, physics settings, and camera state. Save and Save As are available through the main menu.

Unsaved scenes are written automatically to:

```text
~/.local/state/physics-sandbox/recovery.json
```

If `XDG_STATE_HOME` is configured, recovery instead uses:

```text
$XDG_STATE_HOME/physics-sandbox/recovery.json
```

Mechanica writes recovery data every five seconds while unsaved changes exist and once more when the window closes. Closing the window does not display a confirmation dialog; the recovery snapshot reopens automatically on the next launch. Explicitly saving or opening a scene clears the recovery file as appropriate.

## License

Mechanica is free and open-source software, licensed under the GNU General Public License, version 2 or (at your option) any later version. See [LICENSE](LICENSE) for the full text. Notices for bundled third-party dependencies are included in [THIRD_PARTY_NOTICES.html](THIRD_PARTY_NOTICES.html) and in the AppImage.
