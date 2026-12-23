# Source provenance

This workspace derives from https://github.com/mbparunabio479-rgb/irc_rover_ws_QBOTIX
at commit `9edc80fd4a44f71b1b22663d118f98f733b2f947`.

The new repository is a standalone snapshot with the autonomy integration repairs,
AGX/SSH scripts, conservative hardware profile, stationary table capture and isolated
RViz/Nav2 rehearsal developed in this project. It does not imply physical validation.

Vendored FAST-LIO, FAST-LIO-SAM, Livox driver, supporting libraries and CAD assets
retain their existing authorship and license notices. This repository does not
relicense those components. See the license files and source headers under `src/`.
The upstream commit history is not duplicated in this snapshot.

The following unused CAD backup files are omitted from publication; active URDF
meshes, source and documentation are retained:

- `src/ro4(final)/ro4/rover_final_assembly_urdf/meshes/chassis.stl.orig`
- `src/ro4(final)/ro4/rover_final_assembly_urdf/meshes/chassis_full_assembly.stl.bak`
