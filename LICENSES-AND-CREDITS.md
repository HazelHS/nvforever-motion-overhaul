# Licenses and Motion Credits — NVForever Motion Overhaul (SOMA + UAL2 Showcase)

This motion overhaul bank (958 entries; 32,514 default matching frames across 773 indexed clips) replaces Epic/GASP and CMU motion assets with 100% license-compatible sources retargeted onto the SOMA skeleton. Code in `HazelHS/nvforever-motion-overhaul` is dual-licensed under **MIT OR Apache-2.0**.

## Active Showcase Bank Sources (M1–M4)

1. **NVIDIA MotionBricks / SOMA (`PlaybackSource.GENERATED`)** — 942 entries (including 14 calibrated entries and 10 Phase 4 parkour clips)
   - Repository: https://github.com/NVlabs/motionbricks
   - Code license: Apache License 2.0
   - Documentation / assets: CC BY 4.0
   - Model terms: NVIDIA Open Model Agreement (https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-open-model-agreement/)
   - Provenance: Only generated SOMA poses (`PlaybackSource.GENERATED`) with timing, trajectory, reflection, and stance edits. No model weights or evaluation BVHs are redistributed.

2. **Quaternius Universal Animation Library 2 & Universal Animation Library 1** — 16 UAL 2 entries. The optional legacy UAL 1 roll is outside this manifest.
   - Source: https://quaternius.com/
   - License: **CC0 1.0 Universal** (Public Domain Dedication)
   - Provenance: Retargeted into SOMA bind space, resampled, mirrored where applicable, and adjusted for root/hip continuity.

## Earlier Profile / Evaluation Attribution

3. **The 100STYLE Dataset** — Ian Mason, Sebastian Starke, and Taku Komura (2022)
   - Website: https://www.ianxmason.com/100style/
   - Paper: *Real-Time Style Modelling of Human Locomotion via Feature-Wise Transformations and Local Motion Phases* (https://doi.org/10.1145/3522618)
   - License: **Creative Commons Attribution 4.0 International (CC-BY 4.0)** (https://creativecommons.org/licenses/by/4.0/)
   - Scope: Credited for earlier style-profile testing (`Neutral`, `Crouched`, `Rushed`, `StartStop` excerpts); no CMU, Epic/GASP, or game assets are included in this package or repository.

## Exclusions

- **Zero** Epic Games / Game Animation Sample Project (GASP) assets.
- **Zero** Carnegie Mellon University (CMU) MoCap assets.
- **Zero** Bethesda Game Studios archives, meshes, or executables.
