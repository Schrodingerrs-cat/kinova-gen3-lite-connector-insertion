# Harness (system integration)

- `integration_section.md`: system integration section for the paper (architecture, execution, coordination, integrated results, limitations, pseudocode, block diagram and flowchart, missing information).
- `INTERNAL_integration_verification_appendix.md`: implementation references and statistics method. **Internal only, not for the paper.**
- `images/`, `plots/`, `videos/`: every image, plot and video from `Media/`, in the original layout (`Task` = integrated runs, `IBVS` = servo runs, `Grasp` = grasp runs, `RL`, `good results`, `Failed_aux_failed_grasp`). Plots are the PNGs inside `plots/` folders of a run; every other PNG is under `images/`.

The media files are hard links to `Media/` (no extra disk space). PDFs and data files (.csv, .json, .npz, .ply) are not included.

Integrated runs with the best-documented results: `Task/run_20261206_184232` (3 cables), `run_20261206_183346`, `run_20261206_175847`, `run_20261206_194305` (final arm speeds).
