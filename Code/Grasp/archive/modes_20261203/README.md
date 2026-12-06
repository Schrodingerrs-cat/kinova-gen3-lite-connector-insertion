# Modes archived on 2026-12-03

Only head mode (`run_pipeline.py --mode head`, the colour flow of `config/cables.yaml`) is left in the active code. Moved here, nothing deleted:

| what | files here |
|---|---|
| cad mode (STEP model fit) | `housing_grasp/cad_place.py`, `cad_report.py`, `tests/test_cad_mode.py`, services `cad_scan`, `cad_grasp` |
| strip mode (white strip, rectangle) | `housing_grasp/strip_config.py`, `strip_fit.py`, `strip_report.py`, `config/strip.yaml`, `tests/test_strip_fit.py`, services `strip_scan`, `strip_grasp`, `strip_refine` |
| model mode (ArUco tag + STEP candidates) | `housing_grasp/model_grasp.py`, `model_mode.py`, `config/panel_map.yaml`, `tags/`, `tools/calibrate_panel_map.py`, `make_candidates.py`, `make_panel_tag.py`, `tests/test_model_*.py`, services `model_grasp`, `execute_proposal` |
| the CAD / strip overlay | `housing_grasp/grasp_overlay.py`, `tools/grasp_overlay.py` (head mode has its own: `cloud_overlay.py`) |
| cloud mode, the old head grid search, `/grasp/pick`, `/grasp/view` | the methods are in `ros2_iface/grasp_node_all_modes.py` (the whole node as it was) |

**Stayed in the active code on purpose:**
- `housing_grasp/cad_fit.py`: head mode uses `close_view_pose` (the 3 close views) and `backproject` (depth to points) from it. Its CAD-fit functions are unused now.
- `housing_grasp/connectors.py`, `config/connectors.yaml`, `tests/test_connectors.py`: `cad_fit.py` imports `connectors`.
- `housing_grasp/color_marker.py` and `color_marker_report.py`: head mode imports from them. They still hold the grid-search code of the old head mode (unused).
- `housing_grasp/pads.py` is new: `box` and `project`, copied word for word from `grasp_overlay.py`, so the head-mode pictures do not need the archived file.

**Head mode was not changed.** Checked by comparing syntax trees: of the 28 methods left in `grasp_node.py`, 27 are identical to the all-modes node, and only `__init__` differs (the list of services, the removed `/grasp/proposal` subscription). `pipeline.py` lost the branches of the other modes; `run_pipeline.py` and `Code/harness/stages.py` lost their imports of the archived modules.

**Restore:** `archive/snapshot_before_archiving_modes_20261203.tar.gz` is the whole `Code/Grasp` (without logs) before this change: `tar xzf` it next to `Code/`.
**Not changed:** the message "camera over the sticker? (/grasp/view)" in `_cloud_plan` still names `/grasp/view`, which no longer exists (head-mode text left as it was). `--skip-scan` of the runner is a no-op in head mode (it was before too: `color_scan` always scans).
