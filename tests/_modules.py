"""Which module's tier each test file belongs to (``mise run test-<module>``).

Every test carries exactly one module marker (``conftest.pytest_collection_modifyitems``
checks it): its own ``@pytest.mark.<module>`` when it has one, else its file's default
from :data:`MODULE_OF_FILE`. A new test file needs a line here (the run stops at
collection otherwise). A package edits only the lines of the files it owns: one plain
entry per file, so merges stay trivial.
"""

from __future__ import annotations

MODULES = ("linkage", "planner", "construction", "hardware", "strength", "api", "sim",
           "server")
"""The module markers, one per area of the engine (``docs/agentlib/TESTING.md``)."""

MODULE_OF_FILE: dict[str, str] = {
    # linkage / kinematics / walk (P1)
    "test_linkage.py": "linkage",
    "test_linkages_diywalkers.py": "linkage",
    "test_linkages_klann.py": "linkage",
    "test_multi_linkage.py": "linkage",
    "test_transforms.py": "linkage",
    "test_mechanisms.py": "linkage",
    "test_cradle.py": "construction",
    "test_cradle_study.py": "construction",
    "test_cradle_skins.py": "construction",
    "test_cradle_mounts.py": "construction",
    "test_cradle_forms_stock.py": "construction",
    "test_cradle_fittings.py": "construction",
    "test_fork_mounts.py": "construction",
    "test_fork_fold_detent.py": "construction",
    "test_fork_fold_hub.py": "construction",
    "test_fork_merged.py": "construction",
    "test_fork_merged_checks.py": "construction",
    "test_fork_merged_drive.py": "construction",
    "test_fork_merged_export.py": "construction",
    "test_fork_merged_nest.py": "construction",
    "test_fork_merged_render.py": "construction",
    "test_fork_merged_scene.py": "construction",
    "test_fork_merged_sockets.py": "construction",
    "test_fork_travel.py": "construction",
    "test_cradle_forms.py": "construction",
    "test_cradle_forms_motion.py": "construction",
    "test_cradle_budget.py": "construction",
    "test_cradle_budget_clearance.py": "construction",
    "test_cradle_budget_drive.py": "construction",
    "test_arm.py": "linkage",
    "test_walk.py": "linkage",
    "test_viewer_parity.py": "linkage",
    # server / view (P1)
    "test_view.py": "server",
    "test_server_hardening.py": "server",
    "e2e/test_drive.py": "server",
    "e2e/test_viewer.py": "server",
    "e2e/test_forms.py": "server",
    "e2e/test_fork.py": "server",
    "test_precision.py": "strength",
    # the planner (P2)
    "test_stack.py": "planner",
    "test_route.py": "planner",
    "test_seam_stack.py": "planner",
    "test_planner_bounds.py": "planner",
    "test_stage_checks.py": "planner",
    "test_recommend.py": "planner",
    "test_clearance.py": "planner",
    # constructions and fabrication (P3)
    "test_axle.py": "construction",
    "test_platform.py": "construction",
    "test_pivots.py": "construction",
    "test_pair.py": "construction",
    "test_stiffness.py": "linkage",
    "test_band.py": "linkage",
    "test_repeatability.py": "strength",
    "test_ball_pivots.py": "construction",
    "test_transmissions.py": "construction",
    "test_turret.py": "construction",
    "test_control.py": "linkage",
    "test_crank.py": "construction",
    "test_bolt_crank.py": "construction",
    "test_standoff.py": "construction",
    "test_servos.py": "construction",
    "test_robot.py": "construction",
    "test_deck.py": "construction",
    "test_joinery.py": "construction",
    "test_klann_lego_cranks.py": "construction",
    "test_machines.py": "construction",
    "test_fabricate.py": "construction",
    "test_contract.py": "construction",
    "test_shapes.py": "construction",
    "test_seam_crank.py": "construction",
    "test_seam_pivots.py": "construction",
    "test_seam_chassis.py": "construction",
    # hardware / BOM / order / layout / manufacture (P4)
    "test_bom.py": "hardware",
    "test_order.py": "hardware",
    "test_cutfiles.py": "hardware",
    "test_seam_hardware.py": "hardware",
    "test_rounding.py": "hardware",
    # strength / wobble / loads (P4)
    "test_strength.py": "strength",
    "test_gate_audits.py": "strength",
    "test_task_targets.py": "strength",
    "test_wobble.py": "strength",
    "test_seam_reports.py": "strength",
    # API / store / verify / MCP / CLI build (P5)
    "test_spiderpig_api.py": "api",
    "test_task.py": "api",
    "test_task_verify.py": "api",
    "test_surfaces.py": "api",
    "test_spiderpig_store.py": "api",
    "test_spiderpig_mcp.py": "api",
    "test_review_fixes.py": "api",
    "test_store_concurrency.py": "api",
    "test_export.py": "api",
    "test_removed_constructions.py": "api",
    # the measuring stick (W0): the build profiler, the doc check
    "test_build_profile.py": "api",
    "test_doc_check.py": "api",
    "test_scorecard.py": "api",
    "test_pyright_baseline.py": "api",
    "test_seam_tools.py": "api",
    # the caches (W3b): incremental keys, the fabrication cache, the build's up-to-date check
    "test_keys.py": "api",
    "test_fabcache.py": "api",
    "test_uptodate.py": "api",
    # sim and bake (P6)
    "test_sim.py": "sim",
    "test_sim_live.py": "sim",
    "test_sim_live_kinds.py": "sim",
    "test_bake_gltf.py": "sim",
    "test_guide.py": "sim",
}
"""Test file (relative to ``tests/``) -> its default module."""
