"""Local fixed-camera body-pitch experiment. Kinematic B2, oracle visibility, no DDS."""

import json
import math
import time
from dataclasses import asdict
from pathlib import Path

from .evidence_selection import select_evidence
from .evidence_store import EvidenceWriter, atomic_json, package_bounded
from .sim_posture import SimulatedPosture
from .sweep_contract import SweepBudget, SweepConfig, SweepStopped, pitch_stations

BANDS = {"lower": (0.0, 0.9), "middle": (0.9, 1.8), "upper": (1.8, 2.75)}
ANGLES = (-90, -45, 0, 45, 90, 135, 180, 225)
SOURCES = {
    "cpp": "https://github.com/unitreerobotics/unitree_sdk2/blob/5ea10f3230e41c6ab62aa79f49f84afa685d84aa/include/unitree/robot/b2/sport/sport_client.hpp",
    "ros": "https://github.com/unitreerobotics/unitree_ros2/blob/bdb68620f3c98f60fa40a0c8f0a7205b62c6b0f5/example/src/include/common/ros2_b2_sport_client.h",
    "python_api_warning": "FreeEuler(bool) is not a numeric Euler pitch setter.",
}


def barcode_fixture(path):
    """Generate local synthetic pixels; the reader must decode the rendered result."""
    import numpy as np
    from PIL import Image

    try:
        import zxingcpp
    except ImportError:
        return False
    barcode = zxingcpp.create_barcode("SIM-LAD-001", zxingcpp.BarcodeFormat.QRCode)
    image = np.asarray(zxingcpp.write_barcode_to_image(barcode, scale=8))
    Image.fromarray(image).convert("RGB").save(path)
    return True


def measured_coverage(sim, frame, rgb, depth, segmentation, key, sector, components):
    """Visible band extent and component pixels, explicitly simulation-oracle evidence."""
    import mujoco
    import numpy as np

    body = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, key)
    ids = np.where(sim.model.geom_bodyid == body)[0]
    v, u = np.nonzero(np.isin(segmentation[:, :, 0], ids))
    frame.update(covers=[], visible_band_pixels={}, quality_accepted=False)
    if len(u) < 100:
        return
    x0, x1, y0, y1 = int(u.min()), int(u.max()) + 1, int(v.min()), int(v.max()) + 1
    gray = rgb[y0:y1, x0:x1].astype(float).mean(axis=2)
    lap = gray[1:-1, :-2] + gray[1:-1, 2:] + gray[:-2, 1:-1] + gray[2:, 1:-1] - 4 * gray[1:-1, 1:-1]
    sharpness = float(lap.var()) if lap.size else 0.0
    frame.update(
        target_box_xyxy=[x0, y0, x1, y1],
        laplacian_variance=sharpness,
        quality_accepted=sharpness >= 10 and min(x1 - x0, y1 - y0) >= 12,
        coverage_source="MUJOCO_VISIBLE_PIXEL_EXTENT_NOT_SURFACE_CERTIFICATION",
    )
    if not frame["quality_accepted"]:
        return
    K = np.asarray(frame["intrinsics"])
    z = depth[v, u]
    camera = np.column_stack(((u - K[0, 2]) * z / K[0, 0], -(v - K[1, 2]) * z / K[1, 1], -z))
    world = camera @ np.asarray(frame["camera_rotation"]).T + np.asarray(frame["camera_position"])
    if sector is not None:
        for band, (low, high) in BANDS.items():
            heights = world[:, 2][(world[:, 2] >= low) & (world[:, 2] <= high)]
            frame["visible_band_pixels"][band] = len(heights)
            if len(heights) >= 30 and float(np.ptp(heights)) >= 0.65 * (high - low):
                frame["covers"].append(f"sector:{sector}:{band}")
    for name in components:
        gid = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM, name)
        rows, cols = np.nonzero(segmentation[:, :, 0] == gid) if gid >= 0 else ([], [])
        if len(cols) >= 20 and min(np.ptp(rows) + 1, np.ptp(cols) + 1) >= 3:
            frame["covers"].append("component:" + name)
    frame["detail_scope"] = "Synthetic component visibility only; fine cracks/function remain unvalidated."


def _gallery(root, records, selected):
    import html

    chosen = {f["image_id"] for f in selected}
    cards = []
    for frame in records:
        text = f"{frame['image_id']} | {frame['purpose']} | pitch {frame['body_rpy_deg'][1]:.1f}"
        if frame["image_id"] in chosen:
            text += " | SELECTED"
        cards.append(
            f'<figure><a href="{html.escape(frame["path"])}"><img width="320" '
            f'src="{html.escape(frame["path"])}"></a><figcaption>{html.escape(text)}</figcaption></figure>'
        )
    (root / "gallery.html").write_text(
        '<!doctype html><meta charset="utf-8"><title>B2 synthetic captures</title>'
        "<h1>Saved B2 body-pitch captures (simulation only)</h1>"
        "<p>All originals retained. Selected subset is for processing, not safe-use certification.</p>"
        "<style>body{background:#14212d;color:white;font:14px sans-serif}figure{display:inline-block}</style>"
        + "".join(cards)
    )


def run_sweep(output, *, viewer=False, config=None, variant="normal", package=False):
    """Run the fixed-camera body-pitch evidence sweep in simulation and write its report to `output`."""
    from PIL import Image

    from .label_search import LabelReader
    from .motion import motion_samples
    from .mujoco_sim import Simulation
    from .planning import Grid

    if variant not in ("normal", "no-barcode", "blocked", "fault"):
        raise ValueError("Unknown sweep fixture")
    config = config or SweepConfig()
    budget = SweepBudget(config)
    root = Path(output).resolve()
    root.mkdir(parents=True, exist_ok=False)
    writer = EvidenceWriter(root)
    asset = "SIM-LAD-001"
    key = "sweep_ladder"
    ladder = dict(
        key=key,
        position=[6.0, 4.5, 0.0],
        type="A_FRAME_STEPLADDER",
        due="2027-12-31",
        defect="rungs" if variant == "fault" else None,
        blocked_side=variant == "blocked",
    )
    if variant != "no-barcode" and barcode_fixture(root / "barcode-fixture.png"):
        ladder["barcode_texture"] = str(root / "barcode-fixture.png")
    components = [
        f"{key}_{name}"
        for name in (
            "rail_-1",
            "rail_1",
            "rear_rail_-1",
            "rear_rail_1",
            "foot_-1",
            "foot_1",
            "rear_foot_-1",
            "rear_foot_1",
            "hinge",
            "spreader",
        )
    ]
    components += [f"{key}_rung_{i}" for i in range(8)]
    required = {f"sector:{i}:{band}" for i in range(8) for band in BANDS}
    required |= {"component:" + name for name in components}
    required.add("label:identity")
    obstacles = [(5.6, 4.3, 6.4, 5.75)]
    if variant == "blocked":
        obstacles.append((7.85, 3.8, 8.55, 5.2))
    grid = Grid((0.2, 0.2, 11.8, 8.6), obstacles, radius=0.65)
    reader = LabelReader(asset, max_images=60)
    sim = None
    records, rejected, events = [], [], []
    stop = "INCOMPLETE"
    fault_evidence = []
    neutral_returned = False
    returned_to_base = False
    viewer_updates = 0

    def event(state, **details):
        item = {
            "state": state,
            "wall_elapsed_s": time.monotonic() - budget.started,
            "synthetic": True,
            **details,
        }
        events.append(item)
        with (root / "sweep-events.jsonl").open("a") as stream:
            stream.write(json.dumps(item) + "\n")
        if sim is not None and sim.viewer:
            covered = set().union(*(set(f["covers"]) for f in records)) if records else set()
            cells = len([c for c in covered if c.startswith("sector:")])
            sim.viewer.capture_status = (
                f"{state} | saved {len(records)} | coverage {cells}/24 | label {reader.status}"
            )

    def move(goal, yaw, purpose):
        budget.check()
        if abs(sim.body_pitch_deg) > 1e-6:
            raise SweepStopped("PITCH_NOT_NEUTRAL")
        path = grid.path(sim.pose[:2], goal)
        if not path:
            rejected.append({"purpose": purpose, "goal": list(goal), "reason": "SIM_GRID_UNREACHABLE"})
            event("POSE_REJECTED", purpose=purpose)
            return False
        event("MOVE", purpose=purpose, goal=list(goal))
        for pose, command in motion_samples(sim.pose, path, yaw):
            budget.check()
            if not grid.free(pose):
                raise SweepStopped("PATH_INHIBITED")
            sim.t += command.dt
            sim.motion_speed = math.hypot(command.vx, command.vy)
            sim.place(pose)
        sim.motion_speed = 0.0
        event("STOP", operation="StopMove", purpose=purpose)
        return True

    def posture(pitch, *, cleanup=False):
        posture_controller.euler(0.0, math.radians(pitch), 0.0, cleanup=cleanup)
        event(
            "NEUTRAL" if pitch == 0 else "PITCH",
            pitch_deg=pitch,
            interface="IN_PROCESS_KINEMATIC_EULER_MOCK_NO_DDS",
        )

    def wait_saved(future):
        started = time.monotonic()
        while not future.done():
            budget.check()
            if time.monotonic() - started >= config.io_timeout_s:
                raise SweepStopped("SAVE_TIMEOUT")
            if sim.viewer:
                sim.viewer.sync()
            time.sleep(0.005)
        return future.result()

    def burst(purpose, sector, pitch):
        if sim.motion_speed != 0:
            raise SweepStopped("CAPTURE_WHILE_MOVING")
        budget.visit((purpose, sector, pitch))
        event("SETTLE", purpose=purpose, floor_s=config.settle_s)
        # This is simulated settle, not a real IMU stability measurement.
        sim.t += config.settle_s
        batch = []
        for _ in range(config.burst):
            budget.frame()
            frame, rgb, depth, seg = sim.capture(save=False)
            frame.update(
                image_id=f"{asset}-{budget.frames:04}",
                asset_id=asset,
                purpose=purpose,
                sector=sector,
                synthetic=True,
                camera_control="FIXED_CAMERA_KINEMATIC_BODY_PITCH",
                pose_valid=True,
                settled=True,
                identity_source="MUJOCO_SEGMENTATION_ORACLE",
            )
            frame.pop("robot_geoms", None)
            frame.pop("scene_geoms", None)
            measured_coverage(sim, frame, rgb, depth, seg, key, sector, components)
            saved = wait_saved(writer.submit(frame, rgb, depth, timeout=config.io_timeout_s))
            records.append(saved)
            batch.append(saved)
            if sim.viewer:
                sim.viewer.show_capture(rgb, saved, reader.status)
            sim.t += 0.05
        for saved in sorted(batch, key=lambda f: (-f.get("laplacian_variance", 0.0), f["image_id"]))[:2]:
            if saved["quality_accepted"]:
                with Image.open(root / saved["path"]) as image:
                    codes = reader.inspect(saved, image.convert("RGB"))
                if codes:
                    saved["covers"].append("label:identity")
                    saved["decoded_codes"] = codes
        atomic_json(root / "capture-manifest.json", records)
        event("CAPTURE_BURST", purpose=purpose, frames=len(batch))

    try:
        sim = Simulation([ladder], root, viewer=viewer, clear_clutter=True)
        posture_controller = SimulatedPosture(sim, config, budget)
        if sim.viewer:
            sim.viewer.capture_preview_path = root / "live-preview.png"
        initial = sim.pose.copy()
        event("DISCOVER")
        if not move((6.0, 1.8), math.pi / 2, "DISCOVER"):
            raise SweepStopped("DISCOVERY_UNREACHABLE")
        frame, rgb, depth, seg = sim.capture(save=False)
        if not sim.oracle_detections(frame, depth, seg):
            raise SweepStopped("LADDER_NOT_CONFIRMED")
        event("LADDER_CONFIRMED", asset_id=asset, source="MUJOCO_SEGMENTATION_ORACLE")
        burst("OVERVIEW", None, 0.0)
        event("APPROACH_LABEL")
        label_goal = (6.0, 3.3)
        if move(label_goal, math.pi / 2, "LABEL_CLOSEUP"):
            # Origin is recomputed by measured capture projection after body pitch.
            origin = sim.data.cam_xpos[sim.camera_id]
            elevation = math.degrees(math.atan2(1.15 - origin[2], 4.44 - origin[1]))
            posture(max(-config.pitch_limit_deg, min(config.pitch_limit_deg, 12.7 - elevation)))
            burst("LABEL_CLOSEUP", None, sim.body_pitch_deg)
            posture(0.0)
        else:
            event("LABEL_POSE_UNREACHABLE")
        if variant == "fault":
            supporting = next(
                (f for f in records if f["purpose"] == "LABEL_CLOSEUP" and f["quality_accepted"]), None
            )
            if supporting:
                supporting["covers"].append("fault:seeded_missing_rung")
                required.add("fault:seeded_missing_rung")
                fault_evidence.append(
                    {
                        "finding": "MISSING_RUNG",
                        "image_id": supporting["image_id"],
                        "source": "SYNTHETIC_FIXTURE_NOT_PIXEL_FAULT_DETECTION",
                    }
                )
                raise SweepStopped("SYNTHETIC_HARD_FAIL")
        event("PLAN_SWEEP")
        for sector, angle in enumerate(ANGLES):
            budget.check()
            theta = math.radians(angle)
            goal = (6 + config.radius * math.cos(theta), 4.5 + config.radius * math.sin(theta))
            yaw = math.atan2(4.5 - goal[1], 6 - goal[0])
            if not move(goal, yaw, f"SECTOR_{sector}"):
                continue
            origin = sim.data.cam_xpos[sim.camera_id]
            distance = math.dist(origin[:2], (6.0, 4.5))
            forward = -sim.data.cam_xmat[sim.camera_id].reshape(3, 3)[:, 2]
            optical = math.degrees(math.atan2(forward[2], math.hypot(*forward[:2])))
            pitches = pitch_stations(
                0.0, 2.75, origin[2], distance, float(sim.model.cam_fovy[sim.camera_id]), optical, config
            )
            event(
                "PITCH_STATIONS_PLANNED",
                sector=sector,
                pitches_deg=pitches,
                vertical_fov_deg=float(sim.model.cam_fovy[sim.camera_id]),
            )
            for pitch in pitches:
                posture(pitch)
                burst(f"SECTOR_{sector}", sector, pitch)
            posture(0.0)
        if not reader.codes and config.max_recovery:
            budget.recovery()
            event("ONE_RECOVERY", reason=reader.status)
            # Choose one accessible front oblique; never perform both side poses.
            for angle in (-140.0, -40.0):
                theta = math.radians(angle)
                goal = (6.0 + 1.6 * math.cos(theta), 4.5 + 1.6 * math.sin(theta))
                yaw = math.atan2(4.5 - goal[1], 6.0 - goal[0])
                if move(goal, yaw, "LABEL_RECOVERY"):
                    posture(max(-config.pitch_limit_deg, -15.0))
                    burst("LABEL_RECOVERY", None, sim.body_pitch_deg)
                    posture(0.0)
                    break
        returned_to_base = move(initial[:2], initial[2], "RETURN_TO_BASE")
        stop = "SWEEP_FINISHED"
    except (SweepStopped, RuntimeError, OSError, ValueError, TypeError) as exc:
        stop = str(exc)
        event("HOLD", reason=stop)
    finally:
        if sim is not None:
            try:
                posture(0.0, cleanup=True)
                neutral_returned = abs(sim.body_pitch_deg) < 1e-6
            except (RuntimeError, ValueError, TypeError) as exc:
                event("NEUTRAL_UNCONFIRMED", reason=str(exc))
            viewer_updates = sim.viewer.capture_updates if sim.viewer else 0
            sim.close()
        writer.close(timeout=config.io_timeout_s)
        # Completed asynchronous saves remain evidence even if a wait deadline fired.
        records = writer.saved
        atomic_json(root / "capture-manifest.json", records)

    selection = select_evidence(records, required, asset_id=asset, budget_s=config.selection_budget_s)
    atomic_json(root / "selected-manifest.json", selection)
    status = "FLAGGED_SYNTHETIC_FIXTURE" if fault_evidence else "MANUAL_REVIEW"
    report = dict(
        asset_id=asset,
        synthetic=True,
        safe_to_use=False,
        status=status,
        capture_stop=stop,
        body_neutral=neutral_returned,
        config=asdict(config),
        returned_to_base=returned_to_base,
        coverage_complete=not selection["missing"],
        viewer_updates=viewer_updates,
        captured_frames=len(records),
        selected_frames=selection["selected_count"],
        original_bytes=sum(f["bytes"] for f in records),
        selected_bytes=selection["selected_bytes"],
        required=selection["required"],
        covered=selection["covered"],
        missing=selection["missing"],
        optimality=selection["optimality"],
        label={"status": reader.status, "codes": reader.codes},
        faults=fault_evidence,
        recovery_count=budget.recoveries,
        rejected_poses=rejected,
        motion="KINEMATIC_NOT_UNITREE_DYNAMICS",
        navigation="KNOWN_SIMULATION_GRID_NOT_NAV2_OR_LIDAR",
        posture_sources=SOURCES,
        hardware_adapter="DISABLED",
        elapsed_s=time.monotonic() - budget.started,
    )
    if package:
        try:
            report["package"] = package_bounded(root, budget_s=config.package_budget_s)
        except (RuntimeError, OSError, ValueError) as exc:
            report["package"] = {"status": "SKIPPED", "reason": str(exc), "uploaded": False}
    _gallery(root, records, selection["selected"])
    atomic_json(root / "sweep-report.json", report)
    return report
