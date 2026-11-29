"""Stage 2, inspection: for each found object, get the views its form needs, then fill the form.

Ladders go through the nesseler Kontrollblatt reader (`ultron.protocol`) and on to the dashboard.
Other kinds get their checklist rows answered and saved next to the object.

A ladder's views include close-ups of its parts (`parts.py`: feet, lower, middle and top band, planned
for the fixed camera). Its form is read from part crops at native resolution of the sharpest frames
(`evidence.py`), the label reader (`ultron.labels`) fills page 1 where it can, and rows still open after
the first read get one bounded round of extra part views (`replan`) before the form is saved. The vision
model may name parts it could not see; which view that needs, and whether to go, is decided here.
"""

import json
import time

from ..protocol import sections
from ..protocol.assess import FLAG_LABEL_CONFLICT, FLAG_LABEL_UNCONFIRMED, assess
from ..protocol.frames import Frame
from ..protocol.store import LIGHT_COLOURS, evidence_crop
from ..protocol.vlm import VlmError
from . import checklists, evidence, parts
from .catalog import KINDS
from .coverage import missing_views
from .navigate import BUSY, PREEMPTED, UNAVAILABLE, Passive


class Inspection:
    """Stage 2: gets the views each found object's form needs, then reads and saves the form."""

    def __init__(
        self,
        objects,
        keyframes,
        vlm,
        store,
        survey=None,
        navigator=None,
        camera=None,
        is_free=None,
        max_extra_views=8,
        max_attempts=12,
        min_sightings=3,
        mission=None,
        by_section=True,
        optics=None,
        crops=True,
        labels=True,
        max_replan_views=3,
        part_views=True,
    ):
        self.objects, self.keyframes, self.vlm, self.store = objects, keyframes, vlm, store
        self.survey = survey  # used to process frames captured at requested views
        self.navigator = navigator or Passive()
        self.camera = camera  # callable returning the current Frame, or None
        self.is_free = is_free  # is_free(x, y) from the occupancy map, or None
        self.max_extra_views = max_extra_views  # extra frames taken per object
        self.max_attempts = max_attempts  # navigation goals tried per object, reached or not
        self.min_sightings = min_sightings  # objects seen less often are not inspected
        self.mission = mission
        self.by_section = by_section  # read the ladder form section by section (seven focused calls)
        self.optics = optics  # parts.Camera: plans part views; default from the calibration
        self.crops = crops  # show the reader part crops (else whole frames, as before)
        self.labels = labels  # run the label reader on close frames
        self.max_replan_views = max_replan_views  # extra part views after the first read, per object
        self.part_views = part_views  # ask for part close-ups (parts.py) besides the catalog views
        self.max_hold = 30.0  # seconds per object to wait while someone else drives
        self.sleep = time.sleep

    def run(self):
        if self.survey:
            self.survey.tidy(self.min_sightings)
        # On a map shared by patrols, an object inspected in an earlier mission is inspected again
        # once this mission has seen it itself (announced it).
        again = {o.id for o in self.objects.all() if o.result.get("mission") != self.mission} & (
            self.survey.announced if self.survey and self.mission else set()
        )
        for site_object in self.objects.pending(self.min_sightings, again):
            self.inspect(site_object)

    def camera_model(self):
        """The camera that plans part views: given, else from the survey's calibration once it has one
        (a live source brings it with its first frame), else the sim B2 rig's defaults for now."""
        if self.optics is not None:
            return self.optics
        calibration = self.survey.calibration if self.survey else None
        camera = parts.Camera.from_env(
            getattr(calibration, "fy", None),
            getattr(calibration, "cy", None),
            getattr(calibration, "height", None),
        )
        if calibration is not None:
            self.optics = camera
        return camera

    def collect_views(self, site_object, plan=None, budget=None, tried=None):
        """Ask the navigator for missing views until none is missing, none is reachable or the budget is spent.
        `plan(tried)` gives the requests (default: `missing_views`); returns the reasons still missing."""
        tried, taken, held = set() if tried is None else tried, 0, 0.0
        budget = self.max_extra_views if budget is None else budget
        plan = plan or (
            lambda tried: missing_views(
                site_object,
                self.keyframes.for_object(site_object.id),
                self.is_free,
                tried,
                self.camera_model(),
                self.part_views,
            )
        )
        attempts = 0
        while getattr(self.navigator, "moves", True) and taken < budget and attempts < self.max_attempts:
            requests = plan(tried)
            if not requests:
                break
            request = requests[0]
            attempts += 1
            tried.add((request.view, request.side))
            self.store.emit(
                "view_requested",
                object=site_object.id,
                view=request.view,
                side=request.side,
                goal=[request.x, request.y, request.yaw],
                reason=request.reason,
            )
            if not self.navigator.go_to(request):
                outcome = getattr(self.navigator, "outcome", None)
                if outcome == UNAVAILABLE:
                    self.store.emit(
                        "navigation_held", reason=outcome, detail=getattr(self.navigator, "detail", "")
                    )
                    break  # no navigation: the views stay missing, the form is read from what there is
                if outcome in (BUSY, PREEMPTED):
                    # The explorer or the operator drives: wait and ask again, the place is not at fault.
                    if held >= self.max_hold:
                        break  # still not ours: read the form from what there is
                    tried.discard((request.view, request.side))
                    attempts -= 1  # someone else drives: the place was not tried
                    self.store.emit(
                        "navigation_held", reason=outcome, detail=getattr(self.navigator, "detail", "")
                    )
                    self.sleep(5.0)
                    held += 5.0
                    continue
                self.store.emit("view_failed", object=site_object.id, view=request.view, side=request.side)
                continue
            if self.camera and self.survey:
                self.survey.feed(self.camera(), force=True)
                taken += 1
        return [
            r.reason
            for r in missing_views(
                site_object,
                self.keyframes.for_object(site_object.id),
                camera=self.camera_model(),
                part_views=self.part_views,
            )
        ]

    def inspect(self, site_object):
        tried = set()
        still_missing = self.collect_views(site_object, tried=tried)
        job = self.prepare(site_object)
        if job is None:
            return self.objects.update(
                site_object.id,
                status="UNREACHABLE",
                result={"reason": "no usable keyframe", "mission": self.mission},
            )
        try:
            answer = self.ask(job)
            if self.replan(site_object, job, answer, tried):
                job = self.prepare(site_object) or job
                answer = self.ask(job)
        except (VlmError, OSError, ValueError) as error:
            self.store.emit("error", stage="inspection", object=site_object.id, message=str(error))
            return site_object
        return self.finish(site_object, job, answer, still_missing)

    def replan_requests(self, site_object, job, answer, tried=()):
        """Part views that could settle rows the first read left open, both faces, at most
        `max_replan_views`: the parts of the open rows and the parts the model said it missed.
        The model only names parts; geometry decides the view (and whether there is one)."""
        if KINDS[site_object.kind].checklist != "ladder":
            return []
        camera, keyframes = self.camera_model(), self.keyframes.for_object(site_object.id)
        requests = []
        # A label or sticker the reader located but could not read from there: one view close enough to.
        meta = job.get("photo_meta") or []
        for found in (answer.get("label_reader") or {}).get("located") or []:
            photo, box = found.get("photo"), found.get("box")
            if (
                not isinstance(photo, int)
                or photo >= len(meta)
                or not meta[photo].get("distance")
                or meta[photo].get("side") is None
            ):
                continue
            row = (box[1] + box[3]) / 2 * camera.height_px / 1000
            z = parts.height_in_frame(camera, meta[photo]["distance"], row)
            side = meta[photo]["side"]
            sides = [side]
            width, height = (box[2] - box[0]) * 16 / 9, box[3] - box[1]  # thousandths of a 16:9 frame
            if width < 0.3 * height and meta[photo].get("box"):
                # Seen edge-on: the label is on the outer face of a rail. Go round to the side it faces
                # (image right is the bearing 90 degrees counter-clockwise of the camera's), 45 then 90 degrees.
                turn = (
                    1 if (box[0] + box[2]) / 2 > (meta[photo]["box"][0] + meta[photo]["box"][2]) / 2 else -1
                )
                sides = [(side + turn) % 8, (side + 2 * turn) % 8, side]
            for candidate in sides:
                request = parts.label_request(
                    site_object, candidate, z, camera, self.is_free, tried, keyframes
                )
                if request:
                    requests.append(request)
                    break
            if requests:
                break
        opened = assess(answer, len(job["frames"]), details=job["details"])["needs_view"]
        named = set(answer.get("missing_parts") or [])
        known = parts.parts_for(site_object)
        wanted = {p.name for p in parts.parts_needed(opened, known)} | (named & {p.name for p in known})
        if wanted:
            requests += parts.part_requests(
                site_object,
                keyframes,
                camera,
                self.is_free,
                tried,
                only=wanted,
                limit=self.max_replan_views,
                faces=2,
            )
        return requests[: self.max_replan_views]

    def replan(self, site_object, job, answer, tried):
        """One bounded round of extra part views after the first read. True if new frames were taken."""
        if (
            not self.part_views
            or not self.max_replan_views
            or not getattr(self.navigator, "moves", True)
            or not (self.camera and self.survey)
        ):
            return False
        requests = self.replan_requests(site_object, job, answer, tried)
        if not requests:
            return False
        before = {k.id for k in self.keyframes.for_object(site_object.id)}
        self.store.emit(
            "replan",
            object=site_object.id,
            views=[r.reason for r in requests],
            named=answer.get("missing_parts") or [],
        )
        pending = list(requests)
        self.collect_views(
            site_object,
            plan=lambda tried: [r for r in pending if (r.view, r.side) not in tried],
            budget=len(requests),
            tried=tried,
        )
        return {k.id for k in self.keyframes.for_object(site_object.id)} != before

    def prepare(self, site_object):
        """What the form reader is shown, loaded into memory so it can be read on another thread
        while the survey goes on: {"kind", "frames", "details", "focal", "crops", ...}, or None without
        keyframes. A ladder's photos and part crops come from `evidence.plan` (sharp, well exposed,
        most detail per part); other kinds use the keyframe store's choice."""
        fy = self.survey.calibration.fy if self.survey and self.survey.calibration else None
        if KINDS[site_object.kind].checklist == "ladder" and self.crops:
            keyframes = self.keyframes.for_object(site_object.id)
            if not keyframes:
                return None

            def load(k):
                path = self.keyframes.root / k.file
                if not path.is_file():
                    return None
                return Frame.from_file(path, name=k.id, stamp=k.stamp, pose=tuple(k.pose) if k.pose else None)

            chosen = evidence.plan(site_object, keyframes, load, self.camera_model())
            if not chosen.frames:
                return None
            self.store.emit(
                "inspecting",
                frames=[f.name for f in chosen.frames],
                object=site_object.id,
                crops=[f"{c.part}@{c.photo}" for c in chosen.crops],
                dropped=chosen.dropped,
            )
            focal = fy or self.camera_model().fy
            return {
                "kind": site_object.kind,
                "frames": chosen.frames,
                "focal": focal,
                "crops": chosen.crops,
                "details": [focal / k.distance if focal and k.distance else None for k in chosen.photos],
                "dropped": chosen.dropped,
                "photo_meta": [{"side": k.side, "distance": k.distance, "box": k.box} for k in chosen.photos],
                "evidence": [
                    {
                        "photo": c.photo,
                        "part": c.part,
                        "box": c.box,
                        "px_per_m": c.detail,
                        "range_m": c.distance,
                        "side": c.side,
                    }
                    for c in chosen.crops
                ],
            }
        chosen = self.keyframes.select(site_object)
        if not chosen:
            return None
        frames = [
            Frame.from_file(
                self.keyframes.root / k.file, name=k.id, stamp=k.stamp, pose=tuple(k.pose) if k.pose else None
            )
            for k in chosen
        ]
        self.store.emit("inspecting", frames=[f.name for f in frames], object=site_object.id)
        # Pixels per metre each frame resolves on the object: decides which rows it can support.
        fy = self.survey.calibration.fy if self.survey and self.survey.calibration else None
        return {
            "kind": site_object.kind,
            "frames": frames,
            "focal": fy,
            "details": [fy / k.distance if fy and k.distance else None for k in chosen],
        }

    def ask(self, job):
        """The vision model's answer for a prepared job. Only model calls: safe off the main thread."""
        frames, details = job["frames"], job["details"]
        if KINDS[job["kind"]].checklist == "ladder":
            if self.by_section:
                labels = None
                if self.labels:
                    from ..labels.inline import read_labels  # optional package, lazy

                    sides = [m.get("side") for m in job.get("photo_meta") or []]
                    labels = read_labels(
                        self.vlm, frames, details, sides=sides if len(sides) == len(frames) else None
                    )
                return sections.read(
                    self.vlm, frames, details, job["focal"], crops=job.get("crops"), labels=labels
                )
            return self.vlm.inspect(frames)
        return self.vlm.ask(
            checklists.prompt(job["kind"], len(frames)),
            frames,
            "checklist",
            checklists.ANSWER_SCHEMA,
            quick=False,
        )

    def finish(self, site_object, job, answer, still_missing):
        """Assess the answer, save the sheet or checklist, report it, mark the object inspected."""
        try:
            if KINDS[job["kind"]].checklist == "ladder":
                result = self._ladder(site_object, job["frames"], job["details"], answer, job)
            else:
                result = self._checklist(site_object, job["frames"], job["details"], answer)
        except (OSError, ValueError) as error:
            self.store.emit("error", stage="inspection", object=site_object.id, message=str(error))
            return site_object
        result["missing_views"] = still_missing
        result["mission"] = self.mission
        return self.objects.update(site_object.id, status="INSPECTED", result=result)

    def _ladder(self, site_object, frames, details, answer, job=None):
        inspection = assess(answer, len(frames), details=details)
        reader = answer.get("label_reader") or {}
        if reader.get("conflicts"):
            inspection["flags"].append(FLAG_LABEL_CONFLICT)
        if reader.get("unconfirmed"):
            inspection["flags"].append(FLAG_LABEL_UNCONFIRMED)
        inspection["label_reader"] = reader
        inspection["missing_parts"] = answer.get("missing_parts") or []
        inspection["observations"] = answer.get("observations") or {}
        if job:
            inspection["evidence_crops"] = job.get("evidence") or []
            inspection["dropped_frames"] = job.get("dropped") or {}
        sheet = self.store.record(
            inspection,
            frames,
            position=site_object.position,
            mission=self.mission,
            model=getattr(self.vlm, "model", None),
            ladder_id=site_object.id,
        )
        last = sheet["inspections"][-1]
        return {
            "form": "ladder",
            "status": last["result"],
            "light": last["light"],
            "open": last["needs_view"],
            "sheet": f"ladders/{sheet['id']}/sheet.json",
        }

    def _checklist(self, site_object, frames, details, answer):
        kind = site_object.kind
        result = checklists.assess(kind, answer, len(frames), details=details, verified=site_object.verified)
        folder = self.store.root / "objects" / site_object.id
        folder.mkdir(parents=True, exist_ok=True)
        for index, frame in enumerate(frames):
            frame.image.save(folder / f"photo-{index}.jpg", quality=88)
        for row_id, row in result["rows"].items():
            row["evidence"] = None
            if row["photo"] is None:
                continue
            row["evidence"] = f"photo-{row['photo']}.jpg"
            if row["box"]:
                colour = LIGHT_COLOURS["red" if row["answer"] == checklists.NO else "green"]
                row["evidence"] = f"beleg-{row_id}.jpg"
                evidence_crop(frames[row["photo"]].image, row["box"], colour).save(
                    folder / row["evidence"], quality=88
                )
        result.update(object=site_object.id, position=site_object.position, mission=self.mission)
        (folder / "checklist.json").write_text(json.dumps(result, ensure_ascii=False, indent=1))
        self.store.emit(
            "checklist",
            object=site_object.id,
            object_kind=kind,
            status=result["status"],
            open=result["open"],
            position=site_object.position,
        )
        return {
            "form": kind,
            "status": result["status"],
            "open": result["open"],
            "sheet": f"objects/{site_object.id}/checklist.json",
        }
