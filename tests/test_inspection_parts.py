"""Part views, part crops, frame quality, the label reader in the form reader. No model, no network."""

import math
import unittest

try:
    import numpy as np
    from PIL import Image, ImageFilter
except ImportError:  # pragma: no cover
    raise unittest.SkipTest("numpy and Pillow are needed")

from ultron.labels import fuse
from ultron.labels.inline import candidates, merge, read_labels, trusted
from ultron.pipeline import evidence, parts
from ultron.pipeline.coverage import missing_views
from ultron.pipeline.types import Keyframe, SiteObject
from ultron.protocol import assess, form, sections
from ultron.protocol.crops import Crop, job_images, source_detail, to_photo
from ultron.protocol.frames import Frame

CAMERA = parts.Camera()


def a_frame(position=(5.0, 5.0), along_x=True, height=2.0, lying=False):
    """A ladder whose footprint is 1.2 m long and 0.5 m wide (an open A-frame), in 0.1 m cells."""
    cells = {}
    long, short = (6, 2) if not lying else (17, 2)
    for a in range(-long, long):
        for b in range(-short, short + 1):
            i, j = (a, b) if along_x else (b, a)
            cells[f"{int(position[0] / 0.1) + i},{int(position[1] / 0.1) + j}"] = 3
    zband = [-CAMERA.height, (0.12 if lying else height) - CAMERA.height]
    return SiteObject("LAD-001", "ladder", list(position), sightings=5, cells=cells, zband=zband)


def keyframe(side, distance, box=(300, 0, 700, 1000), name="KF-00001"):
    return Keyframe(
        name, "LAD-001", f"keyframes/{name}.jpg", 0.0, list(box), None, distance, side, 500.0, 0.9
    )


def noise(size=(1280, 720), seed=0, level=None):
    pixels = np.random.default_rng(seed).integers(60, 200, (size[1], size[0], 3), dtype=np.uint8)
    if level is not None:
        pixels[:] = level
    return Image.fromarray(pixels)


class CameraGeometryTest(unittest.TestCase):
    def test_feet_on_the_floor_fit_only_from_far_enough_and_cannot_reach_condition_detail(self):
        feet = parts.STANDING[0]
        distance, detail = parts.plan_range(feet, CAMERA)
        self.assertAlmostEqual(distance, 1.73, delta=0.05)  # the floor enters the frame from here
        self.assertLess(detail, form.CONDITION)  # ~340 px/m: wear on a foot cap is out of reach
        self.assertEqual(parts.ceiling(feet, CAMERA), {"5.1": True, "5.2": False})

    def test_the_middle_band_is_planned_close_enough_for_condition_rows(self):
        middle = parts.STANDING[2]
        distance, detail = parts.plan_range(middle, CAMERA)
        self.assertLess(distance, 0.8)
        self.assertGreaterEqual(detail, form.CONDITION)
        self.assertTrue(parts.frame_sees(middle, CAMERA, distance))
        self.assertFalse(parts.frame_sees(parts.STANDING[0], CAMERA, distance))  # feet below the frame there

    def test_a_short_ladder_has_no_top_band_and_a_lying_one_is_one_part(self):
        self.assertEqual([p.name for p in parts.parts_for(a_frame(height=1.0))], ["feet", "lower", "middle"])
        self.assertEqual([p.name for p in parts.parts_for(a_frame(lying=True))], ["lying"])


class PartViewTest(unittest.TestCase):
    def test_the_broad_side_is_asked_first_with_the_middle_band_first(self):
        ladder = a_frame(along_x=True)  # spread along x: rungs face +-x
        self.assertEqual(sorted(parts.face_sides(ladder)), [0, 4])
        requests = parts.part_requests(ladder, [keyframe(2, 3.0)], CAMERA, limit=8)
        self.assertEqual(requests[0].view, "part:middle")
        self.assertIn(requests[0].side, (0, 4))
        # the camera, 0.34 m ahead of the base, ends up ~0.77 m from the near face (0.65 m from the centre)
        stand = math.dist((requests[0].x, requests[0].y), ladder.position)
        self.assertAlmostEqual(stand, 0.77 + 0.65 + parts.CAMERA_FORWARD, delta=0.1)
        self.assertAlmostEqual(abs(requests[0].yaw), 0.0 if requests[0].side == 4 else math.pi, delta=0.05)

    def test_blocked_faces_fall_back_to_45_degrees_and_tried_views_are_not_asked_again(self):
        ladder = a_frame(along_x=True)
        blocked = parts.part_requests(
            ladder, [keyframe(2, 3.0)], CAMERA, is_free=lambda x, y: abs(y - 5.0) > 0.3, only={"middle"}
        )
        self.assertTrue(blocked and blocked[0].side in (1, 3, 5, 7))
        again = parts.part_requests(
            ladder, [keyframe(2, 3.0)], CAMERA, only={"middle"}, exclude={("part:middle", s) for s in (0, 4)}
        )
        self.assertTrue(again and again[0].side not in (0, 4))

    def test_a_part_a_keyframe_already_shows_is_not_asked_again_and_the_replan_asks_the_other_face(self):
        ladder = a_frame(along_x=True)
        middle_distance, _ = parts.plan_range(parts.STANDING[2], CAMERA)
        seen = [keyframe(0, middle_distance)]
        self.assertFalse(parts.part_requests(ladder, seen, CAMERA, only={"middle"}))
        other = parts.part_requests(ladder, seen, CAMERA, only={"middle"}, faces=2)
        self.assertEqual([r.side for r in other], [4])

    def test_requests_are_bounded_and_need_a_position(self):
        ladder = a_frame()
        self.assertLessEqual(len(parts.part_requests(ladder, [keyframe(2, 3.0)], CAMERA, limit=2)), 2)
        ladder.position = None
        self.assertEqual(parts.part_requests(ladder, [keyframe(2, 3.0)], CAMERA), [])

    def test_a_lying_ladder_is_seen_across_its_length(self):
        ladder = a_frame(along_x=True, lying=True)
        requests = parts.part_requests(ladder, [keyframe(0, 3.0)], CAMERA)
        self.assertEqual([(r.view, r.side in (2, 6)) for r in requests], [("part:lying", True)])

    def test_missing_views_adds_part_views_only_for_a_ladder_it_can_get_near(self):
        ladder = a_frame()
        self.assertFalse([r for r in missing_views(ladder, [keyframe(2, 3.0)]) if r.view.startswith("part:")])
        views = missing_views(ladder, [keyframe(2, 3.0)], part_views=True)
        self.assertTrue(any(r.view.startswith("part:") for r in views))
        self.assertLessEqual(sum(r.view.startswith("part:") for r in views), parts.MAX_PART_VIEWS)
        self.assertFalse(
            [
                r
                for r in missing_views(ladder, [keyframe(2, 3.0)], part_views=False)
                if r.view.startswith("part:")
            ]
        )
        # nothing standable within close range on any side (behind a no-cross line): no close-ups
        far_only = lambda x, y: math.dist((x, y), ladder.position) > 3.0  # noqa: E731
        self.assertFalse(
            [
                r
                for r in missing_views(ladder, [keyframe(2, 3.0)], far_only, part_views=True)
                if r.view.startswith("part:")
            ]
        )


class FrameQualityTest(unittest.TestCase):
    def test_blur_and_bad_exposure_are_told_apart_from_a_good_frame(self):
        from PIL import ImageDraw

        def room():  # smooth walls, no pixel noise (like a render)
            ramp = np.linspace(70, 180, 1280, dtype=np.float32)[None, :, None].repeat(720, 0).repeat(3, 2)
            return Image.fromarray(ramp.astype(np.uint8))

        scene = room()
        draw = ImageDraw.Draw(scene)
        for x in range(300, 1000, 90):  # rungs and rails: edges at every scale
            draw.rectangle([x, 80, x + 12, 650], fill=(20, 20, 20))
            draw.rectangle([250, x - 200, 1050, x - 190], fill=(230, 230, 230))
        box = [200, 100, 800, 900]
        good = evidence.frame_quality(scene, box)
        canvas = room()
        canvas.paste(scene.resize((640, 360), Image.LANCZOS), (320, 180))  # the same ladder from twice as far
        far = evidence.frame_quality(canvas, [250, 250, 750, 750])
        blurred = evidence.frame_quality(scene.filter(ImageFilter.BoxBlur(2)), box)
        smeared = evidence.frame_quality(room(), box)  # nothing in focus at all
        dark = evidence.frame_quality(noise(level=10), box)
        self.assertTrue(good.usable and far.usable)
        self.assertFalse(smeared.usable)
        self.assertEqual((dark.usable, dark.reason), (False, "too dark"))
        dropped = evidence.drop_blurred({"good": good, "blurred": blurred, "far": far})
        self.assertNotIn("far", dropped)  # a coarser sharp frame is not taken for a blurred one
        self.assertTrue(not blurred.usable or "motion blur" in dropped.get("blurred", ""))
        self.assertLess(blurred.focus, evidence.BLUR_SHARE * good.focus)

    def test_viewing_along_the_rungs_counts_less(self):
        self.assertEqual(evidence.angle_factor(0, [0, 4]), 1.0)
        self.assertAlmostEqual(evidence.angle_factor(2, [0, 4]), 0.3)
        self.assertEqual(evidence.angle_factor(3, []), 1.0)


class CropTest(unittest.TestCase):
    def frames(self):
        middle_distance, _ = parts.plan_range(parts.STANDING[2], CAMERA)
        keyframes = [
            keyframe(4, 2.5, (350, 60, 650, 980), "KF-00001"),
            keyframe(4, middle_distance, (150, 0, 850, 1000), "KF-00002"),
            keyframe(5, 1.8, (300, 0, 700, 1000), "KF-00003"),
            keyframe(3, 1.0, (200, 0, 800, 1000), "KF-00004"),
        ]
        images = {
            "KF-00001": noise(seed=1),
            "KF-00002": noise(seed=2),
            "KF-00003": noise(seed=3),
            "KF-00004": noise(seed=4).filter(ImageFilter.GaussianBlur(8)),
        }  # motion blurred
        return keyframes, images

    def test_crops_are_cut_at_native_resolution_from_sharp_frames_with_camera_detail(self):
        keyframes, images = self.frames()
        plan = evidence.plan(
            a_frame(along_x=True), keyframes, lambda k: Frame(images[k.id], name=k.id), CAMERA
        )
        self.assertIn("KF-00004", plan.dropped)  # blurred: not used
        self.assertEqual(plan.photos[0].id, "KF-00001")  # the whole ladder in view leads
        by_part = {}
        for crop in plan.crops:
            by_part.setdefault(crop.part, crop)  # the best crop of each part comes first
        self.assertIn("middle", by_part)
        middle = by_part["middle"]
        self.assertEqual(plan.photos[middle.photo].id, "KF-00002")  # the close view gives the middle band
        self.assertGreaterEqual(middle.detail, form.CONDITION)
        x0, y0, x1, y1 = evidence.pixel_box(middle.box, (1280, 720))
        self.assertLessEqual(abs(middle.image.width - (x1 - x0)), 2)  # native pixels, not resampled
        self.assertGreater(max(middle.view().size), max(middle.image.size) - 1)
        feet = by_part["feet"]
        self.assertLess(feet.detail, form.CONDITION)

    def test_a_box_in_a_crop_maps_back_to_its_photo(self):
        crop = Crop(2, "feet", [200, 600, 600, 1000], noise((40, 40)), 340, 1.7)
        self.assertEqual(to_photo((2, crop.box, crop), [0, 0, 1000, 1000]), (2, [200, 600, 600, 1000]))
        self.assertEqual(to_photo((2, crop.box, crop), [500, 500, 1000, 1000]), (2, [400, 800, 600, 1000]))
        self.assertEqual(source_detail((2, crop.box, crop), 900.0), 340)
        self.assertEqual(source_detail((0, None, 0.5), 800.0), 400.0)  # the downscaled overview resolves less


class SectionCropTest(unittest.TestCase):
    class Vlm:
        def __init__(self, cite=1, box=(0, 0, 1000, 1000), state="OK"):
            self.calls, self.cite, self.box, self.state = [], cite, box, state

        def ask(self, prompt, frames, name, schema, quick=True):
            self.calls.append((name, len(frames), prompt))
            if name == "identity":
                return {
                    "aufstiegsart": "Stehleiter",
                    "werkstoff": "Aluminium",
                    "anzahl_sprossen": None,
                    "leiterlaenge": None,
                    "hersteller": "LW",
                    "artikel_typ_nummer": None,
                    "inventar_nummer": None,
                    "plakette": {
                        "present": True,
                        "next_month": 3,
                        "next_year": 2026,
                        "text": "26",
                        "image": None,
                        "box": None,
                    },
                }
            keys = schema["properties"]["criteria"]["items"]["properties"]["key"]["enum"]
            return {
                "observations": [{"image": self.cite, "shows": "two rails, five rungs"}],
                "criteria": [
                    {
                        "key": k,
                        "state": self.state,
                        "severity": "none",
                        "seen": "straight rail",
                        "reason": "sichtbar",
                        "image": self.cite,
                        "box": list(self.box) if self.box else None,
                        "confidence": 0.9,
                    }
                    for k in keys
                ],
                "missing_parts": ["feet"],
            }

    def setUp(self):
        self.frames = [Frame(noise(seed=s), name=f"p{s}") for s in range(2)]
        self.crops = [
            Crop(1, "middle", [100, 0, 900, 900], noise((800, 650)), 840, 0.77),
            Crop(0, "feet", [300, 700, 700, 1000], noise((500, 210)), 340, 1.73),
        ]

    def test_each_section_sees_the_overview_and_its_own_parts_and_citations_go_back_to_photos(self):
        vlm = self.Vlm(cite=0)
        answer = sections.read(vlm, self.frames, [300.0, 840.0], 643.6, crops=self.crops)
        names = [c[0] for c in vlm.calls]
        self.assertEqual(names, [f"section-{n}" for n in range(1, 8)] + ["identity"])
        rails = vlm.calls[0][2]
        self.assertIn("Image 0: close crop of the ladder's middle band (photo 1)", rails)
        self.assertIn("Image 1: overview of the whole ladder (photo 0)", rails)  # crops lead, overview last
        self.assertIn("1. observations", rails)
        feet = vlm.calls[4][2]
        self.assertIn("feet band (photo 0)", feet)
        self.assertNotIn("middle band", feet)
        by_id = {c["id"]: c for c in answer["criteria"]}
        self.assertEqual(
            (by_id["1.2"]["status"], by_id["1.2"]["image"], by_id["1.2"]["box"]),
            (form.OK, 1, [100, 0, 900, 900]),
        )  # crop 0 is photo 1's middle band
        self.assertEqual(by_id["1.3"]["status"], form.NOT_VISIBLE)  # burrs need 2000 px/m: refused
        self.assertEqual(by_id["5.2"]["status"], form.NOT_VISIBLE)  # foot wear from 340 px/m: refused
        self.assertEqual(by_id["5.1"]["status"], form.OK)  # a foot there or not: 150 px/m is enough
        self.assertIn("[Bild 0: straight rail]", by_id["1.2"]["remark"])
        self.assertEqual(answer["missing_parts"], ["feet"])

    def test_an_ok_without_a_box_or_only_from_the_overview_is_not_taken(self):
        answer = sections.read(
            self.Vlm(cite=0, box=None), self.frames, [300.0, 840.0], 643.6, crops=self.crops
        )
        self.assertEqual({c["status"] for c in answer["criteria"]}, {form.NOT_VISIBLE})
        # section 3 is shown the middle crop and the overview: citing the overview (image 1) is refused
        answer = sections.read(self.Vlm(cite=1), self.frames, [300.0, 840.0], 643.6, crops=self.crops)
        by_id = {c["id"]: c for c in answer["criteria"]}
        self.assertEqual(by_id["1.1"]["status"], form.NOT_VISIBLE)
        self.assertIn("Übersicht", by_id["1.1"]["remark"])

    def test_the_overview_is_downscaled_and_counts_at_its_sent_resolution(self):
        images, captions, sources = job_images(self.crops, self.frames, 0, None, 5)
        self.assertEqual(max(images[-1].image.size), 1024)
        self.assertAlmostEqual(source_detail(sources[-1], 300.0), 300.0 * 0.8)
        self.assertEqual(len(images), 3)


class LabelFusionTest(unittest.TestCase):
    def page1(self, **changes):
        base = {
            "inventar_nr": None,
            "hersteller": "LW-Leitern",
            "artikel_typ_nr": "85294",
            "aufstiegsart": None,
            "anzahl_stufen": 6,
            "leiterlaenge_m": None,
            "naechste_pruefung_mm_yyyy": "03/2026",
            "plakette_status": fuse.EXPIRED,
            "flags": [],
            "evidence": {
                "plakette": {"photo": 1, "box": [400, 300, 500, 400], "literal_text": "26, 3 punched"},
                "hersteller": {"method": "vlm", "photo": 1},
            },
        }
        base.update(changes)
        return base

    def test_the_reader_stands_the_model_fills_gaps_and_disagreements_are_flagged(self):
        ladder, plakette, conflicts, provenance = merge(
            self.page1(),
            {
                "hersteller": "LW Leitern",
                "artikel_typ_nummer": "85249",
                "werkstoff": "Aluminium",
                "inventar_nummer": "Nr. 4",
                "anzahl_sprossen": None,
            },
            {"present": True, "next_month": 4, "next_year": 2026},
        )
        self.assertEqual(ladder["hersteller"], "LW-Leitern")  # same text, no conflict
        self.assertEqual(ladder["artikel_typ_nummer"], "85294")  # the reader's
        self.assertEqual(ladder["inventar_nummer"], "Nr. 4")  # the reader had none: the model's
        self.assertEqual(ladder["anzahl_sprossen"], 6)
        self.assertEqual(provenance["inventar_nummer"], "model")
        self.assertTrue(provenance["artikel_typ_nummer"].startswith("label_reader"))
        self.assertEqual({c["field"] for c in conflicts}, {"artikel_typ_nummer", "plakette"})
        self.assertEqual((plakette["next_month"], plakette["next_year"], plakette["image"]), (3, 2026, 1))

    def test_a_label_read_from_too_far_or_edge_on_does_not_stand(self):
        model = {"hersteller": "LW Leitern", "artikel_typ_nummer": "85249", "aufstiegsart": "Stehleiter"}
        ladder, plakette, conflicts, provenance = merge(
            self.page1(), dict(model), {"present": False}, trusted=False
        )
        self.assertEqual(ladder, model)  # nothing overridden, nothing filled
        self.assertEqual(plakette, {"present": False})
        self.assertEqual({c["field"] for c in conflicts}, {"artikel_typ_nummer"})
        self.assertEqual(conflicts[0]["kept"], "model")
        self.assertEqual(set(provenance.values()), {"model"})
        sources = [{"photo": 1, "cls": "type_instruction_label", "box": [500, 300, 520, 700]}]
        self.assertFalse(trusted(sources, [300.0, 860.0]))  # 860 px/m: below READING
        self.assertTrue(trusted(sources, [300.0, 1600.0]))
        self.assertFalse(trusted(sources, [300.0, None]))  # unknown range: not trusted either
        self.assertFalse(trusted(sources, None))

    def test_text_values_and_the_sticker_date_need_an_image_and_a_box(self):
        reading = {
            "fields": {
                "hersteller": {"value": "Layher", "confidence": 0.9, "image": 0},
                "artikel_typ_nr": {"value": "34937", "confidence": 0.9, "image": 0},
                "leiterlaenge_m": {"value": "3,75", "confidence": 0.9, "image": 0, "box": [10, 10, 300, 90]},
                "inventar_nr": {"value": "Nr. 1", "confidence": 0.9, "image": 5, "box": [10, 10, 300, 90]},
            },
            "plakette": {
                "kind": "round_sticker",
                "marked": True,
                "month": 3,
                "year": 2027,
                "legible": True,
                "damaged": False,
                "confidence": 0.9,
                "literal_text": "27",
                "image": 0,
                "box": None,
            },
        }
        sources = [{"photo": 0, "cls": "type_instruction_label", "box": [100, 100, 400, 500]}]
        page = fuse.fuse(reading, [], sources, True, (2026, 11))
        self.assertEqual(page["hersteller"], "Layher")  # a name: no box needed
        self.assertIsNone(page["artikel_typ_nr"])  # no box: dropped
        self.assertEqual(page["leiterlaenge_m"], "3,75")
        self.assertIsNone(page["inventar_nr"])  # image 5 was never shown
        self.assertEqual((page["plakette_status"], page["naechste_pruefung_mm_yyyy"]), (fuse.ILLEGIBLE, None))
        self.assertIn("NOT_LOCATED:artikel_typ_nr", page["flags"])
        self.assertIn("NOT_LOCATED:plakette", page["flags"])
        self.assertEqual(page["evidence"]["artikel_typ_nr"]["dropped"], "34937")

    def test_a_reader_with_unknown_detail_is_listed_for_review_not_taken(self):
        frames = [Frame(noise(seed=s), name=f"p{s}") for s in range(2)]
        page1 = self.page1(aufstiegsart="Schiebeleiter")
        for labels in ({"page1": page1, "sources": [], "trusted": False}, {"page1": page1, "sources": []}):
            answer = sections.read(SectionCropTest.Vlm(cite=0), frames, None, None, labels=labels)
            self.assertEqual(answer["ladder"]["aufstiegsart"], "Stehleiter")  # the model's, not the reader's
            self.assertEqual(answer["ladder"]["hersteller"], "LW")
            reader = answer["label_reader"]
            self.assertFalse(reader["trusted"])
            self.assertTrue(reader["needs_manual_review"])
            self.assertEqual(reader["unconfirmed"]["artikel_typ_nr"], "85294")
        answer = sections.read(
            SectionCropTest.Vlm(cite=0),
            frames,
            None,
            None,
            labels={"page1": page1, "sources": [], "trusted": True},
        )
        self.assertEqual(answer["ladder"]["artikel_typ_nummer"], "85294")

    def test_an_unreadable_sticker_stays_unread_whatever_the_model_claims(self):
        _, plakette, conflicts, _ = merge(
            self.page1(naechste_pruefung_mm_yyyy=None, plakette_status=fuse.ILLEGIBLE),
            {},
            {"present": True, "next_month": 8, "next_year": 2027},
        )
        self.assertEqual((plakette["present"], plakette["next_year"]), (True, None))
        self.assertEqual(conflicts[0]["field"], "plakette")

    def test_without_a_label_in_view_or_without_the_reader_the_model_counts(self):
        model = {"present": True, "next_month": 8, "next_year": 2027, "image": 0, "box": [1, 1, 50, 50]}
        no_label = self.page1(
            hersteller=None,
            artikel_typ_nr=None,
            anzahl_stufen=None,
            naechste_pruefung_mm_yyyy=None,
            plakette_status=fuse.ILLEGIBLE,
            flags=[fuse.FLAG_NO_LABEL],
        )
        for page1 in (no_label, None):
            _, plakette, conflicts, _ = merge(page1, {"hersteller": "X"}, dict(model))
            self.assertEqual((plakette["next_year"], conflicts), (2027, []))

    def test_only_close_frames_are_searched_and_sources_point_at_frames(self):
        self.assertEqual(candidates([200.0, 900.0, 600.0, None], 4), [1, 2, 3])
        # with the photos' sides, the --objectmap rule: the closest of each side before a second of one side
        self.assertEqual(candidates([900.0, 800.0, 600.0, 700.0], 4, 3, sides=[0, 0, 2, 4]), [0, 3, 2])
        self.assertIsNone(read_labels(None, [Frame(noise())], [200.0]))

        class Vlm:
            def ask(self, prompt, frames, name, schema, quick=True):
                if name == "locate":
                    return {
                        "detections": [
                            {
                                "cls": "type_instruction_label",
                                "box": [400, 200, 600, 800],
                                "confidence": 0.9,
                                "note": "",
                            }
                        ]
                    }
                return {
                    "fields": {"hersteller": {"value": "LW-Leitern", "confidence": 0.9, "image": 0}},
                    "plakette": {
                        "kind": "none_seen",
                        "marked": False,
                        "month": None,
                        "year": None,
                        "legible": False,
                        "damaged": False,
                        "confidence": 0,
                        "literal_text": "",
                        "image": None,
                    },
                    "endkontrolle_seen": False,
                    "notes": "",
                }

        frames = [Frame(noise((640, 480), seed=s), name=f"p{s}") for s in range(2)]
        result = read_labels(Vlm(), frames, [200.0, 900.0], today=(2026, 11))
        self.assertEqual(result["searched"], [1])
        self.assertEqual(result["sources"][0]["photo"], 1)
        self.assertEqual(result["page1"]["hersteller"], "LW-Leitern")
        self.assertEqual(result["page1"]["evidence"]["hersteller"]["photo"], 1)
        # 900 px/m is below READING: the reading is flagged for review, and `merge` will not let it stand
        self.assertFalse(result["trusted"])
        self.assertIn("LABEL_DETAIL_UNKNOWN_OR_TOO_COARSE", result["page1"]["flags"])
        self.assertTrue(result["page1"]["needs_manual_review"])


if __name__ == "__main__":
    unittest.main()


class ReplanTest(unittest.TestCase):
    def test_open_rows_and_named_parts_become_bounded_views_of_both_faces(self):
        from ultron.pipeline.inspection import Inspection

        ladder = a_frame(along_x=True)
        middle_distance, _ = parts.plan_range(parts.STANDING[2], CAMERA)
        frames = [keyframe(0, middle_distance), keyframe(0, 1.8, name="KF-00002")]

        class Keyframes:
            def for_object(self, object_id):
                return frames

        inspection = Inspection(None, Keyframes(), None, None, optics=CAMERA, max_replan_views=3)
        answer = {
            "criteria": [
                {"id": "1.2", "status": form.OK, "image": 0, "box": [1, 1, 500, 500], "confidence": 0.9}
            ],
            "missing_parts": ["feet", "wheels"],
            "ladder": {},
        }
        job = {"frames": [None, None], "details": [840.0, 350.0]}
        requests = inspection.replan_requests(ladder, job, answer)
        self.assertLessEqual(len(requests), 3)
        self.assertTrue(requests)
        self.assertTrue(all(r.view.startswith("part:") for r in requests))
        self.assertIn(
            ("part:middle", 4), {(r.view, r.side) for r in requests}
        )  # the other face of the middle band
        none = inspection.replan_requests(
            ladder,
            job,
            answer,
            tried={(r.view, r.side) for r in requests}
            | {(f"part:{p}", s) for p in ("feet", "lower", "middle", "upper", "top") for s in range(8)},
        )
        self.assertEqual(none, [])


class LabelViewTest(unittest.TestCase):
    def test_a_label_near_camera_height_gets_a_reading_view_and_a_high_one_none(self):
        ladder = a_frame()
        request = parts.label_request(ladder, 4, 0.75, CAMERA)
        self.assertEqual(request.view, "part:label")
        reach = math.dist((request.x, request.y), ladder.position) - parts.extent(ladder, 4) - CAMERA.forward
        self.assertGreaterEqual(CAMERA.detail(0.75, reach), form.READING)
        self.assertIsNone(
            parts.label_request(ladder, 4, 1.4, CAMERA)
        )  # 0.5 m above the lens: never 1500 px/m
        self.assertIsNone(parts.label_request(ladder, 4, 0.75, CAMERA, keyframes=[keyframe(4, 0.38)]))
        row = CAMERA.row(0.75, 1.2)
        self.assertAlmostEqual(parts.height_in_frame(CAMERA, 1.2, row), 0.75, places=3)

    def test_an_ok_cited_from_a_crop_of_another_part_is_refused(self):
        frames = [Frame(noise(seed=s), name=f"p{s}") for s in range(2)]
        lower = Crop(
            1, "lower", [100, 300, 900, 1000], noise((800, 400)), 900, 0.6, rows=parts.STANDING[1].criteria
        )
        answer = sections.read(SectionCropTest.Vlm(cite=0), frames, [300.0, 900.0], 643.6, crops=[lower])
        by_id = {c["id"]: c for c in answer["criteria"]}
        self.assertEqual(by_id["1.2"]["status"], form.OK)  # rails: the lower band shows them
        self.assertEqual(by_id["5.1"]["status"], form.NOT_VISIBLE)  # feet: not in the lower crop
        self.assertIn("zeigt dieses Teil nicht", by_id["5.1"]["remark"])

    def test_a_defect_not_pinned_to_its_part_is_unknown_and_one_from_too_far_a_suspicion(self):
        frames = [Frame(noise(seed=s), name=f"p{s}") for s in range(2)]
        lower = Crop(
            1, "lower", [100, 300, 900, 1000], noise((800, 400)), 900, 0.6, rows=parts.STANDING[1].criteria
        )

        def judged(crop, cite=0, box=(100, 100, 900, 900), state="DEFECT", details=(300.0, 900.0)):
            vlm = SectionCropTest.Vlm(cite=cite, box=box)
            vlm.state = state
            return {
                c["id"]: c for c in sections.read(vlm, frames, list(details), 643.6, crops=[crop])["criteria"]
            }

        got = judged(lower)
        self.assertEqual((got["1.2"]["status"], got["1.2"]["confidence"]), (form.DEFECT, 0.9))  # its own crop
        self.assertEqual(got["5.1"]["status"], form.NOT_VISIBLE)  # feet: not shown
        self.assertIn("nicht belegt", got["5.1"]["remark"])
        self.assertEqual(judged(lower, cite=1)["1.2"]["status"], form.NOT_VISIBLE)  # the overview
        # no box, or a point: neither an OK nor a defect is taken; a box past the image edge is clamped
        for box in (None, [0, 0, 0, 0]):
            self.assertEqual(judged(lower, box=box)["1.2"]["status"], form.NOT_VISIBLE)
            self.assertEqual(judged(lower, box=box, state="OK")["1.2"]["status"], form.NOT_VISIBLE)
        wide = judged(lower, box=[0, 0, 2000, 1400], state="OK")["1.2"]
        self.assertEqual((wide["status"], wide["box"]), (form.OK, lower.box))  # the whole crop, not beyond
        # a wear defect (CONDITION, 800 px/m) from a crop at 400 px/m is a suspicion; a bent rail (SHAPE) stands
        coarse = Crop(
            1, "lower", [100, 300, 900, 1000], noise((800, 400)), 400, 1.6, rows=parts.STANDING[1].criteria
        )
        got = judged(coarse, details=(300.0, 400.0))
        self.assertEqual(
            (got["1.4"]["status"], got["1.4"]["confidence"], got["1.1"]["confidence"]),
            (form.DEFECT, 0.0, 0.9),
        )
        # a spreader defect depends on the ladder's type, read from shape: a suspicion, however well pinned
        self.assertEqual((got["3.1"]["status"], got["3.1"]["confidence"]), (form.DEFECT, 0.0))
        self.assertIn("Leitertyp", got["3.1"]["remark"])
        # assess turns that zero-confidence defect into a suspicion for a person (amber), not a red verdict
        sheet = assess.assess(
            {"ladder": {"aufstiegsart": "Stehleiter", "werkstoff": "Aluminium"}, "criteria": [got["1.4"]]},
            photo_count=2,
        )
        self.assertEqual(
            (sheet["criteria"]["1.4"]["status"], sheet["criteria"]["1.4"]["suspected"]),
            (form.HUMAN_CHECK, True),
        )


class ApplicabilityTest(unittest.TestCase):
    def test_the_model_cannot_declare_the_spreader_rows_not_applicable(self):
        class Vlm(SectionCropTest.Vlm):
            def ask(self, prompt, frames, name, schema, quick=True):
                answer = super().ask(prompt, frames, name, schema, quick)
                for item in answer.get("criteria", []):
                    item.update(state="N_A", image=None, box=None)
                return answer

        frames = [Frame(noise(seed=s), name=f"p{s}") for s in range(2)]
        answer = sections.read(Vlm(), frames, [300.0, 840.0], 643.6)
        by_id = {c["id"]: c for c in answer["criteria"]}
        self.assertEqual(by_id["3.1"]["status"], form.NOT_VISIBLE)  # type decides, in assess
        self.assertEqual(
            by_id["6.1"]["status"], form.NOT_APPLICABLE
        )  # no accessory fitted: the model may say so
