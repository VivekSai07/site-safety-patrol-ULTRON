"""Patrol history (pipeline/history.py), questions to the memory (pipeline/recall.py) and the Ask tab's routes."""

import tempfile
import unittest
from pathlib import Path

from tests.test_pipeline import CALIBRATION, SeesEverything, facing, frame
from ultron.pipeline import history, recall
from ultron.pipeline.history import PatrolHistory
from ultron.pipeline.keyframes import KeyframeStore
from ultron.pipeline.objects import ObjectMap
from ultron.pipeline.survey import Survey
from ultron.protocol.store import Store

try:
    from fastapi.testclient import TestClient

    from ultron.dashboard.app import create_app

    HAVE_DASHBOARD = True
except ImportError:
    HAVE_DASHBOARD = False

EXTINGUISHER, KIT = (2.0, 0.0), (0.0, 3.0)
FIRE = "Is the site safe against fire?"
INJURY = "Are there safety measures for worker injuries?"


class Patrols(unittest.TestCase):
    """Two patrols on one object map: the first finds an extinguisher, the second the extinguisher
    again and a first-aid kit someone put up since."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.patrol("P1", [("fire_extinguisher", EXTINGUISHER)])
        self.patrol("P2", [("fire_extinguisher", EXTINGUISHER), ("first_aid_kit", KIT)])
        self.memory = recall.Memory([self.root])

    def patrol(self, mission, things):
        store = Store(self.root)
        survey = Survey(
            SeesEverything(), ObjectMap(self.root), KeyframeStore(self.root), store, CALIBRATION, interval=0
        )
        record = PatrolHistory(store, survey.objects, survey.keyframes, mission, site="yard", survey=survey)
        for kind, target in things:
            for side in (0, 1, 2, 3):
                survey.feed(frame(f"{kind}-{mission}-{side}", facing(target, side, 2.0), side, depth=2.0))
        survey.tidy()
        return record.close()


class HistoryTest(Patrols):
    def test_each_patrol_is_one_line_with_what_it_made_of_each_object(self):
        rows = history.read(self.root)
        self.assertEqual([1, 2], [r["seq"] for r in rows])
        self.assertEqual(["P1", "P2"], [r["patrol"] for r in rows])
        first = {o["kind"]: o for o in rows[0]["objects"]}
        second = {o["kind"]: o for o in rows[1]["objects"]}
        self.assertEqual("new", first["fire_extinguisher"]["state"])
        self.assertEqual("seen", second["fire_extinguisher"]["state"])
        self.assertEqual("new", second["first_aid_kit"]["state"])
        self.assertTrue(second["first_aid_kit"]["keyframes"])  # its photos are named
        self.assertGreater(rows[1]["frames"], 0)
        self.assertGreater(len(rows[1]["path"]), 1)  # where the robot walked

    def test_a_second_process_of_the_same_patrol_adds_to_its_line(self):
        store = Store(self.root)
        survey = Survey(
            SeesEverything(), ObjectMap(self.root), KeyframeStore(self.root), store, CALIBRATION, interval=0
        )
        PatrolHistory(
            store, survey.objects, survey.keyframes, "P2", site="yard", survey=survey
        ).close()  # inspect stage
        rows = history.read(self.root)
        self.assertEqual(2, len(rows))
        self.assertEqual("new", {o["kind"]: o for o in rows[1]["objects"]}["first_aid_kit"]["state"])


class LiveTest(Patrols):
    def test_a_running_patrol_is_answered_from_before_it_ends(self):
        store = Store(self.root)
        survey = Survey(
            SeesEverything(), ObjectMap(self.root), KeyframeStore(self.root), store, CALIBRATION, interval=0
        )
        record = PatrolHistory(store, survey.objects, survey.keyframes, "P3", site="yard", survey=survey)
        for side in (0, 1, 2, 3):
            survey.feed(frame(f"fire_hydrant-P3-{side}", facing((4.0, 4.0), side, 2.0), side, depth=2.0))
        self.assertTrue((self.root / "history-live.json").is_file())
        answer = recall.ask(recall.Memory([self.root]), FIRE)
        hydrant = next(o for o in answer["evidence"] if o["kind"] == "fire_hydrant")
        self.assertEqual("P3", hydrant["first_patrol"]["patrol"])
        self.assertEqual("new", hydrant["latest_patrol_state"])
        self.assertTrue(answer["patrols"][-1]["patrol"] == "P3")
        record.close()
        self.assertFalse((self.root / "history-live.json").exists())
        self.assertEqual(["P1", "P2", "P3"], [r["patrol"] for r in history.read(self.root, live=True)])


class StatesTest(Patrols):
    def test_an_object_gone_from_its_place_is_not_counted_as_found(self):
        ObjectMap(self.root).update("FEX-001", status="MOVED")
        answer = recall.ask(recall.Memory([self.root]), FIRE)
        self.assertEqual("not_covered", answer["coverage"])
        self.assertIn("fire_extinguisher", answer["not_found"])
        self.assertTrue(
            any("Gone from its place" in p["text"] for p in answer["points"] if p["objects"] == ["FEX-001"])
        )
        self.assertIn("FEX-001", answer["answer"])

    def test_found_with_an_open_checklist_row_is_open_not_covered(self):
        answer = recall.ask(self.memory, INJURY)  # the kit was found and nothing about it is open
        self.assertEqual("covered", answer["coverage"])
        ObjectMap(self.root).update(
            "AID-001", result={"sheet": "objects/AID-001/checklist.json", "status": "OFFEN", "open": ["EH-1"]}
        )
        answer = recall.ask(recall.Memory([self.root]), INJURY)
        self.assertEqual("open", answer["coverage"])
        self.assertIn("open", answer["answer"])

    def test_weak_or_rejected_sightings_are_said_as_candidates(self):
        objects = ObjectMap(self.root)
        objects.update("AID-001", status="REJECTED")
        answer = recall.ask(recall.Memory([self.root]), INJURY)
        self.assertEqual(["first_aid_kit"], answer["not_found"])
        self.assertTrue(
            any("rejected by the vision check" in p["text"] for p in answer["points"]), answer["points"]
        )

    def test_a_patrol_killed_before_close_is_recovered_by_the_next(self):
        store = Store(self.root)
        survey = Survey(
            SeesEverything(), ObjectMap(self.root), KeyframeStore(self.root), store, CALIBRATION, interval=0
        )
        PatrolHistory(store, survey.objects, survey.keyframes, "P3", site="yard", survey=survey)
        for side in (0, 1, 2, 3):
            survey.feed(frame(f"fire_hydrant-P3-{side}", facing((4.0, 4.0), side, 2.0), side, depth=2.0))
        # killed here: no close(). The next patrol starts:
        nxt = Store(self.root)
        survey = Survey(
            SeesEverything(), ObjectMap(self.root), KeyframeStore(self.root), nxt, CALIBRATION, interval=0
        )
        PatrolHistory(nxt, survey.objects, survey.keyframes, "P4", site="yard", survey=survey).close()
        rows = history.read(self.root)
        self.assertEqual(["P1", "P2", "P3", "P4"], [r["patrol"] for r in rows])
        self.assertTrue(rows[2]["recovered"])
        self.assertEqual("new", {o["kind"]: o for o in rows[2]["objects"]}["fire_hydrant"]["state"])
        self.assertEqual("not_seen", {o["kind"]: o for o in rows[3]["objects"]}["fire_hydrant"]["state"])


class OpenRowTest(unittest.TestCase):
    def test_an_open_row_without_remark_is_not_read_as_met(self):
        row = {"text": "Die Prüffrist der Feuerlöscher ist nicht abgelaufen.", "remark": None}
        self.assertEqual(
            'BS-2 not confirmed: "Die Prüffrist der Feuerlöscher ist nicht abgelaufen"',
            recall._open_row("BS-2", row, de=False),
        )
        self.assertEqual(
            "BS-2: Sticker unreadable", recall._open_row("BS-2", {"remark": "Sticker unreadable."}, de=False)
        )


class DamagedFilesTest(Patrols):
    def test_garbage_history_files_never_stop_a_patrol_or_an_answer(self):
        with open(self.root / "history.jsonl", "a") as log:
            log.write('{"patrol": "X"}\n[1, 2]\nnot json\n')
        (self.root / "history-live.json").write_text('{"patrol": "P9", "objects": [{"id": 1}]}')
        store = Store(self.root)
        survey = Survey(
            SeesEverything(), ObjectMap(self.root), KeyframeStore(self.root), store, CALIBRATION, interval=0
        )
        record = PatrolHistory(store, survey.objects, survey.keyframes, "P3", site="yard", survey=survey)
        for side in (0, 1, 2, 3):
            survey.feed(frame(f"fire_hydrant-P3-{side}", facing((4.0, 4.0), side, 2.0), side, depth=2.0))
        record.close()
        self.assertEqual(["P1", "P2", "P3"], [r["patrol"] for r in history.read(self.root)])
        self.assertTrue(recall.ask(recall.Memory([self.root]), FIRE)["evidence"])

    def test_a_failing_record_does_not_reach_the_survey(self):
        store = Store(self.root)
        survey = Survey(
            SeesEverything(), ObjectMap(self.root), KeyframeStore(self.root), store, CALIBRATION, interval=0
        )
        record = PatrolHistory(store, survey.objects, survey.keyframes, "P3", site="yard", survey=survey)
        record.record = lambda: 1 / 0
        survey.feed(frame("fire_hydrant-x", facing((4.0, 4.0), 0, 2.0), 0, depth=2.0))  # no exception
        self.assertIsNone(record.close())


class RecallTest(Patrols):
    def test_questions_pick_their_kinds(self):
        self.assertEqual(["fire_extinguisher", "fire_hydrant", "fire_alarm"], recall.plan(FIRE).kinds)
        injury = recall.plan(INJURY)
        self.assertEqual(["first_aid_kit"], injury.kinds)
        self.assertEqual(["ladder"], injury.context)
        self.assertEqual(["first_aid_kit"], recall.plan("Gibt es einen Verbandkasten?").kinds)
        self.assertTrue(recall.plan("What changed since the last patrol?").changes)

    def test_injury_answer_cites_the_new_kit_with_its_photo_and_patrol(self):
        answer = recall.ask(self.memory, INJURY)
        self.assertEqual("covered", answer["coverage"])
        self.assertEqual("template", answer["by"])
        kit = next(o for o in answer["evidence"] if o["kind"] == "first_aid_kit")
        self.assertEqual("P2", kit["first_patrol"]["patrol"])
        self.assertEqual("new", kit["latest_patrol_state"])
        self.assertTrue(kit["photos"])
        self.assertTrue((self.memory.maps[0].folder / kit["photos"][0]["file"]).is_file())
        self.assertNotIn("safe", answer["answer"].lower().replace("safety", ""))

    def test_kinds_never_seen_are_reported_with_what_was_covered(self):
        answer = recall.ask(self.memory, FIRE)
        self.assertEqual("partly", answer["coverage"])
        self.assertEqual(["fire_hydrant", "fire_alarm"], answer["not_found"])
        absent = [p["text"] for p in answer["points"] if not p["objects"]]
        self.assertEqual(2, len(absent))
        self.assertTrue(all("seen in 2 patrol(s)" in text for text in absent), absent)

    def test_german_question_gets_a_german_answer(self):
        answer = recall.ask(self.memory, "Ist die Baustelle gegen Feuer gesichert?")
        self.assertIn("Gefunden", answer["answer"])
        self.assertIn("befähigte Person", answer["answer"])

    def test_the_model_writes_the_summary_and_the_points_stay_the_checked_facts(self):
        class Model:
            model = "fake-model"

            def __init__(self, text):
                self.text, self.calls = text, []

            def ask(self, prompt, frames, name, schema, quick=True):
                self.calls.append((name, prompt, [f.name for f in frames]))
                return {"answer": self.text}

        model = Model("FEX-001 hangs at the gate; no hydrant or alarm was seen.")
        answer = recall.ask(self.memory, FIRE, vlm=model)
        self.assertEqual("fake-model", answer["by"])
        self.assertEqual(model.text, answer["answer"])
        self.assertEqual(recall.ask(self.memory, FIRE)["points"], answer["points"])
        self.assertEqual("partly", answer["coverage"])  # counted: two kinds were never seen
        name, prompt, photos = model.calls[0]
        self.assertEqual("recall", name)
        self.assertIn("FEX-001", prompt)
        self.assertTrue(photos)  # photos went with the question

    def test_a_summary_naming_unknown_objects_or_calling_the_site_safe_is_not_used(self):
        class Model:
            model = "fake-model"

            def __init__(self, text):
                self.text = text

            def ask(self, *args, **kwargs):
                return {"answer": self.text}

        ObjectMap(self.root).update(
            "FEX-001", result={"sheet": "objects/FEX-001/checklist.json", "status": "OFFEN", "open": ["BS-2"]}
        )
        self.memory = recall.Memory([self.root])
        for text in (
            "HYD-009 covers the north wall.",
            "The site is safe against fire.",
            "Die Baustelle ist sicher.",
            "There is FEX-001. FEX-001 is confirmed to be in order.",
            "FEX-001 hangs there. All other fire safety equipment appears in order.",
        ):
            answer = recall.ask(self.memory, FIRE, vlm=Model(text))
            self.assertEqual("template", answer["by"], text)
            self.assertNotEqual(text, answer["answer"])
            self.assertTrue(answer["model_error"])
        kept = recall.ask(
            self.memory, FIRE, vlm=Model("FEX-001 hangs there; its sticker is not readable, so BS-2 is open.")
        )
        self.assertEqual("fake-model", kept["by"])

    def test_a_failing_model_falls_back_to_the_template(self):
        class Down:
            model = "down"

            def ask(self, *args, **kwargs):
                raise OSError("no route to host")

        answer = recall.ask(self.memory, INJURY, vlm=Down())
        self.assertEqual("template", answer["by"])
        self.assertTrue(answer["points"])

    def test_what_changed_lists_the_latest_patrols_changes(self):
        class Never:
            model = "never"

            def ask(self, *args, **kwargs):
                raise AssertionError("change questions are answered without the model")

        calls = []

        class Counting(Never):
            def ask(self, *args, **kwargs):
                calls.append(args)
                raise AssertionError("change questions are answered without the model")

        answer = recall.ask(self.memory, "What changed since the last patrol?", vlm=Counting())
        self.assertEqual("template", answer["by"])
        self.assertEqual([], calls)
        self.assertIn("P2", answer["answer"])
        texts = [p["text"] for p in answer["points"]]
        self.assertTrue(any("AID-001" in t and "new" in t for t in texts), texts)

    def test_no_memory_says_so(self):
        with tempfile.TemporaryDirectory() as empty:
            answer = recall.ask(recall.Memory([empty]), FIRE)
        self.assertEqual("unknown", answer["coverage"])
        self.assertEqual([], answer["evidence"])


@unittest.skipUnless(HAVE_DASHBOARD, "dashboard extra not installed")
class AskRoutesTest(Patrols):
    def setUp(self):
        super().setUp()
        self.client = TestClient(
            create_app(
                ":memory:", media_dir=str(self.root / "media"), memory=[self.root], ask_model=lambda: None
            )
        )

    def test_ask_returns_evidence_with_photo_urls_that_serve_jpegs(self):
        response = self.client.post("/api/ask", json={"question": INJURY, "lang": "en"})
        self.assertEqual(200, response.status_code)
        body = response.json()
        kit = next(o for o in body["evidence"] if o["kind"] == "first_aid_kit")
        photo = self.client.get(kit["photos"][0]["url"])
        self.assertEqual(200, photo.status_code)
        self.assertTrue(photo.content.startswith(b"\xff\xd8"))
        self.assertTrue(body["path"])

    def test_memory_summary_and_bad_ids(self):
        summary = self.client.get("/api/memory").json()
        self.assertEqual(2, summary["maps"][0]["patrols"])
        self.assertEqual("yard", summary["maps"][0]["site"])
        self.assertEqual(404, self.client.get("/api/memory/0/keyframes/KF-99999.jpg").status_code)
        self.assertEqual(404, self.client.get("/api/memory/7/keyframes/KF-00001.jpg").status_code)
        self.assertIn(self.client.get("/api/memory/0/keyframes/..%2Fobjects.jpg").status_code, (400, 404))
        self.assertEqual(422, self.client.post("/api/ask", json={"question": ""}).status_code)


if __name__ == "__main__":
    unittest.main()
