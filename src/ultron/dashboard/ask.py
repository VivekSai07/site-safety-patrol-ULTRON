"""Ask tab: questions to the site's memory (ultron.pipeline.recall), answered with evidence photos.

  POST /api/ask {"question": "...", "site": optional, "lang": "de"|"en" optional}
       -> {answer, coverage, points: [{text, objects}], evidence: [object with photos (url, box)], ...}
  GET  /api/memory/{map}/keyframes/{id}.jpg            a keyframe photo of an object map
  GET  /api/memory/{map}/evidence/{object}/{file}      a checklist row's evidence crop

The memory is read from disk on every question (`--memory` folders: where the pipeline keeps its
object maps), so an answer always includes the latest patrol. The vision model writes the answer
when one is configured (config/vlm.env, OPENAI_API_KEY or OPENAI_BASE_URL); otherwise, or when it
fails, the answer is written from a template over the same facts. Handlers are plain functions:
FastAPI runs them on its thread pool, so a slow model never stalls the live stream.
"""

import os
import re
import threading
from pathlib import Path

from fastapi import HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

EVIDENCE_FILE = re.compile(r"^[A-Za-z0-9_.-]+\.(jpg|jpeg|png)$")


class Question(BaseModel):
    question: str = Field(min_length=1, max_length=500)
    site: str | None = None
    lang: str | None = Field(default=None, pattern="^(de|en)$")


def default_vlm():
    """The pipeline's vision-model client when a model is configured, else None (template answers)."""
    from ..protocol.vlm import OpenAIVlm, load_env

    load_env()
    if not os.environ.get("OPENAI_API_KEY") and not os.environ.get("OPENAI_BASE_URL"):
        return None
    return OpenAIVlm(timeout=15, retries=0)  # a person is waiting: the template answers if the model is slow


def register(app, roots, checked_id, vlm_factory=default_vlm):
    """Add the ask routes to `app`. `roots`: folders searched for object maps."""
    try:
        from ..pipeline import recall
    except Exception as error:  # the dashboard still starts; the Ask tab says why it cannot answer
        reason = f"the site memory cannot be read here: {error}"

        @app.get("/api/memory")
        def no_memory():
            return {"roots": [str(r) for r in roots], "maps": [], "error": reason}

        @app.post("/api/ask")
        def no_answer(body: Question):
            raise HTTPException(503, reason)

        return
    state = {"vlm": None, "made": False}
    lock = threading.Lock()

    def vlm():
        with lock:
            if not state["made"]:
                state["made"] = True
                try:
                    state["vlm"] = vlm_factory() if vlm_factory else None
                except Exception:
                    state["vlm"] = None
            return state["vlm"]

    def memory():
        return recall.Memory(roots)

    def memory_map(index):
        maps = memory().maps
        if not 0 <= index < len(maps):
            raise HTTPException(404, "unknown object map")
        return maps[index]

    @app.get("/api/memory")
    def memory_summary():
        """What the memory holds: maps, their site, patrols and objects (for the tab's header)."""
        return {
            "roots": [str(r) for r in roots],
            "maps": [
                {
                    "index": m.index,
                    "site": m.site,
                    "patrols": len(m.patrols),
                    "objects": sum(
                        1
                        for o in m.objects
                        if o.get("status") != "REJECTED"
                        and (o.get("verified") or o.get("sightings", 0) >= recall.MIN_SIGHTINGS)
                    ),
                    "latest": m.patrols[-1]["started"] if m.patrols else None,
                }
                for m in memory().maps
            ],
        }

    @app.post("/api/ask")
    def ask(body: Question):
        result = recall.ask(memory(), body.question.strip(), site=body.site, vlm=vlm(), lang=body.lang)
        index = result.get("map")
        for site_object in result.get("evidence", []):
            for photo in site_object["photos"]:
                photo["url"] = f"/api/memory/{index}/keyframes/{photo['id']}.jpg"
            sheet = site_object.get("checklist")
            if sheet:
                sheet.pop("folder", None)
                for row in sheet["rows"]:
                    if row.get("evidence") and EVIDENCE_FILE.match(row["evidence"]):
                        row["url"] = f"/api/memory/{index}/evidence/{site_object['id']}/{row['evidence']}"
        return result

    @app.get("/api/memory/{index}/keyframes/{keyframe_id}.jpg")
    def keyframe(index: int, keyframe_id: str):
        keyframe_id = checked_id(keyframe_id)
        chosen = memory_map(index)
        entry = next((k for k in chosen.keyframes if k["id"] == keyframe_id), None)
        path = chosen.folder / entry["file"] if entry else None
        if path is None or not path.is_file() or chosen.folder.resolve() not in path.resolve().parents:
            raise HTTPException(404, "unknown keyframe")
        return FileResponse(path, media_type="image/jpeg")

    @app.get("/api/memory/{index}/evidence/{object_id}/{name}")
    def evidence(index: int, object_id: str, name: str):
        object_id = checked_id(object_id)
        if not EVIDENCE_FILE.match(name):
            raise HTTPException(400, "bad file name")
        chosen = memory_map(index)
        site_object = next((o for o in chosen.objects if o["id"] == object_id), None)
        sheet = chosen.checklist(site_object) if site_object else None
        folder = Path(sheet["_folder"]) if sheet and sheet.get("_folder") else None
        path = folder / name if folder else None
        if path is None or not path.is_file():
            raise HTTPException(404, "unknown evidence")
        return FileResponse(path, media_type="image/png" if name.endswith(".png") else "image/jpeg")
