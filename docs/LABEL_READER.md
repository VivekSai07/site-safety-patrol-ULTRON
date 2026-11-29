# Ladder label + Prüfplakette reader

`src/ultron/labels/` reads the ladder's type/instruction label and its inspection sticker (Prüfplakette) from photos of one ladder and fills page 1 of nesseler's `kontrollblatt_checkliste_leitern_tritte.pdf`. It assumes the ladder has already been found and photographed from one or more angles.

The output is visual evidence for a qualified person. It is never a safe-to-use certificate, and model output has no control over the robot.

## Status (2026-11-28)

| Part | State |
|---|---|
| Pipeline code, CLI, HTML report | Written |
| Unit tests (`tests/test_labels.py`) | Offline tests cover the reader and bounded input selection |
| Barcodes (zxing-cpp) | Work on the real photos: the euroline EAN `4003311325080` is read from ladder_05 and ladder_13 |
| Local model (Ollama `qwen2.5vl:3b`) | **Not yet verified end-to-end** with the compact 4k path. |
| Cloud model (OpenAI-compatible) | **Not run**: no API key on the dev machine |
| Accuracy on the 19 real photos | **Not measured yet** |

### What is blocking

1. **Ollama structured output crashes.** With Ollama 0.40.13, any `response_format` (`json_schema` or `json_object`) makes Qwen2.5-VL fail with `Unexpected empty grammar stack after accepting piece`. `PromptJsonVlm` drops `response_format` and uses a compact example instead.
2. **The context has to stay at the default 4096 tokens on a 4 GB GPU.** At `OLLAMA_CONTEXT_LENGTH=8192` the model was split 44% CPU / 56% GPU and failed every call, even "describe this image", with `prediction aborted, token repeat limit reached`. At the default 4096 it answers correctly: asked plainly, it read "Layher. 1043.010" from ladder_01. On a GPU with 8 GB or more, try 8192 again.
3. **The 4096-token path still needs a real model run.** The Ollama configuration now uses compact JSON examples, at most three images and a 640-pixel long side; the cloud limit is six images. The first selection pass covers the best label, sticker and handwritten ID, then the overview; remaining slots use additional crops. These limits reduce input size but do not guarantee the model's total token count fits 4096.
4. **No cloud key is set.** Set `OPENAI_API_KEY` (and `OPENAI_BASE_URL` for Gemini or another provider) to run the cloud backend.

## How it works

```
photos of one ladder
  └─ locate.py   VLM per photo: boxes for type_instruction_label, pruefplakette, handwritten_id
  └─ zoom.py     pad 15% (keeps "Nr. 1" next to a label), crop at full resolution, Lanczos
                 upscale to 1200 px, CLAHE; extra crop of the bottom 40% of each type label
                 (the round sticker is often printed there: HACA, euroline);
                 view score = confidence × log(area) × log(1 + sharpness)
  └─ barcode.py  zxing-cpp on raw + enhanced crops and full photos, 0/90/180/270°
  └─ read.py     one VLM call on selected crops and, if budget allows, an overview
  └─ fuse.py     rules only: barcode confirms/corrects near-identical numbers, fields below
                 0.5 confidence are dropped, Prüfplakette status vs. --today
  └─ report.py   self-contained report.html (annotated views, crops, Page 1 per backend)
```

`plakette_status` rules (`fuse.plakette_status`):

| Situation | Status |
|---|---|
| Month/year marked and readable, not before today's month | `VALID` (valid through the marked month) |
| Marked month/year before today's month | `EXPIRED` |
| Label visible, no sticker or grid at all | `MISSING` |
| Layher "Nächste regelmäßige Leiternprüfung" grid left empty | `MISSING` |
| Round sticker present but nothing punched (e.g. the HACA photos) | `ILLEGIBLE` + `PLAKETTE_UNMARKED` |
| Torn, faded, low confidence or impossible date | `ILLEGIBLE` |
| No label found in any view | `ILLEGIBLE` + `LABEL_NOT_IN_VIEW` (take another photo) |

The factory "Endkontrolle" sticker (Layher) is never used as the next-inspection date; when it is seen, the output gets the flag `ENDKONTROLLE_IGNORED`.

Output per ladder: `outputs/labels/<backend>/<ladder>.json`. It has the page 1 fields `inventar_nr, hersteller, artikel_typ_nr, aufstiegsart, anzahl_stufen, leiterlaenge_m, naechste_pruefung_mm_yyyy, plakette_status`, plus `evidence`, `barcodes`, `flags`, `needs_manual_review`, and `master_data`. Human review is always required, even for an unexpired sticker. `master_data` uses the `form.MASTER_DATA` keys so the existing dashboard/PDF can take it. Crops and annotated photos are written next to the JSON.

## Set up on a new PC

Tested on Ubuntu (also WSL2) with Python 3.12 and `uv`.

```bash
git clone https://github.com/VivekSai07/site-safety-patrol-ULTRON.git
cd site-safety-patrol-ULTRON
git switch om/b2-ros-stack   # after the integrated changes have been pushed

# 1. small isolated venv (no torch needed)
uv venv .venv-labels --python 3.12
uv pip install --python .venv-labels/bin/python -e ".[labels]"
PYTHONPATH=src .venv-labels/bin/python -m unittest tests.test_labels -v

# 2. photos: nesseler-data from the hackathon_aachen2026 repo (branch om/personal-workspace)
PHOTOS=<path>/hackathon_aachen2026/ctrl-hackathon-2026/site-safety-patrol/nesseler-data/photos
```

### Local backend (Ollama)

```bash
curl -fsSL https://ollama.com/install.sh | sh    # or reuse an existing install
ollama serve &                                   # default context 4096; see "What is blocking" #2
ollama pull qwen2.5vl:3b                         # ~3.2 GB
# optional: ULTRON_OLLAMA_MODEL=qwen2.5vl:7b on a GPU with ≥ 8 GB, ULTRON_OLLAMA_URL=http://host:11434/v1
```

### Cloud backend

```bash
export OPENAI_API_KEY=...                        # models: ULTRON_TRIAGE_MODEL (locate), ULTRON_VLM_MODEL (read)
# Gemini via its OpenAI-compatible endpoint:
# export OPENAI_BASE_URL=https://generativelanguage.googleapis.com/v1beta/openai
# export ULTRON_TRIAGE_MODEL=gemini-2.5-flash ULTRON_VLM_MODEL=gemini-2.5-pro
```

The cloud backend sends the nesseler photos to the provider. The organizers supplied them for model testing, and each JSON records which backend and model saw them.

### Run

```bash
PYTHONPATH=src .venv-labels/bin/python -m ultron.labels \
  --photos "$PHOTOS" --backend both --today 2026-11 --out outputs/labels
# one ladder only:  --only ladder_01 haca_schiebeleiter
# open outputs/labels/report.html
```

Backends without a key or server are skipped with a message. Model answers are cached in `outputs/labels/cache/`, so re-running only re-calls the model when the image or the prompt changes. `outputs/` is git-ignored.

## Photo groups and hand-checked values

`src/ultron/labels/nesseler.json` groups photos of the same ladder: the 5 HACA `lables/PXL_*` photos form one group, and so do ladder_05 + ladder_13 (euroline 3257708, "Nr. 1"). Every other top-level photo counts as its own ladder. The file also lists the values a person could read in the photos, and only those fields are scored in the report. Add a group or expected values there when you take new photos (for example from the B2 on the test course).

## Not done yet

- Verify the compact path on Ollama at the 4096-token context, then run all 19 photos with both backends and record the per-field accuracy here.
- The clean sticker templates in `photos/lables/*.webp|gif` are not used yet (planned: sanity set / synthetic copy-paste data).
- No open-vocabulary detector cross-check yet. YOLO-World is already in the `detector` extra; Grounding DINO/OWLv2 need torch.
- PaddleOCR was left out: the vision model reads text well enough for now, and PaddleOCR would need a heavy install.
