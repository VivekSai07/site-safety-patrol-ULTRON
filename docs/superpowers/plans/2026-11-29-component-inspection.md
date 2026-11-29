# Component inspection implementation plan

> **For agentic workers:** Use test-driven development and verification-before-completion. Preserve existing uncommitted dashboard fixes and all recorded/API evidence. No push, robot connection or motion is authorized.

**Goal:** Address the six diagnosed inspection weaknesses using better recorded evidence, focused requests, explicit applicability, partial observations, complete master-data extraction and a controlled evaluation path.

**Architecture:** Add an opt-in `ultron.inspection_workflow` package using the existing 23-key rubric, Responses transport and dashboard contract. Frozen evidence manifests bind source frame hashes, crop coordinates, quality ranking, section routing, prompt/schema versions, model settings and confirmed profile inputs. Existing v1/v2 packs and old runs stay immutable.

**Execution:** Continue in the existing checkout to preserve prior session changes and the user's native dashboard setup. Independent evidence extraction and dashboard presentation tasks may run in parallel; primary agent owns requests, policy, execution and integration.

## Interfaces

- `inspection_workflow.evidence.prepare_recording(database, catalog, output, window_s=0.4, candidates_per_seed=25)` reads a ROS2 SQLite recording read-only, ranks all RGB frames inside reviewed time windows using crop sharpness/exposure, preserves distinct viewpoints, and emits `evidence.json` plus review sheets. Catalog input uses `rgb_topic`, `recording_start_ns` when known, and `assets`: `{asset_id, description, seeds:[{time_s, target_box_xyxy, regions:{section_key: box_xyxy}}]}`. Region boxes are absolute original image pixels; section keys are the seven rubric keys, plus `identity` and `label`. Output uses `assets:[{asset_id, views:[{image_id,path,sha256,source_message_id,source_timestamp_ns,source_cdr_sha256,source_box_xyxy,kind,sections,quality}], sections:{section_key:[image_id]}, identity:[image_id], label:[image_id]}]`. Paths are output-relative. Unknown/cropped regions are retained as gaps, never invented as visible.
- Model stage output: bundle/asset binding plus criterion-local state, literal observation, coverage, reason, missing-evidence list, current image IDs and uncalibrated confidence. Separate identity and sticker stages populate page one with evidence; inspector/acquisition/disposal/sign-off fields remain caller/human entries.
- Confirmed profile metadata is distinct from model proposals. Only confirmed caller applicability permits N/A; local defects survive unrelated gaps. Missing/invalid stages become explicit review findings.
- Dashboard `CriterionDetail` adds optional `observation`, `coverage`, `missing_evidence`; page-one metadata remains compatible with `LadderData` and additional inspection metadata is versioned. No fabricated coordinates or automatic safe-use verdict.

## Tasks

- [x] Evidence extraction: failing tests for CDR decoding, quality ranking, unchanged source, crop hash/provenance, routing, deduplication and invalid paths/boxes; implement bounded full-rate windows and prepare reviewed real evidence. *Continued 2026-11-29: crops keep a context margin and are enlarged (provenance: `region_box_xyxy`, `scale`); per-seed `window_s`; overview fallback for sections without a region; eight-image cap per request. Evidence regenerated as `runs/component-inspection-20261129-b` with ten closer seeds, 110 views, contact sheets reviewed.*
- [x] Focused assessment: tests for exact seven-section routing, frozen digests, strict stage validation, proposed vs confirmed profile, human-only enforcement, partial observations and defect precedence; implement identity, label and seven section Responses requests. *Continued: per-criterion coverage standard, finding for the covered part kept as `visible_part`, German free text, review overlay at freeze.*
- [x] Execution: bounded opt-in paid attempts; persist markers before POST; no automatic paid retries; resume cached responses, evidence-first dashboard publishing, record/media reconciliation and closure verification. Failed stages cannot masquerade as successful inference.
- [x] Dashboard: preserve/display partial observations, gaps, coverage, extracted page-one data and row evidence without breaking historical records. *Continued: PDF appendix with row observations and every photo; open rows distinguish seen-in-part from not captured.*
- [ ] Evaluation: produce a one-ladder baseline/candidate comparison, raw output preservation and row-level human-label template; report coverage separately from accuracy. Retain v1 low-effort baseline; higher effort is a separate frozen experiment. *Tooling and label templates are ready; the live candidate run and the human labels are still outstanding.*
- [x] Verification/documentation: focused tests, API-independent route rehearsal, JS syntax and whitespace checks; run candidate locally only if network permits, otherwise provide one native command for authorized live evaluation. *Rehearsed with injected answers through a real local dashboard (36 stage requests, rerun without repeats, one ladder then all). Live commands are in `docs/ASSESSMENT_RUNBOOK.md`; they run natively because the credential file is not readable from the assistant session.*

## Acceptance and limits

The original real run had two resolved visual entries, 62 UNKNOWN and 28 human-only entries. Improvement must retain observations and actionable gaps without manufacturing OKs. Human labels are required to claim accuracy; additional resolved rows alone do not establish it. No prompt can recover invisible surfaces, unreadable original text or physical function from these static images.

## Review focus

Crop-to-original provenance; wrong-target contamination; repeated near-identical frames; original JPEG resolution; profile-based false N/A; unaudited OK on incomplete coverage; schema-valid fallback mistaken for a real response; repeated billable calls; partial dashboard delivery; all 23 explanation fields retained.
