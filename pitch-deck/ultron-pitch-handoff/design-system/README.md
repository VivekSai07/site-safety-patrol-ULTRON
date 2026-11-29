# ULTRON

The visual language for ULTRON, the site-safety patrol: a robot dog that walks a nesseler construction site, checks ladders and fire and first-aid equipment against nesseler's own forms, and shows the results live. This system covers the dashboard, the pitch deck and the reports. It is a small first system, written from the pitch and the dashboard's status language, not from the dashboard's code; replace values with the code's when they are synced.

## Content fundamentals

- **Say what changes on site.** Write for a site manager on Monday morning, not for an engineer. "I took it away", not "acknowledge removal event".
- **Plain words, short lines.** German by default, English with one tap. One idea per slide, one action per button.
- **The three status words are fixed:** *Do not use* · *Have it checked* · *No damage seen*. Never "safe", "OK" or "passed": the robot only looks, and a qualified person releases every ladder.
- **Proof, not ticks.** Every claim points to a photo, a time or a form row.
- Numbers are concrete: "5 minutes", "5 rounds side by side". Unknowns are marked, not guessed.

## Visual foundations

- **Steel blue on concrete.** `concrete` is the ground; `primary`, a dull steel blue, is the brand and appears as big, flat, square blocks. `ink` carries text and the dark live/demo surfaces, where `primary-light` takes over as the highlight.
- **No yellow anywhere.** The middle status is an orange (`status-check`), not a yellow.
- **Square by default** (`radius-0`). `radius-sm` only for interactive controls; `radius-pill` only for status chips.
- **Status colours mean status and nothing else.** `status-stop`, `status-check`, `status-ok` always come with their word and a dot. `live`, a brighter blue than `primary`, is reserved for the robot. Never use status colours for decoration.
- **Diagonal stripes** (`primary-dark` on `primary`, 45°, at `space-4` pitch) are the one pattern, a quiet nod to site hazard tape. Use them sparingly: one stripe band per surface, never behind text.
- **Type:** `Barlow Condensed` bold for headlines (road-sign lineage), `Barlow` for text, `IBM Plex Mono` for times, IDs and measured values. All three load from Google Fonts.
- **Space:** slide margins `space-8`; card gaps `space-4`; card padding `space-2`.
- No gradients, no shadows, no rounded hero cards.

## Iconography

No icon set yet. Use a filled dot for status, plain type everywhere else. Do not draw robots or ladders as illustrations; use real photos from the robot's camera when a picture is needed.

## Assets

No logo yet: set the name "ULTRON" in `display-xl` in ink. Partner names (nesseler, CTRL) are set as plain text, never as redrawn logos.
