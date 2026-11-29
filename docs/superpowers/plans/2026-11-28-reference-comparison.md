# Verified-reference assessment diagnostic

!!! note "Archive"
    Historical planning document; current behaviour is in [Architecture](../../ARCHITECTURE.md).


The first real API runs completed but did not detect the seeded absent rung, including after a close-up. Preserve those misses. Do not coerce the model to label an ambiguous spacing pattern as damage.

Add optional caller-verified intact design-reference images to the request builder. Require matching design ID, explicit verification/source, unique reference IDs, confined JPEG paths and hashes. Bind reference metadata and exact comparison policy into the evidence bundle only when references are supplied, preserving existing no-reference bundle IDs. Reference IDs must never qualify as current inspection evidence or current coverage. Keep all seven sections, schema, model settings and conservative verdict rules.

Tests: reject unverified, wrong-design, duplicate-ID, changed pixels and escaped paths; reject reference IDs cited as current findings; verify reference hashes/policy affect bundle identity and no-reference behavior remains compatible. Prepare the same damaged/intact pair with an independently identified synthetic CAD reference, keeping expected outcomes outside prompts. Native-terminal API testing is still required by network restrictions; do not claim success before response validation.
