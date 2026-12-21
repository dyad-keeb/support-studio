# Support Studio (browser, Phase 0)

Static, zero-server app. Everything runs in the browser. Serve this folder with any static server, for example:

    node serve.mjs 8770

Then open http://127.0.0.1:8770/

Files
- index.html, style.css, app.js: UI, Three.js viewer, transforms, layer scrubber, export, session restore
- slicer.js: STL reader (binary and ASCII), binary STL writer, typed-array layer slicer (sliceMesh)
- slicer_worker.js: runs the slicer off the main thread
- session.js: IndexedDB session checkpoint (loaded STL bytes, poses, printer, slice settings, camera)
- presets.js: the 44 Film Tension Tuner printer presets, with L_long_mm and L_short_mm
- vendor/three: Three.js 0.188.0 (MIT), vendored for offline use
- samples/: Ripple case Right D45 v3 part and supports
- benchmarks/truth_set.json: matched Saturn 4 Ultra print outcomes
- tests/verify_phase0.mjs: headless check, writes tests/phase0_preview.png and tests/phase0_mobile.png

Phase 2 hook points in app.js (window.SupportStudio.hooks): onSlice callbacks, setPeelRisk(risk per layer),
heatmap.set(objectId, rgbPerVertex) / heatmap.clear(), getScene().

Coordinates: printer frame, origin at the front-left LCD corner, +Y toward the back (vat hinge), Z up, mm.
