# HAND20 silhouette check

Measures finger and palm proportions on real meshes and compares them with [targets.json](targets.json). It judges shape only, not fit, clearance or strength.

    python measure.py compare EXPORT/manifest.json --tier slim             # or elegant
    python measure.py compare EXPORT/manifest.json --group organic         # one cover alone
    python measure.py wuji PATH/hand2/hand2_3/body/urdf/right_with_cover.urdf
    python -m pytest test_measure.py

Exit code 1 means something is over a limit. Needs NumPy, one core, a few seconds. Fingers must be straight. Spread is allowed, and a total fan of 15° or more switches to the larger air limits. Works on baseline and Slim manifests. Include the cover in the export or name it with `--group`, otherwise you are judging bare hardware.

* **W** runs along the hinge axis, **D** from palm to back. Cuts are square to the bone, so there is no perspective.
* A **band** is the widest cut in a short window: ±6 mm at joints, the middle 40 % of a bone, the middle 30 % of the tip, the last stretch for `tip85`. Open hinges therefore do not make a finger look thin.
* **L/W** is knuckle axis to skin tip, divided by the mean of the six bands before `tip85`.
* **Swell** is a joint band minus the mean of its two neighbours.
* Palm levels are distances from the middle knuckle toward the wrist. Thumb links and Wuji's thenar and adductor pads are left out.
* A one-piece posed cover is split between fingers by the nearest bone line. That is approximate within 6 mm of the web. Thumb geometry in such a cover is not removed, so palm levels read too wide there.

[reference.json](reference.json) holds numbers derived from [wuji-description](https://github.com/wuji-technology/wuji-description/tree/21af8a041ede95e8e8c9993db85a2dd7c4646e72) (MIT, commit 21af8a0). To repeat them, clone that commit outside this repo. No Wuji mesh, image or user photo is stored here.
