"""Put the reviewed print files into one offline kit library, to ship as dist/print/.

    python3 delivery/library.py --cache REVIEW/print --passive-evidence PASSIVE \\
        --cover-evidence COVER/proof --out dist/print

Use --scope unpowered for the separate manual-fit selection. The pinned review
inputs are read-only. No project is resliced and no release metadata is inherited.

Legacy custom recipes use print-review*/ and slim-mockup-output/. Run from hands/hand20, or
point --hand at it. Copies only what library.json names. A sliced project is
held back if its file changed since review, or its shapes are no longer the
CAD's. Writes nothing if a source is missing or carries a private path, G-code
or a plate name. Slices, launches and sends nothing.

Exit 0: complete. 3: written, with items held back. 1: not written.
"""
from __future__ import annotations

import argparse
import ast
import csv
import hashlib
import json
import re
import shutil
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402
import meshes  # noqa: E402
from common import HERE, SUMS, sha256, walk  # noqa: E402
from pages import count_of, document, esc, markdown, relative  # noqa: E402

SCHEMA = "hand20.print-library.v1"
MANIFEST = "MANIFEST.json"
STATUS = {
    "sliced": ("Sliced, not printed", "A slicer turned it into layers and the paths were checked."),
    "look": ("Sliced, look first", "Sliced, with something a person should look at in the layer preview."),
    "verified": ("Project and fit checked", "Meshes and embedded settings verified. No current layer estimate."),
    "screened": ("Computer-checked, not sliced", "Shapes checked in software only. No slicer has seen it."),
    "held": ("Held back", "Not in this library until it has been reviewed again."),
}
FALLBACK = ("No automatic slicing on macOS. If Anycubic Slicer Next closes or a 3MF project will not open, "
            "do not keep retrying: start a new project, import the geometry-only STL files below, and enter the settings above.")
NOT_GCODE = ("A 3MF here is a Kobra X reslice project (mesh + settings only, blank plater_name, no G-code), "
             "not printer instructions. Open it, check the layers and temperatures, and slice it yourself.")

# Explicit digest allowlist for G-code-free projects that carry preserved per-object settings.
PER_OBJECT_ALLOWLIST = {
    "ce3a1496ad97273362740dcaa03cedb721bbacf206e787d494fd937e99d8bf46": {
        "base.stl": {"wall_generator": "arachne"},
    },
}
FORBIDDEN_PART_DIGESTS = {
    "e1ec784affd197c378116e3cf8b379e3849829ba00a4f81ab466f56b4c6b7f85": "obsolete rig cheek e1ec784a (replaced by 2f2362d0)",
    "852300790f88192ba7f95b8e8fb9c5f8d6a9fd6416f820b859efb59e7957ede0": "obsolete failed wrist_stub 852300790f88 (replaced by cuff109 stub_v2 42233456)",
    "5a8f68fc403efd357e89da5b9a4d03d0a783e752858b961a047a90f1d61e114c6": "obsolete failed wrist_stub STEP (replaced by cuff109 stub_v2)",
    "ea83f19e0fb0a3da58760644c0b2b202f279cd5d0332f02afe0e15707cd379b6": "stale slim-mockup-output manifest (replaced by passbuild125 82-solid manifest)",
    "8a5298575f8e152d1c89e32ae1e90e769bbfc6417ef33ed169b53fd8939d3ce4": "stale slim-mockup-output assembled.step (replaced by passbuild125 assembly.step)",
    "5a645d29a0e87e973cbf287e41eb6a538e95e068cc6a0112442ac98335f5ac1b": "stale passbuild117 manifest with v15 title (replaced by passbuild125/assets/manifest.json)",
    "8e7e71836477b41fea4c3a366b2dd0f327978d971c239f5dd4ba756c5034baa0": "stale passive-guide85 A4 PDF (replaced by passive-guide125 A4 PDF)",
    "77c3da5f2edfa91d5495f60a4aac9e55beeff3039687d1bfada49883535954f1": "stale passive-guide85 Letter PDF (replaced by passive-guide125 Letter PDF)",
    "9ba267d788d4570f2fef6aa537a5fca64ff46f25495ccf37ae40c306b3b4ba42": "stale passive-guide117 A4 PDF (replaced by passive-guide125 A4 PDF)",
    "421b09cdeb9a422e089111fc641d568ccc49ea0f8962192884b07373f0e134e3": "stale passive-guide117 Letter PDF (replaced by passive-guide125 Letter PDF)",
    "73bd7dcd2320c419f1180d3aef36b1cab58a97f51038f48a4018506471a5de11": "stale pre-fbb333dc size-check A4 PDF",
    "52acfe593300118292a7d0fab4e5308f577e06fecd3649026214639a658187f9": "stale pre-fbb333dc size-check Letter PDF",
    "b737e144c024a89a0c7966669004231396a9cd59af40098f7f1fe95fce3d3ea4": "stale conflated bom.csv (M3x14 5/9 instead of split 5/5 M3x14 + 0/4 M3x12 stand-only)",
    "69c0a158ef9c26f3240ddba4968203eb8a843493ba11bb634d9af718e975387f": "excluded plate110-s1-nails-x5 (superseded on thumb by print-review136; 4 finger nails under revision)",
    "314a7e760572664411249264503c1d151fb422631600a2d555d58af8acfcee14": "superseded plate118-thumb-mcp-back-local-z-down (replaced by print-review121 distal_pitch28)",
    "77fc2ea4bbaf2451c0ee52e0c518320c939d947683ad197044453abc9288d1ad": "defective 4-blocker palm_frame (4 blind M2 bores support-filled; replaced by print-review168 8-blocker)",
    "6c0a3dd1f97f05e6c1bd70dab36a2aae21c4282a8707bcea4e29652d9085a87a": "obsolete 4-blocker print-review5 palm_frame_recipe.json (replaced by print-review168)",
    "8d2c1e29fce0b9153d52f958171159e10e7e806488bba3ef17a601afd85f9b3b": "obsolete 4-blocker print-review5 README.md (replaced by print-review168)",
    "dfb26960d0c68671ed6180a0e965ce31b1bcd26a90c59ad8556120d848f0b418": "withheld nondeterministic 2-blocker print-review168 radial crop (replaced by print-review170 810efbbc)",
    "c3443f8ef8a5889032b8e2444a363fd62c57e35f535f72d5de3ca04f2eb41b55": "superseded print-review168 8-blocker palm_frame (0.023 mm3 lip trace; replaced by print-review170 99e8b631)",
    "e5fcf344b2cc3d45fbae4a3be296e2b6578f93e62dbbcd74a011099ccd5f6245": "retired print-review168 recipe.json (replaced by print-review170)",
    "331ffae8dacc5752f8251ba09fb8c106dd84ad6938b766edcf37fad5dc0ef7c2": "retired historic pre-Opus cast65 middle-tip cup mold (print-review69; awaiting X/cast173 mold tooling)",
    "d4092390346821f700c5dc665fb45e954aee6a4955b2a153102120dcb52654a5": "retired historic pre-Opus cast65 middle nail (print-review69; replaced by print-review172 fillet169 nails)",
    "5cdeff8a45b9859fa61397714b7b6078f54b3452e985ba6eec9a54acc245c36d": "exploratory diagnostic cast110 mold kit (print-review117; must not be promoted for fillet169 nails, awaiting X/cast173)",
    "2ea11e85bca17c2865b0e0e391988a6a33947eda97465134399359f0ed11efae": "exploratory diagnostic cast110 middle nail (print-review117; must not be promoted for fillet169 nails)",
    "e9eb5dc8ef44f53080731482a14c65fb7e805916e0a97188a2c31211014c3f14": "exploratory diagnostic cast110 grouped plate (print-review117; must not be promoted for fillet169 nails, awaiting X/cast173)",
    "7ba7d4b78bc7e77418ee6baf4493ebdb88714b8d4e4ab8383ad66565831a3309": "retired historic pre-Opus 5-up C-wrap nails (print-review67 / 9-plate-cosmetic-nails; replaced by 8d .925 thumb + 8e fillet169 4-finger nails)",
    "485fe62f09aa55c039afd9d633bc073657cf88095899806a0789c141417311ba": "retired pre-.925 thumb IP nail (print-review136; replaced by print-review163 .925 broad thumb nail in 8d-thumb-asymmetric-trial)",
    "da711f49b80d983a49eff22417db552b5ad754cbc3a6456dec734d59b90afd50": "retired pre-.925 TPU thumb IP shell (print-review116 s3; replaced by print-review169 C1 .925 TPU thumb hood in 8d-thumb-asymmetric-trial)",
    "688b6b78d440aedc056d404a326ecf16550df4341cf2bcbeff91b6f7007e80af": "superseded print-review163 TPU thumb shell (replaced by print-review169 C1 .925 TPU thumb hood in 8d-thumb-asymmetric-trial)",
    "087fb23643af6d12728b0c45d83ae22de5287f2fae00d2ad86d02bc6e4715c1b": "superseded print-review172 fillet169 4 PETG nails (replaced by print-review188 thick179 02677d7f8432)",
    "b5e6e39ca8590af70af3109f3d2da565343d32117137c0d598bc19797994a611": "failed print-review173 cast173 middle 0.12 mm stock mold candidate (replaced by print-review185 0.08 mm bdd607a81aae)",
    "a4ffeeae0b0421cb84ba456074c92bd6d62af3d99864d7ea99497bd19b8ba4a1": "failed print-review173 cast173 middle 0.12 mm arachne65 mold candidate (replaced by print-review185 0.08 mm bdd607a81aae)",
    "17e964769e54695097dcddae8d09c744bfbf8b611b49612694fff0743ef610d7": "failed print-review173 cast173 index 0.12 mm stock mold candidate (replaced by arachne65 2cc652d95726)",
    "2246320b6ad58a18100e39f7b800bc3c6dc25968c050fcdc1d03059ac9b0678a": "failed print-review173 cast173 ring 0.12 mm stock mold candidate (replaced by arachne65 6f36414dfc47)",
    "22b059ecccccd26f7337bb93f21263063e951be730a1aea2b96a89ba86b7168b": "obsolete print-review124 seam-nails116 middle pair (replaced by print-review192 seam-nails190 a5bce7cfc005)",
    "2fde1f43ce3fbdf2ca8d29bf4ce5aadbd24e593d9f1a443b97264ee0d0fe11f4": "obsolete print-review124 seam-nails116 remaining 4 pairs (replaced by print-review192 seam-nails190 d40b9e25a1fd)",
    "69831fe559dfabcbc670d001f073e1ca6e1857213a5bc21f6068c260d7aa3843": "obsolete seam-nails116/kit/manifest.json (replaced by seam-nails190/kit/manifest.json e0fcbdc385a5)",
    "27e22959a7783f8d7530763c127555a3126b845a8a80323610a91e68f8854c2e": "retired pre-C print-review30 profile-sample27 fingertip plate (replaced by Option C print-review216 1e177e89da90)",
    "3194a022235f0c0b518836c0eaf56b8326b2d74d23a8553dab3d61df9e60fbfc": "retired pre-C print-review166 palm165-guard-and-tab-x2 (replaced by Option C print-review215 215fb0d1721f)",
    "810efbbc9dc5737e4189757860fa3884337fc3144b01579e900cd06269c8a37c": "retired pre-C print-review170 palm165-frame-crop-2blk (replaced by Option C print-review215 2af6327f165d)",
    "e4f3791c9c3e75fad5a2dfa1c6f19a1efe3c9bfc3e6092b2d058d8ead1ba2ff5": "retired pre-C print-review83 trial11-nowaste-plate1-palm (replaced by Option C print-review218 mock212-palm 8335b2b5ea07)",
    "213f696d6e40cd333ffb2423c4dcaaffdc79fb30eacaaa050e0c4ccf80d91cb6": "retired pre-C print-review76 passive74-tips-x5 (replaced by Option C print-review218 mock212-tips-full-x5 9e8e670bd834)",
    "a1fb6ab9957a52e4606e3a0a7cbb84f7b9afe1b460f8416434f55428f686e139": "permanently removed print-review118 plate118-pip-clamps-x3-distal-down (3 cosmetic PIP clamps removed per padclamp197; keep all 5 MCP clamps)",
    "8565b14937f4ae83f1f79a9d68b4f6f82fcd9a8b552c83da0d9f5e28c9cf5720": "retired pre-C passive-guide125 A4 PDF (replaced by Option C size220 A4 PDF d2abca03fa66)",
    "0427991a9f7541ba3c69c1146df965aa5267a344e104b58a7fd11d374d1ca0fe": "retired pre-C passive-guide125 Letter PDF (replaced by Option C size220 Letter PDF eb8a57b5d76f)",
    "11b48271e28dbadb487eb78813eea0cf721be9c306254208b62c61cfca0bb305": "retired provisional pre-C size-check A4 PDF (replaced by Option C final size220 A4 PDF f2f39a6ff6ed)",
    "fc3c2ddd0e2b981dfc8ebbfbb6cdd00258d24244a26032255b2673d1bbd222c8": "retired provisional pre-C size-check Letter PDF (replaced by Option C final size220 Letter PDF dfc38afb5a96)",
    "b4be8bd95ac1753c6675edede73adac5a05ac0b8a00bb17d748b0de0af0f53f5": "retired pre-C print-review34 loom-fit32-plate (replaced by Option C print-review226 loom225 273cedb244c2)",
    "1ad55baab42a2de179569eab1797308ac2ef37593492a6deef67d633632d30c8": "retired pre-C print-review44 slim-t44-tips-x5 (replaced by Option C print-review219 slim-c219-tips-x5 42b396bd9bb5)",
    "6cdcd5978d278f10342927aeb4c9cf7c7a6214b57772dddd90fe8381229566ec": "retired pre-C print-review4 slim-d14-palm-guard (replaced by Option C print-review219 slim-c219-palm-guard c77636120635)",
    "99e8b6317ed212d16db80b326535fdf2bd90afff44dd982f9f8235fd1b0217d1": "retired pre-C print-review170 8-blocker palm_frame (Option C bare palm_frame pending new 226)",
    "564c5be439d8b1552ea11f708e57c2734ddc8c0e373ebf56f446aa7950545e84": "retired pre-C print-review86 opus-shield-plate-shield (replaced by Option C print-review220 ca73635921a8)",
    "8c8e7aa04c6514838557d564f295acd466a4c007e79368739389cce45fbbe438": "retired pre-C print-review86 opus-shield-plate-palm (Option C plate_palm ON HOLD pending independent reslice)",
    "de15f7721de776edd239f40a1ad3c5f08a6c83acd8eaaced5a8b0b7f4d9f3c1c": "retired pre-C print-review86 opus-shield-plate-palm-grip (replaced by Option C print-review220 3428cb54ee76)",
    "c76a9127cf289a39ddc6c96657059ad9655c22f9def4c169e4cd988e11c9cc7f": "retired pre-C print-review147 opal141-spread-caps-x4 (replaced by Option C print-review220 5171dc747da2)",
    "5ae37e2519be04844478fa20b300a2f443cac3dd84375a118d3ca876c4fcaeb7": "retired pre-C print-review116 plate110-s2c-back-panels-x5 (replaced by Option C print-review220 7a0a549ee8fa)",
    "9ec4cee8b5742d2a70ee2116aae9ae1764b3fb2e0dd08b37074cef34643db5ce": "retired pre-C print-review141 opal118-pip-backs-ring-little-x2 (replaced by Option C print-review220 d20a82a91b47)",
    "0ba9bf8530c6ed36dde8509400e31c8cdfd5f2f83f217feb6992e9dfd03f8c56": "retired pre-C print-review147 opal141-index-pip-back-x1 (replaced by Option C print-review220 46b804f84d1e)",
    "02677d7f843203c1972b3aaea024417714aa06ee333d58b50cd0e1576b008484": "retired pre-C print-review188 thick179 4 PETG nails (replaced by Option C print-review220 a83fb7176670)",
    "2cc652d9572628a64a8e0d650060e56e0db51499efc12f28c7e8471d0d92a3ae": "retired pre-C print-review173 cast173 index mold (replaced by Option C print-review225 cast224 010f1056fd38)",
    "bdd607a81aaeafdc8a3819ceacc115ab590a57b54f0201a172d901ecd3e8b67a": "retired pre-C print-review185 cast173 middle mold (replaced by Option C print-review225 cast224 34adef0c848f)",
    "6f36414dfc478b9df8afb1b7b6b4df7a24a0345035fbab1c2c1a6b7fbf211283": "retired pre-C print-review173 cast173 ring mold (replaced by Option C print-review225 cast224 ca62f31f5225)",
    "6a71a45a1f6b01373d3a42ab0bdaf86a2254d1bbc1f4ce2b32fc43aa71f86fbc": "retired pre-C print-review173 cast173 little mold (replaced by Option C print-review225 cast224 441184caebfe)",
    "46ff90f0cb8f31c71f909f02e0b56f8225db69929eb029876971ec0bbbc1989f": "superseded Option C print-review219 palm_frame (z=16.68 air-start dot; replaced by print-review229 idir30 f0a54c7f9db5)",
    "bc536e529fcf6a92efb8304be40b69818f047f2f66ab075b940c7499ed0c0031": "superseded Option C print-review228 palm_frame (z=16.68 unsupported internal infill dot; replaced by print-review229 idir30 f0a54c7f9db5)",
    "e9f1736d2a9d27441543874dc2d8621a042f907273b946acb9bd1d711e479fd6": "retired pre-C print-review80 115.49 mm form74 dressing form (replaced by Option C rev7 print-review235 form232 b207af9f674f)",
    "da2d3c79d479eae743f86da0d59ba5b46c75ff2200fb6b9e84f6ff36fa302360": "retired pre-C knit90 middle_trial_p58 A4 PDF (replaced by Option C sew232 middle_trial_c221 A4 12760ca4b09c)",
    "97b45fd175ec3f839bbab56bf998ee5e72a3f6b79419fd4325b189c0038bd06b": "retired pre-C knit90 middle_trial_p58 Letter PDF (replaced by Option C sew232 middle_trial_c221 Letter b16c86a8ce25)",
    "e38c8b0f356192c6b055652bfe8ba51c0bf94b82e0939b2714d0b316675e1e20": "retired pre-C knit90 middle_trial_p58 1:1 SVG (replaced by Option C sew232 middle_trial_c221 SVG 74c6b8f9f272)",
    "441184caebfe055955747eaa6fc38a1a930845920f52f16878644234249de8b2": "superseded stock Option C print-review225 cast224-little-mold-3pcs (replaced by A2 relief print-review236 cast235-R-little-A2-mold-3pcs 9c4fe462da82)",
    "32ade6f4e9d42d51ea5e13ff6b1244fb65a23cdf52bb23b0e729009323cc89a9": "superseded stock Option C cast224 prod_c_little_mold_neg.stl (replaced by A2 relief cast235 prod_c_R_little_A2_mold_neg.stl 041b8fd49a2c)",
    "a5bce7cfc005939c5c2873b8394ce73bbba417156c97152705e76529f22039e7": "obsolete pre-C print-review192 seam-nails190 middle pair (replaced by Option C print-review238 seam235 4ad8aaa0fff5)",
    "d40b9e25a1fdc336aef76d9aea9c4daba19945c3bbefd5f26a30dda32f3b8ba8": "obsolete pre-C print-review192 seam-nails190 remaining 8 tools (replaced by Option C print-review238 seam235 4669df33b70b)",
    "e0fcbdc385a57b417aaae213a576876322f352f308e9dda8567aa3928fe9cae4": "obsolete pre-C seam-nails190/kit/manifest.json (replaced by Option C seam235/transfer/manifest.json a0a8be2647be)",
    "ee2a4a494818fcd3a114f8820022fa116fff891b664e395135ba3dacbc9b604f": "obsolete pre-C seam-nails190/kit/nails_a4.pdf (replaced by Option C seam235/transfer/nails_a4.pdf)",
    "c723355c3d6e53f83ead0a62030358654615f8fd120b537d95ce2f33a73bbf37": "obsolete pre-C seam-nails190/kit/nails_letter.pdf (replaced by Option C seam235/transfer/nails_letter.pdf)",
    "fbadc0b314c3f341c37d8e7e598625ec28936784a05195f7bc14082aad5fcd6a": "obsolete pre-C seam-nails190/kit/nails_true_size.svg (replaced by Option C seam235/transfer/nails_true_size.svg)",
    "4bba30e2af6fd7731f207e1658f8d6bc1b5c7048ac841e57a89d5b12a758fd55": "obsolete pre-C seam-nails190/kit/nails_cut_only.svg (replaced by Option C seam235/transfer/nails_cut_only.svg)",
    "54a24312883be00d38c676799e9ffcb7b648c8db9eb1b8150dd7b11507348f62": "rejected print-review238 seam235-all-ten a60_f15_t25 candidate (ring_form air start at z=0.52; replaced by arachne65 a502511a3807)",
    "2af6327f165de29c69606b69633e1c025aa1ecb0d498188ffa8810b359e84d5f": "obsolete pre-661e74ac palm_fit214 radial frame crop (5.428 cm3, print-review215; replaced by palm253-frame-crop-2blk 3cb20c714590 in print-review253)",
    "45e3744592b84849c9b873223772c3a21ffebe628077e527710b2b1cea26e931": "withdrawn 4b-thumb-wire-jig thumbjig144 plate (print-review152; incompatible per jig252 & superseded by R120 L8 thumb_cmc_yoke/loom_thumb_mcp)",
    "24ab6ced4bac43b28019630b0522ced74d4d97b3b187a90efe5fcaadf81b5007": "withdrawn 4b-thumb-wire-jig thumbjig144 arm.stl (incompatible per jig252 & superseded by R120 L8)",
    "c952cb9390d2844ecd8029e332c2b551662d515b1cfcc42323bb82129bd29fd3": "withdrawn 4b-thumb-wire-jig thumbjig144 cap.stl (incompatible per jig252 & superseded by R120 L8)",
    "29f6adbeeba9fce6d7acd017e6f4abe2afadbb0e9c33077c54d1b1d3541469ea": "withdrawn 4b-thumb-wire-jig thumbjig144 cutter.stl (incompatible per jig252 & superseded by R120 L8)",
    "68002b80fbbb234d3625f51030917289d70aa4111cec04f069f191029cf258fd": "withdrawn 4b-thumb-wire-jig thumbjig144 fixed_post.stl (incompatible per jig252 & superseded by R120 L8)",
    "ced7d72828874e294835ef0699503ec97fd852fa590ca41ac997c66a17a9d2da": "withdrawn 4b-thumb-wire-jig thumbjig144 moving_post.stl (incompatible per jig252 & superseded by R120 L8)",
    "349462bd668872ccc7660362f3a6601f40731059188fb49d29a5493827975676": "withdrawn 4b-thumb-wire-jig thumbjig144 plate.stl (incompatible per jig252 & superseded by R120 L8)",
    "0772140c63be7da6b29301ec9f9b185b4dd678c16649f3ca0fc6dff3b10470f4": "withdrawn 4d-opposition-wire-jig opp177 plate (print-review177; incompatible per jig252: 0.63 mm harness fails 1.20 mm height & clashes post rims; opp252 is TEST ONLY)",
    "51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11": "superseded 2-passive-hand trial11-nowaste-plate4-thumb (pre-R120-L8 thumb CMC/MCP orientation; requires new R120 L8 passive thumb plate)",
    "9e8e670bd8347fa14a46f89d3275fb47565e5e2e0b9fa9bdc9da1d308801677f": "superseded 2-passive-hand mock212-tips-full-x5 (pre-R120-L8 multi-tip plate; replaced by R120 L8 passive256 / print-review256)",
    "e7dbf029dbb2a2985844a4c9b19611651e8e87644ae2b25a40c2f11457504969": "superseded 2-passive-hand mock212-tips-short-alt-x5 (pre-R120-L8 multi-tip plate; replaced by R120 L8 passive256 / print-review256)",


    "4669df33b70b46db62df449d04002fe1081be2f07d78876e6b5e3e7dda265717": "superseded 2e-seam-film-nails seam235-remaining-eight (0.36-0.44 mm mismatch on all 5 archived nail forms vs 0.05 mm criterion on R120 L8 sleeve)",
    "a502511a38079d4bf3b3a4904a08b43e42d34e949147ee5c1294d3c5f95e0b58": "superseded 2e-seam-film-nails seam235-all-ten (0.36-0.44 mm mismatch on all 5 archived nail forms vs 0.05 mm criterion on R120 L8 sleeve)",
    "4ad8aaa0fff5843ceb350d60294f834b21c3ed589756ebef1d0f2babcf6aa664": "superseded 2e-seam-film-nails seam235-middle-trial-2pcs (0.36-0.44 mm mismatch on all 5 archived nail forms vs 0.05 mm criterion on R120 L8 sleeve)",
    "b207af9f674ff7e59506db5410c9f148e1e271dfda3b3dd581ffe1887fdbc3d7": "superseded 2b-cold-sleeve-form form232-dressing-form-middle (obsolete matched glove/finger form withdrawn until R120 L8 matched rechecks)",
    "5b0ca96aaf304954412ce00466b93582de01d499d6ccad1aead02f8f2075fa71": "superseded 2b-cold-sleeve-form dressing_form_middle.stl (obsolete matched glove/finger form withdrawn until R120 L8 matched rechecks)",
}
YOKE_UNPOWERED_SURROGATE_STL_SHA256 = "4b6178c14e3cd5de92737c00fe018d6c020bca849eaa5d5363bf1b81641f036c"
# The two superseded sheets stay blocked under every filename.
SUPERSEDED_PRE_R120L8_SIZE_CHECK_DIGESTS = {
    "f2f39a6ff6eda637b23ec729781e5d06711db6e9077c95cadc63b18769aa54e5": "pre-R120-L8 size-check A4 PDF (old thumb landmarks; regenerate against R120 L8 before release)",
    "dfc38afb5a969b1eeb2da2ed04c5b52e88844ab99738db09b54790a3aa721977": "pre-R120-L8 size-check Letter PDF (old thumb landmarks; regenerate against R120 L8 before release)",
}
FORBIDDEN_PART_DIGESTS.update(SUPERSEDED_PRE_R120L8_SIZE_CHECK_DIGESTS)
FORBIDDEN_PART_DIGESTS.update({
    "2d6f5a7fb1d9e3acd529e0a4488a49ed7c95722317e773d4a90ff27e93aecc0a": "held 8b-plate-palm-covers",
    "3428cb54ee763796af7204c3b03beae6b7b7c15d96e67c92f6d309a9ba69c56c": "held 8b-plate-palm-covers",
    "ca73635921a84aed71c5deb4f7353f3b53ed13c96b3121eb2c78ca361588fb0e": "held 8b-plate-palm-covers",
    "76f3793b888650e2fde5802efc8051cebb51624e4bf76da12dc0c048a32dcb65": "held 8d-thumb-asymmetric-trial",
    "846ccf41cedc91d8d09a4fa8b15b4c63370501fa24b0a7db02cdac7e2e42781d": "held 8d-thumb-asymmetric-trial",
})
CARRYOVER_PLATES = {
    "98cb180097d35f330cde670dcc9c2a16e99c97f12d1cf64ea8535d1e6d28dbb1":
        "8c-plate-digit-covers/plate110-s2b1-standing-clamps-x2_PETG_L0.12_no_sup.3mf",
    "7a6568a852cb3fc1e4e0e13e2fd994dbaacc2b827b8ec2b8a84fdc3a8318a89f":
        "8c-plate-digit-covers/plate121-thumb-mcp-back-distal-pitch28_PETG_L0.12_sup45.3mf",
}
HELD_MOTOR_KIT_IDS = frozenset({
    "8-slim-powered-parts",
    "8a-palm-insert-coupons",
    "8b-plate-palm-covers",
    "8d-thumb-asymmetric-trial",
    "8e-plate-four-finger-nails",
    "10b-thumb-pad-mold",
    "10c-cast224-pad-molds",
})
# Explicit per-project SHA-256 allowlist for reviewed tight-gap missing_edge_count cautions.
# Never auto-approve missing_edge_count on arbitrary published projects.
MISSING_EDGE_ALLOWLIST = {
    "d583271a29e30886e54556d4ef33441119113211fb87196549d138ebd5b1e3b5": "cuff-release93-glove-collar tight 0.25-0.30 mm latch split gap",
    "3cb20c7145902ec6b96dbfe2185b224c9fe51ffa3a2017116db04c13839dd554": "print-review253 Option C palm253-frame-crop-2blk single 0.088 mm2 missing_edge at z=6.44 mm (enc=0.0, 0.000 mm3 pocket support)",
    "8335b2b5ea07260280327581eedffab0cd76f1d63bdf370dee8dece4fc851f1f": "print-review218 Option C mock212-palm inherited 2-layer M3 counterbore sequential bridge (11 missing_edge boxes, all 4 outer walls intact)",
    "273cedb244c2cf127b3c595725319f592f645c8c98f76c1f5ebbdddd2cf7ac77": "print-review226 Option C loom225 single sub-threshold 0.076 mm2 review feather at z=13.80 mm",
}
# Explicit per-project SHA-256 allowlist for reviewed support-free bridge cautions (tot_oh / oh).
# Never auto-approve arbitrary overhangs on published projects.
OVERHANG_ALLOWLIST = {
    "8602f9d572a316d265d8fa3989bba759c1344750ce395cb62704a132d76348e0": "print-review178 thumb_stencil_cradle_bed single 0.8 mm bridge (5.57 mm reach, 18.77 mm2)",
    "3cb20c7145902ec6b96dbfe2185b224c9fe51ffa3a2017116db04c13839dd554": "print-review253 Option C palm253-frame-crop-2blk single short overhang (1.44 mm reach / 0.63 mm2 at z=13.80 mm; enc=0.0, 0.000 mm3 pocket support)",
}
ALLOWED_PROJECT_METADATA = {"Metadata/project_settings.config", "Metadata/model_settings.config"}
ALLOWED_OBJECT_META_KEYS = {"name", "extruder", "wall_generator"}


def verify_per_object_project(path: Path, expected_sha: str) -> None:
    """Strictly validate an allowlisted per-object-settings 3MF (zero G-code/macros/unapproved metadata)."""
    actual = sha256(path)
    if actual != expected_sha or actual not in PER_OBJECT_ALLOWLIST:
        raise Refused(f"{path.name}: digest {actual[:12]} is not in PER_OBJECT_ALLOWLIST")
    expected_overrides = PER_OBJECT_ALLOWLIST[actual]
    with zipfile.ZipFile(path, "r") as zf:
        names = zf.namelist()
        for member in names:
            low = member.lower()
            if low.endswith((".gcode", ".gco", ".bgcode", ".nc", ".py", ".sh", ".bat", ".ps1", ".js")):
                raise Refused(f"{path.name}: forbidden G-code or macro member {member}")
            if member.startswith("Metadata/") and member not in ALLOWED_PROJECT_METADATA:
                raise Refused(f"{path.name}: unapproved metadata member {member}")
        if "Metadata/project_settings.config" not in names or "Metadata/model_settings.config" not in names:
            raise Refused(f"{path.name}: missing required Metadata config for per-object project")
        proj_cfg = json.loads(zf.read("Metadata/project_settings.config").decode("utf-8"))
        if proj_cfg.get("wall_generator") != "classic":
            raise Refused(f"{path.name}: global wall_generator must be classic, got {proj_cfg.get('wall_generator')!r}")
        root = ET.fromstring(zf.read("Metadata/model_settings.config"))
        found_overrides: dict[str, dict[str, str]] = {}
        for obj in root.findall("object"):
            obj_meta = {m.attrib.get("key", ""): m.attrib.get("value", "") for m in obj.findall("metadata")}
            extra_keys = set(obj_meta) - ALLOWED_OBJECT_META_KEYS
            if extra_keys:
                raise Refused(f"{path.name}: unapproved object metadata keys {sorted(extra_keys)}")
            obj_name = obj_meta.get("name", "")
            if "wall_generator" in obj_meta:
                found_overrides[obj_name] = {"wall_generator": obj_meta["wall_generator"]}
        if found_overrides != expected_overrides:
            raise Refused(f"{path.name}: per-object overrides {found_overrides} != allowlisted {expected_overrides}")


def _read_python_constants(path: Path) -> dict[str, object]:
    """Read top-level literal assignments from a Python source lock file without importing it."""
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    constants: dict[str, object] = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            try:
                constants[node.targets[0].id] = ast.literal_eval(node.value)
            except (ValueError, TypeError):
                pass
    return constants


def _nested_get(mapping: dict, dotted: str):
    cur: object = mapping
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return None
        cur = cur[part]
    return cur


def verify_source_hashes(manifest_label: str, data: dict, spec: dict, hand_root: Path) -> None:
    """Enforce current cover/nail/tooling source hashes instead of accepting skeleton_sha256 alone."""
    source = data.get("source")
    schema = str(data.get("schema", ""))
    if schema == "hand20-seam-nails/1":
        lock_file = hand_root / "qualification/seam_nails/source.py"
        if lock_file.is_file():
            consts = _read_python_constants(lock_file)
            if not isinstance(source, dict):
                raise Refused(f"{manifest_label} missing source block required by qualification/seam_nails/source.py")
            live_glove = consts.get("GLOVE_SHA")
            if isinstance(live_glove, str) and source.get("balanced_glove") != live_glove:
                raise Refused(
                    f"{manifest_label} stale Seam glove hash "
                    f"({str(source.get('balanced_glove', ''))[:12]} != live {live_glove[:12]} in qualification/seam_nails/source.py)"
                )
            live_nails = consts.get("NAIL_SHA")
            if isinstance(live_nails, dict):
                got_nails = source.get("nails") if isinstance(source.get("nails"), dict) else {}
                for digit, expected in live_nails.items():
                    if got_nails.get(digit) != expected:
                        raise Refused(
                            f"{manifest_label} stale Seam {digit} nail hash "
                            f"({str(got_nails.get(digit, ''))[:12]} != live {str(expected)[:12]} in qualification/seam_nails/source.py)"
                        )
            live_rev = consts.get("REVISION")
            if isinstance(live_rev, str) and source.get("revision") != live_rev:
                raise Refused(
                    f"{manifest_label} stale Seam source revision "
                    f"({source.get('revision')!r} != live {live_rev!r} in qualification/seam_nails/source.py)"
                )
            live_mfs = consts.get("MANIFEST_SHA")
            if isinstance(live_mfs, dict) and isinstance(source.get("manifests"), dict):
                got_mfs = source["manifests"]
                for pose_k, expected in live_mfs.items():
                    if got_mfs.get(pose_k) != expected:
                        raise Refused(
                            f"{manifest_label} stale Seam {pose_k} manifest hash "
                            f"({str(got_mfs.get(pose_k, ''))[:12]} != live {str(expected)[:12]} in qualification/seam_nails/source.py)"
                        )
    if schema.startswith("hand20-pearl-nails/") or spec.get("require_non_skeleton_source"):
        if not isinstance(source, dict):
            raise Refused(f"{manifest_label} missing source hash block (cannot rely on skeleton alone)")
        non_skel = {k: v for k, v in source.items()
                    if k not in ("skeleton_sha256", "pose", "released_export") and v}
        if not non_skel:
            raise Refused(f"{manifest_label} carries skeleton_sha256 only without cover/nail source hashes")
        if schema.startswith("hand20-pearl-nails/"):
            lock_file = hand_root / "qualification/pearl_nails/source.py"
            if lock_file.is_file():
                consts = _read_python_constants(lock_file)
                for const_name, key in (("SKIN_SHA", "organic_skin"), ("APPROVED_MANIFEST_SHA", "manifest_sha256")):
                    expected = consts.get(const_name)
                    if isinstance(expected, str) and source.get(key) != expected:
                        raise Refused(
                            f"{manifest_label} stale Pearl {key} "
                            f"({str(source.get(key, ''))[:12]} != live {expected[:12]} in qualification/pearl_nails/source.py)"
                        )
                live_nails = consts.get("NAIL_SHA")
                if isinstance(live_nails, dict):
                    got_nails = source.get("nails") if isinstance(source.get("nails"), dict) else {}
                    for digit, expected in live_nails.items():
                        if got_nails.get(digit) != expected:
                            raise Refused(
                                f"{manifest_label} stale Pearl {digit} nail hash "
                                f"({str(got_nails.get(digit, ''))[:12]} != live {str(expected)[:12]} in qualification/pearl_nails/source.py)"
                            )
    for dotted, expected in sorted((spec.get("source_hashes") or {}).items()):
        actual = _nested_get(source if isinstance(source, dict) else {}, dotted)
        if actual != expected:
            raise Refused(f"{manifest_label} source.{dotted} hash mismatch ({str(actual)[:12]} != {str(expected)[:12]})")
    for ref, expected in sorted((spec.get("repo_files") or {}).items()):
        root, _, rel = ref.partition(":")
        if root != "hand" or not rel:
            raise Refused(f"{manifest_label} repo_files entry must use hand: prefix, got {ref!r}")
        target = hand_root / rel
        if not target.is_file() or target.is_symlink():
            raise Refused(f"{manifest_label} locked repo file missing or symlink: {ref}")
        actual = sha256(target)
        if actual != expected:
            raise Refused(f"{manifest_label} repo file {ref} drifted ({actual[:12]} != {expected[:12]})")


class Refused(Exception):
    pass


def minutes(text: str) -> str:
    """'1h 11m 53s' -> 'about 1 h 12 min'."""
    units = dict((u, int(n)) for n, u in re.findall(r"(\d+)([dhms])", text))
    total = units.get("d", 0) * 1440 + units.get("h", 0) * 60 + units.get("m", 0) + round(units.get("s", 0) / 60)
    hours, rest = divmod(total, 60)
    return f"about {hours} h {rest} min" if hours else f"about {rest} min"


def slicing(record: Path, project: Path) -> dict | None:
    """Find one project's entry in any of the five record layouts we have."""
    data = json.loads(record.read_text(encoding="utf-8"))
    rows = (data if isinstance(data, list)
            else data.get("accepted_plates") if isinstance(data, dict) and "accepted_plates" in data
            else data.get("delivered_plates") if isinstance(data, dict) and "delivered_plates" in data
            else None)
    if isinstance(rows, list):  # a print review's plates.json (review1/2/3/5 list, review4 accepted_plates, review30 delivered_plates)
        for row in rows:
            if row.get("project") == project.name:
                errors = list(row.get("gate_errors", []))
                if (row.get("same_motion_as_prior") is False
                        or row.get("deterministic_reopen") is False
                        or row.get("deterministic_reopen_x2") is False):
                    errors.append("reopen motion differed from prior slice")
                return {"time": row["time"], "grams": row["grams"], "sha256": row.get("project_sha256"),
                        "errors": errors, "look": row.get("needs_a_look", [])}
    elif isinstance(data, dict) and any(k in data for k in (
            "plates", "published_plates", "published_dev_plate", "part_a_palm_frame_8blk",
            "full_palm_corrected_separate", "radial_crop_trial_separate",
            "full_palm_8blk_clean_separate", "radial_crop_pilot_separate")):
        entries = list(data.get("plates", data.get("published_plates", [])))
        for key in ("published_dev_plate", "part_a_palm_frame_8blk",
                    "full_palm_corrected_separate", "radial_crop_trial_separate",
                    "full_palm_8blk_clean_separate", "radial_crop_pilot_separate"):
            if isinstance(data.get(key), dict):
                entries.append(data[key])
        for plate in entries:
            row = plate.get("slice", plate) if isinstance(plate, dict) else {}
            row_name = Path(str(row.get("project") or row.get("project_file") or row.get("file") or "")).name
            if row_name == project.name:
                raw_errors = list(row.get("errors", row.get("gate_errors", row.get("bad", []))))
                look = list(row.get("needs_a_look", [])) + list(row.get("review", []))
                status_val = str(row.get("status", ""))
                proj_sha = row.get("project_sha256")
                errors = []
                for err in raw_errors:
                    if (proj_sha in MISSING_EDGE_ALLOWLIST
                            and isinstance(err, str)
                            and "uncovered wall areas" in err):
                        look.append(err)
                    else:
                        errors.append(err)
                if status_val.upper().startswith("WITHHELD"):
                    errors.append(f"status={status_val}")
                for counter in ("bad_count", "floating_count", "fl", "tot_fl",
                                "tot_true_gaps", "tot_gaps", "tot_disc", "moves_outside_bed"):
                    if row.get(counter, 0):
                        errors.append(f"{counter}={row[counter]}")
                oh_val = row.get("tot_oh", row.get("oh", 0))
                if oh_val:
                    if (proj_sha in OVERHANG_ALLOWLIST
                            and (row.get("passed") is True
                                 or str(data.get("verdict", "")).upper().startswith("PUBLISHED_PASS")
                                 or row.get("deterministic_reopen_x2_1thread") is True)
                            and not row.get("bad_count", 0)
                            and not errors):
                        look.append(f"oh={oh_val} ({OVERHANG_ALLOWLIST[proj_sha]})")
                    else:
                        errors.append(f"tot_oh={oh_val}")
                miss_val = row.get("missing_edge_count", row.get("miss", row.get("tot_miss", 0)))
                if miss_val:
                    if (proj_sha in MISSING_EDGE_ALLOWLIST
                            and status_val.lower() in ("published", "published_pass", "")
                            and not row.get("bad_count", 0)
                            and not errors):
                        look.append(f"missing_edge_count={miss_val}")
                    else:
                        errors.append(f"missing_edge_count={miss_val}")
                if (row.get("same_motion_as_prior") is False
                        or row.get("deterministic_reopen") is False
                        or row.get("deterministic_reopen_x2") is False
                        or row.get("deterministic_reopen_x2_1thread") is False):
                    errors.append("reopen motion differed from prior slice")
                return {"time": row.get("time") or row.get("estimated_time", ""), "grams": row["grams"],
                        "sha256": row.get("project_sha256"), "errors": errors, "look": look}
    elif isinstance(data, dict) and record.stem == project.stem:  # one record beside its project
        return {"time": data["time"], "grams": data["grams"], "sha256": None,
                "errors": data.get("errors", []), "look": []}
    return None



RELEASE = "hand20.r120l8.v40"
PASSIVE = "2-passive-hand"
COVERS = "8c-plate-digit-covers"
WITNESS = "fit-only"
RECIPE_SHA256 = "a47483b0df26724e6675d5f058f6d90d5af4e00d0828b8df245e77f439b3389c"
READ_ERRORS = (Refused, OSError, ValueError, TypeError, KeyError, AttributeError,
               IndexError, ET.ParseError, zipfile.BadZipFile)


def require(ok, message):
    if not ok:
        raise Refused(message)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def release_config(scope):
    """The two editions share one immutable project and evidence inventory."""
    path = HERE / "library.json"
    require(sha256(path) == RECIPE_SHA256, "library.json differs from the reviewed v40 recipe")
    config = read_json(path)
    require(scope in {"all", "unpowered"}, "invalid release scope")
    config["scope"] = scope
    if scope == "unpowered":
        config["kits"] = [k for k in config["kits"] if k["id"] not in HELD_MOTOR_KIT_IDS]
        config["title"] = "HAND20 R120 L8 unpowered fit kits"
        config["not_included"].insert(0, ["Mechanism, casting and machining",
                                           "These references are held separately in the full digital library."])
        config["start"][-1].update(text="One unpowered polymer fit witness. Keep it off the moving mechanism.",
                                   links=[["Fit witness", "fit-only/index.html"]])
        # The mandrel is included here. Its companion mold is only in the full library.
        for kit in config["kits"]:
            if kit["id"] == "4e-little-a2-fit-tools":
                kit.update(json.loads(json.dumps(kit).replace("cast235 in 10c-cast224-pad-molds",
                                                             "cast235, held separately")))
    return config


def checksums(path):
    rows = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        digest, sep, rel = line.partition("  ")
        require(sep and re.fullmatch("[0-9a-f]{64}", digest) and rel not in rows
                and "\\" not in rel and not Path(rel).is_absolute()
                and all(p not in ("", ".", "..") for p in rel.split("/")),
                f"{path.name}: duplicate or unsafe checksum entry")
        rows[rel] = digest
    return rows


def verify_bytes(root, expected, *, exact=False):
    """Validate the independent inventory before opening any package metadata."""
    require(root.is_dir() and not root.is_symlink(), "missing or linked input directory")
    if exact:
        entries = list(root.rglob("*"))
        require(not any(p.is_symlink() for p in entries), "symlink in library or input")
        files = {p.relative_to(root).as_posix() for p in entries if not p.is_dir()}
        require(files == set(expected), f"inventory mismatch: {sorted(files ^ set(expected))[:3]}")
    for rel, digest in expected.items():
        p = root / rel
        require(p.is_file() and p.resolve() == p and sha256(p) == digest,
                f"{rel}: missing, linked or changed since review")


def inventory(config):
    """Return only permitted destination -> (source reference, digest) pairs."""
    result = {}
    rev = config["review"]

    def add(rel, ref, digest):
        require(rel not in result and digest not in FORBIDDEN_PART_DIGESTS, f"{rel}: duplicate or forbidden")
        result[rel] = (ref, digest)

    for kit in config["kits"]:
        kid = kit["id"]
        require(kid not in config["withheld_kits"] + rev["archived_designs"], f"{kid}: withdrawn")
        for p in kit["projects"]:
            ref = p["file"]
            rel = ref.removeprefix("cache:")
            require(rel.startswith(kid + "/") and rel.endswith(".3mf"), f"{kid}: misplaced project")
            add(rel, ref, p["sha256"])
        for ref in [*kit["files"], *kit["stl"], *(g[1] for g in kit["guides"])]:
            rel = ref.removeprefix("cache:")
            require(rel.startswith(kid + "/"), f"{kid}: misplaced record")
            add(rel, ref, rev["support_sha256"][rel])
    if config["scope"] == "all":
        rel = rev["machining"]
        add(rel, "cache:" + rel, rev["support_sha256"][rel])
    for ref, digest in config["size_check"]["sheet_sha256"].items():
        add("size-check/" + Path(ref).name, ref, digest)
    for sub, src, key in [(PASSIVE, "passive", "passive_evidence"), (COVERS, "cover", "cover_evidence")]:
        for name, digest in rev[key].items():
            add(f"{sub}/audit/{name}", f"{src}:{name}", digest)
    return result


def verify_inputs(config, roots):
    """Verify the closed review set, independent audits and actual current source locks."""
    import restore_print
    rev = config["review"]
    src = config["source_revision"]
    stage, hand = roots["cache"], roots["hand"]
    for root, pin in [(stage, "stage_sums_sha256"), (roots["passive"], "passive_sums_sha256")]:
        verify_bytes(root, {SUMS: rev[pin]})
        verify_bytes(root, {**checksums(root / SUMS), SUMS: rev[pin]}, exact=True)
    verify_bytes(roots["cover"], rev["cover_evidence"])
    errors, _ = restore_print.verify_print_dir(stage, hand, allow_internal_review=True)
    require(not errors, "review inputs: " + ", ".join(errors[:3]))
    partial = read_json(stage / "PARTIAL_MANIFEST.json")
    require(partial["status"] == "PARTIAL_STAGING_NOT_COMPLETE_RELEASE" and
            all(partial["target_" + key] == src[key] for key in ("profile_sha256", "skeleton_sha256", "wire_stamp")),
            "wrong stage or mechanism identity")
    staged = checksums(stage / SUMS)
    staged.pop("PARTIAL_MANIFEST.json")
    require(len(partial["files"]) == len(staged) == partial["file_count"] and
            {r["path"]: r["sha256"] for r in partial["files"]} == staged, "stage manifest coverage mismatch")
    all_projects = {p["file"][6:] for k in release_config("all")["kits"] for p in k["projects"]}
    eligible = {rel for rel in staged if rel.endswith(".3mf")
                and rel.split("/")[0] not in rev["archived_designs"] and rel not in rev["excluded_optional"]}
    require(eligible == all_projects, "stage project distribution mismatch")
    for kit in config["kits"]:
        if kit["id"] in (PASSIVE, WITNESS):
            continue
        # Cross-check legacy human reviews against the pinned source pages. Never ship the old index.
        card = (stage / kit["id"] / "index.html").read_text(encoding="utf-8")
        for p in kit["projects"]:
            name, audit = Path(p["file"]).name, p["review"]
            rows = [r for r in card.split("</li>") if f'class="open" href="{name}"' in r]
            require(len(rows) == 1 and f'class="badge {audit["status"]}"' in rows[0] and
                    f'{audit["time"]} · about {audit["grams"]:g} g' in rows[0], f"{name}: review data changed")
    sc = hand / "docs/size-check"
    verify_bytes(sc, {Path(ref).name: digest for ref, digest in config["size_check"]["sheet_sha256"].items()})
    recheck = read_json(sc / "widths.recheck.json")
    verify_bytes(hand, {**src["method_files_sha256"], **recheck["sources"],
                        "slim/architecture/profile.json": src["profile_sha256"]})
    verify_bytes(sc, {"widths.json": recheck["widths_sha256"]})
    widths = read_json(sc / "widths.json")
    require(widths["status"] == "final" and widths["skeleton_sha256"] == src["skeleton_sha256"]
            and [r["manifest_sha256"] for r in recheck["robot_inputs"]] == [src["plate_manifest_sha256"]],
            "size-check does not bind the current Plate and passive sources")


def metadata(node):
    return {m.get("key"): m.get("value") for m in node.findall("metadata")}


def read_project(path, spec, face_counts=None):
    """Count actual printable instances independently of flat part labels and support blockers."""
    name = path.name
    require(sha256(path) == spec["sha256"], f"{name}: unreviewed project")
    if spec.get("per_object_settings"):
        verify_per_object_project(path, spec["sha256"])
    with zipfile.ZipFile(path) as archive:
        require(len(set(archive.namelist())) == len(archive.namelist()) and archive.testzip() is None,
                f"{name}: duplicate or corrupt members")
        model = ET.fromstring(archive.read("3D/3dmodel.model"))
        layout = ET.fromstring(archive.read("Metadata/model_settings.config"))
        settings = json.loads(archive.read("Metadata/project_settings.config"))
        require(model.get("unit") == "millimeter" and settings["printer_model"] == "Anycubic Kobra X"
                and settings["nozzle_diameter"] == ["0.4"] and settings["filament_type"] == [spec["material_code"]]
                and not settings["post_process"] and settings["print_sequence"] == "by layer"
                and settings["textured_plate_temp"] == (["75"] if spec["material_code"] == "PETG" else ["60"]),
                f"{name}: unexpected material, scale, printer or profile")
        objects = {o.get("id"): o for o in layout.findall("object")}
        model_objects = {o.get("id"): o for o in model.findall("./{*}resources/{*}object")}
        items = model.findall("./{*}build/{*}item")
        ids = [i.get("objectid") for i in items]
        require(len(items) == len(objects) == len(layout.findall("object"))
                and set(ids) == set(objects) == set(model_objects)
                and all(i.get("printable") == "1" for i in items)
                and len(layout.findall("plate")) == 1 and not metadata(layout.find("plate")).get("plater_name"),
                f"{name}: build distribution or plate name mismatch")
        brims, blockers, names = {}, [], []
        for oid in ids:
            obj = objects[oid]
            meta = metadata(obj)
            part = meta["name"].removesuffix(".stl")
            names.append(part)
            brims[part] = (0.0 if meta.get("brim_type", settings["brim_type"]) == "no_brim" else
                           float(meta.get("brim_width", settings["brim_width"])))
            normal = obj.findall("./part[@subtype='normal_part']")
            masks = obj.findall("./part[@subtype='support_blocker']")
            blockers.extend(metadata(m)["name"] for m in masks)
            components = model_objects[oid].findall("./{*}components/{*}component")
            require(len(normal) == 1 and len(obj.findall("part")) == len(masks) + 1
                    and sorted(x.get("objectid") for x in components) == sorted(x.get("id") for x in normal + masks),
                    f"{name}: model / slicer part mismatch")
            if face_counts is not None:
                obj_id = normal[0].get("id")
                comp = next(x for x in components if x.get("objectid") == obj_id)
                member = next(v for k, v in comp.attrib.items() if k.endswith("}path")).lstrip("/")
                resource = ET.fromstring(archive.read(member))
                mesh = resource.find(f"./{{*}}resources/{{*}}object[@id='{obj_id}']/{{*}}mesh")
                require(mesh is not None and len(mesh.find("{*}triangles")) == face_counts[part],
                        f"{name}: {part} triangle count mismatch")
                if part == "R120_L8_CMC_yoke_UNPOWERED_BED":
                    verts = [tuple(float(v.get(k)) for k in "xyz") for v in mesh.find("{*}vertices")]
                    faces = [tuple(int(t.get(k)) for k in ("v1", "v2", "v3")) for t in mesh.find("{*}triangles")]
                    require(meshes.same(meshes.measure(verts, faces), meshes.stl(path.parent / (part + "_mm.stl"))),
                            f"{name}: witness dimensions disagree with BED STL")
        require(sorted(names) == spec["build_objects"], f"{name}: wrong printable object names or quantities")
    return settings, brims, blockers


def release_evidence(config, files):
    """Read the independent auditors' records, never the old library manifest."""
    ref = config["source_revision"]
    rev = config["review"]
    load = lambda rel: read_json(files[rel])
    bindings = load(PASSIVE + "/audit/proof/binding.json")
    decision = load(PASSIVE + "/audit/readback.json")
    kit = load(PASSIVE + "/manifest.json")
    parts = load(PASSIVE + "/audit/proof/parts.json")["parts"]
    profiles = load(PASSIVE + "/audit/proof/profile.json")["projects"]
    reports = load(PASSIVE + "/audit/proof/operator.json")["projects"]
    operator = load(PASSIVE + "/print-review269/plates.json")
    kits = {k["id"]: k for k in config["kits"]}
    digests = {p["file"][6:]: p["sha256"] for p in kits[PASSIVE]["projects"]}
    active = decision["projects"]
    require(decision["passed"] is True and decision["decision"] == "INCLUDE_SEVEN_DIGITAL_PROJECTS"
            and all(decision[k] is False for k in ("printed_or_measured", "physical_print_authorized",
                                                  "powered_motion_authorized"))
            and active == bindings["active_projects"]
            and digests == {p: row["sha256"] for p, row in active.items()}
            and digests == checksums(files[PASSIVE + "/audit/ACTIVE_3MF_SHA256SUMS"])
            and sorted(r["provenance"] for r in active.values()) == ["library265"] * 5 + ["print-review269"] * 2
            and set(profiles) == set(digests) and bindings["optional_names_excluded"] == rev["excluded_optional"]
            and decision["proof_sha256"] == {p: h for p, h in rev["passive_evidence"].items()
                                             if p.startswith("proof/")}, "passive decision or project set mismatch")
    require(kit["schema"] == "hand20.passive_kit.manifest.v4"
            and bindings["kit_manifest_sha256"] == sha256(files[PASSIVE + "/manifest.json"])
            and bindings["reslice_sha256"] == kit["reslice_sha256"] == sha256(files[PASSIVE + "/reslice.json"])
            and bindings["target"]["geometry_sha256"] == kit["target"]["geometry_sha256"]
            and bindings["method_files_sha256"] == ref["method_files_sha256"]
            and bindings["wire_stamp"] == ref["wire_stamp"]
            and all(kit[k] == bindings[k] == ref[k] for k in ("profile_sha256", "skeleton_sha256"))
            and all(kit["target"][k] == ref[k] for k in ("roll_deg", "lift_deg")),
            "passive geometry or source mismatch")
    count = kit["counts"]
    require(len(parts) == len(kit["parts"]) == count["total_stl_files"] == 24 and
            {p["name"] for p in kit["parts"]} == set(parts) and
            sum(r["role"] == "hand_23" for r in parts.values()) == count["active_hand_parts"] == 23
            and [n for n, r in parts.items() if r["role"] == "gauge"] == ["gauge"], "hand/gauge count mismatch")
    for item in kit["parts"]:
        row = parts[item["name"]]
        # Retained 3MFs can use a different triangulation. Compare each artifact to its own signed record.
        # The source kit separates gauge/gauge.stl. The audited library collects all STLs under stl/.
        origin = "gauge/gauge.stl" if item["name"] == "gauge" else f'stl/{item["name"]}.stl'
        require(item["stl"] == origin, "unexpected source STL path")
        stl = files[PASSIVE + "/" + row["source_stl"]]
        with stl.open("rb") as stream:
            stream.seek(80)
            triangles = int.from_bytes(stream.read(4), "little")
        require(row["match_ok"] and item["stl_ok"] and item["watertight"]
                and stl.stat().st_size == 84 + 50 * triangles and triangles == item["triangles"]
                and row["source_stl"] == "stl/" + Path(origin).name
                and row["source_sha256"] == item["stl_sha256"] == sha256(stl),
                f'{item["name"]}: passive STL mismatch')
    with files[PASSIVE + "/bom.csv"].open(encoding="utf-8", newline="") as fp:
        rows = list(csv.DictReader(fp))
    require([r["item"] for r in rows[5:]] == ["PETG", "2.5 mm hex key"]
            and rows[-1]["qty hand"] == "1", "material or hand tool record mismatch")
    quantities = [int(row["qty hand"]) for row in rows[:5]]
    require(quantities == [17, 5, 0, 22, 15] and sum(quantities) == count["fastener_solids"] == 59
            and count["total_assembled_solids"] == 82, "passive hardware distribution mismatch")
    require(operator["review_id"] == "print-review269" and operator["verdict"] == "PUBLISHED_PASS_2_OF_2"
            and operator["frozen_passive256_sha256sums_digest"] == bindings["kit_sha256sums"]
            and operator["reslice_json_sha256"] == bindings["reslice_sha256"], "passive slicer binding mismatch")
    slices = {PASSIVE + "/" + row["project"]: row for row in operator["plates"]}
    require(set(slices) == set(reports) == {k for k, v in active.items() if v["provenance"] == "print-review269"},
            "wrong passive replacement projects")
    for rel, row in slices.items():
        proof = reports[rel]
        require(proof["deterministic_reopen"] and proof["bad"] == [] and proof["support_lines"] == 0
                and row["support_type_lines"] == 0 and row["motion_sha256"] == proof["motion_sha256"]
                and row["project_sha256"] == proof["project_sha256"] == digests[rel]
                and row["grams"] == proof["estimate_grams"] and row["time"] == proof["estimate_time"],
                f"{rel}: operator evidence mismatch")
    cov = load(COVERS + "/audit/placement.json")
    project = load(COVERS + "/audit/projects.json")
    require(cov["physical_test"] is False and cov["production_release"] is False
            and cov["bare"]["parts"] == 412 and cov["plate"]["parts"] == 443
            and cov["bare"]["artifacts_sha256"]["manifest.json"] == ref["bare_manifest_sha256"]
            and cov["plate"]["artifacts_sha256"]["manifest.json"] == project["plate_manifest_sha256"]
            == ref["plate_manifest_sha256"] and cov["wiring_stamp"] == ref["wire_stamp"]
            and all(cov[k] == ref[k] for k in ("profile_sha256", "skeleton_sha256"))
            and [cov[k + "_sha256"] for k in ("guard", "waypoints", "contacts")]
            == [ref["method_files_sha256"][s] for s in ("slim/architecture/motion_guard.py",
                 "slim/reach/results/waypoints.json", "slim/reach/results/contacts.json")],
            "cover checks reference another geometry or method")
    locked = {p["file"][6:]: p["sha256"] for p in kits[COVERS]["projects"]}
    require(locked == {k: h for k, h in project["files_sha256"].items() if k.startswith(COVERS + "/")}
            and set(project["reviewed_holds"]) == set(CARRYOVER_PLATES.values()), "digit cover approval mismatch")
    cover_parts = {k: v for k, v in project["parts"].items() if v["file"] in locked}
    require(len(cover_parts) == 18 and len(locked) == 7, "wrong cover distribution")
    pairs = {}
    for name, expected in (("production", 13237), ("projects_fit", 3508)):
        evidence = load(f"{COVERS}/audit/{name}.json")
        pairs[name] = sum(evidence[k] for k in ("fixed_pairs", "hinge_pairs", "other_moving_pairs"))
        require(pairs[name] == expected, f"{name}: incomplete focused pair evidence")
    recipe = load(WITNESS + "/sliceyoke256/recipe.json")
    yoke = load(WITNESS + "/sliceyoke256/plates.json")
    sel = yoke["selected"]
    require(yoke["verdict"] == recipe["status"] == "PUBLISHED_PASS"
            and recipe["policy"] == {"gcode_shipped": False, "geometry_edited": False, "unpowered_dry_fit_only": True}
            and recipe["quantity"] == recipe["scale"] == 1 and yoke["part_info"]["faces"] == 6906
            and recipe["bed_stl_sha256"] == yoke["part_info"]["stl_sha256"]
            == sha256(files[WITNESS + "/" + recipe["bed_stl"]])
            and sel["no_support_inside_total_mm3"] == sel["fl"] == sel["enc_mm3"] == sel["air_starts"] == 0
            and sel["island_z2p68_audit"]["caught"] and sel["thin_lip_z19p16_audit"]["present"]
            and sel["miss"] == 2 and sel["oh"] == 1 and len(sel["blockers_used"]) == 5,
            "unpowered yoke recipe, fit or support mismatch")
    slices[kits[WITNESS]["projects"][0]["file"][6:]] = sel
    for rel, row in slices.items():
        require(row["bad"] == [] and row["deterministic_reopen_x2_1thread"] is True
                and row["bounds"]["moves_outside_bed"] == 0 and row["project_sha256"] == sha256(files[rel]),
                f"{rel}: failed operator gate")
    return dict(parts=parts, profiles=profiles, covers=cover_parts, recipe=recipe, slices=slices,
                audit={"passive": decision["verified"], "focused_cover_pairs": pairs,
                       "cover_scope": "Seven digit-cover projects only. No global clearance or powered use.",
                       "yoke": "One unpowered BED witness with five support blockers."})


def reviewed_project(spec, files, evidence, inspect):
    rel = spec["file"][6:]
    kid = rel.split("/")[0]
    names = spec["build_objects"]
    faces = None
    if kid == PASSIVE:
        faces = {n: r["triangles"] for n, r in evidence["parts"].items() if r["project"] == rel}
    if kid == COVERS:
        faces = {n: r["project_faces"] for n, r in evidence["covers"].items() if r["file"] == rel}
    if kid == WITNESS:
        faces = {"R120_L8_CMC_yoke_UNPOWERED_BED": 6906}
    if faces is not None:
        require(sorted(faces) == names == spec["parts"], f"{rel}: evidence redistribution")
    row = evidence["slices"].get(rel)
    if inspect:
        settings, brims, blockers = read_project(files[rel], spec, faces)
        if kid == PASSIVE:
            prof = evidence["profiles"][rel]
            require(prof["profile_ok"] and not blockers
                    and all(settings[k] == v for k, v in prof["effective"].items())
                    and brims == {n: v["effective_brim_mm"] for n, v in prof["overrides"].items()},
                    f"{rel}: passive settings or brim mismatch")
            if row:
                require(brims == row["per_object_brim_mm"] and sorted(row["parts"]) == names
                        and all(settings[k] == v for k, v in row["settings"].items()),
                        f"{rel}: operator settings mismatch")
        if kid == WITNESS:
            require(sorted(blockers) == sorted(row["blockers_used"])
                    and all(settings[k] == v for k, v in evidence["recipe"]["settings"].items()),
                    "witness blocker or profile mismatch")
    if row:
        facts = dict(status="look", time=minutes(row["time"]), grams=row["grams"],
                     motion_sha256=row["motion_sha256"], layers=row["layers"])
    elif kid == PASSIVE:
        facts = dict(status="verified", time="", grams=None)
    else:
        facts = spec["review"]
    notes = [spec["look_note"]] if spec.get("look_note") else []
    return dict(spec, **facts, place=rel, why="", look_text=notes, quantity=len(names))


def release_fields(config, audit, home):
    return {"release_id": RELEASE, "source_revision": config["source_revision"], "home": home,
            "withheld_kits": config["withheld_kits"], "physical_holds": config["physical_holds"],
            "physical_print_authorized": False, "powered_motion_authorized": False,
            "production_release": False, "audit": audit,
            "review_stage_sha256": config["review"]["stage_sums_sha256"],
            "passive_review_sha256": config["review"]["passive_sums_sha256"]}


def kit_record(k):
    keys = ("title", "place", "status", "time", "grams", "why", "material", "sha256", "quantity",
            "build_objects", "parts", "motion_sha256", "layers")
    return {"id": k["id"], "title": k["title"], "role": k["role"], "page": k["page"],
            "summary": k["summary"], "baseline": False, "status": [STATUS[s][0] for s in k["states"]],
            "projects": [{key: p[key] for key in keys if key in p} for p in k["projects"]],
            "stl": len(k["stl_places"])}


def verify_release(folder: Path) -> list[str]:
    """Verify a relocated v40 print directory against this reader's immutable recipe."""
    try:
        require(not folder.is_symlink(), "linked print directory")
        root = folder.resolve()
        require(all((root / n).is_file() and not (root / n).is_symlink() for n in (MANIFEST, SUMS)),
                "missing or linked print control file")
        sums = checksums(root / SUMS)
        require(SUMS not in sums, "recursive checksum entry")
        verify_bytes(root, dict(sums, **{SUMS: sha256(root / SUMS)}), exact=True)
        mf = read_json(root / MANIFEST)
        config = release_config(mf["scope"])
        home = mf["home"]
        require(home in (None, "../index.html"), "unsupported front page link")
        lib = Library(config, {}, root, home)
        expected = inventory(config)
        for rel, (_, digest) in expected.items():
            require(sums.get(rel) == digest, f"{rel}: missing, changed or misplaced")
            lib.files[rel] = root / rel
        lib.size_pages((root / "size-check/guide.md").read_text(encoding="utf-8"))
        kits = lib.reviewed_pages(inspect=False)
        expected_pages = set(lib.pages)
        require(set(sums) == set(expected) | expected_pages | {MANIFEST}, "unexpected or missing file")
        for name, body in lib.pages.items():
            require((root / name).read_bytes() == body.encode("utf-8"), f"{name}: rebuilt page differs")
        rows = [{"path": n, "source": expected[n][0] if n in expected else "generated:" + n,
                 "sha256": sums[n]} for n in sorted(set(sums) - {MANIFEST})]
        require(mf == lib.release_manifest(kits, rows), "v40 manifest differs from approved inventory or holds")
        return []
    except READ_ERRORS as exc:
        return [f"v40 print library: {exc.strerror if isinstance(exc, OSError) else exc}"]


class Library:
    def __init__(self, config: dict, roots: dict[str, Path], out: Path, home: str | None,
                 preserve_from: Path | None = None, refresh_kits: set[str] | None = None):
        self.config, self.roots, self.out, self.home = config, dict(roots), out, home
        self.preserve_from = preserve_from.resolve() if preserve_from else None
        self.refresh_kits = set(refresh_kits or ())
        self._preserve_manifest: dict | None = None
        self._preserve_sums: dict[str, str] = {}
        if self.preserve_from is not None:
            self.roots["preserve"] = self.preserve_from
            mf_p = self.preserve_from / MANIFEST
            sm_p = self.preserve_from / SUMS
            if not (mf_p.is_file() and sm_p.is_file()):
                raise Refused(f"preserve_from missing {MANIFEST} or {SUMS}")
            self._preserve_manifest = json.loads(mf_p.read_text(encoding="utf-8"))
            if self._preserve_manifest.get("schema") != SCHEMA:
                raise Refused(f"preserve_from {MANIFEST} has unexpected schema")
            self._preserve_sums = dict(
                reversed(line.split("  ", 1))
                for line in sm_p.read_text(encoding="utf-8").splitlines()
                if line.strip()
            )
        self.files: dict[str, Path] = {}  # place in the library -> source
        self.pages: dict[str, str] = {}
        self.held: list[str] = []
        self.notes: list[str] = []

    def preserve_kit(self, kit_spec: dict) -> dict:
        """Preserve an unmodified kit byte-for-byte from a verified prior library."""
        assert self.preserve_from is not None and self._preserve_manifest is not None
        kid = kit_spec["id"]
        kit_dir = self.preserve_from / kid
        if not kit_dir.is_dir():
            raise Refused(f"preserve_from missing kit folder {kid}/")
        by_id = {k["id"]: k for k in self._preserve_manifest.get("kits", [])}
        if kid not in by_id:
            raise Refused(f"preserve_from {MANIFEST} missing kit {kid!r}")
        prior = by_id[kid]
        status_to_key = {v[0]: k for k, v in STATUS.items()}
        for src in walk(kit_dir):
            if src.is_symlink():
                raise Refused(f"preserve_from contains symlink in {kid}/")
            rel = src.relative_to(self.preserve_from).as_posix()
            expected = self._preserve_sums.get(rel)
            if not expected or sha256(src) != expected:
                raise Refused(f"preserve_from checksum mismatch for {rel}")
            self.add(src, rel)
        stl_places = [
            rel for rel in sorted(self.files)
            if rel.startswith(f"{kid}/") and rel.lower().endswith(".stl")
        ]
        return {
            "id": kid,
            "title": kit_spec.get("title", prior["title"]),
            "page": prior["page"],
            "summary": kit_spec.get("summary", prior["summary"]),
            "baseline": bool(prior.get("baseline")),
            "states": [status_to_key.get(s, "ready") for s in prior.get("status", [])],
            "projects": prior.get("projects", []),
            "stl_places": stl_places,
            "_preserved": True,
        }

    # ---- Sources

    def source(self, ref: str) -> Path:
        root, _, relative_path = ref.partition(":")
        path = self.roots[root] / relative_path
        if not path.exists():
            raise Refused(f"{ref} is missing")
        return path

    def expand(self, ref: str) -> list[Path]:
        if "*" not in ref:
            return [self.source(ref)]
        root, _, pattern = ref.partition(":")
        found = sorted(self.roots[root].glob(pattern), key=lambda p: p.name)
        if not found:
            raise Refused(f"{ref} matches nothing")
        return found

    def label(self, path: Path) -> str:
        """Where a file came from, without saying where on this machine."""
        for root, folder in self.roots.items():
            if folder in path.parents:
                return f"{root}:{path.relative_to(folder).as_posix()}"
        raise Refused(f"{path.name} is outside the source folders")

    def add(self, source: Path, place: str) -> str:
        if source.is_symlink():
            raise Refused(f"{self.label(source)} is a symlink")
        digest = sha256(source)
        if digest in CARRYOVER_PLATES and (place != CARRYOVER_PLATES[digest]
                                          or self.config.get("release_id") != RELEASE):
            raise Refused(f"{place}: cover approval belongs only to its reviewed digit trial")
        if digest in FORBIDDEN_PART_DIGESTS:
            raise Refused(f"{self.label(source)} matches forbidden historical part: {FORBIDDEN_PART_DIGESTS[digest]}")
        if place.startswith("8-slim-powered-parts/") and digest == YOKE_UNPOWERED_SURROGATE_STL_SHA256:
            raise Refused(f"{self.label(source)} is the UNPOWERED yoke fit-only surrogate (excluded from 8-slim-powered-parts)")
        other = self.files.get(place)
        if other and other != source and sha256(other) != digest:
            raise Refused(f"two different files both want {place}")
        self.files[place] = source
        return place

    # ---- Projects

    def project(self, kit: dict, spec: dict, mockup: dict | None) -> dict:
        path = self.source(spec["file"])
        item = dict(spec, name=path.name, time="", grams=None, look_text=[], why="")
        shapes = [p for ref in spec.get("shapes", []) for p in self.expand(ref)]
        if mockup and spec.get("mockup_plate"):
            plate = mockup.get("plates", {}).get(spec["mockup_plate"])
            if not plate or not (plate.get("readback_ok") and plate.get("inside_bed")):
                item["why"] = "the mockup's own checks do not cover it"
            else:
                folder = self.source(kit["mockup"])
                shapes = shapes + [folder / "stl" / f"{n}.stl" for n in plate["parts"]]
                item["parts"] = plate["parts"]
        if item["why"]:
            pass
        elif "record" in spec:
            if spec.get("per_object_settings"):
                verify_per_object_project(path, spec["sha256"])
            entry = slicing(self.source(spec["record"]), path)
            if sha256(path) != spec["sha256"] or (entry and entry["sha256"] not in (None, spec["sha256"])):
                item["why"] = "the file changed since it was reviewed"
            elif not entry:
                item["why"] = "no slicing record names it"
            elif entry["errors"]:
                item["why"] = "its slicing record lists errors"
            else:
                item.update(time=minutes(entry["time"]), grams=round(entry["grams"], 1), status="sliced")
                if entry["look"]:
                    item.update(status="look", look_text=[spec["look_note"]] if spec.get("look_note") else entry["look"])
        else:
            plate = (mockup or {}).get("plates", {}).get(path.stem)
            if not plate or not (plate.get("readback_ok") and plate.get("inside_bed")):
                item["why"] = "the mockup's own checks do not cover it"
            else:
                folder = self.source(kit["mockup"])
                shapes = [folder / "stl" / f"{n}.stl" for n in plate["parts"]]
                item.update(status="screened", grams=plate.get("estimate_g"), parts=plate["parts"])
        if not item["why"] and shapes and meshes.unmatched(path, shapes):
            item["why"] = "its shapes are no longer the ones in the CAD"
        if item["why"]:
            item["status"] = "held"
            self.held.append(f"{kit['title']}: {spec['title']}, {item['why']}")
        else:
            item["place"] = self.add(path, f"{kit['id']}/{path.name}")
        return item

    def mockup(self, kit: dict) -> dict | None:
        """The passive hand must agree with its own manifest and today's Slim axes."""
        if "mockup" not in kit:
            return None
        folder = self.source(kit["mockup"])
        manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
        profile = self.roots["hand"] / "slim/architecture/profile.json"
        if not profile.is_file():
            raise Refused(f"{kit['mockup']} cannot verify Slim profile (slim/architecture/profile.json is missing)")
        profile_sha = sha256(profile)
        if manifest.get("schema") == "hand20.passive_kit.manifest.v3":
            if manifest.get("profile_sha256") != profile_sha:
                raise Refused(f"{kit['mockup']} was built for other Slim joint axes, rebuild it")
            counts = manifest.get("counts", {})
            if (counts.get("active_hand_parts"), counts.get("separate_gauge_parts"),
                    counts.get("fastener_solids"), counts.get("total_assembled_solids")) != (23, 1, 59, 82):
                raise Refused(f"{kit['mockup']} manifest solid counts {counts} != expected 23+1 / 59 / 82")
            for part in manifest.get("parts", []):
                stl_rel = part.get("stl") or f"stl/{part['name']}.stl"
                stl = folder / stl_rel
                expected_sha = part.get("stl_sha256")
                if not stl.is_file() or (expected_sha and sha256(stl) != expected_sha):
                    raise Refused(f"{kit['mockup']}/{stl_rel} does not match its manifest")
            manifest["plates"] = manifest.get("plates", {})
            return manifest
        direct_match = profile_sha == manifest.get("slim", {}).get("sha256")
        repo_mockup = self.roots["hand"] / "slim/mockup"
        refreshed_inputs = repo_mockup / "inputs.json"
        refreshed_match = False
        if not direct_match and refreshed_inputs.is_file():
            inputs_data = json.loads(refreshed_inputs.read_text(encoding="utf-8"))
            if inputs_data.get("source", {}).get("sha256") == profile_sha:
                refreshed_match = all(
                    (repo_mockup / "stl" / f"{part['name']}.stl").is_file()
                    and sha256(repo_mockup / "stl" / f"{part['name']}.stl") == part["stl_sha256"]
                    for part in manifest["parts"]
                )
        if not (direct_match or refreshed_match):
            raise Refused(f"{kit['mockup']} was built for other Slim joint axes, rebuild it")
        for part in manifest["parts"]:
            stl = folder / "stl" / f"{part['name']}.stl"
            if not stl.is_file() or sha256(stl) != part["stl_sha256"]:
                raise Refused(f"{kit['mockup']}/stl/{stl.name} does not match its manifest")
        manifest["plates"] = manifest.get("plates", {})
        return manifest

    # ---- Guides

    def guide(self, source: Path, place: str, back: tuple[str, str]):
        """A readable page from a note. Pictures come along, other links only if shipped."""
        digest = sha256(source)
        if digest in FORBIDDEN_PART_DIGESTS:
            raise Refused(f"{self.label(source)} matches forbidden historical part: {FORBIDDEN_PART_DIGESTS[digest]}")
        if place.startswith("8-slim-powered-parts/") and digest == YOKE_UNPOWERED_SURROGATE_STL_SHA256:
            raise Refused(f"{self.label(source)} is the UNPOWERED yoke fit-only surrogate (excluded from 8-slim-powered-parts)")
        folder = place.rsplit("/", 1)[0]
        shipped = {p.resolve(): where for where, p in self.files.items() if where.startswith(folder + "/")}

        def link(target: str):
            if re.match(r"[a-z][a-z0-9+.-]*:", target, re.I) or target.startswith("#"):
                return None
            path = (source.parent / target.split("#")[0]).resolve()
            where = shipped.get(path)
            inside = any(root.resolve() in path.parents for root in self.roots.values())
            if not where and inside and path.is_file() and path.suffix.lower() in (".png", ".jpg", ".svg"):
                where = self.add(path, f"{folder}/media/{path.name}")
            return relative(where, place) if where else None

        text = markdown(source.read_text(encoding="utf-8"), link)
        self.pages[place] = document(f"HAND20: {back[1]}", (
            f'<p class="back"><a href="{relative(back[0], place)}">Back to {esc(back[1])}</a></p>\n'
            f'<main class="guide">{text}</main>\n'))

    def verify_manifest_files(self, kit: dict) -> None:
        """Verify a kit's manifest SHA-256, skeleton lock, and every listed file digest."""
        spec = kit.get("manifest_check")
        if not spec:
            return
        mf_path = self.source(spec["manifest"])
        if sha256(mf_path) != spec["manifest_sha256"]:
            raise Refused(f"{spec['manifest']} is stale or changed (sha256 {sha256(mf_path)[:12]} != {spec['manifest_sha256'][:12]})")
        data = json.loads(mf_path.read_text(encoding="utf-8"))
        if spec.get("schema") and data.get("schema") != spec["schema"]:
            raise Refused(f"{spec['manifest']} schema {data.get('schema')!r} != {spec['schema']!r}")
        if spec.get("skeleton_sha256") and data.get("source", {}).get("skeleton_sha256") != spec["skeleton_sha256"]:
            raise Refused(f"{spec['manifest']} skeleton_sha256 does not match locked revision")
        verify_source_hashes(spec["manifest"], data, spec, self.roots["hand"])
        for rel, expected_sha in sorted((data.get("files") or {}).items()):
            target = mf_path.parent / rel
            if not target.is_file() or target.is_symlink():
                raise Refused(f"{spec['manifest']} listed file missing or symlink: {rel}")
            actual = sha256(target)
            if actual != expected_sha:
                raise Refused(f"{spec['manifest']} file hash mismatch for {rel}: {actual[:12]} != {expected_sha[:12]}")

    # ---- Pages

    def kit(self, kit: dict) -> dict:
        folder = kit["id"]
        page = f"{folder}/index.html"
        self.verify_manifest_files(kit)
        mockup = self.mockup(kit)
        projects = [self.project(kit, spec, mockup) for spec in kit["projects"]]
        stl = []
        for ref in kit["stl"]:
            for path in self.expand(ref):
                stl.append(self.add(path, f"{folder}/stl/{path.name}"))
        extras = []
        for ref in kit["files"]:
            ref, _, rename = ref.partition("=")
            path = self.source(ref)
            extras.append(self.add(path, f"{folder}/{rename or path.name}"))
        guides = []
        for words, ref in kit["guides"]:
            place = f"{folder}/guide-{re.sub(r'[^a-z0-9]+', '-', words.lower()).strip('-')}.html"
            self.guide(self.source(ref), place, (page, kit["title"]))
            guides.append((words, place))
        states = {p["status"] for p in projects}
        return dict(kit, page=page, projects=projects, stl_places=sorted(set(stl)), extras=extras,
                    guide_places=guides,
                    states=[s for s in STATUS if s in states])

    def kit_page(self, kit: dict):
        page = kit["page"]

        def href(place):
            return relative(place, page)

        rows = ""
        for p in kit["projects"]:
            facts = [p["material"], p["time"]]
            if p.get("quantity"):
                facts.append(count_of(p["quantity"], "build object"))
            if p["grams"]:
                facts.append(f"about {p['grams']:g} g" if p["status"] != "screened" else f"roughly {p['grams']:g} g (estimate)")
            if p.get("slicer"):
                facts.append(p["slicer"])
            if p["status"] == "screened":
                facts.append("shapes only, enter the settings")
            notes = [p.get("note", "")] + p["look_text"] + ([f"Held back: {p['why']}."] if p["why"] else [])
            if p.get("parts"):
                notes.append("Parts: " + ", ".join(p["parts"]) + ".")
            opener = (f'<a class="open" href="{href(p["place"])}">Open 3MF</a>' if "place" in p else "")
            path = f'<span class="path">{esc(p["place"])}</span>' if "place" in p else ""
            rows += (f'<li{" data-first" if p.get("first") else ""}><div><strong>{esc(p["title"])}</strong>'
                     f'<span class="badge {p["status"]}">{STATUS[p["status"]][0]}</span></div>'
                     f'<p>{esc(" · ".join(f for f in facts if f))}</p>'
                     + "".join(f"<p class=\"why\">{esc(n)}</p>" for n in notes if n)
                     + f"<div>{opener}{path}</div></li>")
        for missing in kit.get("withheld", []):
            rows += (f'<li><div><strong>{esc(missing["title"])}</strong>'
                     f'<span class="badge held">{STATUS["held"][0]}</span></div>'
                     f'<p class="why">{esc(missing["why"])}</p></li>')
        settings = "".join(f"<div><dt>{esc(k)}</dt><dd>{esc(v)}</dd></div>" for k, v in kit["settings"])
        steps = "".join(f"<li>{esc(s)}</li>" for s in kit["steps"])
        look = "".join(f"<li>{esc(s)}</li>" for s in kit["look"])
        parts = "".join(f'<li><a href="{href(p)}">{esc(p.rsplit("/", 1)[1])}</a></li>' for p in kit["stl_places"])
        stl_block = (f'<p class="aside">{esc(FALLBACK)}</p>'
                     f'<details><summary>{count_of(len(kit["stl_places"]), "geometry-only STL file")} in '
                     f'<code>{esc(kit["stl_places"][0].rsplit("/", 1)[0])}/</code></summary><ul class="columns">{parts}</ul></details>'
                     if kit["stl_places"] else
                     '<p class="aside">No separate geometry-only STL files are packaged in this kit yet; '
                     'the Kobra X 3MF projects above carry the verified meshes.</p>')
        other = "".join(f'<li><a href="{href(w)}">{esc(words)}</a></li>' for words, w in kit["guide_places"])
        other += "".join(f'<li><a href="{href(e)}">{esc(e.split("/", 1)[1])}</a></li>' for e in kit["extras"])
        warnings = []
        if self.config.get("release_id") == RELEASE:
            warnings.append(self.config["physical_holds"][0])
        if kit.get("baseline"):
            warnings.append("Baseline geometry. Do not mix these with Slim parts.")
        if kit.get("warning"):
            warnings.append(kit["warning"])
        warning = "".join(f'<p class="warning">{esc(w)}</p>' for w in warnings)
        self.pages[page] = document(f"HAND20: {kit['title']}", f"""<p class="back"><a href="../index.html">All print kits</a></p>
<main class="kit">
<h1>{esc(kit["title"])}</h1>
<p class="lede">{esc(kit["summary"])}</p>
{warning}<p class="aside">Nothing here has been printed or measured. Folder: <code>{esc(kit["id"])}/</code></p>
<h2>Kobra X reslice projects (3MF)</h2>
<ul class="projects">{rows}</ul>
<p class="aside">{esc(NOT_GCODE)}</p>
<h2>Settings</h2>
<dl class="settings">{settings}</dl>
<h2>Steps</h2>
<ol>{steps}</ol>
<h2>Look for</h2>
<ul>{look}</ul>
<h2>Geometry-only STL fallback</h2>
{stl_block}
<h2>Guides and records</h2>
<ul>{other}</ul>
</main>
""")

    def home_page(self, kits: list[dict]):
        steps = ""
        for number, step in enumerate(self.config["start"], 1):
            links = ""
            for words, place in step["links"]:
                if place in self.files or place in self.pages:
                    links += f'<a href="{relative(place, "index.html")}">{esc(words)}</a>'
                else:
                    links += f'<span class="badge held">{esc(words)}: held back</span>'
            steps += (f'<li><b>{number}</b><h3>{esc(step["title"])}</h3><p>{esc(step["text"])}</p>'
                      f'<nav{" data-primary" if number == 1 else ""}>{links}</nav></li>')
        cards = ""
        for kit in kits:
            badges = "".join(f'<span class="badge {s}">{STATUS[s][0]}</span>' for s in kit["states"])
            cards += (f'<article><h3><a href="{relative(kit["page"], "index.html")}">{esc(kit["title"])}</a></h3>'
                      f'<p>{esc(kit["summary"])}</p><p class="badges">{badges}</p>'
                      f'<p class="path">{esc(kit["id"])}/</p></article>')
        legend = "".join(f'<div><dt><span class="badge {k}">{name}</span></dt><dd>{esc(text)}</dd></div>'
                         for k, (name, text) in STATUS.items())
        left = "".join(f"<li><strong>{esc(t)}.</strong> {esc(why)}</li>" for t, why in
                       [*self.config["not_included"], *(("Changed since review", h) for h in self.held)])
        before_rows = "".join(f"<div><dt>{esc(k)}</dt><dd>{esc(v)}</dd></div>" for k, v in self.config.get("before_print", []))
        before_block = f'<h2>Before you print</h2>\n<dl class="settings">{before_rows}</dl>\n' if before_rows else ""
        home = f'<p class="back"><a href="{esc(self.home)}">HAND20 front page: 3D viewer and CAD</a></p>\n' if self.home else ""
        away = "" if self.home or self.config.get("release_id") else " The 3D viewer and CAD are on the HAND20 front page, one folder up."
        self.pages["index.html"] = document(self.config["title"], f"""{home}<main class="library">
<h1>{esc(self.config["title"]) if self.config.get("release_id") else "Print kits"}</h1>
<p class="lede">HAND20, a right hand with 20 joints. Nothing here has been printed or measured on a real part.{away}</p>
<h2>Start here</h2>
<ol class="start">{steps}</ol>
{before_block}<h2>Kits</h2>
<div class="kits">{cards}</div>
<h2>What the labels mean</h2>
<dl class="legend">{legend}<div><dt><span class="badge">Measured</span></dt><dd>Confirmed on a real part with tools. Nothing here is yet.</dd></div></dl>
<h2>Not in this library</h2>
<ul>{left}</ul>
<p class="aside">{esc(NOT_GCODE)} <a href="{SUMS}">SHA-256 sums</a></p>
</main>
""")

    # ---- Writing


    def size_pages(self, excerpt):
        # Only ship the user-facing portion. Source-tree rebuild links do not resolve offline.
        require(hashlib.sha256(excerpt.encode("utf-8")).hexdigest() ==
                "8ae276d3a7bae39284f321783d0f0c736c2e281706e154c091bd43a64f7ba4a5",
                "size-check guide excerpt changed")
        self.pages["size-check/guide.md"] = excerpt
        body = markdown(excerpt, lambda target: target if "size-check/" + target in self.files else None)
        self.pages["size-check/index.html"] = document("HAND20 right-hand size check", (
            '<p class="back"><a href="../index.html">Back to print kits</a></p>'
            f'<main class="guide">{body}<p><a href="widths.json">Nominal widths</a> · '
            '<a href="widths.recheck.json">Independent check</a> · '
            '<a href="guide.md">Plain-text instructions</a></p></main>'))

    def reviewed_pages(self, *, inspect):
        evidence = release_evidence(self.config, self.files)
        self.audit = evidence["audit"]
        kits = []
        for kit in self.config["kits"]:
            kid = kit["id"]
            projects = [reviewed_project(p, self.files, evidence, inspect) for p in kit["projects"]]
            page = kid + "/index.html"
            guides = [(label, ref[6:]) for label, ref in kit["guides"]]
            if kid == PASSIVE:
                self.guide(self.files[kid + "/README.md"], kid + "/guide.html", (page, kit["title"]))
                guides.insert(0, ("Assembly, hardware and manual posing", kid + "/guide.html"))
            extras = sorted(rel for rel in self.files if rel.startswith(kid + "/")
                            and not rel.lower().endswith((".3mf", ".stl", ".html")))
            entry = dict(kit, page=page, projects=projects, stl_places=[ref[6:] for ref in kit["stl"]],
                         extras=extras, guide_places=guides, states=[s for s in STATUS
                                                                    if any(p["status"] == s for p in projects)])
            self.kit_page(entry)
            kits.append(entry)
        self.home_page(kits)
        return kits

    def release_manifest(self, kits, rows):
        return {"schema": SCHEMA, "title": self.config["title"], "edition": self.config["edition"],
                "release_tier": "digital-prototype", "scope": self.config["scope"], "physically_validated": False,
                "held_motor_kits": sorted(k["id"] for k in kits if k["id"] in HELD_MOTOR_KIT_IDS),
                "held_back": [], "kits": [kit_record(k) for k in kits], "files": rows,
                **release_fields(self.config, self.audit, self.home)}

    def release_plan(self):
        require(self.config == release_config(self.config["scope"]) and self.preserve_from is None
                and not self.refresh_kits and self.home in (None, "../index.html"),
                "incompatible overlay, scope or front page for the frozen review")
        verify_inputs(self.config, self.roots)
        for rel, (ref, digest) in inventory(self.config).items():
            path = self.source(ref)
            require(sha256(path) == digest, f"{rel}: differs from reviewed bytes")
            self.add(path, rel)
        size = self.config["size_check"]
        guide = self.source(size["guide"])
        require(sha256(guide) == size["guide_sha256"], "size guide is stale or changed")
        self.size_pages(guide.read_text(encoding="utf-8").split("## Sources and rebuilding")[0])
        return self.reviewed_pages(inspect=True)

    def plan(self) -> list[dict]:
        if self.config.get("release_id") == RELEASE:
            return self.release_plan()
        config_text = json.dumps(self.config)
        not_promoted = set(self.config.get("not_promoted_reviews", []))
        for pattern in ("print-review*", "slicer-frozen/print-review*"):
            for review in sorted(self.roots["cache"].glob(pattern)):
                rel = review.relative_to(self.roots["cache"]).as_posix()
                if review.name in not_promoted or rel in not_promoted:
                    self.notes.append(f"{rel} is marked interim/not promoted in library.json, excluded")
                elif f'"cache:{rel}/' not in config_text and f'"cache:slicer-frozen/{review.name}/' not in config_text:
                    self.notes.append(f"{rel} is not classified in library.json, nothing from it is included")
        size_cfg = self.config["size_check"]
        sheet_hashes = size_cfg.get("sheet_sha256", {})
        for ref in size_cfg["sheets"]:
            path = self.source(ref)
            expected = sheet_hashes.get(ref)
            if expected and sha256(path) != expected:
                raise Refused(f"{ref} is stale or changed (sha256 {sha256(path)[:12]} != {expected[:12]})")
            self.add(path, f"size-check/{path.name}")
        guide_path = self.source(size_cfg["guide"])
        guide_expected = size_cfg.get("guide_sha256")
        if guide_expected and sha256(guide_path) != guide_expected:
            raise Refused(f"{size_cfg['guide']} is stale or changed (sha256 {sha256(guide_path)[:12]} != {guide_expected[:12]})")
        self.guide(guide_path, "size-check/index.html", ("index.html", "print kits"))
        kits = []
        for kit_spec in self.config["kits"]:
            if self.preserve_from is not None and kit_spec["id"] not in self.refresh_kits:
                kits.append(self.preserve_kit(kit_spec))
            else:
                k = self.kit(kit_spec)
                self.kit_page(k)
                kits.append(k)
        self.home_page(kits)
        return kits

    def writable(self):
        """Replace only a folder this tool wrote and nobody has added to since."""
        if not self.out.exists() or not any(self.out.iterdir()):
            return
        try:
            ours = json.loads((self.out / MANIFEST).read_text())["schema"] == SCHEMA
            listed = dict(reversed(line.split("  ", 1)) for line in (self.out / SUMS).read_text().splitlines())
        except (OSError, ValueError, KeyError):
            ours, listed = False, {}
        if not ours:
            raise Refused(f"{self.out.name}/ exists and was not written by this tool")
        strangers = [p.relative_to(self.out).as_posix() for p in walk(self.out)
                     if p.name != SUMS and listed.get(p.relative_to(self.out).as_posix()) != sha256(p)]
        if strangers:
            raise Refused(f"{self.out.name}/ has files added or edited by hand, move them first: {', '.join(strangers[:5])}")

    def write(self) -> list[dict]:
        self.writable()
        kits = self.plan()
        fresh = self.out.with_name(self.out.name + ".new")
        if fresh.exists():
            raise Refused(f"{fresh.name}/ is left over from an earlier run, remove it")
        fresh.mkdir(parents=True)
        try:
            for place, source in sorted(self.files.items()):
                (fresh / place).parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(source, fresh / place)
            for place, text in self.pages.items():
                (fresh / place).parent.mkdir(parents=True, exist_ok=True)
                (fresh / place).write_bytes(text.encode("utf-8"))
            (fresh / SUMS).touch()  # the home page links to it
            faults, notes = check.check_contents(fresh, walk(fresh))
            broken = check.check_links(fresh, fresh, False)[0]
            if self.home:  # the one link meant to leave the folder
                broken = [b for b in broken if repr(self.home) not in b]
            if faults or broken:
                raise Refused("\n".join(faults + broken))
            self.notes += notes
            manifest = {"schema": SCHEMA, "title": self.config["title"],
                        "edition": self.config.get("edition", ""),
                        "release_tier": "digital-prototype",
                        "scope": self.config.get("scope", "all"),
                        "physically_validated": False,
                        "held_motor_kits": sorted(k["id"] for k in kits if k["id"] in HELD_MOTOR_KIT_IDS),
                        "held_back": self.held,
                        "kits": [{"id": k["id"], "title": k["title"], "page": k["page"], "summary": k["summary"],
                                  "baseline": bool(k.get("baseline")),
                                  "status": [STATUS[s][0] for s in k["states"]],
                                  "projects": [{key: p.get(key) for key in ("title", "place", "status", "time", "grams", "why")}
                                               for p in k["projects"]],
                                  "stl": len(k["stl_places"])} for k in kits],
                        "files": [{"path": place, "source": self.label(source), "sha256": sha256(source)}
                                  for place, source in sorted(self.files.items())]}
            if self.config.get("release_id") == RELEASE:
                rows = [{"path": n, "source": self.label(self.files[n]) if n in self.files else "generated:" + n,
                         "sha256": sha256(fresh / n)} for n in sorted(set(self.files) | set(self.pages))]
                manifest = self.release_manifest(kits, rows)
            (fresh / MANIFEST).write_bytes((json.dumps(manifest, indent=1, ensure_ascii=False) + "\n").encode("utf-8"))
            (fresh / SUMS).write_bytes("".join(
                f"{sha256(p)}  {p.relative_to(fresh).as_posix()}\n" for p in walk(fresh) if p.name != SUMS
            ).encode("utf-8"))
            if self.config.get("release_id") == RELEASE:
                faults = verify_release(fresh)
                require(not faults, ", ".join(faults))
        except BaseException:
            shutil.rmtree(fresh)
            raise
        if self.out.exists():
            shutil.rmtree(self.out)
        fresh.rename(self.out)
        return kits


def merge_overlay(config: dict, overlay: dict) -> dict:
    """Deterministically apply a verified review overlay (hand20.print-library.overlay.v1)."""
    if overlay.get("schema") != "hand20.print-library.overlay.v1":
        raise Refused("overlay schema is not hand20.print-library.overlay.v1")
    merged = json.loads(json.dumps(config))
    kits_by_id = {k["id"]: k for k in merged.get("kits", [])}
    for kit in overlay.get("kits", []):
        if kit["id"] in kits_by_id:
            idx = next(i for i, k in enumerate(merged["kits"]) if k["id"] == kit["id"])
            merged["kits"][idx] = kit
        else:
            merged["kits"].append(kit)
        kits_by_id[kit["id"]] = kit
    for kit_id, projects in overlay.get("add_projects", {}).items():
        if kit_id not in kits_by_id:
            raise Refused(f"overlay add_projects references unknown kit {kit_id!r}")
        target = kits_by_id[kit_id]
        existing = {p["file"]: i for i, p in enumerate(target["projects"])}
        for spec in projects:
            if spec["file"] in existing:
                target["projects"][existing[spec["file"]]] = spec
            else:
                target["projects"].append(spec)
    for kit_id, guides in overlay.get("add_guides", {}).items():
        if kit_id not in kits_by_id:
            raise Refused(f"overlay add_guides references unknown kit {kit_id!r}")
        target = kits_by_id[kit_id]
        for pair in guides:
            if pair not in target["guides"]:
                target["guides"].append(pair)
    for kit_id, needles in overlay.get("resolve_withheld", {}).items():
        if kit_id in kits_by_id:
            target = kits_by_id[kit_id]
            target["withheld"] = [w for w in target.get("withheld", [])
                                  if not any(n.lower() in w["title"].lower() for n in needles)]
    for name in overlay.get("remove_not_promoted", []):
        merged["not_promoted_reviews"] = [r for r in merged.get("not_promoted_reviews", []) if r != name]
    return merged


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cache", type=Path, required=True, help="reviewed print stage (legacy recipes use a review cache)")
    parser.add_argument("--passive-evidence", type=Path, help="final passive audit directory")
    parser.add_argument("--cover-evidence", type=Path, help="cover study proof directory")
    parser.add_argument("--hand", type=Path, default=HERE.parent, help="hands/hand20")
    parser.add_argument("--out", type=Path, required=True, help="library folder, usually dist/print")
    parser.add_argument("--home", help="relative link back to the front page, ../index.html inside dist/")
    parser.add_argument("--config", type=Path, default=HERE / "library.json")
    parser.add_argument("--scope", choices=("all", "unpowered"), default="all",
                        help="all kits (default) or unpowered trial kits only (motor-dependent held kits kept separate)")
    parser.add_argument("--overlay", type=Path, action="append", default=[],
                        help="optional verified review overlay JSON (hand20.print-library.overlay.v1), applied in order")
    parser.add_argument("--preserve-from", type=Path, default=None,
                        help="optional verified prior print library folder to preserve unmodified kits byte-for-byte")
    parser.add_argument("--refresh-kit", action="append", default=[],
                        help="kit ID(s) to rebuild fresh when --preserve-from is set (all other kits preserved byte-for-byte)")
    parser.add_argument("--withdraw-kit", action="append", default=[],
                        help="kit ID(s) to withdraw cleanly from config kits before building")
    args = parser.parse_args(argv)
    config = json.loads(args.config.read_text(encoding="utf-8"))
    frozen = config.get("release_id") == RELEASE
    if frozen:
        if (args.withdraw_kit or args.overlay or args.preserve_from or args.refresh_kit or config.get("overlays")
                or not args.passive_evidence or not args.cover_evidence or sha256(args.config) != RECIPE_SHA256):
            print("not written: v40 needs its exact recipe, --passive-evidence and --cover-evidence without overrides")
            return 1
    if args.withdraw_kit:
        wset = set(args.withdraw_kit)
        config["kits"] = [k for k in config.get("kits", []) if k["id"] not in wset]
    if args.scope == "unpowered":
        omitted = [k["id"] for k in config.get("kits", []) if k["id"] in HELD_MOTOR_KIT_IDS]
        config["kits"] = [k for k in config.get("kits", []) if k["id"] not in HELD_MOTOR_KIT_IDS]
        config["scope"] = "unpowered"
        config["title"] = "HAND20 unpowered print trial kits (Option C digital prototype — motor-dependent kits held separately)"
        config.setdefault("not_included", []).insert(0, [
            "Held motor-dependent & cast prototype kits (" + ", ".join(omitted) + ")",
            "Intentionally separated from this unpowered-only trial library. Available in the full Option C digital prototype library (library236) under active motor, load, power, and physical cast holds.",
        ])
    else:
        config["scope"] = "all"
    try:
        for ov_path in [*map(Path, config.get("overlays", [])), *args.overlay]:
            resolved = ov_path if ov_path.is_absolute() else args.config.parent / ov_path
            config = merge_overlay(config, json.loads(resolved.read_text(encoding="utf-8")))
        roots = {"hand": args.hand.resolve(), "cache": args.cache.resolve()}
        if frozen:
            config = release_config(args.scope)
            roots.update(passive=args.passive_evidence.resolve(), cover=args.cover_evidence.resolve())
        library = Library(config, roots,
                          args.out.resolve(), args.home,
                          preserve_from=args.preserve_from, refresh_kits=set(args.refresh_kit))
        kits = library.write()
    except READ_ERRORS as error:
        print(f"not written: {error}")
        return 1
    for note in library.notes:
        print("note ", note)
    for item in library.held:
        print("HELD ", item)
    print(f"written: {args.out.name}/, {count_of(len(kits), 'kit')}, {len(library.files)} files, "
          f"{count_of(len(library.pages), 'page')}")
    return 3 if library.held else 0


if __name__ == "__main__":
    sys.exit(main())
