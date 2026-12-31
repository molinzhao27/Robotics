# R120 L8 working-hand cinema

Use the current 416-part working export and a freshly generated plan with `--guard working`. Follow the build and reopen steps in [the rig guide](../README.md). Confirm the report passed and refers to the same Blender file, manifest and skeleton. Use clean frame directories for this rig. The renderer resumes existing numbered PNGs.

## Pilot

Read the actual frame numbers for open, index precontact (`contact_index`), `via_fold` and fist from `timeline.markers`. Queue these four frames first. Use a separate pilot directory if reducing resolution or samples. Check the lifted thumb and wrist margins, finger overlap, wire shape and highlight detail in the warm-white coating and fingertip surfaces. Keep motors, screws, boards and wiring in their original finishes.

The camera orbits from 134° to 150° at 6.5° elevation with a 165 mm lens. The full sequence uses square 1440-pixel frames and 128 samples. The cinema pass keeps the rig, motion, shape keys and part identities intact.

## Batches and verification

The current open → pinch_index → open → fist → open sequence has 380 playback frames at 30 fps. Frame zero is neutral and excluded. Preview the schedule without rendering or queueing anything.

```bash
bash render_motion81.sh --ranges 380
```

The six inclusive ranges are 1–64, 65–128, 129–192, 193–256, 257–320 and 321–380. Use the reopened rig's `timeline.frame_count` when rendering another verified clip. The queue wrapper accepts the count after the Python and Blender executables.

```bash
bash render_motion81.sh "$BLEND" "$WORK" "$OUT" "$PYTHON" "$BLENDER" "$FRAME_COUNT"
```

The wrapper joins the frames into a silent faststart H.264 video. It checks the container and Blender decoder metadata in `verify.json`. Project Python with Pillow checks consecutive source PNGs, exposure and duplicate frames in `verify_frames.json`. Both commands require the expected frame count. A visual playback check remains necessary.

The imagery represents sampled nominal geometry only. No physical contact, strain, motor or manufacturing approval follows from a render.
