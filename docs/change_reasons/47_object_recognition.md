# 47: Opt-in camera object recognition, including pipes, with a can-pass / cannot-pass decision

| | |
|---|---|
| Component | `masqiller_perception` (`object_safety.py`, `objects_core.py`, `tools/`), `spawn_masqiller.launch.py` arg `object_safety` |
| When | 31 Dec 2026 |
| Status | **Opt-in, default off** (`object_safety:=true` or `MASQ_OBJECT_SAFETY=true`) |

## Why
The rover measured things in front of it but could not say what they were. The user asked for people, chairs, everyday
objects and pipes, from the camera only, with a decision on whether it may move.

## What
- **Model:** YOLOE-11s with a fixed word list (`tools/open_vocab_words.py`; six wordings map to "pipe"), exported to
  ONNX, run by onnxruntime on the CPU. Fallback: YOLOX-tiny (80 COCO classes, OpenCV DNN, no pipes).
- **Position and size:** from the depth image (front camera only; no LiDAR in this feature).
- **Decision:** person / animal in the lane within 2 m: stop and wait. Vehicle / robot: slow within 4 m, stop within
  1.5 m. Grass: never stops it. Other things: top <= 30 mm roll over; low and between the wheels: straddle (uses the
  current lift); else blocked: stop forward motion within 0.8 m. Reversing always passes. A stop made for something closer than
  1 m stays until the thing is seen farther away or the rover has backed off 0.3 m (near things leave the view).
- It sits between the last velocity filter and the driver and **only reduces** commands, so other limits still hold.

## Licences and files (nothing below is committed)
- Ultralytics code and YOLOE weights: **AGPL-3.0**. MobileCLIP (export only, ~600 MB): Apple's licence.
  Our export script imports the library; no Ultralytics code is copied. onnxruntime: MIT.
- YOLOX-tiny: Apache-2.0, sha256 427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7.
- On disk: venv `~/.venvs/masq_det` 1.5 GB, models under `~/masqiller_models/`.

## Evidence (offline)
- 7 real photos containing pipes (openly licensed, Wikimedia Commons): pipes found in **5**; both close-up pipe cross
  sections on a white background were missed. **[Corrected 1 Jan (rerun gave the same detections): one of the five is a museum photo of 19th-century SMOKING pipes. Of the six photos of the kind of pipe the rover could meet, 4 were found.]** Scores are often low (0.15-0.7), so the pipe threshold is 0.15.
- People, chairs, dog, bicycle, car found on photos. One image of bone/ivory tubes also gave "bottle".
- About **185 ms per frame** on this laptop's CPU (4 threads). The node runs at most 5 frames/s.
- YOLO-World s/m/x and YOLOE-11l were compared and did worse on the pipe photos.
- Sim frames without people or everyday things still gave a few false detections (box 7, pole 2, person 1, chair 1
  in about 200 frames). A false "person" stops the rover for at least 1.5 s.
- 7 unit tests (`test/test_objects_core.py`).

## Sim run (31 Dec, `tests/masqiller_tests/objects/`, plain `/cmd_vel`, no mission or Nav2 node)
- **Person: stopped** with 2.0 m between rover centre and person, reversing still worked, drove on after the person was
  moved. So the stop does not depend on `/reconfig/speed_limit`.
- **Chair: stopped too late.** First recognised at 0.4 m; the last camera image is under the chair seat, so the rover
  had reached it. First run: the stop was released once the chair left the view and the rover drove into it (fixed by
  the latch; second run it stayed stopped until backed off).
- **Why it is late:** the camera looks 30 degrees down. At 2 m it sees only a person's feet, and of the chair only the
  wheeled base. The chair was recognised in 13 frames (best 0.58); the blue test cylinder as "pipe" in 7 (best 0.29).
- First run also crashed at shutdown (signal 11, detector thread); fixed, not seen in the second run.
- Not tested: car, animals, a pipe lying in the path, moving people, the elevation map running alongside.

## Limits
- It only knows the listed words. A rock, ditch or thin cable may well be missed; the geometry layers are unchanged.
- Heights assume flat ground; size comes from a box, so it is rough.
- "Blocked" stops; it does not plan a way round. Very close things leave the camera view and are no longer seen.
- **Not run on a Jetson Orin Nano. Speed there is unverified.**
- Never tried on a real camera or robot.
