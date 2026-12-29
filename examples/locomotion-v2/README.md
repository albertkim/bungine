# Locomotion v2

The demo loads the committed clip packs and search tables. Use Node 24+ and run `npm ci` at the repository root. Open `/examples/locomotion-v2/` on the dev server.

## Rebuild from SOMA v6

Use Python 3.11+ in an active virtual environment. Install NumPy, SciPy, ONNX and one ONNX Runtime package. For CPU, run `python -m pip install numpy scipy onnx onnxruntime`. For DirectML or CUDA substitute `onnxruntime-directml` or `onnxruntime-gpu` and install the corresponding GPU drivers.

Put the [mixed FP16 model and skeleton](../../pipeline/motion-bricks/README.md#set-up-soma-v6) in one directory as `soma.onnx` and `joints.npy`. The generator checks their hashes. Keep these files outside the checkout.

With `SOMA_ASSETS` set, this rebuilds from an empty output directory, checks both rigs and builds the site. In PowerShell run

```powershell
$env:SOMA_ASSETS = 'D:\models\soma-v6'
npm run rebuild:motion:v2
```

On a POSIX shell use `SOMA_ASSETS=/path/to/soma-v6 npm run rebuild:motion:v2`. To run the stages separately from the repository root, supply the asset directory directly.

```sh
python examples/locomotion-v2/tools/generate_dancecard.py /path/to/soma-v6 --provider auto --output examples/locomotion-v2/tools/dancecard.json.gz
npm run cook:motion:v2
npm run build
```

`auto` selects the first available provider in order of CUDA, DirectML and CPU. Pin one with `CUDAExecutionProvider`, `DmlExecutionProvider` or `CPUExecutionProvider`. For repeatable hashes use the same hardware, provider and tool versions. The committed source used Python 3.12.10, NumPy 2.5.5, SciPy 1.18.1, ONNX 1.23.2 and ONNX Runtime DirectML 1.24.4. Provider and model provenance travel with the source.

`--output` defaults to the path above, which is also the cooker's input. Use a different path for experiments. The cooker checks decoded contacts and joint limits at 30, 60, 120 and 240 Hz, then round-trips every search row. Commit the source with both `.bin` and `.bmm` pairs in `public/locomotion-v2/`. The build runs `npm run check` first.

## Tune the motion

Change runtime settings in this directory and reload. For new motion targets or pose cues, edit `tools/generate_dancecard.py` and run the full rebuild. For retargeting changes alone, rerun the cook and build.

| Control | Runtime | Generated motion |
| --- | --- | --- |
| Travel in m/s | `controller.ts` sets `pace` to 1.45, 3.9 and 6.8. Sprint jumps start at 5.0. | `standing()` ramps through 0.7, 1.45, 2.6, 3.9, 5.4 and 6.8 with banked turns and cuts. Steady runs and sprints use unmasked SOMA strides. Straight stops at 1.45, 3.9 and 6.8 use a 0.4 s braking stride, 0.85 s of free settling and 0.8 s of idle. |
| Terrain | Sprint eases into the 3.5 m/s running stride on inclines. `predict()` caps uphill queries at 24% grade, or 18% while aiming above 1.5 m/s. `grounding.ts` rolls from ball to toe tip as leg reach runs out, with a 6 mm soft zone and up to 0.115 m of pelvis drop. The course has 12° and 22° ramps and level treads over a continuous stair ramp. | `standing()` uses rise per metre of run, ±0.24 walking, +0.18/−0.16 at `TACTICAL_PACE` (1.85 m/s) and +0.16/−0.13 running at 3.5 m/s. Update the query cap with the steepest uphill guide. |
| Crouch | `move()` requests 1.05 or 1.85 m/s. `match()` switches at 0.26 m below rest entering and 0.11 m below rest exiting. | `CROUCH_HEIGHT` 0.65 m, `HIP_CEILING` 0.68 m, `LEAN` 38°, `stance()` half-width 0.15 m and fore-aft offsets ±0.19 m for 0.22–0.29 m of stagger after retargeting. Keep `CROUCH_PACES` in sync. `crouching()` uses standing approaches at 0, 1.5 and 2.6 m/s. |
| Aim | `move()` opens to 43° standing or 28° low. Idle blades are −28° and −22°. Enter backpedal past 108° and return at 92°. Crouch keeps its full compass. Hip changes blend over 0.22 s. `combat.ts` carries 85% of spine, chest and clavicle motion at low ready and 55% while aiming. Shoulder stabilization rises from 50% in stride to 75% during recoil. | `standing()` adds ±42° diagonals. `backpedal()` uses 180° and ±140°. `fit_stance()` corrects passing feet below 0.095 m spacing, 0.135 m in crouch. |
| Feel | `controller.ts` maps the slider to `responsiveness` from 0 to 1. Grounded, Balanced and Snappy search every 7, 5 and 3 ticks. Speed caps are 1.12×, 1.20× and 1.28× the sampled stride. Stop blends last 160, 130 and 100 ms. Velocity change is capped at 0.29, 0.40 and 0.51 m/s per 60 Hz tick. | All settings share the same card. Adjust braking entry windows in `match()` and steering, turn rates and acceleration in `move()`. |
