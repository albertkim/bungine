# Locomotion

Hybrid motion matching powered by a deterministic Hub-and-Spoke NVIDIA MotionBricks (SOMA v6) pipeline. The demo loads the committed clip packs and search tables for both the Male (trainers) and Female (heels) rigs. Use Node 24+ and run `npm ci` at the repository root. Open `/examples/locomotion/` on the dev server.

## Rebuild from SOMA v6

Use Python 3.11+ in an active virtual environment with NumPy, SciPy, ONNX and one ONNX Runtime package (`onnxruntime`, `onnxruntime-directml` or `onnxruntime-gpu`).

Put the [mixed FP16 model and skeleton](../../pipeline/motion-bricks/README.md#set-up-soma-v6) in one directory as `soma.onnx` and `joints.npy`. The generator checks both hashes. Keep these files outside the checkout.

With `SOMA_ASSETS` set, this rebuilds from scratch, cooks both rigs and builds the site:

```powershell
$env:SOMA_ASSETS = 'D:\models\soma-v6'
npm run rebuild:motion
```

To run each stage separately:

```sh
python examples/locomotion/tools/generate_dancecard.py /path/to/soma-v6 --provider auto --output examples/locomotion/tools/dancecard.json.gz
npm run cook:motion
npm run build
```

`auto` picks CUDA, then DirectML, then CPU. Pin one with `CUDAExecutionProvider`, `DmlExecutionProvider` or `CPUExecutionProvider`.

## Two-stage deterministic workflow

- **Stage 1 (Deterministic Hub-and-Spoke generation):** `tools/generate_dancecard.py` builds canonical steady-state hubs (`hub_idle`, `hub_walk`, `hub_jog`, `hub_run`, `hub_fast`, `hub_aim_fwd`, `hub_backpedal`, `hub_crouch`), detects Left-foot and Right-foot plant launch frames on each hub, and branches independent modular spokes (starts, stops, speed shifts, arcs, sharp 90° and 180° plant-and-push cuts, slopes, crouch transitions and combos).
- **Stage 1 QA manifest:** Every take is scored automatically and written to `tools/manifest.json` (`max_chest_deg`, `min_hip_m`, `mean_speed`, `peak_speed`, `steps`, `PASS`/`FLAG`). Flagged takes are automatically excluded from the runtime search table during cooking so bad frames never pollute motion matching.
- **Stage 2 (Targeted cleanup):** Because every spoke is independent, any follow-up cleanup pass reads `tools/manifest.json`, adjusts only the flagged or selected spoke recipes (or applies explicit per-take cleanup overrides), and re-runs `cook:motion` without disturbing approved takes.

## Runtime architecture

| Layer | Responsibility |
| --- | --- |
| **Game Motor (`motor.ts`)** | Pure physics capsule owning exact position, velocity, walk/run/sprint/crouch/aim speeds (`motor.config`), acceleration, braking, yaw, capsule collisions, impulses and trajectory forecast. |
| **Hybrid Motion Matching (`controller.ts`, `library.ts`)** | Explicit movement states (`idle`, `start`, `move`, `cut`, `stop`, `slope`, `transition`, `combo`) with a `0.42 s` minimum hold window between non-urgent cuts and strict Hub-vs-Spoke separation so steady travel rides multi-stride Hubs without limping. Scales `playRate` (`0.65×–1.45×`) to stay 1:1 with the Motor on flat ground and slopes. |
| **Live Posture & Stance (`posture.ts`)** | Programmatic per-weapon stance & carriage knobs (`hipBladeDeg`, `footStagger`, `stanceWidth`, `hipDrop`, `torsoLeanDeg`, `shoulderTwistDeg`, `headPitchDeg`, `runStanceHold`, `speedScale`), live-tunable in the Motion Studio Stance drawer. |
| **Weapons & Traversals (`combat.ts`, `traversal.ts`)** | Carbine two-hand foregrip IK, sprint carry, katana carry, two-handed cleave & queued one-handed reverse cut, armed jump/fall grip preservation, Low/Medium/High landing scale, generic surface-based far-range vault/clamber and mid-air ledge catch. |
| **Grounding (`grounding.ts`)** | Contact locks, foot swivel, pelvis offset and reach-driven toe roll. Mid-air forefoot reach-down activates only on lower steps (stairs/downhill). |
| **Camera & controls (`controls.ts`, `studio.ts`)** | Game-style click-and-drag look/aim, mouse-wheel zoom and damped obstacle pull-in. |
