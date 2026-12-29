# Locomotion v2

Hybrid motion matching powered by a deterministic Hub-and-Spoke NVIDIA MotionBricks (SOMA v6) pipeline. The demo loads the committed clip packs and search tables. Use Node 24+ and run `npm ci` at the repository root. Open `/examples/locomotion-v2/` on the dev server.

## Rebuild from SOMA v6

Use Python 3.11+ in an active virtual environment with NumPy, SciPy, ONNX and one ONNX Runtime package (`onnxruntime`, `onnxruntime-directml` or `onnxruntime-gpu`).

Put the [mixed FP16 model and skeleton](../../pipeline/motion-bricks/README.md#set-up-soma-v6) in one directory as `soma.onnx` and `joints.npy`. The generator checks both hashes. Keep these files outside the checkout.

With `SOMA_ASSETS` set, this rebuilds from scratch, cooks both rigs and builds the site:

```powershell
$env:SOMA_ASSETS = 'D:\models\soma-v6'
npm run rebuild:motion:v2
```

To run each stage separately:

```sh
python examples/locomotion-v2/tools/generate_dancecard.py /path/to/soma-v6 --provider auto --output examples/locomotion-v2/tools/dancecard.json.gz
npm run cook:motion:v2
npm run build
```

`auto` picks CUDA, then DirectML, then CPU. Pin one with `CUDAExecutionProvider`, `DmlExecutionProvider` or `CPUExecutionProvider`.

## Two-stage deterministic workflow

- **Stage 1 (Deterministic Hub-and-Spoke generation):** `tools/generate_dancecard.py` builds canonical steady-state hubs (`hub_idle`, `hub_walk`, `hub_jog`, `hub_run`, `hub_fast`, `hub_aim_fwd`, `hub_backpedal`, `hub_crouch`), detects Left-foot and Right-foot plant launch frames on each hub, and branches independent modular spokes (starts, stops, speed shifts, arcs, sharp 90° and 180° plant-and-push cuts, slopes, crouch transitions and combos).
- **Stage 1 QA manifest:** Every take is scored automatically and written to `tools/manifest.json` (`max_chest_deg`, `min_hip_m`, `mean_speed`, `peak_speed`, `steps`, `PASS`/`FLAG`). Flagged takes are automatically excluded from the runtime search table during cooking so bad frames never pollute motion matching.
- **Stage 2 (Targeted cleanup):** Because every spoke is independent, any follow-up cleanup pass reads `tools/manifest.json`, adjusts only the flagged or selected spoke recipes (or applies explicit per-take cleanup overrides), and re-runs `cook:motion:v2` without disturbing approved takes.

## Runtime architecture

| Layer | Responsibility |
| --- | --- |
| **Hybrid states (`controller.ts`, `library.ts`)** | Explicit movement states (`idle`, `start`, `move`, `cut`, `stop`, `slope`, `transition`, `combo`) restrict which takes are eligible. Flat movement never pulls slope or stop clips. |
| **Root speed & cuts (`controller.ts`)** | Steady speeds (`pace`: 1.5, 3.2 and 4.5 m/s, with `sprintRate` 1.22× for ~6.0 m/s flat sprint) track the matched clip's real root speed 1:1. Sharp 90° and 180° plant cuts play forward continuously using the clip's own root spin so footwork completes without rewinding. |
| **Aim & crouch (`controller.ts`, `combat.ts`)** | Dynamic hemisphere split-body aim uses `hub_aim_fwd` (±42°) and `hub_backpedal` (180°, ±140°), switching hemispheres at 108°/92° with a 0.22 s inertialized blend. Crouch uses a progressive C-curve stealth spine (`18°→28°→39°→49°`) across 8 directions plus moving transitions. |
| **Grounding (`grounding.ts`)** | Contact locks, foot swivel, pelvis offset and reach-driven toe roll. Mid-air forefoot reach-down activates only when stepping onto a lower surface (stairs/downhill), keeping flat landings grounded. |
| **Camera & controls (`controls.ts`, `studio.ts`)** | Game-style click-and-drag look/aim, mouse-wheel zoom and damped obstacle pull-in. |
