# Bungine

Before starting or continuing work on Bungine, read and follow [G-stack in Home](../home/.codex/skills/g-stack/SKILL.md). If Home is elsewhere, use the skill from that local checkout.

Work in the primary checkout. Commit and push directly to `main` unless the user explicitly requests a branch.

Before implementing a change, outline the proposed architecture and have a fresh Gemini Neon subagent critically review it against the project goals. Resolve substantive objections before writing code.

Keep example scenes current. Showcase the latest relevant engine features with sensible defaults and remove superseded paths. Do not keep legacy modes for compatibility.

Keep documentation minimal and current. When public imports or behavior change, update the affected docs in the same commit. Check the root README against package exports and keep one short row per import. Use the examples for implementation details.

Build for real-time browser rendering. Keep control of the WebGPU pipelines and reuse established utilities such as Three.js and meshoptimizer when they fit. Prefer precomputation and the least expensive technique that delivers the intended visual result. Measure CPU time, GPU time, memory and loading costs before adopting expensive defaults.

Games own cameras, controls, gameplay, content and editors. Keep the package independent of example code, private assets and other repositories. Use the public renderer for every example. Expose new material behaviour through reusable inputs or shader extensions.

Aim for 120 FPS in the browser on strong dedicated GPUs and 60 FPS on less powerful machines. These are guidelines. Each game sets its own frame rate and quality targets.

Use fixed 1920 × 1080 on an RTX 4070 as the reference target for 120 FPS (8.33 ms per frame). Compare matched views with the same settings. Report hardware, actual dimensions, average FPS, p95 frame time and GPU sample counts. Label results from other configurations separately.

Commit the data each example needs so every scene runs from a fresh Bungine checkout. Preserve source licences and keep lab builds private. Verify changes with the type checker, production build and affected lab scenes.
