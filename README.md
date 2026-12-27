# Sevyn Physics & Animation

Own deterministic physics/animation/facial/cloth solvers replacing Havok/Morpheme/FaceFX/NvCloth. Part of SevynOS / Sevyn Engine.

> "Anything that needs a license, we make an open-source to replace it."
> — "and make it better."
> — Kevon Porter, 2026-12-26

> "With this approach, we can have SevynOS as a beacon of hope in the gaming
> space, open, play our games on any machine, no lock-in."
> — Kevon Porter, 2026-12-26

**Replaces:** Havok ($50k/product), Morpheme/Granny, FaceFX (~$35k/yr reported), NvCloth, Chaos/Blast
**Status:** Building — XPBD cloth, ragdoll, facial, fracture solvers implemented; rigid-body core lives in Sevyn Engine

## Better, measurably

$0 vs five figures per title, cross-platform determinism neither Havok nor PhysX markets, animation/facial data open + diffable + AI-editable, no license-server kill switch.

**Trails today:** Authoring UX, lip-sync quality, large-stack solver maturity. Solver-to-Jolt parity is XL and explicitly not promised — benchmark honesty instead.

## Approach

- **Physics:** Sevyn's own deterministic rigid-body solver stays core. Rapier (Apache-2.0) and Jolt (MIT) are published benchmarks, not dependencies of record. PhysX is BSD-3 open; NvCloth (NVIDIA Source Code License) and Blast (murky licensing) are not used.
- **Animation:** glTF/BVH open pipeline, own animation graph + motion matching, GPU skinning, IK, root motion.
- **Facial:** own phoneme/viseme model driving morph targets, published lip-sync error metric.
- **Cloth/hair:** own XPBD cloth; TressFX-class (MIT) hair technique.
- **Destruction:** own Voronoi fracture + connectivity.

## Implemented increment (2026-12-26)

Four deterministic, hash-verifiable solvers in `src/lib.rs`:

- **XPBD cloth** — compliance-based distance constraints (stiffness is a
  physical parameter), structural + shear, pinning, wind. Tests: bounded
  stretch when inextensible, measurably more sag when compliant.
- **Verlet ragdoll** — humanoid skeleton, joint angle limits, ground +
  friction, impulse entry for ragdoll blending.
- **Facial** — phoneme->viseme morph weights with coarticulation and
  lip-closure dominance; `error_vs` is the published lip-sync metric.
- **Voronoi fracture** — seeded cells + bonds; impact breaks bonds,
  connected components are debris.

Same input -> identical state hash (tested). Honest limits: no
rigid-body stack solver here (Sevyn Engine core; Jolt parity is XL and
not promised), no cloth self-collision, phoneme-table facial (no ML
lip-sync), no authoring UX — the trailing axes.

## Proof criteria

- Published benchmark suite vs Rapier/Jolt: body count @60 Hz, stack height, CCD tunneling, cross-platform replay-hash identity.
- Hero-character proof: root-motion melee, IK foot placement, ragdoll blending, facial lip-sync with measured error.
- Determinism: same input replay → identical hash on every platform.

## Program rules

1. The open replacement is the deliverable. Licensed integration is not
   planned; any exception requires Kevon's explicit word.
2. "Better" is measurable, not a slogan — it appears above with numbers,
   and the trailing axis is stated just as plainly.
3. Adopting a genuinely open library (MIT/Apache/BSD/zlib/CC0) satisfies
   the principle. Source-available-but-restricted does not.
4. No binary blobs, no patent-pool codecs as load-bearing paths, no
   hosted-service dependencies that can be revoked, no kernel anti-cheat.
5. Built properly: no shims, no approximation labeled as the real
   technique. Quality tiers for performance are proper engineering;
   faking a system is not.
6. Adaptive by default: quality knobs + tier budgets + frame-cost
   reporting for the engine's adaptive runtime, so games run playable
   and honest on any machine.

Full spec: [docs/SPEC.md](docs/SPEC.md). Contributing:
[CONTRIBUTING.md](CONTRIBUTING.md) (DCO sign-off, no CLA).

Part of [SevynOS](https://github.com/realkevonporter/sevynos) /
[Sevyn Engine](https://github.com/realkevonporter/sevyn-game-engine).
Sister replacement repos live under
[github.com/realkevonporter](https://github.com/realkevonporter) with the
`sevyn-` prefix.

## Round 2 (2026-12-27): hair, tearable cloth, bond-graph destruction

`src/hair_destruction.rs` — guide-strand hair (verlet chains, distance+bend
constraints, scalp roots, head-sphere collision, wind; max segment stretch
3.05% after settling, tip lag under head motion, deterministic hash),
tearable cloth (constraints break past a strain threshold: gravity alone
tears 0/180, a hard yank rips 3+ and propagates), and bond-graph destruction
(impact energy propagates with attenuation, bonds break past strength:
moderate impact 15/38 bonds -> 6 fragments, massive impact -> 24 fragments,
mass conserved, debris velocity/kinetic energy per fragment). 11 tests.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE). Adopted open libraries keep
their own licenses, recorded where they are adopted.
