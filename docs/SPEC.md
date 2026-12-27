# Sevyn Physics & Animation — Specification

**Replaces:** Havok ($50k/product), Morpheme/Granny, FaceFX (~$35k/yr reported), NvCloth, Chaos/Blast
**Status:** Building — deterministic solver core exists in Sevyn Engine v0.9
**Size:** Inside Sevyn Engine animation/physics/cinematic steps
**Sequence:** With Sevyn Engine hero-character and character-controller work.

## Principle

> "Anything that needs a license, we make an open-source to replace it."
> — "and make it better." — Kevon Porter, 2026-12-26

The open replacement is the deliverable, never the licensed integration.
"Better" means measurably better on named axes in the proof criteria,
with the trailing axis stated honestly and a plan to close it.

## Better axis

$0 vs five figures per title, cross-platform determinism neither Havok nor PhysX markets, animation/facial data open + diffable + AI-editable, no license-server kill switch.

## Trailing axis

Authoring UX, lip-sync quality, large-stack solver maturity. Solver-to-Jolt parity is XL and explicitly not promised — benchmark honesty instead.

## Approach

- **Physics:** Sevyn's own deterministic rigid-body solver stays core. Rapier (Apache-2.0) and Jolt (MIT) are published benchmarks, not dependencies of record. PhysX is BSD-3 open; NvCloth (NVIDIA Source Code License) and Blast (murky licensing) are not used.
- **Animation:** glTF/BVH open pipeline, own animation graph + motion matching, GPU skinning, IK, root motion.
- **Facial:** own phoneme/viseme model driving morph targets, published lip-sync error metric.
- **Cloth/hair:** own XPBD cloth; TressFX-class (MIT) hair technique.
- **Destruction:** own Voronoi fracture + connectivity.

## Proof criteria

- Published benchmark suite vs Rapier/Jolt: body count @60 Hz, stack height, CCD tunneling, cross-platform replay-hash identity.
- Hero-character proof: root-motion melee, IK foot placement, ragdoll blending, facial lip-sync with measured error.
- Determinism: same input replay → identical hash on every platform.

## Refused shortcuts

- No licensed SDK, binary blob, or hosted service as a load-bearing path.
- No approximation labeled as the real technique; honest partials are
  labeled with their limits.
- No silent quality degradation: adaptive tiers are declared, measured,
  and published.
- No copied licensed code, assets, models, weights, or text. Original
  work and genuinely open libraries only, with provenance recorded.

## Relation to Sevyn Engine / SevynOS

This replacement serves the Sevyn Engine AAA roadmap (God of War /
GTA-class capability) and the adaptive-runtime commitment: same game
package, any machine, no lock-in, resolution and quality decided
automatically from measured device capability. A system is not done
until it exposes quality knobs to the adaptive layer and holds its tier
budgets on more than the reference machine.
