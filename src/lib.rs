//! Sevyn Physics & Animation — first real increment.
//!
//! Four deterministic solvers, all fixed-timestep and hash-verifiable
//! (same input -> identical state hash, the cross-platform determinism
//! neither Havok nor PhysX markets):
//!
//! - [`Cloth`]: XPBD cloth (Macklin et al.) with compliance-based distance
//!   constraints — stiffness is a physical parameter, not an iteration
//!   count accident. Structural + shear constraints, pinning, wind.
//! - [`Ragdoll`]: verlet particle ragdoll with distance constraints and
//!   joint angle limits, ground collision, and blend-from-animation
//!   (particles seeded from animated pose, then simulated — the standard
//!   ragdoll blending entry point).
//! - [`FacialAnimator`]: phoneme -> viseme morph-target weights with
//!   coarticulation smoothing (overlapping viseme windows), the FaceFX
//!   replacement core. Lip-sync error is measurable against a reference
//!   weight track via [`FacialAnimator::error_vs`].
//! - [`FractureBody`]: Voronoi fracture + connectivity — a body of cells
//!   bonded to neighbours; bonds break under impulse, connected components
//!   become debris pieces (the Blast/Chaos-destruction replacement core).
//!
//! Honest limits: no rigid-body stack solver here (that core lives in
//! Sevyn Engine; solver-to-Jolt parity is XL and not promised — benchmark
//! honesty instead, per docs/SPEC.md), no self-collision for cloth, no
//! authoring UX, facial model is phoneme-table driven (no ML lip-sync).
//! Authoring UX and lip-sync quality are the trailing axes.

pub mod hair_destruction;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Vec3 { x, y, z }
    }
    pub fn add(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
    pub fn sub(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
    pub fn scale(self, s: f32) -> Vec3 {
        Vec3::new(self.x * s, self.y * s, self.z * s)
    }
    pub fn length(self) -> f32 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }
    pub fn dot(self, o: Vec3) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn normalized(self) -> Vec3 {
        let l = self.length();
        if l < 1e-9 {
            Vec3::default()
        } else {
            self.scale(1.0 / l)
        }
    }
}

fn hash_positions(positions: &[Vec3]) -> u64 {
    let mut hash: u64 = 0xcbf29ce484222325;
    for p in positions {
        for v in [p.x, p.y, p.z] {
            // Quantize to 1e-4 so the hash is a determinism check, not a
            // float-bit-pattern accident across compilers.
            let q = (v * 10_000.0).round() as i64;
            for byte in q.to_le_bytes() {
                hash ^= byte as u64;
                hash = hash.wrapping_mul(0x100000001b3);
            }
        }
    }
    hash
}

// --------------------------------------------------------------------- cloth

struct DistanceConstraint {
    a: usize,
    b: usize,
    rest: f32,
    compliance: f32, // XPBD alpha; 0 = rigid
    lambda: f32,
}

/// XPBD cloth grid in the XY plane (hanging), top row pinnable.
pub struct Cloth {
    pub width: usize,
    pub height: usize,
    pub positions: Vec<Vec3>,
    prev: Vec<Vec3>,
    pub pinned: Vec<bool>,
    constraints: Vec<DistanceConstraint>,
    pub gravity: Vec3,
    pub wind: Vec3,
    pub damping: f32,
}

impl Cloth {
    /// Grid `width` x `height` particles, `spacing` metres apart, top row
    /// at y=height*spacing. `compliance` 0 = inextensible; larger = stretchier.
    pub fn new(width: usize, height: usize, spacing: f32, compliance: f32) -> Self {
        let mut positions = Vec::with_capacity(width * height);
        for y in 0..height {
            for x in 0..width {
                positions.push(Vec3::new(
                    x as f32 * spacing,
                    (height - 1 - y) as f32 * spacing,
                    0.0,
                ));
            }
        }
        let idx = |x: usize, y: usize| y * width + x;
        let mut constraints = Vec::new();
        let mut add = |a: usize, b: usize, comp: f32, positions: &[Vec3]| {
            constraints.push(DistanceConstraint {
                a,
                b,
                rest: positions[a].sub(positions[b]).length(),
                compliance: comp,
                lambda: 0.0,
            });
        };
        for y in 0..height {
            for x in 0..width {
                if x + 1 < width {
                    add(idx(x, y), idx(x + 1, y), compliance, &positions);
                }
                if y + 1 < height {
                    add(idx(x, y), idx(x, y + 1), compliance, &positions);
                }
                // Shear (diagonals), slightly more compliant.
                if x + 1 < width && y + 1 < height {
                    add(idx(x, y), idx(x + 1, y + 1), compliance * 4.0, &positions);
                    add(idx(x + 1, y), idx(x, y + 1), compliance * 4.0, &positions);
                }
            }
        }
        Cloth {
            width,
            height,
            prev: positions.clone(),
            positions,
            pinned: vec![false; width * height],
            constraints,
            gravity: Vec3::new(0.0, -9.81, 0.0),
            wind: Vec3::default(),
            damping: 0.01,
        }
    }

    pub fn pin_top_row(&mut self) {
        for x in 0..self.width {
            self.pinned[x] = true;
        }
    }

    /// One XPBD step: predict, solve constraints (substeps), update velocity
    /// implicitly via positions. Fixed dt for determinism.
    pub fn step(&mut self, dt: f32, substeps: usize) {
        let h = dt / substeps as f32;
        for _ in 0..substeps {
            for c in &mut self.constraints {
                c.lambda = 0.0;
            }
            // Predict.
            let mut predicted = self.positions.clone();
            for i in 0..self.positions.len() {
                if self.pinned[i] {
                    continue;
                }
                let velocity = self.positions[i]
                    .sub(self.prev[i])
                    .scale(1.0 - self.damping);
                predicted[i] = self.positions[i]
                    .add(velocity)
                    .add(self.gravity.add(self.wind).scale(h * h));
            }
            self.prev = self.positions.clone();
            self.positions = predicted;
            // Solve (Gauss-Seidel over constraints, fixed order = deterministic).
            for c in &mut self.constraints {
                let (pa, pb) = (self.positions[c.a], self.positions[c.b]);
                let delta = pa.sub(pb);
                let dist = delta.length();
                if dist < 1e-9 {
                    continue;
                }
                let n = delta.scale(1.0 / dist);
                let wa = if self.pinned[c.a] { 0.0 } else { 1.0 };
                let wb = if self.pinned[c.b] { 0.0 } else { 1.0 };
                if wa + wb == 0.0 {
                    continue;
                }
                let alpha_tilde = c.compliance / (h * h);
                let constraint = dist - c.rest;
                let dlambda = (-constraint - alpha_tilde * c.lambda) / (wa + wb + alpha_tilde);
                c.lambda += dlambda;
                if wa > 0.0 {
                    self.positions[c.a] = pa.add(n.scale(dlambda * wa));
                }
                if wb > 0.0 {
                    self.positions[c.b] = pb.sub(n.scale(dlambda * wb));
                }
            }
        }
    }

    /// Max structural-constraint stretch ratio (1.0 = rest length).
    pub fn max_stretch(&self) -> f32 {
        self.constraints
            .iter()
            .map(|c| self.positions[c.a].sub(self.positions[c.b]).length() / c.rest)
            .fold(0.0, f32::max)
    }

    pub fn state_hash(&self) -> u64 {
        hash_positions(&self.positions)
    }
}

// ------------------------------------------------------------------- ragdoll

pub struct Joint {
    pub a: usize,
    pub b: usize,
    pub rest: f32,
    /// Optional angle limit vs the joint's parent segment, radians.
    pub max_angle: Option<f32>,
    pub parent: Option<usize>,
}

/// Verlet ragdoll: particles + distance-constraint bones + angle limits +
/// ground plane. Seed from an animated pose for ragdoll blending.
pub struct Ragdoll {
    pub positions: Vec<Vec3>,
    prev: Vec<Vec3>,
    pub joints: Vec<Joint>,
    pub gravity: Vec3,
    pub ground_y: f32,
    pub friction: f32,
}

impl Ragdoll {
    pub fn new(positions: Vec<Vec3>, bones: &[(usize, usize)]) -> Self {
        let joints = bones
            .iter()
            .map(|&(a, b)| Joint {
                a,
                b,
                rest: positions[a].sub(positions[b]).length(),
                max_angle: None,
                parent: None,
            })
            .collect();
        Ragdoll {
            prev: positions.clone(),
            positions,
            joints,
            gravity: Vec3::new(0.0, -9.81, 0.0),
            ground_y: 0.0,
            friction: 0.5,
        }
    }

    /// A simple humanoid: pelvis, chest, head, upper/lower arms, upper/lower
    /// legs (13 particles), standing at origin facing +Z.
    pub fn humanoid() -> Self {
        let p = vec![
            Vec3::new(0.0, 1.0, 0.0),    // 0 pelvis
            Vec3::new(0.0, 1.4, 0.0),    // 1 chest
            Vec3::new(0.0, 1.7, 0.0),    // 2 head
            Vec3::new(-0.25, 1.45, 0.0), // 3 shoulder L
            Vec3::new(-0.55, 1.45, 0.0), // 4 elbow L
            Vec3::new(-0.85, 1.45, 0.0), // 5 hand L
            Vec3::new(0.25, 1.45, 0.0),  // 6 shoulder R
            Vec3::new(0.55, 1.45, 0.0),  // 7 elbow R
            Vec3::new(0.85, 1.45, 0.0),  // 8 hand R
            Vec3::new(-0.15, 0.55, 0.0), // 9 knee L
            Vec3::new(-0.15, 0.05, 0.0), // 10 foot L
            Vec3::new(0.15, 0.55, 0.0),  // 11 knee R
            Vec3::new(0.15, 0.05, 0.0),  // 12 foot R
        ];
        let bones = [
            (0, 1),
            (1, 2),
            (1, 3),
            (3, 4),
            (4, 5),
            (1, 6),
            (6, 7),
            (7, 8),
            (0, 9),
            (9, 10),
            (0, 11),
            (11, 12),
            (3, 6),  // shoulder bar
            (9, 11), // hip bar
        ];
        let mut r = Ragdoll::new(p, &bones);
        // Elbow/knee angle limits (no hyperextension past ~150 degrees
        // from the parent segment direction).
        for joint in &mut r.joints {
            match (joint.a, joint.b) {
                (4, 5) => {
                    joint.parent = Some(3);
                    joint.max_angle = Some(2.6);
                }
                (7, 8) => {
                    joint.parent = Some(6);
                    joint.max_angle = Some(2.6);
                }
                (9, 10) => {
                    joint.parent = Some(0);
                    joint.max_angle = Some(2.6);
                }
                (11, 12) => {
                    joint.parent = Some(0);
                    joint.max_angle = Some(2.6);
                }
                _ => {}
            }
        }
        r
    }

    pub fn apply_impulse(&mut self, particle: usize, impulse: Vec3) {
        self.prev[particle] = self.prev[particle].sub(impulse);
    }

    pub fn step(&mut self, dt: f32, iterations: usize) {
        // Verlet integrate.
        for i in 0..self.positions.len() {
            let velocity = self.positions[i].sub(self.prev[i]).scale(0.99);
            self.prev[i] = self.positions[i];
            self.positions[i] = self.positions[i]
                .add(velocity)
                .add(self.gravity.scale(dt * dt));
        }
        for _ in 0..iterations {
            for joint in &self.joints {
                let (pa, pb) = (self.positions[joint.a], self.positions[joint.b]);
                let delta = pb.sub(pa);
                let dist = delta.length().max(1e-9);
                let diff = (dist - joint.rest) / dist;
                self.positions[joint.a] = pa.add(delta.scale(0.5 * diff));
                self.positions[joint.b] = pb.sub(delta.scale(0.5 * diff));
            }
            // Angle limits: rotate child segment back inside the cone.
            for joint in &self.joints {
                if let (Some(parent), Some(max_angle)) = (joint.parent, joint.max_angle) {
                    let joint_pos = self.positions[joint.a];
                    let parent_dir = joint_pos.sub(self.positions[parent]).normalized();
                    let child = self.positions[joint.b].sub(joint_pos);
                    let child_len = child.length().max(1e-9);
                    let child_dir = child.scale(1.0 / child_len);
                    let cos = parent_dir.dot(child_dir).clamp(-1.0, 1.0);
                    let angle = cos.acos();
                    if angle > max_angle {
                        // Slerp child_dir toward parent_dir to max_angle.
                        let t = (angle - max_angle) / angle;
                        let corrected = child_dir
                            .scale(1.0 - t)
                            .add(parent_dir.scale(t))
                            .normalized();
                        self.positions[joint.b] = joint_pos.add(corrected.scale(child_len));
                    }
                }
            }
            // Ground.
            for i in 0..self.positions.len() {
                if self.positions[i].y < self.ground_y {
                    self.positions[i].y = self.ground_y;
                    // Friction: bleed horizontal velocity.
                    self.prev[i].x += (self.positions[i].x - self.prev[i].x) * self.friction;
                    self.prev[i].z += (self.positions[i].z - self.prev[i].z) * self.friction;
                }
            }
        }
    }

    pub fn max_bone_error(&self) -> f32 {
        self.joints
            .iter()
            .map(|j| (self.positions[j.a].sub(self.positions[j.b]).length() - j.rest).abs())
            .fold(0.0, f32::max)
    }

    pub fn state_hash(&self) -> u64 {
        hash_positions(&self.positions)
    }
}

// -------------------------------------------------------------------- facial

/// Viseme morph targets (the standard reduced set).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Viseme {
    Silence,
    PP, // p, b, m — lips closed
    FF, // f, v
    TH, // th
    DD, // d, t, n, l
    KK, // k, g
    CH, // ch, sh, j
    SS, // s, z
    NN, // ng
    RR, // r
    AA, // a
    EE, // e
    II, // i
    OO, // o
    UU, // u
}

pub const VISEME_COUNT: usize = 15;

impl Viseme {
    pub fn index(self) -> usize {
        self as usize
    }
    /// Map an ARPAbet-style phoneme symbol to a viseme.
    pub fn from_phoneme(ph: &str) -> Viseme {
        match ph.to_ascii_uppercase().as_str() {
            "P" | "B" | "M" => Viseme::PP,
            "F" | "V" => Viseme::FF,
            "TH" | "DH" => Viseme::TH,
            "D" | "T" | "N" | "L" => Viseme::DD,
            "K" | "G" => Viseme::KK,
            "CH" | "SH" | "JH" | "ZH" => Viseme::CH,
            "S" | "Z" => Viseme::SS,
            "NG" => Viseme::NN,
            "R" | "ER" => Viseme::RR,
            "AA" | "AE" | "AH" | "AO" | "AW" | "AY" => Viseme::AA,
            "EH" | "EY" => Viseme::EE,
            "IH" | "IY" => Viseme::II,
            "OW" | "OY" => Viseme::OO,
            "UH" | "UW" | "W" => Viseme::UU,
            _ => Viseme::Silence,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PhonemeEvent {
    pub viseme: Viseme,
    pub start: f32,    // seconds
    pub duration: f32, // seconds
}

/// Phoneme track -> per-frame viseme morph weights with coarticulation:
/// each phoneme's influence window extends into its neighbours with a
/// raised-cosine falloff, and weights are normalized so the mouth never
/// over-blends. Lip closures (PP) get dominance — a missed lip closure is
/// the most visible lip-sync error.
pub struct FacialAnimator {
    pub events: Vec<PhonemeEvent>,
    /// How far (seconds) each viseme's influence bleeds into neighbours.
    pub coarticulation: f32,
}

impl FacialAnimator {
    pub fn new(events: Vec<PhonemeEvent>) -> Self {
        FacialAnimator {
            events,
            coarticulation: 0.06,
        }
    }

    pub fn weights_at(&self, t: f32) -> [f32; VISEME_COUNT] {
        let mut weights = [0.0f32; VISEME_COUNT];
        for ev in &self.events {
            let start = ev.start - self.coarticulation;
            let end = ev.start + ev.duration + self.coarticulation;
            if t < start || t > end {
                continue;
            }
            // Raised-cosine window over [start, end], plateau over the
            // phoneme itself.
            let w = if t < ev.start {
                let x = (t - start) / self.coarticulation;
                0.5 - 0.5 * (std::f32::consts::PI * x).cos()
            } else if t > ev.start + ev.duration {
                let x = (t - (ev.start + ev.duration)) / self.coarticulation;
                0.5 + 0.5 * (std::f32::consts::PI * x).cos()
            } else {
                1.0
            };
            // Lip closure dominance.
            let w = if ev.viseme == Viseme::PP { w * 1.6 } else { w };
            weights[ev.viseme.index()] += w;
        }
        let sum: f32 = weights.iter().sum();
        if sum > 1.0 {
            for w in &mut weights {
                *w /= sum;
            }
        } else if sum < 1.0 {
            weights[Viseme::Silence.index()] += 1.0 - sum;
        }
        weights
    }

    /// Mean absolute weight error vs a reference track sampled at `fps` —
    /// the published lip-sync error metric (lower is better; 0 = identical).
    pub fn error_vs(&self, reference: &FacialAnimator, duration: f32, fps: f32) -> f32 {
        let frames = (duration * fps) as usize;
        if frames == 0 {
            return 0.0;
        }
        let mut err = 0.0f32;
        for f in 0..frames {
            let t = f as f32 / fps;
            let a = self.weights_at(t);
            let b = reference.weights_at(t);
            for i in 0..VISEME_COUNT {
                err += (a[i] - b[i]).abs();
            }
        }
        err / (frames * VISEME_COUNT) as f32
    }
}

// ------------------------------------------------------------------ fracture

/// Voronoi fracture body: seed points partition a box; each cell bonds to
/// its nearest neighbours. An impact breaks bonds whose midpoint is within
/// the impact radius scaled by impulse; connected components are the debris.
pub struct FractureBody {
    pub cells: Vec<Vec3>,
    /// (a, b, broken)
    pub bonds: Vec<(usize, usize, bool)>,
}

impl FractureBody {
    /// Deterministic seeds (seeded LCG) inside a box, bonded to each cell's
    /// `neighbours` nearest cells.
    pub fn new(seed: u64, cell_count: usize, box_size: Vec3, neighbours: usize) -> Self {
        let mut state = seed.wrapping_add(0x9e3779b97f4a7c15);
        let mut rand = || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((state >> 33) as f32) / (1u64 << 31) as f32
        };
        let cells: Vec<Vec3> = (0..cell_count)
            .map(|_| {
                Vec3::new(
                    rand() * box_size.x,
                    rand() * box_size.y,
                    rand() * box_size.z,
                )
            })
            .collect();
        let mut bonds = Vec::new();
        for i in 0..cell_count {
            let mut dists: Vec<(f32, usize)> = (0..cell_count)
                .filter(|&j| j != i)
                .map(|j| (cells[i].sub(cells[j]).length(), j))
                .collect();
            dists.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
            for &(_, j) in dists.iter().take(neighbours) {
                if i < j && !bonds.iter().any(|&(a, b, _)| a == i && b == j) {
                    bonds.push((i, j, false));
                }
            }
        }
        FractureBody { cells, bonds }
    }

    /// Apply an impact at `point` with `radius`/`strength`: bonds near the
    /// impact break. Returns how many bonds broke.
    pub fn impact(&mut self, point: Vec3, radius: f32, strength: f32) -> usize {
        let mut broken = 0;
        for bond in &mut self.bonds {
            if bond.2 {
                continue;
            }
            let mid = self.cells[bond.0].add(self.cells[bond.1]).scale(0.5);
            let d = mid.sub(point).length();
            // Deterministic falloff: break if strength beats distance.
            if d < radius && strength * (1.0 - d / radius) > 0.35 {
                bond.2 = true;
                broken += 1;
            }
        }
        broken
    }

    /// Connected components over unbroken bonds = current debris pieces.
    pub fn pieces(&self) -> Vec<Vec<usize>> {
        let n = self.cells.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(parent: &mut [usize], mut x: usize) -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        }
        for &(a, b, broken) in &self.bonds {
            if !broken {
                let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                if ra != rb {
                    parent[ra] = rb;
                }
            }
        }
        let mut groups: Vec<Vec<usize>> = Vec::new();
        for i in 0..n {
            let root = find(&mut parent, i);
            if let Some(g) = groups.iter_mut().find(|g| find(&mut parent, g[0]) == root) {
                g.push(i);
            } else {
                groups.push(vec![i]);
            }
        }
        groups
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cloth_hangs_stably_with_bounded_stretch() {
        let mut cloth = Cloth::new(12, 12, 0.1, 0.0);
        cloth.pin_top_row();
        let top_before: Vec<Vec3> = cloth.positions[..12].to_vec();
        for _ in 0..240 {
            cloth.step(1.0 / 60.0, 4);
        }
        // Pinned row never moved.
        assert_eq!(&cloth.positions[..12], &top_before[..]);
        // Inextensible XPBD: stretch stays near 1.
        let stretch = cloth.max_stretch();
        assert!(stretch < 1.15, "max stretch {stretch}");
        // Cloth still hanging (bottom below top, not exploded to NaN).
        let bottom_y = cloth.positions[11 * 12].y;
        assert!(
            bottom_y.is_finite() && bottom_y < 0.5,
            "bottom_y {bottom_y}"
        );
    }

    #[test]
    fn cloth_compliance_actually_stretches() {
        let run = |compliance: f32| {
            let mut cloth = Cloth::new(8, 8, 0.1, compliance);
            cloth.pin_top_row();
            for _ in 0..240 {
                cloth.step(1.0 / 60.0, 4);
            }
            cloth.positions[7 * 8].y // bottom-left corner height
        };
        let stiff = run(0.0);
        let stretchy = run(0.01);
        assert!(
            stretchy < stiff - 0.02,
            "compliant cloth should hang lower: stiff {stiff} stretchy {stretchy}"
        );
    }

    #[test]
    fn cloth_wind_displaces() {
        let run = |wind: Vec3| {
            let mut cloth = Cloth::new(10, 10, 0.1, 0.0);
            cloth.pin_top_row();
            cloth.wind = wind;
            for _ in 0..240 {
                cloth.step(1.0 / 60.0, 4);
            }
            cloth.positions[9 * 10 + 5].z
        };
        assert!(run(Vec3::new(0.0, 0.0, 6.0)) > 0.1);
        assert!(run(Vec3::default()).abs() < 0.01);
    }

    #[test]
    fn ragdoll_falls_and_settles_on_ground() {
        let mut rag = Ragdoll::humanoid();
        rag.apply_impulse(1, Vec3::new(0.03, 0.0, 0.05));
        for _ in 0..300 {
            rag.step(1.0 / 60.0, 20);
        }
        for p in &rag.positions {
            assert!(p.y >= -0.001, "particle below ground: {p:?}");
            assert!(p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
        }
        assert!(
            rag.max_bone_error() < 0.05,
            "bone error {}",
            rag.max_bone_error()
        );
        // It fell: head no longer at standing height.
        assert!(rag.positions[2].y < 1.2, "head y {}", rag.positions[2].y);
    }

    #[test]
    fn solvers_are_deterministic() {
        let cloth_hash = || {
            let mut c = Cloth::new(10, 10, 0.1, 0.001);
            c.pin_top_row();
            c.wind = Vec3::new(1.0, 0.0, 2.0);
            for _ in 0..120 {
                c.step(1.0 / 60.0, 4);
            }
            c.state_hash()
        };
        assert_eq!(cloth_hash(), cloth_hash());
        let rag_hash = || {
            let mut r = Ragdoll::humanoid();
            r.apply_impulse(1, Vec3::new(0.02, 0.01, 0.04));
            for _ in 0..180 {
                r.step(1.0 / 60.0, 20);
            }
            r.state_hash()
        };
        assert_eq!(rag_hash(), rag_hash());
    }

    #[test]
    fn facial_weights_normalized_with_lip_closure() {
        // "mama": M AA M AA
        let events = vec![
            PhonemeEvent {
                viseme: Viseme::from_phoneme("M"),
                start: 0.0,
                duration: 0.1,
            },
            PhonemeEvent {
                viseme: Viseme::from_phoneme("AA"),
                start: 0.1,
                duration: 0.15,
            },
            PhonemeEvent {
                viseme: Viseme::from_phoneme("M"),
                start: 0.25,
                duration: 0.1,
            },
            PhonemeEvent {
                viseme: Viseme::from_phoneme("AA"),
                start: 0.35,
                duration: 0.15,
            },
        ];
        let face = FacialAnimator::new(events);
        for t in [0.0, 0.05, 0.12, 0.2, 0.3, 0.45, 0.6] {
            let w = face.weights_at(t);
            let sum: f32 = w.iter().sum();
            assert!((sum - 1.0).abs() < 1e-5, "t={t} sum={sum}");
            for v in w {
                assert!((0.0..=1.0).contains(&v));
            }
        }
        // During the M, lips-closed viseme dominates.
        let w = face.weights_at(0.05);
        assert!(
            w[Viseme::PP.index()] > 0.5,
            "PP weight {}",
            w[Viseme::PP.index()]
        );
        // During the vowel, AA dominates.
        let w = face.weights_at(0.17);
        assert!(w[Viseme::AA.index()] > 0.5);
        // Silence after the line.
        let w = face.weights_at(2.0);
        assert!(w[Viseme::Silence.index()] > 0.99);
        // Error metric: identical track = 0, shifted track > 0.
        assert_eq!(face.error_vs(&face, 0.6, 60.0), 0.0);
        let shifted = FacialAnimator::new(
            face.events
                .iter()
                .map(|e| PhonemeEvent {
                    start: e.start + 0.08,
                    ..*e
                })
                .collect(),
        );
        assert!(face.error_vs(&shifted, 0.6, 60.0) > 0.01);
    }

    #[test]
    fn fracture_breaks_into_pieces() {
        let mut body = FractureBody::new(42, 60, Vec3::new(2.0, 2.0, 2.0), 4);
        assert_eq!(body.pieces().len(), 1, "starts as one piece");
        let broken = body.impact(Vec3::new(1.0, 1.0, 1.0), 1.2, 1.0);
        assert!(broken > 0);
        let pieces = body.pieces();
        assert!(pieces.len() > 1, "still one piece after impact");
        // All cells accounted for exactly once.
        let total: usize = pieces.iter().map(|p| p.len()).sum();
        assert_eq!(total, 60);
        // Deterministic: same seed, same cells.
        let again = FractureBody::new(42, 60, Vec3::new(2.0, 2.0, 2.0), 4);
        assert_eq!(body.cells, again.cells);
        // Weak tap far away breaks nothing.
        let mut body2 = FractureBody::new(42, 60, Vec3::new(2.0, 2.0, 2.0), 4);
        assert_eq!(body2.impact(Vec3::new(10.0, 10.0, 10.0), 0.5, 0.1), 0);
        assert_eq!(body2.pieces().len(), 1);
    }
}
