//! Round 2: hair strands, tearable cloth, and bond-graph destruction.
//!
//! Hair: guide strands as verlet particle chains with distance + bend
//! constraints, roots pinned to a moving scalp anchor, sphere collision
//! (head/shoulders proxy), wind and gravity. Destruction: a bond graph
//! over fracture cells — impact energy propagates through bonds with
//! attenuation, bonds break past their strength, fragments are connected
//! components with mass/velocity/kinetic energy for debris spawning.
//! Tearable cloth: XPBD-style grid whose constraints break past a strain
//! threshold, so a rip propagates instead of stretching forever.

use crate::Vec3;

// ------------------------------------------------------------ hair
#[derive(Clone, Debug)]
pub struct HairStrand {
    pub particles: Vec<Vec3>,
    prev: Vec<Vec3>,
    pub segment_length: f32,
    pub root: Vec3,
}

#[derive(Clone, Debug)]
pub struct Hair {
    pub strands: Vec<HairStrand>,
    pub gravity: Vec3,
    pub wind: Vec3,
    pub damping: f32,
    /// Collision spheres (centre, radius): head, shoulders, etc.
    pub colliders: Vec<(Vec3, f32)>,
}

impl Hair {
    /// Strands rooted on a disc (scalp patch) hanging down -Y.
    pub fn new(
        strand_count: usize,
        segments: usize,
        segment_length: f32,
        root_centre: Vec3,
        patch_radius: f32,
    ) -> Self {
        let mut strands = Vec::new();
        // Deterministic sunflower distribution over the patch.
        for i in 0..strand_count {
            let t = (i as f32 + 0.5) / strand_count.max(1) as f32;
            let r = patch_radius * t.sqrt();
            let a = i as f32 * 2.399_963; // golden angle
            let root = Vec3::new(
                root_centre.x + r * a.cos(),
                root_centre.y,
                root_centre.z + r * a.sin(),
            );
            let particles: Vec<Vec3> = (0..=segments)
                .map(|s| Vec3::new(root.x, root.y - s as f32 * segment_length, root.z))
                .collect();
            strands.push(HairStrand {
                prev: particles.clone(),
                particles,
                segment_length,
                root,
            });
        }
        Hair {
            strands,
            gravity: Vec3::new(0.0, -9.81, 0.0),
            wind: Vec3::new(0.0, 0.0, 0.0),
            damping: 0.02,
            colliders: Vec::new(),
        }
    }

    /// Move every root by `delta` (head motion); particles follow through
    /// constraints, which is what produces tip lag/swing.
    pub fn move_roots(&mut self, delta: Vec3) {
        for strand in self.strands.iter_mut() {
            strand.root = strand.root.add(delta);
        }
        for (centre, _) in self.colliders.iter_mut() {
            *centre = centre.add(delta);
        }
    }

    pub fn step(&mut self, dt: f32, iterations: usize) {
        let accel = self.gravity.add(self.wind);
        for strand in self.strands.iter_mut() {
            for i in 1..strand.particles.len() {
                let p = strand.particles[i];
                let vel = p.sub(strand.prev[i]).scale(1.0 - self.damping);
                strand.prev[i] = p;
                strand.particles[i] = p.add(vel).add(accel.scale(dt * dt));
            }
            strand.particles[0] = strand.root;
            strand.prev[0] = strand.root;
        }
        for _ in 0..iterations {
            for strand in self.strands.iter_mut() {
                // Distance constraints.
                for i in 0..strand.particles.len() - 1 {
                    let (a, b) = (strand.particles[i], strand.particles[i + 1]);
                    let delta = b.sub(a);
                    let dist = delta.length().max(1e-8);
                    let diff = (dist - strand.segment_length) / dist;
                    if i == 0 {
                        strand.particles[i + 1] = b.sub(delta.scale(diff));
                    } else {
                        strand.particles[i] = a.add(delta.scale(0.5 * diff));
                        strand.particles[i + 1] = b.sub(delta.scale(0.5 * diff));
                    }
                }
                // Bend constraint: keep i and i+2 near 2 segment lengths
                // (resists kinking; stiffness < 1 keeps hair supple).
                for i in 0..strand.particles.len().saturating_sub(2) {
                    let (a, b) = (strand.particles[i], strand.particles[i + 2]);
                    let delta = b.sub(a);
                    let dist = delta.length().max(1e-8);
                    let target = 2.0 * strand.segment_length * 0.98;
                    if dist < target {
                        let diff = (dist - target) / dist * 0.25;
                        if i > 0 {
                            strand.particles[i] = a.add(delta.scale(diff));
                        }
                        strand.particles[i + 2] = b.sub(delta.scale(diff));
                    }
                }
                strand.particles[0] = strand.root;
                // Sphere collision: push particles out of colliders.
                for (centre, radius) in &self.colliders {
                    for p in strand.particles.iter_mut().skip(1) {
                        let d = p.sub(*centre);
                        let dist = d.length();
                        if dist < *radius && dist > 1e-8 {
                            *p = centre.add(d.scale(radius / dist));
                        }
                    }
                }
            }
        }
        self.enforce_lengths();
    }

    fn enforce_lengths(&mut self) {
        for _ in 0..16 {
            // Alternate collision projection with length enforcement so
            // neither stretch nor penetration wins outright.
            for strand in self.strands.iter_mut() {
                for (centre, radius) in &self.colliders {
                    for p in strand.particles.iter_mut().skip(1) {
                        let d = p.sub(*centre);
                        let dist = d.length();
                        if dist < *radius && dist > 1e-8 {
                            *p = centre.add(d.scale(radius / dist));
                        }
                    }
                }
            }
            for strand in self.strands.iter_mut() {
                for i in 0..strand.particles.len() - 1 {
                    let (a, b) = (strand.particles[i], strand.particles[i + 1]);
                    let delta = b.sub(a);
                    let dist = delta.length().max(1e-8);
                    let diff = (dist - strand.segment_length) / dist;
                    if i == 0 {
                        strand.particles[i + 1] = b.sub(delta.scale(diff));
                    } else {
                        strand.particles[i] = a.add(delta.scale(0.5 * diff));
                        strand.particles[i + 1] = b.sub(delta.scale(0.5 * diff));
                    }
                }
                strand.particles[0] = strand.root;
            }
        }
    }

    pub fn max_stretch(&self) -> f32 {
        let mut worst = 0.0f32;
        for strand in &self.strands {
            for w in strand.particles.windows(2) {
                let ratio = w[1].sub(w[0]).length() / strand.segment_length;
                worst = worst.max((ratio - 1.0).abs());
            }
        }
        worst
    }

    pub fn tip_positions(&self) -> Vec<Vec3> {
        self.strands
            .iter()
            .filter_map(|s| s.particles.last().copied())
            .collect()
    }

    pub fn state_hash(&self) -> u64 {
        let mut h = 0xcbf29ce484222325u64;
        for strand in &self.strands {
            for p in &strand.particles {
                for v in [p.x, p.y, p.z] {
                    h ^= (v * 10000.0) as i64 as u64;
                    h = h.wrapping_mul(0x100000001b3);
                }
            }
        }
        h
    }
}

// ------------------------------------------------------------ tearable cloth
#[derive(Clone, Debug)]
struct TearConstraint {
    a: usize,
    b: usize,
    rest: f32,
    broken: bool,
}

#[derive(Clone, Debug)]
pub struct TearableCloth {
    pub width: usize,
    pub height: usize,
    pub particles: Vec<Vec3>,
    prev: Vec<Vec3>,
    constraints: Vec<TearConstraint>,
    pub pinned: Vec<bool>,
    /// Strain (dist/rest - 1) past which a constraint tears.
    pub tear_strain: f32,
    pub gravity: Vec3,
}

impl TearableCloth {
    pub fn new(width: usize, height: usize, spacing: f32, tear_strain: f32) -> Self {
        let mut particles = Vec::new();
        for y in 0..height {
            for x in 0..width {
                particles.push(Vec3::new(x as f32 * spacing, -(y as f32) * spacing, 0.0));
            }
        }
        let mut constraints = Vec::new();
        let idx = |x: usize, y: usize| y * width + x;
        for y in 0..height {
            for x in 0..width {
                if x + 1 < width {
                    constraints.push(TearConstraint {
                        a: idx(x, y),
                        b: idx(x + 1, y),
                        rest: spacing,
                        broken: false,
                    });
                }
                if y + 1 < height {
                    constraints.push(TearConstraint {
                        a: idx(x, y),
                        b: idx(x, y + 1),
                        rest: spacing,
                        broken: false,
                    });
                }
            }
        }
        TearableCloth {
            width,
            height,
            prev: particles.clone(),
            particles,
            constraints,
            pinned: vec![false; width * height],
            tear_strain,
            gravity: Vec3::new(0.0, -9.81, 0.0),
        }
    }
    pub fn pin_top_corners(&mut self) {
        self.pinned[0] = true;
        self.pinned[self.width - 1] = true;
    }
    pub fn torn_count(&self) -> usize {
        self.constraints.iter().filter(|c| c.broken).count()
    }
    pub fn constraint_count(&self) -> usize {
        self.constraints.len()
    }
    /// Pull a particle (grabbing/ripping force applied as displacement).
    pub fn displace(&mut self, particle: usize, delta: Vec3) {
        if let Some(p) = self.particles.get_mut(particle) {
            *p = p.add(delta);
        }
    }
    pub fn step(&mut self, dt: f32, iterations: usize) {
        for i in 0..self.particles.len() {
            if self.pinned[i] {
                self.prev[i] = self.particles[i];
                continue;
            }
            let p = self.particles[i];
            let vel = p.sub(self.prev[i]).scale(0.99);
            self.prev[i] = p;
            self.particles[i] = p.add(vel).add(self.gravity.scale(dt * dt));
        }
        for _ in 0..iterations {
            for c in self.constraints.iter_mut() {
                if c.broken {
                    continue;
                }
                let (a, b) = (self.particles[c.a], self.particles[c.b]);
                let delta = b.sub(a);
                let dist = delta.length().max(1e-8);
                if dist / c.rest - 1.0 > self.tear_strain {
                    c.broken = true;
                    continue;
                }
                let diff = (dist - c.rest) / dist;
                let (wa, wb) = match (self.pinned[c.a], self.pinned[c.b]) {
                    (true, true) => (0.0, 0.0),
                    (true, false) => (0.0, 1.0),
                    (false, true) => (1.0, 0.0),
                    (false, false) => (0.5, 0.5),
                };
                self.particles[c.a] = a.add(delta.scale(diff * wa));
                self.particles[c.b] = b.sub(delta.scale(diff * wb));
            }
        }
    }
}

// ------------------------------------------------------------ destruction
#[derive(Clone, Debug)]
pub struct DebrisFragment {
    pub cells: Vec<usize>,
    pub mass_kg: f32,
    pub centre: Vec3,
    pub velocity: Vec3,
    pub kinetic_energy_j: f32,
}

/// Bond graph over fracture cells (e.g. the round-1 Voronoi cells).
#[derive(Clone, Debug)]
pub struct BondGraph {
    pub centres: Vec<Vec3>,
    pub masses: Vec<f32>,
    /// (a, b, strength in joules)
    pub bonds: Vec<(usize, usize, f32)>,
    pub broken: Vec<bool>,
}

impl BondGraph {
    /// Grid of cells with bonds between neighbours — a wall/panel.
    pub fn grid(
        nx: usize,
        ny: usize,
        nz: usize,
        spacing: f32,
        density: f32,
        bond_strength_j: f32,
    ) -> Self {
        let mut centres = Vec::new();
        let idx = |x: usize, y: usize, z: usize| (z * ny + y) * nx + x;
        for z in 0..nz {
            for y in 0..ny {
                for x in 0..nx {
                    centres.push(Vec3::new(
                        x as f32 * spacing,
                        y as f32 * spacing,
                        z as f32 * spacing,
                    ));
                }
            }
        }
        let mut bonds = Vec::new();
        for z in 0..nz {
            for y in 0..ny {
                for x in 0..nx {
                    if x + 1 < nx {
                        bonds.push((idx(x, y, z), idx(x + 1, y, z), bond_strength_j));
                    }
                    if y + 1 < ny {
                        bonds.push((idx(x, y, z), idx(x, y + 1, z), bond_strength_j));
                    }
                    if z + 1 < nz {
                        bonds.push((idx(x, y, z), idx(x, y, z + 1), bond_strength_j));
                    }
                }
            }
        }
        let mass = density * spacing.powi(3);
        BondGraph {
            masses: vec![mass; centres.len()],
            broken: vec![false; bonds.len()],
            centres,
            bonds,
        }
    }

    /// Impact at a point with energy: energy spreads cell-to-cell through
    /// bonds, attenuating per hop; a bond breaks when the energy arriving
    /// at it exceeds its strength. Returns broken-bond count this impact.
    pub fn impact(&mut self, point: Vec3, energy_j: f32, attenuation_per_hop: f32) -> usize {
        // Nearest cell receives the energy.
        let mut start = 0usize;
        let mut best = f32::MAX;
        for (i, c) in self.centres.iter().enumerate() {
            let d = c.sub(point).length();
            if d < best {
                best = d;
                start = i;
            }
        }
        let mut cell_energy = vec![0.0f32; self.centres.len()];
        cell_energy[start] = energy_j;
        // Relaxation passes propagate energy outward (bounded, deterministic).
        for _ in 0..self.centres.len() {
            let mut changed = false;
            for (bi, &(a, b, _)) in self.bonds.iter().enumerate() {
                if self.broken[bi] {
                    continue;
                }
                for (from, to) in [(a, b), (b, a)] {
                    let arriving = cell_energy[from] * attenuation_per_hop;
                    if arriving > cell_energy[to] {
                        cell_energy[to] = arriving;
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        let mut newly_broken = 0;
        for (bi, &(a, b, strength)) in self.bonds.iter().enumerate() {
            if !self.broken[bi] && cell_energy[a].min(cell_energy[b]) > strength {
                self.broken[bi] = true;
                newly_broken += 1;
            }
        }
        newly_broken
    }

    /// Connected components over unbroken bonds = debris fragments, with
    /// impulse velocity away from `impact_point` scaled by fragment mass.
    pub fn fragments(&self, impact_point: Vec3, impulse_ns: f32) -> Vec<DebrisFragment> {
        let n = self.centres.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(parent: &mut [usize], mut x: usize) -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        }
        for (bi, &(a, b, _)) in self.bonds.iter().enumerate() {
            if !self.broken[bi] {
                let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                if ra != rb {
                    parent[ra] = rb;
                }
            }
        }
        let mut groups: std::collections::HashMap<usize, Vec<usize>> =
            std::collections::HashMap::new();
        for i in 0..n {
            let r = find(&mut parent, i);
            groups.entry(r).or_default().push(i);
        }
        let mut out: Vec<DebrisFragment> = groups
            .into_values()
            .map(|cells| {
                let mass: f32 = cells.iter().map(|&i| self.masses[i]).sum();
                let mut centre = Vec3::new(0.0, 0.0, 0.0);
                for &i in &cells {
                    centre = centre.add(self.centres[i].scale(self.masses[i] / mass));
                }
                let dir = centre.sub(impact_point);
                let velocity = if dir.length() > 1e-6 {
                    dir.normalized().scale(impulse_ns / mass.max(1e-6))
                } else {
                    Vec3::new(0.0, 0.0, 0.0)
                };
                DebrisFragment {
                    kinetic_energy_j: 0.5 * mass * velocity.length().powi(2),
                    cells,
                    mass_kg: mass,
                    centre,
                    velocity,
                }
            })
            .collect();
        out.sort_by_key(|f| std::cmp::Reverse(f.cells.len()));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hair_hangs_stretches_little_and_collides() {
        let mut hair = Hair::new(64, 12, 0.03, Vec3::new(0.0, 1.7, 0.0), 0.09);
        hair.colliders.push((Vec3::new(0.0, 1.60, 0.0), 0.11)); // head sphere
        for _ in 0..120 {
            hair.step(1.0 / 60.0, 8);
        }
        eprintln!("hair max stretch {:.4}", hair.max_stretch());
        assert!(hair.max_stretch() < 0.05, "stretch {}", hair.max_stretch());
        // No particle inside the head sphere.
        for strand in &hair.strands {
            for p in strand.particles.iter().skip(1) {
                assert!(p.sub(Vec3::new(0.0, 1.60, 0.0)).length() >= 0.109);
            }
        }
        // Deterministic.
        let mut again = Hair::new(64, 12, 0.03, Vec3::new(0.0, 1.7, 0.0), 0.09);
        again.colliders.push((Vec3::new(0.0, 1.60, 0.0), 0.11));
        for _ in 0..120 {
            again.step(1.0 / 60.0, 8);
        }
        assert_eq!(hair.state_hash(), again.state_hash());
    }

    #[test]
    fn hair_tip_lags_head_motion_and_wind_deflects() {
        let mut hair = Hair::new(16, 10, 0.04, Vec3::new(0.0, 1.7, 0.0), 0.05);
        for _ in 0..60 {
            hair.step(1.0 / 60.0, 8);
        }
        let tip_before = hair.tip_positions()[0].x;
        for _ in 0..10 {
            hair.move_roots(Vec3::new(0.02, 0.0, 0.0)); // head moves +x fast
            hair.step(1.0 / 60.0, 8);
        }
        let root_x = hair.strands[0].root.x;
        let tip_x = hair.tip_positions()[0].x;
        assert!(
            tip_x < root_x - 0.05,
            "tip should lag: root {root_x} tip {tip_x} (was {tip_before})"
        );
        // Wind deflects tips downwind after settling.
        let mut windy = Hair::new(8, 10, 0.04, Vec3::new(0.0, 1.7, 0.0), 0.03);
        windy.wind = Vec3::new(6.0, 0.0, 0.0);
        for _ in 0..240 {
            windy.step(1.0 / 60.0, 8);
        }
        assert!(
            windy.tip_positions()[0].x > 0.05,
            "wind tip {}",
            windy.tip_positions()[0].x
        );
    }

    #[test]
    fn cloth_tears_under_extreme_strain_only() {
        let mut cloth = TearableCloth::new(10, 10, 0.1, 0.6);
        cloth.pin_top_corners();
        for _ in 0..120 {
            cloth.step(1.0 / 60.0, 10);
        }
        assert_eq!(cloth.torn_count(), 0, "gravity alone must not tear");
        // Yank the bottom centre hard, repeatedly: a rip must open.
        let bottom = 9 * 10 + 5;
        for _ in 0..30 {
            cloth.displace(bottom, Vec3::new(0.0, -0.08, 0.0));
            cloth.step(1.0 / 60.0, 10);
        }
        eprintln!("torn {}/{}", cloth.torn_count(), cloth.constraint_count());
        assert!(cloth.torn_count() > 0, "expected tearing");
    }

    #[test]
    fn destruction_energy_breaks_bonds_and_fragments() {
        let mut wall = BondGraph::grid(6, 4, 1, 0.25, 800.0, 50.0);
        let weak = wall.impact(Vec3::new(0.6, 0.4, 0.0), 40.0, 0.7);
        assert_eq!(weak, 0, "sub-strength impact breaks nothing");
        let broken = wall.impact(Vec3::new(0.6, 0.4, 0.0), 200.0, 0.6);
        eprintln!("broken bonds {broken}/{}", wall.bonds.len());
        assert!(broken > 0);
        let frags = wall.fragments(Vec3::new(0.6, 0.4, 0.0), 200.0);
        assert!(
            frags.len() > 1,
            "expected multiple fragments, got {}",
            frags.len()
        );
        let total_cells: usize = frags.iter().map(|f| f.cells.len()).sum();
        assert_eq!(total_cells, 24);
        let total_mass: f32 = frags.iter().map(|f| f.mass_kg).sum();
        assert!((total_mass - 24.0 * 800.0 * 0.25f32.powi(3)).abs() < 0.01);
        // Smaller fragments fly faster under equal impulse share.
        let fastest = frags
            .iter()
            .map(|f| f.velocity.length())
            .fold(0.0f32, f32::max);
        assert!(fastest > 0.0);
        // Massive impact shatters into many pieces.
        let mut wall2 = BondGraph::grid(6, 4, 1, 0.25, 800.0, 50.0);
        wall2.impact(Vec3::new(0.6, 0.4, 0.0), 1.0e7, 0.9);
        let frags2 = wall2.fragments(Vec3::new(0.6, 0.4, 0.0), 200.0);
        eprintln!(
            "fragments moderate={} massive={}",
            frags.len(),
            frags2.len()
        );
        assert!(frags2.len() > frags.len());
    }
}
