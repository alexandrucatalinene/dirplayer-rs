use super::*;
use parry3d_f64::{
    na::{Isometry3, Point3, Quaternion, Translation3, UnitQuaternion, Vector3},
    query::{ContactManifold, details},
    shape::{Ball, Cuboid, SupportMap},
};

enum Geometry<'a> {
    Sphere(Ball),
    Box(Cuboid),
    Hull(&'a [V3]),
}

impl SupportMap for Geometry<'_> {
    fn local_support_point(&self, dir: &Vector3<f64>) -> Point3<f64> {
        match self {
            Self::Sphere(s) => s.local_support_point(dir),
            Self::Box(b) => b.local_support_point(dir),
            Self::Hull(vertices) => {
                let mut best = vertices[0];
                let mut score = f64::NEG_INFINITY;
                for &v in *vertices {
                    let d = v3_dot(v, (*dir).into());
                    if d > score {
                        best = v;
                        score = d;
                    }
                }
                Point3::from(best)
            }
        }
    }
}

struct Collider<'a> {
    index: usize,
    shape: Geometry<'a>,
    pose: Isometry3<f64>,
    min: V3,
    max: V3,
}

fn rotation([w, x, y, z]: Quat) -> UnitQuaternion<f64> {
    UnitQuaternion::new_normalize(Quaternion::new(w, x, y, z))
}

impl<'a> Collider<'a> {
    fn new(index: usize, body: &'a HavokRigidBody) -> Option<Self> {
        let mut origin = v3_add(body.position, terrain_offset(body, body.orientation));
        let mut half = body.inertia_half_extents;
        let mut center = [0.0; 3];
        let shape = if let Some(r) = body.sphere_radius {
            if !r.is_finite() || r <= 0.0 { return None; }
            half = [r; 3];
            Geometry::Sphere(Ball::new(r))
        } else if uses_hull_support(body) {
            let vertices = &body.collision_hull_local;
            let (mut lo, mut hi) = (vertices[0], vertices[0]);
            for v in vertices {
                for k in 0..3 {
                    if !v[k].is_finite() { return None; }
                    lo[k] = lo[k].min(v[k]);
                    hi[k] = hi[k].max(v[k]);
                }
            }
            center = v3_scale(v3_add(lo, hi), 0.5);
            half = v3_scale(v3_sub(hi, lo), 0.5);
            if vertices.len() < 4 || half.iter().any(|&h| h <= 1e-9) {
                origin = v3_add(origin, quat_rotate_v(body.orientation, center));
                center = [0.0; 3];
                half = half.map(|h| h.max(1e-9));
                Geometry::Box(Cuboid::new(half.into()))
            } else {
                Geometry::Hull(vertices)
            }
        } else {
            if !body.is_box { origin = v3_add(body.position, body.center_of_mass); }
            if half.iter().any(|&h| !h.is_finite() || h <= 0.0) { return None; }
            Geometry::Box(Cuboid::new(half.into()))
        };
        let pose = Isometry3::from_parts(Translation3::from(Vector3::from(origin)), rotation(body.orientation));
        let world = pose * Point3::from(center);
        let extent = if body.sphere_radius.is_some() {
            half
        } else {
            mat3_transform(quat_to_mat3(body.orientation).map(f64::abs), half)
        };
        let min = v3_sub(world.coords.into(), extent);
        let max = v3_add(world.coords.into(), extent);
        if !min.iter().chain(&max).all(|x| x.is_finite()) { return None; }
        Some(Self { index, shape, pose, min, max })
    }

    fn contact(&self, other: &Self) -> Option<(V3, V3, f64)> {
        let relative = self.pose.inv_mul(&other.pose);
        let hit = match (&self.shape, &other.shape) {
            (Geometry::Sphere(a), Geometry::Sphere(b)) => details::contact_ball_ball(&relative, a, b, 0.0),
            (Geometry::Sphere(a), Geometry::Box(b)) => details::contact_ball_convex_polyhedron(&relative, a, b, 0.0),
            (Geometry::Box(a), Geometry::Sphere(b)) => details::contact_convex_polyhedron_ball(&relative, a, b, 0.0),
            (Geometry::Box(a), Geometry::Box(b)) => {
                let mut face = ContactManifold::<(), ()>::new();
                details::contact_manifold_cuboid_cuboid(&relative, a, b, 0.0, &mut face);
                let mut sum = Vector3::zeros();
                let mut depth = 0.0_f64;
                let mut count = 0;
                for p in &face.points {
                    if p.dist > 0.0 { continue; }
                    sum += (self.pose * p.local_p1).coords + (other.pose * p.local_p2).coords;
                    depth = depth.max(-p.dist);
                    count += 1;
                }
                if count == 0 { return None; }
                let normal = self.pose.rotation * -face.local_n1;
                return Some(((sum / (2 * count) as f64).into(), normal.into(), depth));
            }
            _ => details::contact_support_map_support_map(&relative, &self.shape, &other.shape, 0.0),
        }?;
        let point = ((self.pose * hit.point1).coords + (other.pose * hit.point2).coords) * 0.5;
        let normal = self.pose.rotation * -hit.normal1.into_inner();
        Some((point.into(), normal.into(), -hit.dist))
    }
}

pub(super) fn append_contacts(state: &HavokPhysicsState, probe: Option<usize>, out: &mut Vec<CollisionContact>) {
    let candidates = state.rigid_bodies.iter().enumerate()
        .filter(|(_, b)| !b.pinned && b.inverse_mass > 0.0 && !b.driven);
    if candidates.clone().take(2).count() < 2 { return; }
    let colliders: Vec<_> = candidates.filter_map(|(i, b)| Collider::new(i, b)).collect();
    for (i, first) in colliders.iter().enumerate() {
        let a = &state.rigid_bodies[first.index];
        for second in &colliders[i + 1..] {
            let b = &state.rigid_bodies[second.index];
            if let Some(index) = probe {
                if first.index != index && second.index != index { continue; }
            } else if !a.active && !b.active { continue; }
            if (0..3).any(|k| first.max[k] < second.min[k] || second.max[k] < first.min[k]) { continue; }
            if state.disabled_collision_pairs.iter().any(|&pair| pair == (a.name, b.name) || pair == (b.name, a.name)) { continue; }
            let Some((point, normal, depth)) = first.contact(second) else { continue };
            if !depth.is_finite() || depth < 0.0 || !point.iter().all(|v| v.is_finite())
                || !(0.999..=1.001).contains(&v3_len_sq(normal)) { continue; }
            let velocity = v3_sub(body_point_velocity(a, point), body_point_velocity(b, point));
            out.push(CollisionContact {
                body_a: first.index, body_b: Some(second.index), point, normal, depth,
                face: None, mesh_index: None, normal_rel_vel: v3_dot(velocity, normal).abs(),
            });
        }
    }
}
