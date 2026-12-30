use super::*;
use parry3d_f64::{
    na::{Isometry3, Point3, Quaternion, Translation3, UnitQuaternion, Vector3},
    query::{ContactManifold, ShapeCastOptions, details},
    shape::{Ball, Cuboid, SupportMap, Triangle},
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

const TOUCH_EPS: f64 = 1e-9;

impl<'a> Collider<'a> {
    fn new(index: usize, body: &'a HavokRigidBody) -> Option<Self> {
        let q = quat_normalize(body.orientation);
        let mut origin = v3_add(body.position, terrain_offset(body, q));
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
                origin = v3_add(origin, quat_rotate_v(q, center));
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
        let [w, x, y, z] = q;
        let rotation = UnitQuaternion::new_unchecked(Quaternion::new(w, x, y, z));
        let pose = Isometry3::from_parts(Translation3::from(Vector3::from(origin)), rotation);
        let world = pose * Point3::from(center);
        let extent = if body.sphere_radius.is_some() {
            half
        } else {
            mat3_transform(quat_to_mat3(q).map(f64::abs), half)
        };
        let min = v3_sub(world.coords.into(), extent);
        let max = v3_add(world.coords.into(), extent);
        if !min.iter().chain(&max).all(|x| x.is_finite()) { return None; }
        Some(Self { index, shape, pose, min, max })
    }

    fn contact(&self, other: &Self) -> Option<(V3, V3, f64)> {
        let relative = self.pose.inv_mul(&other.pose);
        let hit = match (&self.shape, &other.shape) {
            (Geometry::Sphere(a), Geometry::Sphere(b)) => details::contact_ball_ball(&relative, a, b, TOUCH_EPS),
            (Geometry::Sphere(a), Geometry::Box(b)) => details::contact_ball_convex_polyhedron(&relative, a, b, TOUCH_EPS),
            (Geometry::Box(a), Geometry::Sphere(b)) => details::contact_convex_polyhedron_ball(&relative, a, b, TOUCH_EPS),
            (Geometry::Box(a), Geometry::Box(b)) => {
                let mut face = ContactManifold::<(), ()>::new();
                details::contact_manifold_cuboid_cuboid(&relative, a, b, TOUCH_EPS, &mut face);
                let mut sum = Vector3::zeros();
                let mut depth = 0.0_f64;
                let mut count = 0;
                for p in &face.points {
                    if p.dist > TOUCH_EPS { continue; }
                    sum += (self.pose * p.local_p1).coords + (other.pose * p.local_p2).coords;
                    depth = depth.max(-p.dist);
                    count += 1;
                }
                if count == 0 { return None; }
                let normal = self.pose.rotation * -face.local_n1;
                return Some(((sum / (2 * count) as f64).into(), normal.into(), depth));
            }
            _ => details::contact_support_map_support_map(&relative, &self.shape, &other.shape, TOUCH_EPS),
        }?;
        let point = ((self.pose * hit.point1).coords + (other.pose * hit.point2).coords) * 0.5;
        let normal = self.pose.rotation * -hit.normal1.into_inner();
        Some((point.into(), normal.into(), -hit.dist))
    }
}

fn first_impact(state: &HavokPhysicsState, index: usize) -> Option<(f64, CollisionContact)> {
    let b = &state.rigid_bodies[index];
    let travel = v3_sub(b.position, b.saved_position);
    let tolerance = state.tolerance.max(0.0);
    let threshold = if let Some(radius) = b.sphere_radius {
        radius
    } else if b.is_box {
        b.inertia_half_extents.into_iter().fold(f64::INFINITY, f64::min)
    } else if uses_hull_support(b) {
        0.0
    } else {
        return None;
    };
    if v3_len_sq(travel) <= (threshold + tolerance).max(1e-8).powi(2) { return None; }
    let collider = Collider::new(index, b)?;
    let mut start = collider.pose;
    start.translation.vector -= Vector3::from(travel);
    let start_center = v3_sub(v3_scale(v3_add(collider.min, collider.max), 0.5), travel);
    let min: V3 = std::array::from_fn(|k| collider.min[k] - travel[k].max(0.0) - tolerance);
    let max: V3 = std::array::from_fn(|k| collider.max[k] - travel[k].min(0.0) + tolerance);
    let passive = passive_scene(state) && !b.driven;
    let mut options = ShapeCastOptions {
        target_distance: tolerance, max_time_of_impact: 1.0, stop_at_penetration: false,
        ..Default::default()
    };
    let mut best = None;
    for (mi, mesh) in state.collision_meshes.iter().enumerate() {
        if let Some(i) = mesh.body_index {
            let Some(owner) = state.rigid_bodies.get(i) else { continue };
            if !owner.pinned || disabled(state, b.name, owner.name) { continue; }
        }
        if (0..3).any(|k| mesh.aabb_max[k] < min[k] || mesh.aabb_min[k] > max[k]) { continue; }
        for &face in &mesh.triangles {
            let Some([a, u, v]) = mesh.triangle(face) else { continue };
            if (0..3).any(|k| (a[k] < min[k] && u[k] < min[k] && v[k] < min[k])
                || (a[k] > max[k] && u[k] > max[k] && v[k] > max[k])) { continue; }
            let axis = v3_cross(v3_sub(u, a), v3_sub(v, a));
            let distance = v3_dot(axis, v3_sub(start_center, a));
            let delta = v3_dot(axis, travel);
            if !distance.is_finite() || distance * delta >= 0.0 || distance.abs() > delta.abs() { continue; }
            let triangle = Triangle::new(a.into(), u.into(), v.into());
            let Some(hit) = details::cast_shapes_support_map_support_map(
                &start, &Vector3::from(travel), &triangle, &collider.shape, options,
            ) else { continue };
            let normal: V3 = hit.normal1.into_inner().into();
            let point: V3 = hit.witness1.coords.into();
            let t = hit.time_of_impact;
            if !(0.0..=options.max_time_of_impact).contains(&t) || !point.iter().all(|v| v.is_finite())
                || !(0.999..=1.001).contains(&v3_len_sq(normal)) || v3_dot(normal, travel) >= -1e-8
                || skip_hover_surface(b, passive, normal, mesh.body_index) { continue; }
            options.max_time_of_impact = t;
            best = Some((t, CollisionContact {
                body_a: index, body_b: mesh.body_index, normal, point, depth: 0.0,
                mesh_index: Some(mi), face: Some(face), normal_rel_vel: 0.0,
            }));
        }
    }
    best
}

pub(super) fn sweep_terrain(state: &mut HavokPhysicsState, dt: f64) {
    if state.collision_meshes.is_empty() { return; }
    for index in 0..state.rigid_bodies.len() {
        let b = &state.rigid_bodies[index];
        if b.pinned || !b.active || b.inverse_mass <= 0.0 { continue; }
        let mut left = dt;
        for pass in 0..4 {
            let Some((t, mut hit)) = first_impact(state, index) else { break };
            let b = &mut state.rigid_bodies[index];
            let travel = v3_sub(b.position, b.saved_position);
            b.position = v3_add(b.saved_position, v3_scale(travel, t));
            b.resting_normal = None;
            hit.normal_rel_vel = compute_normal_rel_velocity(state, &hit).abs();
            resolve_contacts(state, std::slice::from_ref(&hit));
            record_contact(state, &hit);
            let b = &mut state.rigid_bodies[index];
            let inward = v3_dot(b.linear_velocity, hit.normal).min(0.0);
            b.linear_velocity = v3_sub(b.linear_velocity, v3_scale(hit.normal, inward));
            b.saved_position = b.position;
            b.saved_orientation = b.orientation;
            left *= 1.0 - t;
            if pass == 3 || left <= 1e-10 { break; }
            b.position = v3_add(b.position, v3_scale(b.linear_velocity, left));
        }
    }
}

fn pair_contact(state: &HavokPhysicsState, first: &Collider<'_>, second: &Collider<'_>) -> Option<CollisionContact> {
    if (0..3).any(|k| first.max[k] < second.min[k] || second.max[k] < first.min[k]) { return None; }
    let (first, second) = if first.index < second.index { (first, second) } else { (second, first) };
    let a = &state.rigid_bodies[first.index];
    let b = &state.rigid_bodies[second.index];
    if disabled(state, a.name, b.name) { return None; }
    let (point, normal, depth) = first.contact(second)?;
    if !depth.is_finite() || depth < -TOUCH_EPS || !point.iter().all(|v| v.is_finite())
        || !(0.999..=1.001).contains(&v3_len_sq(normal)) { return None; }
    let velocity = v3_sub(body_point_velocity(a, point), body_point_velocity(b, point));
    let closing = -v3_dot(velocity, normal);
    if !closing.is_finite() || (depth <= 0.0 && closing <= 1e-8) { return None; }
    Some(CollisionContact {
        body_a: first.index, body_b: Some(second.index), point, normal, depth: depth.max(0.0),
        face: None, mesh_index: None, normal_rel_vel: closing.max(0.0),
    })
}

fn sweep_axis(colliders: &[Collider<'_>]) -> usize {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for c in colliders {
        for k in 0..3 {
            let center = 0.5 * (c.min[k] + c.max[k]);
            lo[k] = lo[k].min(center);
            hi[k] = hi[k].max(center);
        }
    }
    let span = v3_sub(hi, lo);
    (0..3).max_by(|&a, &b| span[a].total_cmp(&span[b])).unwrap()
}

pub(super) fn append_contacts(state: &HavokPhysicsState, probe: Option<usize>, out: &mut Vec<CollisionContact>) {
    let eligible = |b: &HavokRigidBody| !b.pinned && !b.driven && b.inverse_mass.is_finite() && b.inverse_mass > 0.0;
    let candidates = state.rigid_bodies.iter().enumerate().filter(|(_, b)| eligible(b));
    if let Some(index) = probe {
        let Some(body) = state.rigid_bodies.get(index).filter(|b| eligible(b)) else { return };
        let Some(target) = Collider::new(index, body) else { return };
        for (i, b) in candidates {
            if i == index { continue; }
            let Some(other) = Collider::new(i, b) else { continue };
            if let Some(hit) = pair_contact(state, &target, &other) {
                if hit.depth > state.tolerance {
                    out.push(hit);
                    return;
                }
            }
        }
        return;
    }
    if candidates.clone().take(2).count() < 2 || !candidates.clone().any(|(_, b)| b.active) { return; }
    let mut colliders: Vec<_> = candidates.filter_map(|(i, b)| Collider::new(i, b)).collect();
    let start = out.len();
    let sorted = colliders.len() >= 16;
    let axis = if sorted { sweep_axis(&colliders) } else { 0 };
    if sorted { colliders.sort_unstable_by(|a, b| a.min[axis].total_cmp(&b.min[axis])); }
    for (i, first) in colliders.iter().enumerate() {
        let awake = state.rigid_bodies[first.index].active;
        for second in &colliders[i + 1..] {
            if sorted && second.min[axis] > first.max[axis] { break; }
            if !awake && !state.rigid_bodies[second.index].active { continue; }
            if let Some(hit) = pair_contact(state, first, second) { out.push(hit); }
        }
    }
    if sorted { out[start..].sort_unstable_by_key(|c| (c.body_a, c.body_b)); }
}
