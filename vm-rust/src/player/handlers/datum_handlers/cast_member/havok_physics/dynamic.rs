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
            let distance = v3_dot(axis, v3_sub(start.translation.vector.into(), a));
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
            if disabled(state, a.name, b.name) { continue; }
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
