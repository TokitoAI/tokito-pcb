//! Narrow repair of zero-area or roundoff-unstable triangles generated for one planar B-rep face.
//!
//! No welding, vertex movement, face omission, or area-threshold deletion is
//! permitted. A candidate must reconstruct one simple oriented boundary from
//! the original indices and return exactly the same directed perimeter.

use std::collections::{BTreeMap, BTreeSet};

const MAX_FACE_TRIANGLES: usize = 128;
const EPS: f64 = 64.0 * f64::EPSILON;

type Triangle = [u32; 3];
type Boundary = BTreeMap<u32, u32>;

pub(super) fn repair(positions: &[[f64; 3]], triangles: &[Triangle]) -> Option<Vec<Triangle>> {
    let (boundary, vertices) = boundary(triangles)?;
    let mut ring = Vec::with_capacity(boundary.len());
    let mut id = *boundary.keys().next()?;
    for _ in 0..boundary.len() {
        ring.push(id);
        id = *boundary.get(&id)?;
        if id == ring[0] {
            break;
        }
    }
    // A single disk, no holes, interior vertices, disconnected rings, or
    // repeated corners. No unverified boundary stitching across faces.
    if ring.len() != boundary.len()
        || ring.len() != vertices.len()
        || ring.len() != triangles.len() + 2
        || id != ring[0]
    {
        return None;
    }

    let origin = *positions.get(ring[0] as usize)?;
    let points = ring
        .iter()
        .map(|&i| {
            let point = *positions.get(i as usize)?;
            let p = std::array::from_fn(|axis| point[axis] - origin[axis]);
            p.iter().all(|v| v.is_finite()).then_some(p)
        })
        .collect::<Option<Vec<[f64; 3]>>>()?;
    let extent = points.iter().flatten().map(|v| v.abs()).fold(0.0, f64::max);
    if extent <= f64::MIN_POSITIVE {
        return None;
    }
    let points: Vec<_> = points.into_iter().map(|p| p.map(|v| v / extent)).collect();
    let original_by_id: BTreeMap<_, _> = ring.iter().copied().zip(points.iter().copied()).collect();
    let crosses: Vec<_> = triangles
        .iter()
        .map(|t| {
            cross(
                original_by_id[&t[0]],
                original_by_id[&t[1]],
                original_by_id[&t[2]],
            )
        })
        .collect();
    let (strongest, normal_size) = crosses
        .iter()
        .map(|n| (*n, n[0].hypot(n[1]).hypot(n[2])))
        .max_by(|a, b| a.1.total_cmp(&b.1))?;
    if !normal_size.is_finite() || normal_size <= EPS {
        return None;
    }
    let normal = strongest.map(|v| v / normal_size);
    if points.iter().any(|p| dot(*p, normal).abs() > EPS) {
        return None;
    }

    let dominant = (0..3).max_by(|&a, &b| normal[a].abs().total_cmp(&normal[b].abs()))?;
    let axes = [(1, 2), (2, 0), (0, 1)];
    let (x, y) = axes[dominant];
    let sign = normal[dominant].signum();
    let points: Vec<[f64; 2]> = points.iter().map(|p| [p[x], p[y] * sign]).collect();
    if !simple_polygon(&points) {
        return None;
    }
    let area2: f64 = (0..points.len())
        .map(|i| orient([0.0; 2], points[i], points[(i + 1) % points.len()]))
        .sum();
    let original_area2: f64 = crosses.iter().map(|n| n[dominant] * sign).sum();
    let area_tolerance = EPS * points.len() as f64;
    if area2 <= area_tolerance
        || (original_area2 - area2).abs() > area_tolerance
        || crosses.iter().any(|n| n[dominant] * sign < -EPS)
    {
        return None;
    }

    // A strict ear contains no other active vertex, even on its diagonal.
    // Keeping collinear perimeter points active avoids a T-junction in an
    // adjacent B-rep face sharing the same sampled edge.
    let mut active: Vec<_> = (0..ring.len()).collect();
    let mut indices = Vec::with_capacity(triangles.len());
    while active.len() > 3 {
        let n = active.len();
        let (slot, ear) = (0..n).find_map(|slot| {
            let ear = [
                active[(slot + n - 1) % n],
                active[slot],
                active[(slot + 1) % n],
            ];
            let [a, b, c] = ear.map(|i| points[i]);
            (orient(a, b, c) > EPS
                && !active.iter().any(|&j| {
                    !ear.contains(&j)
                        && orient(a, b, points[j]) >= -EPS
                        && orient(b, c, points[j]) >= -EPS
                        && orient(c, a, points[j]) >= -EPS
                }))
            .then_some((slot, ear))
        })?;
        indices.push(ear);
        active.remove(slot);
    }
    indices.push(active.try_into().ok()?);
    let mut repaired_area2 = 0.0;
    for &tri in &indices {
        let [a, b, c] = tri.map(|i| points[i]);
        let area = orient(a, b, c);
        if area <= EPS {
            return None;
        }
        repaired_area2 += area;
    }
    if (repaired_area2 - area2).abs() > area_tolerance {
        return None;
    }
    let repaired: Vec<_> = indices
        .into_iter()
        .map(|tri| tri.map(|i| ring[i]))
        .collect();
    let (result_boundary, result_vertices) = self::boundary(&repaired)?;
    (repaired.len() == triangles.len()
        && result_boundary == boundary
        && result_vertices == vertices)
        .then_some(repaired)
}

fn boundary(triangles: &[Triangle]) -> Option<(Boundary, BTreeSet<u32>)> {
    if triangles.is_empty() || triangles.len() > MAX_FACE_TRIANGLES {
        return None;
    }
    let mut edges = BTreeMap::<(u32, u32), (u8, i8)>::new();
    let mut seen = BTreeSet::new();
    let mut vertices = BTreeSet::new();
    for &[a, b, c] in triangles {
        let mut sorted = [a, b, c];
        sorted.sort_unstable();
        if a == b || a == c || b == c || !seen.insert(sorted) {
            return None;
        }
        vertices.extend([a, b, c]);
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let edge = edges.entry((u.min(v), u.max(v))).or_default();
            edge.0 += 1;
            edge.1 += if u < v { 1 } else { -1 };
            if edge.0 > 2 || (edge.0 == 2 && edge.1 != 0) {
                return None;
            }
        }
    }
    let mut perimeter = Boundary::new();
    let mut incoming = BTreeSet::new();
    for ((lo, hi), (count, direction)) in edges {
        if count == 2 {
            continue;
        }
        let (start, end) = if direction == 1 { (lo, hi) } else { (hi, lo) };
        if perimeter.insert(start, end).is_some() || !incoming.insert(end) {
            return None;
        }
    }
    (perimeter.keys().copied().eq(incoming)).then_some((perimeter, vertices))
}

fn simple_polygon(points: &[[f64; 2]]) -> bool {
    let n = points.len();
    for i in 0..n {
        let a = points[i];
        let b = points[(i + 1) % n];
        let prev = points[(i + n - 1) % n];
        if (b[0] - a[0]).hypot(b[1] - a[1]) <= EPS
            || (orient(prev, a, b).abs() <= EPS
                && (prev[0] - a[0]) * (b[0] - a[0]) + (prev[1] - a[1]) * (b[1] - a[1]) > 0.0)
        {
            return false;
        }
        for j in i + 2..n {
            if i == 0 && j + 1 == n {
                continue;
            }
            if intersects(a, b, points[j], points[(j + 1) % n]) {
                return false;
            }
        }
    }
    true
}

fn intersects(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let [abc, abd, cda, cdb] = [
        orient(a, b, c),
        orient(a, b, d),
        orient(c, d, a),
        orient(c, d, b),
    ];
    let opposite = |u: f64, v: f64| (u > EPS && v < -EPS) || (u < -EPS && v > EPS);
    let contact = |u: [f64; 2], v: [f64; 2], p: [f64; 2], o: f64| {
        o.abs() <= EPS
            && (0..2).all(|i| p[i] >= u[i].min(v[i]) - EPS && p[i] <= u[i].max(v[i]) + EPS)
    };
    (opposite(abc, abd) && opposite(cda, cdb))
        || contact(a, b, c, abc)
        || contact(a, b, d, abd)
        || contact(c, d, a, cda)
        || contact(c, d, b, cdb)
}

fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn cross(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    let u: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
    let v: [f64; 3] = std::array::from_fn(|i| c[i] - a[i]);
    [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    const PERIMETER: [[f64; 3]; 6] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [2.0, 1.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ];
    const FAN: [Triangle; 4] = [[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5]];

    #[test]
    fn collinear_perimeter_vertices_and_orientation_both_survive() {
        for triangles in [FAN, FAN.map(|[a, b, c]| [a, c, b])] {
            let fixed = repair(&PERIMETER, &triangles).expect("strict ear decomposition");
            assert_eq!(boundary(&triangles), boundary(&fixed));
            assert_eq!(fixed.len(), triangles.len());
            let areas: Vec<_> = fixed
                .iter()
                .map(|&t| {
                    let [a, b, c] = t.map(|i| PERIMETER[i as usize]);
                    cross(a, b, c)[2]
                })
                .collect();
            let sign = if triangles == FAN { 1.0 } else { -1.0 };
            assert!(areas.iter().all(|area| area * sign > 0.0));
            assert_eq!(areas.iter().sum::<f64>(), sign * 4.0);
        }
    }

    #[test]
    fn geometry_and_topology_outside_profile_are_never_repaired() {
        let mut points = PERIMETER;
        points[1] = points[0];
        assert!(repair(&points, &FAN).is_none(), "coincident corners");
        points = PERIMETER;
        points[4][2] = 0.01;
        assert!(repair(&points, &FAN).is_none(), "non-planar face");
        points = PERIMETER;
        points.swap(1, 3);
        assert!(repair(&points, &FAN).is_none(), "crossing ring");
        assert!(repair(&PERIMETER, &[[0, 0, 1]]).is_none(), "repeated index");
        assert!(
            repair(&PERIMETER, &[[0, 1, 2]]).is_none(),
            "wholly flat face"
        );
        assert!(
            repair(&PERIMETER, &[[0, 1, 2], [3, 4, 5]]).is_none(),
            "disconnected rings"
        );
        assert!(repair(&PERIMETER, &[[0, 1, 2]; MAX_FACE_TRIANGLES + 1]).is_none());
    }
}
