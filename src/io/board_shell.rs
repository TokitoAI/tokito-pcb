//! Board shell geometry in metres, Y-up, centred on the physical board bounds.
use crate::io::EngineError;
use crate::io::topology::{Aabb, ContourRole, OutlineContour, OutlineReport, OutlineShape, Point2};
use std::f64::consts::{PI, TAU};

const MM_TO_M: f64 = 0.001;
pub const MAX_FLOAT_POSITION_ERROR_M: f64 = 0.000_001;
pub const MAX_CHORD_ERROR_MM: f64 = 0.01;
const AREA_REL_TOLERANCE: f64 = 1e-10;
const AREA_ABS_TOLERANCE_MM2: f64 = 1e-8;

/// Extrude a validated outline without substituting geometry for incomplete boards.
pub fn board_shell(outline: &OutlineReport, thickness_mm: f64) -> Result<Mesh, EngineError> {
    let thickness_valid = 0.0 < thickness_mm && thickness_mm <= 1_000.0;
    if !outline.is_valid() || !thickness_valid {
        return Err(EngineError::new(
            "board shell requires a closed outline and positive thickness up to 1000 mm",
        ));
    }
    let rings = polygonize_outline(outline)?;
    let triangulation = triangulate(&rings, outline)?;
    extrude_shell(
        &rings,
        &triangulation.points,
        &triangulation.triangles,
        thickness_mm,
        outline,
    )
}

#[derive(Clone, Debug)]
pub struct Ring {
    role: ContourRole,
    points: Vec<Point2>,
    signed_area: f64,
    area_residual: f64,
}

#[derive(Clone, Debug)]
pub struct Triangulation {
    pub points: Vec<[f64; 2]>,
    pub triangles: Vec<u32>,
    pub exact_area_mm2: f64,
    pub polygonized_area_mm2: f64,
    pub triangle_area_mm2: f64,
}

#[cfg(test)]
thread_local! {
    static ANNULUS_CHORD_TESTS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    static ANNULUS_PAIRS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    static BOARD_PASSES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub fn polygonize_outline(outline: &OutlineReport) -> Result<Vec<Ring>, EngineError> {
    let contours = &outline.contours;
    let outers: Vec<_> = contours
        .iter()
        .filter(|c| c.role == ContourRole::Outer)
        .collect();
    if outers.len() != 1 || contours.iter().any(|c| c.edges.is_empty()) {
        return Err(EngineError::new(
            "outline must have one outer contour and non-empty cutouts",
        ));
    }
    let mut ordered = vec![outers[0]];
    ordered.extend(contours.iter().filter(|c| c.role == ContourRole::Cutout));
    let bounds = outline
        .bounds
        .ok_or_else(|| EngineError::new("outline bounds unavailable"))?;
    let origin = [
        (bounds.min_x + bounds.max_x) * 0.5,
        (bounds.min_y + bounds.max_y) * 0.5,
    ];
    let annulus = annulus_samples(outline, &ordered, origin)?;
    let mut subdivisions = vec![1usize; outline.primitives.len()];
    let mut phases = vec![0.; subdivisions.len()];
    loop {
        #[cfg(test)]
        BOARD_PASSES.set(BOARD_PASSES.get() + 1);
        let (rings, sources) = sample_contours(
            outline,
            &ordered,
            &subdivisions,
            &phases,
            annulus.as_deref(),
        )?;
        let mut points: Vec<_> = rings
            .iter()
            .flat_map(|r| r.points.iter().map(|p| [p.x, p.y]))
            .collect();
        // A shallow arc and its closing line can initially produce
        // just two vertices. Refine a lost or inverted ring as a whole.
        let mut conflicts = Vec::new();
        let mut offset = 0;
        for (ring, contour) in rings.iter().zip(&ordered) {
            let end = offset + ring.points.len();
            if ring.signed_area.abs() <= f64::EPSILON
                || ring.signed_area.signum() != contour.signed_area_mm2.signum()
            {
                conflicts.extend(offset..end);
            }
            offset = end;
        }
        if conflicts.is_empty() {
            conflicts = ring_conflicts(&rings, &points, "polygonized", &mut Vec::new())?;
        }
        let packed = conflicts.is_empty();
        if packed {
            for p in &mut points {
                *p = pack_point(*p, origin);
            }
            let mut touching = Vec::new();
            let result = ring_conflicts(&rings, &points, "f32", &mut touching);
            let can_refine = result.as_ref().is_ok_and(|hits| {
                hits.iter().any(|&i| {
                    !matches!(
                        outline.primitives[sources[i]].shape,
                        OutlineShape::Line { .. }
                    )
                })
            });
            if annulus.is_none()
                && !can_refine
                && !touching.is_empty()
                && rotate_touching_circles(
                    outline,
                    &sources,
                    &points,
                    origin,
                    &rings,
                    &touching,
                    &mut phases,
                )
            {
                continue;
            }
            conflicts = result?;
            if conflicts.is_empty() {
                return Ok(rings);
            }
        }
        let mut refine = vec![false; subdivisions.len()];
        for index in conflicts {
            let source = sources[index];
            if !matches!(outline.primitives[source].shape, OutlineShape::Line { .. }) {
                refine[source] = true;
            }
        }
        if annulus.is_some() || !refine.contains(&true) {
            return Err(EngineError::new(if packed {
                "f32 packing crosses or collapses board boundaries"
            } else {
                "polygonized board boundaries cross, collapse or change orientation"
            }));
        }
        for (i, count) in subdivisions.iter_mut().enumerate() {
            if refine[i] {
                // Preserve the angular phase when halving the chord step.
                phases[i] *= 2.;
                *count = count
                    .checked_mul(2)
                    .ok_or_else(|| EngineError::new("curve sample count overflow"))?;
            }
        }
    }
}

fn circle_point(center: Point2, radius: f64, index: usize, count: usize, shift: f64) -> Point2 {
    let angle = TAU * (index as f64 + shift) / count as f64;
    Point2 {
        x: center.x + radius * angle.cos(),
        y: center.y + radius * angle.sin(),
    }
}

fn pack_point(p: [f64; 2], origin: [f64; 2]) -> [f64; 2] {
    std::array::from_fn(|k| ((p[k] - origin[k]) * MM_TO_M) as f32 as f64)
}

// A rotated vertex may land in the interior of a fixed line. Store the
// bounds of each subtree at its median so point queries skip distant walls.
struct PackedWall {
    a: [f64; 2],
    b: [f64; 2],
    bounds: Aabb,
}

impl PackedWall {
    fn index(walls: &mut [Self]) {
        if walls.is_empty() {
            return;
        }
        let bounds = walls
            .iter()
            .fold(walls[0].bounds, |b, wall| b.union(wall.bounds));
        let axis = usize::from(bounds.max_y - bounds.min_y > bounds.max_x - bounds.min_x);
        let center = |wall: &Self| wall.a[axis] + wall.b[axis];
        let (left, wall, right) =
            walls.select_nth_unstable_by(walls.len() / 2, |a, b| center(a).total_cmp(&center(b)));
        wall.bounds = bounds;
        Self::index(left);
        Self::index(right);
    }

    fn touches(walls: &[Self], p: [f64; 2]) -> bool {
        let mid = walls.len() / 2;
        let Some(wall) = walls.get(mid) else {
            return false;
        };
        if !wall
            .bounds
            .intersects(Aabb::from_point(Point2 { x: p[0], y: p[1] }))
        {
            return false;
        }
        let (a, b) = (wall.a, wall.b);
        ((0..2).all(|k| a[k].min(b[k]) <= p[k] && p[k] <= a[k].max(b[k]))
            && orient2d_sign(a, b, p) == 0)
            || Self::touches(&walls[..mid], p)
            || Self::touches(&walls[mid + 1..], p)
    }
}

const PHASES: [f64; 8] = [0., 0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875];

// Each bit is a phase. For a neighbour's phase k, conflicts[i][&neighbour][k]
// lists the phases here that occupy one of the same packed vertices.
type PhaseConflicts = std::collections::BTreeMap<usize, [u8; PHASES.len()]>;

fn propagate_phases(
    choices: &mut [u8],
    conflicts: &[PhaseConflicts],
    mut pending: Vec<usize>,
    undo: &mut Vec<(usize, u8)>,
) -> bool {
    while let Some(i) = pending.pop() {
        let available = choices[i];
        if available == 0 {
            return false;
        }
        for (&j, blocked) in &conflicts[i] {
            let old = choices[j];
            let mut remaining = old;
            for (k, &mask) in blocked.iter().enumerate() {
                if available & !mask == 0 {
                    remaining &= !(1 << k);
                }
            }
            if remaining != old {
                undo.push((j, old));
                choices[j] = remaining;
                pending.push(j);
            }
        }
    }
    true
}

// Propagation is exact on trees. On cycles, roll back a tentative choice
// if it empties another domain. Never enumerate combinations of past choices.
fn choose_phases(order: &[usize], choices: &mut [u8], conflicts: &[PhaseConflicts]) -> bool {
    let mut undo = Vec::new();
    if !propagate_phases(choices, conflicts, order.to_vec(), &mut undo) {
        return false;
    }
    // A prior choice can leave a cycle arc-consistent but unsatisfiable.
    // Retry once with the failed circle first, without branching on earlier decisions.
    let initial: Vec<_> = order.iter().map(|&i| choices[i]).collect();
    let Some(failed) = assign_phases(order, choices, conflicts) else {
        return true;
    };
    for (&i, mask) in order.iter().zip(initial) {
        choices[i] = mask;
    }
    let mut retry = order.to_vec();
    retry.swap(0, failed);
    assign_phases(&retry, choices, conflicts).is_none()
}

fn assign_phases(
    order: &[usize],
    choices: &mut [u8],
    conflicts: &[PhaseConflicts],
) -> Option<usize> {
    let mut undo = Vec::new();
    for (position, &i) in order.iter().enumerate() {
        let mut options = choices[i];
        if options.is_power_of_two() {
            continue;
        }
        loop {
            undo.clear();
            choices[i] = 1 << options.trailing_zeros();
            if propagate_phases(choices, conflicts, vec![i], &mut undo) {
                break;
            }
            for (j, old) in undo.drain(..).rev() {
                choices[j] = old;
            }
            options &= options - 1;
            if options == 0 {
                return Some(position);
            }
        }
    }
    None
}

// Only expand circles reached through a possible contact. The outer loop
// still certifies both geometries, including chord crossings.
fn rotate_touching_circles(
    outline: &OutlineReport,
    sources: &[usize],
    points: &[[f64; 2]],
    origin: [f64; 2],
    rings: &[Ring],
    touching: &[usize],
    phases: &mut [f64],
) -> bool {
    use std::collections::HashMap;
    let movable = |i: usize| matches!(outline.primitives[i].shape, OutlineShape::Circle { .. });
    let mut active = vec![false; phases.len()];
    for &v in touching {
        let i = sources[v];
        active[i] = movable(i);
    }
    if !active.contains(&true) {
        return false;
    }
    let mut walls = Vec::new();
    let mut ranges = vec![0..0; phases.len()];
    let mut offset = 0;
    for ring in rings {
        let end = offset + ring.points.len();
        for v in offset..end {
            let i = sources[v];
            match outline.primitives[i].shape {
                OutlineShape::Circle { .. } => {
                    ranges[i] = offset..end;
                    break;
                }
                OutlineShape::Line { .. } => {
                    let a = points[v];
                    let b = points[if v + 1 == end { offset } else { v + 1 }];
                    let bound = |[x, y]: [f64; 2]| Aabb::from_point(Point2 { x, y });
                    walls.push(PackedWall {
                        a,
                        b,
                        bounds: bound(a).union(bound(b)),
                    });
                }
                OutlineShape::Arc { .. } => {}
            }
        }
        offset = end;
    }
    PackedWall::index(&mut walls);

    // Coincident vertices stop the sweep before it sees wall contacts.
    // Include those circles now, even when the contacts are independent.
    for (i, range) in ranges.iter().enumerate() {
        if points[range.clone()]
            .iter()
            .any(|&p| PackedWall::touches(&walls, p))
        {
            active[i] = true;
        }
    }
    // Match the sweep's equality for positive and negative zero.
    let key = |p: [f64; 2]| p.map(|v| if v == 0. { 0 } else { (v as f32).to_bits() });
    let mut owners = HashMap::with_capacity(points.len());
    for (&p, &i) in points.iter().zip(sources) {
        if !active[i] {
            owners.insert(key(p), i);
        }
    }

    // Resolve ties geometrically so primitive ordinals cannot pick a phase.
    let mut order: Vec<_> = (0..phases.len()).filter(|&i| active[i]).collect();
    let circle = |i: usize| match outline.primitives[i].shape {
        OutlineShape::Circle { center, radius_mm } => (center, radius_mm),
        _ => unreachable!(),
    };
    order.sort_unstable_by(|&a, &b| {
        let ((a, r), (b, s)) = (circle(a), circle(b));
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(r.total_cmp(&s))
    });

    let mut choices = vec![0u8; phases.len()];
    let mut vertices = Vec::new();
    let mut cursor = 0;
    while cursor < order.len() {
        let i = order[cursor];
        cursor += 1;
        let (center, radius_mm) = circle(i);
        let count = ranges[i].len();
        'phase: for (k, &shift) in PHASES.iter().enumerate() {
            let start = vertices.len();
            for v in 0..count {
                let p = circle_point(center, radius_mm, v, count, shift);
                let p = pack_point([p.x, p.y], origin);
                let point = key(p);
                if PackedWall::touches(&walls, p)
                    || owners.get(&point).is_some_and(|&j| !movable(j))
                {
                    vertices.truncate(start);
                    continue 'phase;
                }
                vertices.push((point, i, k));
            }
            choices[i] |= 1 << k;
            for (point, _, _) in &vertices[start..] {
                let Some(&j) = owners.get(point) else {
                    continue;
                };
                if !active[j] {
                    active[j] = true;
                    order.push(j);
                }
            }
        }
    }

    // Keep every blocking pair, including contacts between two rotated
    // candidates. A repeated vertex within one candidate rules it out.
    drop(owners);
    let mut conflicts = vec![PhaseConflicts::new(); phases.len()];
    vertices.sort_unstable_by_key(|v| v.0);
    for group in vertices.chunk_by(|a, b| a.0 == b.0) {
        for (n, &(_, i, k)) in group.iter().enumerate() {
            for &(_, j, l) in &group[..n] {
                if i != j {
                    conflicts[i].entry(j).or_default()[l] |= 1 << k;
                    conflicts[j].entry(i).or_default()[k] |= 1 << l;
                } else if k == l {
                    choices[i] &= !(1 << k);
                }
            }
        }
    }
    if !choose_phases(&order, &mut choices, &conflicts) {
        return false;
    }
    let mut changed = false;
    for i in order {
        let shift = PHASES[choices[i].trailing_zeros() as usize];
        changed |= phases[i] != shift;
        phases[i] = shift;
    }
    changed
}

// Rotating just one boundary of a thin annulus can put every inner
// vertex outside an outer chord. Keep corresponding samples on parallel radii.
fn annulus_samples(
    outline: &OutlineReport,
    ordered: &[&OutlineContour],
    origin: [f64; 2],
) -> Result<Option<Vec<[Point2; 2]>>, EngineError> {
    let [outer, inner] = ordered else {
        return Ok(None);
    };
    let circle = |contour: &OutlineContour| match outline
        .primitives
        .get(contour.edges[0].primitive_index)?
        .shape
    {
        OutlineShape::Circle { center, radius_mm } => Some((center, radius_mm)),
        _ => None,
    };
    let (Some((a, r)), Some((b, s))) = (circle(outer), circle(inner)) else {
        return Ok(None);
    };
    if r - s > MAX_CHORD_ERROR_MM {
        return Ok(None);
    }

    let n = curve_segments(r, TAU, outline.join_tolerance_mm)?;
    // If the apothem difference exceeds the offset, every shared grid
    // keeps the inner chords strictly inside the outer polygon before packing.
    if distance(a, b) >= (r - s) * (PI / n as f64).cos() {
        return Ok(None);
    }
    let pair = |i, count, shift| {
        #[cfg(test)]
        ANNULUS_PAIRS.set(ANNULUS_PAIRS.get() + 1);
        [
            circle_point(a, r, i, count, shift),
            circle_point(b, s, i, count, shift),
        ]
    };
    let packed = |p: Point2| pack_point([p.x, p.y], origin);
    for shift in PHASES {
        let samples: Vec<_> = (0..n).map(|i| pair(i, n, shift)).collect();
        if (0..n).all(|i| {
            let [p, u] = samples[i].map(packed);
            let [q, v] = samples[(i + 1) % n].map(packed);
            orient2d_sign(p, q, u) > 0 && orient2d_sign(p, q, v) > 0
        }) {
            return Ok(Some(samples));
        }
    }

    // With an eccentric hole every uniform rotation can have a contact.
    // Divide each sector into n ticks and take the longest safe step up to
    // one sector. The closing chord respects the same angular bound.
    let ticks = n
        .checked_mul(n)
        .ok_or_else(|| EngineError::new("circle sample grid overflow"))?;
    let outer_point = |i| packed(circle_point(a, r, i % ticks, ticks, 0.));
    let candidate = |i: usize| {
        let sample = pair(i % ticks, ticks, 0.);
        let [p, q] = sample.map(packed);
        if p == q {
            return None;
        }
        // Test the longest incident chords after rounding. Shorter chords
        // and the closing edge still go through the full boundary sweep.
        #[cfg(test)]
        ANNULUS_CHORD_TESTS.set(ANNULUS_CHORD_TESTS.get() + 1);
        let before = outer_point(i + ticks - n);
        let after = outer_point(i + n);
        (orient2d_sign(before, p, q) > 0 && orient2d_sign(p, after, q) > 0).then_some((i, sample))
    };
    let Some((first, sample)) = (0..n).find_map(candidate) else {
        return Ok(None);
    };
    let mut samples = vec![sample];
    let mut i = first;
    while i + n < first + ticks {
        let Some((next, sample)) = (i + 1..=i + n).rev().find_map(candidate) else {
            return Ok(None);
        };
        samples.push(sample);
        i = next;
    }
    Ok(Some(samples))
}

fn sample_contours(
    outline: &OutlineReport,
    ordered: &[&OutlineContour],
    subdivisions: &[usize],
    phases: &[f64],
    annulus: Option<&[[Point2; 2]]>,
) -> Result<(Vec<Ring>, Vec<usize>), EngineError> {
    let mut sources = Vec::new();
    let mut rings = Vec::with_capacity(ordered.len());
    let mut total_points = 0usize;
    for &contour in ordered {
        let mut points = Vec::new();
        for (edge_index, edge) in contour.edges.iter().enumerate() {
            let shape = &outline
                .primitives
                .get(edge.primitive_index)
                .ok_or_else(|| EngineError::new("contour references a missing primitive"))?
                .shape;
            let before = points.len();
            let refine = |count: usize| {
                count
                    .checked_mul(subdivisions[edge.primitive_index])
                    .filter(|&n| n < u32::MAX as usize)
                    .ok_or_else(|| EngineError::new("outline vertex index exceeds u32 range"))
            };
            match shape {
                OutlineShape::Line { start, end } => {
                    let (start, _) = orient(*start, *end, edge.reversed);
                    points.push(canonical_join(contour, edge_index, outline, start)?);
                }
                OutlineShape::Arc { start, mid, end } => {
                    let canonical = canonical_join(
                        contour,
                        edge_index,
                        outline,
                        orient(*start, *end, edge.reversed).0,
                    )?;
                    let (center, radius, a0, am, a1) =
                        super::topology::arc_parameters(*start, *mid, *end).ok_or_else(|| {
                            EngineError::new("validated arc has no circle parameters")
                        })?;
                    let original = sweep_through_mid(a0, am, a1)?;
                    let (angle0, sweep) = if edge.reversed {
                        (a0 + original, -original)
                    } else {
                        (a0, original)
                    };
                    let count = refine(curve_segments(radius, sweep, outline.join_tolerance_mm)?)?;
                    for index in 0..count {
                        if index == 0 {
                            points.push(canonical);
                        } else {
                            let angle = angle0 + sweep * index as f64 / count as f64;
                            points.push(Point2 {
                                x: center.x + radius * angle.cos(),
                                y: center.y + radius * angle.sin(),
                            });
                        }
                    }
                }
                OutlineShape::Circle { center, radius_mm } => {
                    if let Some(samples) = annulus {
                        points.extend(samples.iter().map(|pair| pair[rings.len()]));
                    } else {
                        let count =
                            refine(curve_segments(*radius_mm, TAU, outline.join_tolerance_mm)?)?;
                        let shift = phases[edge.primitive_index];
                        for index in 0..count {
                            points.push(circle_point(*center, *radius_mm, index, count, shift));
                        }
                    }
                }
            }
            sources.extend(std::iter::repeat_n(
                edge.primitive_index,
                points.len() - before,
            ));
        }
        if points.iter().any(|p| !finite_point(*p)) {
            return Err(EngineError::new("contour produced a non-finite vertex"));
        }
        total_points = total_points
            .checked_add(points.len())
            .ok_or_else(|| EngineError::new("outline point count overflow"))?;
        let (signed_area, area_residual) = if points.len() < 3 {
            (0., 0.)
        } else {
            polygon_area(&points)?
        };
        let error_bound = contour_area_error_bound(contour, outline)?;
        let tolerance = error_bound
            + AREA_ABS_TOLERANCE_MM2
            + contour.signed_area_mm2.abs() * AREA_REL_TOLERANCE;
        if (signed_area - contour.signed_area_mm2).abs() > tolerance {
            return Err(EngineError::new(
                "polygonized contour exceeds its declared chord/join area bound",
            ));
        }
        rings.push(Ring {
            role: contour.role,
            points,
            signed_area,
            area_residual,
        });
    }
    if total_points >= u32::MAX as usize {
        return Err(EngineError::new("outline vertex index exceeds u32 range"));
    }

    Ok((rings, sources))
}

// A rectangle and disjoint interior boxes let us check each hole
// independently. A failed certificate always falls back to the full sweep.
fn separate_cutouts(rings: &[Ring], points: &[[f64; 2]]) -> bool {
    use std::collections::BTreeSet;

    if rings.len() < 2 || rings[0].points.len() != 4 {
        return false;
    }
    let (a, b, c, d) = (points[0], points[1], points[2], points[3]);
    if !((b == [a[0], c[1]] && d == [c[0], a[1]]) || (d == [a[0], c[1]] && b == [c[0], a[1]]))
        || orient2d_sign(a, b, c) != rings[0].signed_area.signum() as i8
    {
        return false;
    }
    let bound = |[x, y]: [f64; 2]| Aabb::from_point(Point2 { x, y });
    let outer = bound(a).union(bound(c));
    let mut boxes = Vec::with_capacity(rings.len() - 1);
    let mut offset = 4;
    for ring in &rings[1..] {
        let end = offset + ring.points.len();
        let hole = &points[offset..end];
        offset = end;
        let mut bounds = bound(hole[0]);
        let sign = ring.signed_area.signum() as i8;
        // A fan about the first vertex is simple if its rays stay
        // strictly ordered within one open half-plane of the first edge.
        // Checking local turns alone would also accept a pentagram.
        for i in 1..hole.len() {
            bounds = bounds.union(bound(hole[i]));
            if i >= 2
                && (orient2d_sign(hole[0], hole[1], hole[i]) != sign
                    || orient2d_sign(hole[0], hole[i - 1], hole[i]) != sign)
            {
                return false;
            }
        }
        if bounds.min_x <= outer.min_x
            || bounds.max_x >= outer.max_x
            || bounds.min_y <= outer.min_y
            || bounds.max_y >= outer.max_y
        {
            return false;
        }
        boxes.push(bounds);
    }

    // Active Y intervals are disjoint until the first overlap, so
    // only the two neighbours can conflict. Insert before removing
    // at equal X to catch touching boxes, including signed zero.
    boxes.sort_unstable_by(|a, b| a.min_y.total_cmp(&b.min_y));
    let mut events = Vec::with_capacity(2 * boxes.len());
    for (i, b) in boxes.iter().enumerate() {
        events.push((b.min_x, false, i));
        events.push((b.max_x, true, i));
    }
    events.sort_unstable_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    let mut active = BTreeSet::<usize>::new();
    for (_, remove, i) in events {
        if remove {
            active.remove(&i);
        } else {
            if active
                .range(..i)
                .next_back()
                .is_some_and(|&j| boxes[j].max_y >= boxes[i].min_y)
                || active
                    .range(i..)
                    .next()
                    .is_some_and(|&j| boxes[i].max_y >= boxes[j].min_y)
            {
                return false;
            }
            active.insert(i);
        }
    }
    true
}

fn orient(start: Point2, end: Point2, reversed: bool) -> (Point2, Point2) {
    if reversed { (end, start) } else { (start, end) }
}

fn canonical_join(
    contour: &OutlineContour,
    index: usize,
    outline: &OutlineReport,
    start: Point2,
) -> Result<Point2, EngineError> {
    let previous = &contour.edges[(index + contour.edges.len() - 1) % contour.edges.len()];
    let current = &contour.edges[index];
    let previous_shape = &outline
        .primitives
        .get(previous.primitive_index)
        .ok_or_else(|| EngineError::new("contour references a missing previous primitive"))?
        .shape;
    let current_shape = &outline
        .primitives
        .get(current.primitive_index)
        .ok_or_else(|| EngineError::new("contour references a missing current primitive"))?
        .shape;
    let prev_end = match previous_shape {
        OutlineShape::Line { start, end } | OutlineShape::Arc { start, end, .. } => {
            orient(*start, *end, previous.reversed).1
        }
        OutlineShape::Circle { .. } => {
            return Err(EngineError::new(
                "a full-circle contour cannot be joined to another edge",
            ));
        }
    };
    let current_start = match current_shape {
        OutlineShape::Line { start, end } | OutlineShape::Arc { start, end, .. } => {
            orient(*start, *end, current.reversed).0
        }
        OutlineShape::Circle { .. } => {
            return Err(EngineError::new(
                "a full-circle contour cannot be joined to another edge",
            ));
        }
    };
    if distance(prev_end, current_start) > outline.join_tolerance_mm
        || distance(start, current_start) > 1e-12
    {
        return Err(EngineError::new(
            "contour join is inconsistent with validated endpoints",
        ));
    }
    Ok(Point2 {
        x: (prev_end.x + current_start.x) * 0.5,
        y: (prev_end.y + current_start.y) * 0.5,
    })
}

fn sweep_through_mid(start: f64, mid: f64, end: f64) -> Result<f64, EngineError> {
    if ![start, mid, end].iter().all(|v| v.is_finite()) {
        return Err(EngineError::new("arc angular parameter is non-finite"));
    }
    let to_end = (end - start).rem_euclid(TAU);
    let to_mid = (mid - start).rem_euclid(TAU);
    let sweep = if to_mid < to_end {
        to_end
    } else {
        to_end - TAU
    };
    if !sweep.is_finite() || sweep.abs() <= 1e-12 || sweep.abs() >= TAU {
        return Err(EngineError::new("arc sweep is degenerate"));
    }
    Ok(sweep)
}

pub fn curve_segments(
    radius: f64,
    sweep: f64,
    join_tolerance_mm: f64,
) -> Result<usize, EngineError> {
    // Reserve midpoint displacement from the combined chord/join error budget.
    let join_error = if join_tolerance_mm == super::topology::JOIN_TOLERANCE_MM {
        join_tolerance_mm
    } else {
        join_tolerance_mm / 2.
    };
    let error = MAX_CHORD_ERROR_MM - join_error;
    if !error.is_finite() || error <= 0. {
        return Err(EngineError::new(
            "join tolerance exhausts curve tessellation budget",
        ));
    }
    if !radius.is_finite() || radius <= 0.0 || !sweep.is_finite() || sweep.abs() <= 0.0 {
        return Err(EngineError::new("curve has invalid radius or sweep"));
    }
    let max_angle = if error >= radius {
        PI
    } else {
        4.0 * (error / (2.0 * radius)).sqrt().asin()
    };
    let raw = (sweep.abs() / max_angle).ceil();
    if !raw.is_finite() || raw > usize::MAX as f64 {
        return Err(EngineError::new("curve sample count overflow"));
    }
    let count = (raw as usize).max(if sweep.abs() >= TAU - 1e-12 { 3 } else { 1 });
    Ok(count)
}

pub fn contour_area_error_bound(
    contour: &OutlineContour,
    outline: &OutlineReport,
) -> Result<f64, EngineError> {
    let mut error = 0.0;
    let mut perimeter = 0.0;
    for edge in &contour.edges {
        let shape = &outline
            .primitives
            .get(edge.primitive_index)
            .ok_or_else(|| EngineError::new("contour references a missing primitive"))?
            .shape;
        match shape {
            OutlineShape::Line { start, end } => perimeter += distance(*start, *end),
            OutlineShape::Arc { start, mid, end } => {
                let (_, radius, a0, am, a1) = super::topology::arc_parameters(*start, *mid, *end)
                    .ok_or_else(|| {
                    EngineError::new("validated arc has no circle parameters")
                })?;
                let sweep = sweep_through_mid(a0, am, a1)?;
                let segments = curve_segments(radius, sweep, outline.join_tolerance_mm)?;
                error += curve_chord_area_loss(radius, sweep, segments);
                perimeter += radius * sweep.abs();
            }
            OutlineShape::Circle { radius_mm, .. } => {
                let segments = curve_segments(*radius_mm, TAU, outline.join_tolerance_mm)?;
                error += curve_chord_area_loss(*radius_mm, TAU, segments);
                perimeter += TAU * *radius_mm;
            }
        }
    }
    error += perimeter * outline.join_tolerance_mm;
    if error.is_finite() {
        Ok(error)
    } else {
        Err(EngineError::new("area error bound overflowed"))
    }
}

pub fn curve_chord_area_loss(radius: f64, sweep: f64, segments: usize) -> f64 {
    0.5 * radius * radius * segments as f64 * stable_sweep_minus_sin(sweep / segments as f64).abs()
}

fn stable_sweep_minus_sin(x: f64) -> f64 {
    if x.abs() > 0.05 {
        x - x.sin()
    } else {
        let x2 = x * x;
        x * x2 * (1.0 / 6.0 + x2 * (-1.0 / 120.0 + x2 * (1.0 / 5040.0 - x2 / 362_880.0)))
    }
}

// Keep the product and addition errors until the cutouts have been
// subtracted. Rounding each ring separately can erase a thin annulus.
#[derive(Default)]
struct AreaSum {
    sum: f64,
    residual: f64,
}

impl AreaSum {
    fn add(&mut self, value: f64, residual: f64) {
        let (sum, error) = two_sum(self.sum, value);
        self.sum = sum;
        self.residual += error + residual;
    }

    fn add_triangle(&mut self, a: [f64; 2], b: [f64; 2], c: [f64; 2]) {
        let (x, dx) = two_diff(b[0], a[0]);
        let (y, dy) = two_diff(b[1], a[1]);
        let (u, du) = two_diff(c[0], a[0]);
        let (v, dv) = two_diff(c[1], a[1]);
        let (left, dl) = two_prod(x, v);
        let (right, dr) = two_prod(y, u);
        let (twice, error) = two_diff(left, right);
        let residual = error + (dl - dr) + (x * dv + dx * v) - (y * du + dy * u);
        self.add(twice * 0.5, residual * 0.5);
    }

    fn value(self) -> f64 {
        self.sum + self.residual
    }
}

fn polygon_area(points: &[Point2]) -> Result<(f64, f64), EngineError> {
    if points.len() < 3 {
        return Err(EngineError::new("polygon has fewer than three points"));
    }
    let origin = [points[0].x, points[0].y];
    let mut area = AreaSum::default();
    for edge in points[1..].windows(2) {
        area.add_triangle(origin, [edge[0].x, edge[0].y], [edge[1].x, edge[1].y]);
    }
    let (signed, residual) = two_sum(area.sum, area.residual);
    if signed.is_finite() {
        Ok((signed, residual))
    } else {
        Err(EngineError::new("polygon area overflowed"))
    }
}

pub fn triangulate(rings: &[Ring], outline: &OutlineReport) -> Result<Triangulation, EngineError> {
    if rings.is_empty() || rings[0].role != ContourRole::Outer {
        return Err(EngineError::new(
            "triangulation requires an outer ring first",
        ));
    }
    let count = rings
        .iter()
        .try_fold(0usize, |n, ring| n.checked_add(ring.points.len()))
        .ok_or_else(|| EngineError::new("outline point count overflow"))?;
    // Reserve u32::MAX as internal sentinel; every triangle vertex index fits in u32.
    if count >= u32::MAX as usize {
        return Err(EngineError::new("outline vertex index exceeds u32 range"));
    }
    let mut points = Vec::with_capacity(count);
    let mut ring_starts = Vec::with_capacity(rings.len());
    let mut material = AreaSum::default();
    let mut exact_area = 0.0;
    let mut exact_cutouts = outline
        .contours
        .iter()
        .filter(|c| c.role == ContourRole::Cutout);
    for (i, ring) in rings.iter().enumerate() {
        if ring.points.len() < 3 {
            return Err(EngineError::new("triangulation ring is too short"));
        }
        if i > 0 && ring.role != ContourRole::Cutout {
            return Err(EngineError::new("unexpected non-cutout ring"));
        }
        ring_starts.push(points.len());
        let forward = (ring.signed_area > 0.) == (ring.role == ContourRole::Outer);
        if forward {
            material.add(ring.signed_area, ring.area_residual);
        } else {
            material.add(-ring.signed_area, -ring.area_residual);
        }
        let contour = if i == 0 {
            outline
                .contours
                .iter()
                .find(|c| c.role == ContourRole::Outer)
        } else {
            exact_cutouts.next()
        }
        .ok_or_else(|| EngineError::new("analytic contour area unavailable"))?;
        exact_area += if i == 0 {
            contour.signed_area_mm2.abs()
        } else {
            -contour.signed_area_mm2.abs()
        };
        points.extend(ring.points.iter().map(|p| [p.x, p.y]));
    }
    let polygonized_area = material.value();
    if !polygonized_area.is_finite()
        || !exact_area.is_finite()
        || polygonized_area <= 0.0
        || exact_area <= 0.0
    {
        return Err(EngineError::new(
            "outline has no positive material area after cutouts",
        ));
    }

    let mut indices = triangulate_sweep(&points, &ring_starts)?;

    if indices.is_empty() || !indices.len().is_multiple_of(3) {
        return Err(EngineError::new(
            "triangulator returned an empty or malformed triangulation",
        ));
    }
    let mut twins = check_boundary(rings, &indices)?;
    repair_slivers(&points, &mut indices, &mut twins);
    let mut triangles = AreaSum::default();
    for tri in indices.chunks_exact(3) {
        let (a, b, c) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if a >= count || b >= count || c >= count || a == b || b == c || c == a {
            return Err(EngineError::new("triangulator returned an invalid index"));
        }
        let signed_twice = cross2(points[a], points[b], points[c]);
        if !signed_twice.is_finite() || orient2d_sign(points[a], points[b], points[c]) <= 0 {
            return Err(EngineError::new(
                "triangulator returned a degenerate or inverted triangle",
            ));
        }
        triangles.add_triangle(points[a], points[b], points[c]);
    }
    let triangle_area = triangles.value();
    let polygon_tol = AREA_ABS_TOLERANCE_MM2 + polygonized_area.abs() * AREA_REL_TOLERANCE;
    if !triangle_area.is_finite() || (triangle_area - polygonized_area).abs() > polygon_tol {
        return Err(EngineError::new(
            "triangulated area does not match polygonized material area",
        ));
    }
    let bound = outline
        .contours
        .iter()
        .try_fold(0.0, |sum, c| {
            let next = contour_area_error_bound(c, outline).ok()?;
            let total = sum + next;
            total.is_finite().then_some(total)
        })
        .ok_or_else(|| EngineError::new("analytic outline area bound overflowed"))?;
    let exact_tol = bound + AREA_ABS_TOLERANCE_MM2 + exact_area.abs() * AREA_REL_TOLERANCE;
    if (triangle_area - exact_area).abs() > exact_tol {
        return Err(EngineError::new(
            "triangulated area exceeds analytic outline/chord error bound",
        ));
    }
    Ok(Triangulation {
        points,
        triangles: indices,
        exact_area_mm2: exact_area,
        polygonized_area_mm2: polygonized_area,
        triangle_area_mm2: triangle_area,
    })
}

// A sweep can connect distant, nearly collinear samples. Flip only shared
// diagonals, and only when both replacement triangles are well resolved.
// Each flip removes at least one suspect face and creates none. Only the
// four neighbours can become newly flippable, so queue work stays linear.
fn repair_slivers(points: &[[f64; 2]], indices: &mut [u32], twins: &mut [usize]) {
    let resolved = |[i, j, k]: [u32; 3]| {
        let [a, b, c] = [i, j, k].map(|v| points[v as usize]);
        let span = (a[0] - b[0])
            .abs()
            .max((a[1] - b[1]).abs())
            .max((a[0] - c[0]).abs())
            .max((a[1] - c[1]).abs());
        cross2(a, b, c) > span * span * f32::EPSILON as f64
    };
    let mut queue = Vec::new();
    for (i, t) in indices.chunks_exact(3).enumerate() {
        if !resolved([t[0], t[1], t[2]]) {
            queue.push(i * 3);
        }
    }
    while let Some(i) = queue.pop() {
        let t = [indices[i], indices[i + 1], indices[i + 2]];
        if resolved(t) {
            continue;
        }
        for k in 0..3 {
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let opposite = twins[i + k];
            if opposite == usize::MAX {
                continue;
            }
            let j = opposite - opposite % 3;
            let l = opposite % 3;
            let d = indices[j + (l + 2) % 3];
            let left = [c, a, d];
            let right = [c, d, b];
            if !resolved(left) || !resolved(right) {
                continue;
            }
            // Preserve the four external twins, then link the new diagonal.
            let links = [
                (i, twins[i + (k + 2) % 3]),
                (i + 1, twins[j + (l + 1) % 3]),
                (j + 1, twins[j + (l + 2) % 3]),
                (j + 2, twins[i + (k + 1) % 3]),
            ];
            indices[i..i + 3].copy_from_slice(&left);
            indices[j..j + 3].copy_from_slice(&right);
            twins[i + 2] = j;
            twins[j] = i + 2;
            for (edge, other) in links {
                twins[edge] = other;
                if other != usize::MAX {
                    twins[other] = edge;
                    queue.push(other - other % 3);
                }
            }
            break;
        }
    }
}

// Cancel the directed ring boundary against the triangles. Every remaining
// edge must occur exactly twice, in opposite directions. For disjoint
// simple rings with one outer and unnested holes, positive orientation
// then proves coverage. The sum of face winding numbers off the edges
// equals the ring winding (one in material, zero in holes).
fn check_boundary(rings: &[Ring], triangles: &[u32]) -> Result<Vec<usize>, EngineError> {
    let n: usize = rings.iter().map(|r| r.points.len()).sum();
    // Bucket half-edges by their lower vertex. Sorting just the other
    // endpoint in each bucket avoids a global edge sort on large boards.
    let visit = |add: &mut dyn FnMut(u32, u32, usize)| {
        for (i, t) in triangles.chunks_exact(3).enumerate() {
            for k in 0..3 {
                add(t[k], t[(k + 1) % 3], 3 * i + k);
            }
        }
        let mut start = 0u32;
        for ring in rings {
            let len = ring.points.len() as u32;
            let forward = (ring.signed_area > 0.) == (ring.role == ContourRole::Outer);
            for i in 0..len {
                let (a, b) = (start + i, start + (i + 1) % len);
                if forward {
                    add(b, a, usize::MAX)
                } else {
                    add(a, b, usize::MAX)
                }
            }
            start += len;
        }
    };
    if triangles.iter().any(|&i| i as usize >= n) {
        return Err(EngineError::new("triangulator returned an invalid index"));
    }
    let mut starts = vec![0usize; n + 1];
    visit(&mut |a, b, _| starts[a.min(b) as usize] += 1);
    let mut total = 0;
    for end in &mut starts {
        total += *end;
        *end = total;
    }
    let mut edges = vec![(0u32, false, 0usize); total];
    visit(&mut |a, b, id| {
        let at = &mut starts[a.min(b) as usize];
        *at -= 1;
        edges[*at] = (a.max(b), a < b, id);
    });
    let mut twins = vec![usize::MAX; triangles.len()];
    for bounds in starts.windows(2) {
        let bucket = &mut edges[bounds[0]..bounds[1]];
        bucket.sort_unstable_by_key(|e| e.0);
        for pair in bucket.chunk_by(|a, b| a.0 == b.0) {
            if pair.len() != 2 || pair[0].1 == pair[1].1 {
                return Err(EngineError::new("cap edges do not match ring boundaries"));
            }
            let (a, b) = (pair[0].2, pair[1].2);
            if a != usize::MAX && b != usize::MAX {
                twins[a] = b;
                twins[b] = a;
            }
        }
    }
    Ok(twins)
}

mod predicates;
use predicates::{orient2d_sign, two_diff, two_prod, two_sum};

mod sweep;
use sweep::{ring_conflicts, triangulate_sweep};

fn cross2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

#[derive(Clone, Debug)]
pub struct Mesh {
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub bin: Vec<u8>,
    pub min: [f32; 3],
    pub max: [f32; 3],
}

pub fn extrude_shell(
    rings: &[Ring],
    points: &[[f64; 2]],
    triangles: &[u32],
    thickness: f64,
    outline: &OutlineReport,
) -> Result<Mesh, EngineError> {
    let bounds = outline
        .bounds
        .ok_or_else(|| EngineError::new("outline bounds unavailable"))?;
    let (origin_x, origin_y) = (
        (bounds.min_x + bounds.max_x) * 0.5,
        (bounds.min_y + bounds.max_y) * 0.5,
    );
    if !rings
        .iter()
        .flat_map(|r| r.points.iter().map(|p| [p.x, p.y]))
        .eq(points.iter().copied())
    {
        return Err(EngineError::new("cap vertices do not match rings"));
    }
    let half_y = thickness * MM_TO_M * 0.5;
    let face_count = triangles
        .len()
        .checked_mul(2)
        .map(|n| n / 3)
        .and_then(|n| {
            rings.iter().try_fold(n, |sum, ring| {
                sum.checked_add(ring.points.len().checked_mul(2)?)
            })
        })
        .ok_or_else(|| EngineError::new("mesh face count overflow"))?;
    let vertex_capacity = face_count
        .checked_mul(9)
        .ok_or_else(|| EngineError::new("mesh vertex count overflow"))?;
    let mut positions = Vec::with_capacity(vertex_capacity);
    let mut normals = Vec::with_capacity(vertex_capacity);
    let world = |p: [f64; 2], y: f64| -> Result<[f64; 3], EngineError> {
        let q = [(p[0] - origin_x) * MM_TO_M, y, -(p[1] - origin_y) * MM_TO_M];
        if q.iter().all(|n| {
            n.is_finite()
                && (*n as f32).is_finite()
                && ((*n as f32) as f64 - *n).abs() <= MAX_FLOAT_POSITION_ERROR_M
        }) {
            Ok(q)
        } else {
            Err(EngineError::new(format!(
                "shell coordinate is non-finite or exceeds the {:.3} micrometre f32 position-error budget",
                MAX_FLOAT_POSITION_ERROR_M * 1_000_000.0
            )))
        }
    };
    // The render lattice can change the order of nearly collinear vertices.
    // In that case sweep the actual packed rings once. This replaces all
    // affected diagonals together, including chains of adjacent slivers.
    let packed = points
        .iter()
        .map(|&p| {
            let q = world(p, half_y)?;
            Ok([q[0] as f32 as f64, -q[2] as f32 as f64])
        })
        .collect::<Result<Vec<_>, EngineError>>()?;
    let positive = |t: &[u32]| {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| packed[i as usize]);
        orient2d_sign(a, b, c) > 0
    };
    if triangles.iter().any(|&i| i as usize >= packed.len()) {
        return Err(EngineError::new("triangle index out of range"));
    }
    let rebuilt;
    let triangles = if triangles.chunks_exact(3).all(positive) {
        triangles
    } else {
        let mut n = 0;
        let starts = rings
            .iter()
            .map(|r| {
                let start = n;
                n += r.points.len();
                start
            })
            .collect::<Vec<_>>();
        rebuilt = triangulate_sweep(&packed, &starts)?;
        check_boundary(rings, &rebuilt)?;
        if !rebuilt.chunks_exact(3).all(positive) {
            return Err(EngineError::new("collapsed packed ring geometry"));
        }
        &rebuilt
    };
    for tri in triangles.chunks_exact(3) {
        let cap = [tri[0], tri[1], tri[2]].map(|i| {
            let [x, y] = packed[i as usize];
            [x, half_y, -y]
        });
        push_face(&mut positions, &mut normals, cap, [0.0, 1.0, 0.0])?;
        push_face(
            &mut positions,
            &mut normals,
            cap.map(|[x, y, z]| [x, -y, z]),
            [0.0, -1.0, 0.0],
        )?;
    }
    for ring in rings {
        for i in 0..ring.points.len() {
            let a = ring.points[i];
            let b = ring.points[(i + 1) % ring.points.len()];
            let dx = b.x - a.x;
            let dy = b.y - a.y;
            let length = dx.hypot(dy);
            if !length.is_finite() || length == 0.0 {
                return Err(EngineError::new("degenerate wall segment"));
            }
            let left = [-dy / length, dx / length];
            let right = [dy / length, -dx / length];
            let outward = match (ring.role, ring.signed_area > 0.0) {
                (ContourRole::Outer, true) | (ContourRole::Cutout, false) => right,
                _ => left,
            };
            let normal = [outward[0], 0.0, -outward[1]];
            let a0 = world([a.x, a.y], -half_y)?;
            let b0 = world([b.x, b.y], -half_y)?;
            let b1 = world([b.x, b.y], half_y)?;
            let a1 = world([a.x, a.y], half_y)?;
            push_face(&mut positions, &mut normals, [a0, b0, b1], normal)?;
            push_face(&mut positions, &mut normals, [a0, b1, a1], normal)?;
        }
    }
    if positions.is_empty() || !positions.len().is_multiple_of(9) {
        return Err(EngineError::new("extruded mesh is empty or malformed"));
    }
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    for p in positions.chunks_exact(3) {
        for axis in 0..3 {
            min[axis] = min[axis].min(p[axis]);
            max[axis] = max[axis].max(p[axis]);
        }
    }
    if !min.iter().chain(max.iter()).all(|v| v.is_finite()) || positions.len() != normals.len() {
        return Err(EngineError::new("mesh positions/normals are invalid"));
    }
    let mut bin = Vec::with_capacity(
        positions
            .len()
            .checked_mul(8)
            .ok_or_else(|| EngineError::new("buffer length overflow"))?,
    );
    for value in positions.iter().chain(&normals) {
        bin.extend_from_slice(&value.to_le_bytes());
    }
    Ok(Mesh {
        positions,
        normals,
        bin,
        min,
        max,
    })
}

fn push_face(
    positions: &mut Vec<f32>,
    normals: &mut Vec<f32>,
    mut p: [[f64; 3]; 3],
    expected: [f64; 3],
) -> Result<(), EngineError> {
    let cross = cross3(sub3(p[1], p[0]), sub3(p[2], p[0]));
    let dot = cross.iter().zip(expected).map(|(a, b)| a * b).sum::<f64>();
    if !dot.is_finite() || dot == 0.0 {
        return Err(EngineError::new("mesh contains a degenerate face"));
    }
    if dot < 0.0 {
        p.swap(1, 2);
    }
    let norm = expected.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !norm.is_finite() || norm <= 0.0 {
        return Err(EngineError::new("invalid mesh normal"));
    }
    let n = [
        (expected[0] / norm) as f32,
        (expected[1] / norm) as f32,
        (expected[2] / norm) as f32,
    ];
    if !n.iter().all(|v| v.is_finite()) {
        return Err(EngineError::new("normal cannot be represented as f32"));
    }
    let mut quantized = [[0.0f64; 3]; 3];
    for (vertex_index, vertex) in p.into_iter().enumerate() {
        for (axis, coordinate) in vertex.into_iter().enumerate() {
            let value = coordinate as f32;
            if !value.is_finite() || (value as f64 - coordinate).abs() > MAX_FLOAT_POSITION_ERROR_M
            {
                return Err(EngineError::new(
                    "position cannot meet the GLB f32 quantization error budget",
                ));
            }
            quantized[vertex_index][axis] = value as f64;
            positions.push(value);
        }
        normals.extend_from_slice(&n);
    }
    let emitted_cross = cross3(
        sub3(quantized[1], quantized[0]),
        sub3(quantized[2], quantized[0]),
    );
    let emitted_dot = emitted_cross
        .iter()
        .zip(expected)
        .map(|(a, b)| a * b)
        .sum::<f64>();
    if !emitted_dot.is_finite() || emitted_dot <= 0.0 {
        return Err(EngineError::new(
            "f32 position quantization collapsed or inverted a mesh face",
        ));
    }
    Ok(())
}
pub fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn distance3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let delta = sub3(a, b);
    delta[0].hypot(delta[1]).hypot(delta[2])
}

fn finite_point(p: Point2) -> bool {
    p.x.is_finite() && p.y.is_finite()
}
fn distance(a: Point2, b: Point2) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

#[cfg(test)]
pub(crate) mod extrusion_tests;
