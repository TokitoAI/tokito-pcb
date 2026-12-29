//! Board shell geometry in metres, Y-up, centred on the physical board bounds.
use crate::EngineError;
use crate::topology::{Aabb, ContourRole, OutlineContour, OutlineReport, OutlineShape, Point2};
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

// Shamos-Hoey sweep. Order events by decreasing Y then increasing X,
// including horizontal edges in that symbolic order. Any first crossing
// must be between neighbours after an insertion or deletion. Drop one
// conflicting edge to keep the active set ordered and find independent
// conflicts in this pass. Each edge enters and leaves at most once.
fn ring_conflicts(
    rings: &[Ring],
    points: &[[f64; 2]],
    stage: &str,
    touching: &mut Vec<usize>,
) -> Result<Vec<usize>, EngineError> {
    if separate_cutouts(rings, points) {
        return Ok(Vec::new());
    }
    let mut events = Vec::with_capacity(points.len() * 2);
    let mut conflicts = Vec::new();
    let mut misplaced = Vec::new();
    let mut first_cutout = vec![false; points.len()];
    let mut material_on_right = vec![false; points.len()];
    let mut offset = 0;
    for ring in rings {
        let n = ring.points.len();
        let top = (0..n)
            .reduce(|a, b| {
                if above(points[offset + a], points[offset + b]) {
                    a
                } else {
                    b
                }
            })
            .unwrap();
        first_cutout[offset + top] = ring.role == ContourRole::Cutout;
        let forward = (ring.signed_area > 0.) == (ring.role == ContourRole::Outer);
        for k in 0..n {
            let i = offset + k;
            let j = offset + (k + 1) % n;
            let prev = offset + (k + n - 1) % n;
            let (a, b, c) = (points[prev], points[i], points[j]);
            if b == c || (above(b, a) == above(b, c) && orient2d_sign(a, b, c) == 0) {
                conflicts.extend([prev, i]);
            }
            if k == top && (orient2d_sign(a, b, c) > 0) != (ring.signed_area > 0.) {
                conflicts.extend([prev, i]);
            }
            material_on_right[i] = above(b, c) == forward;
            let (u, v) = if above(b, c) { (i, j) } else { (j, i) };
            let e = ActiveEdge {
                u: u as u32,
                v: v as u32,
                helper: i as u32,
                helper_is_merge: false,
            };
            events.push((u, true, e));
            events.push((v, false, e));
        }
        offset += n;
    }
    events.sort_unstable_by(|&(a, start_a, _), &(b, start_b, _)| {
        let (a, b) = (points[a], points[b]);
        b[1].partial_cmp(&a[1])
            .unwrap()
            .then_with(|| a[0].partial_cmp(&b[0]).unwrap())
            .then(start_a.cmp(&start_b))
    });
    for pair in events.windows(2) {
        let (i, j) = (pair[0].0, pair[1].0);
        if i != j && points[i] == points[j] {
            touching.extend([i, j]);
        }
    }
    if !touching.is_empty() {
        return Err(EngineError::new(format!(
            "{stage} board boundaries have coincident vertices"
        )));
    }
    let mut tree = SweepTree::new(0);
    for (i, start, mut e) in events {
        if start {
            let neighbours = tree.neighbours(e, points);
            // A small hole may fit wholly between an arc and its chord.
            // Before its first edge enters, both neighbours must face it
            // with material. Use this order only on a crossing-free pass.
            if first_cutout[i] {
                first_cutout[i] = false;
                let [left, right] = neighbours;
                if !left.is_some_and(|a| material_on_right[a.helper as usize])
                    || right.is_none_or(|a| material_on_right[a.helper as usize])
                {
                    misplaced.extend(neighbours.into_iter().flatten().map(|a| a.helper as usize));
                    if left.is_none() || right.is_none() {
                        misplaced.push(i);
                    }
                }
            }
            if !neighbours
                .into_iter()
                .flatten()
                .any(|o| record_conflict(e, o, points, &mut conflicts, touching))
            {
                tree.insert(e, points);
            }
        } else {
            while tree.remove(e.u, e.v, points).is_some() {
                let [Some(left), Some(right)] = tree.neighbours(e, points) else {
                    break;
                };
                if !record_conflict(left, right, points, &mut conflicts, touching) {
                    break;
                }
                e = right;
            }
        }
    }
    if conflicts.is_empty() && !misplaced.is_empty() {
        // Outside the board there may be no active edge on this ray.
        misplaced.extend(0..rings[0].points.len());
        return Ok(misplaced);
    }
    Ok(conflicts)
}

fn record_conflict(
    a: ActiveEdge,
    b: ActiveEdge,
    points: &[[f64; 2]],
    conflicts: &mut Vec<usize>,
    touching: &mut Vec<usize>,
) -> bool {
    // Adjacent segments may share their endpoint. Foldbacks were
    // checked at the vertex before inserting either segment.
    if a.u == b.u || a.u == b.v || a.v == b.u || a.v == b.v {
        return false;
    }
    let [p, q, r, s] = [a.u, a.v, b.u, b.v].map(|i| points[i as usize]);
    if (0..2).any(|k| p[k].max(q[k]) < r[k].min(s[k]) || r[k].max(s[k]) < p[k].min(q[k])) {
        return false;
    }
    let (pr, ps) = (orient2d_sign(p, q, r), orient2d_sign(p, q, s));
    let (rp, rq) = (orient2d_sign(r, s, p), orient2d_sign(r, s, q));
    let (ab, ba) = (pr * ps, rp * rq);
    if ab > 0 || ba > 0 {
        return false;
    }
    // Separate the vertices of a T junction from the chords that
    // subdivision can move.
    for (index, side) in [(a.u, rp), (a.v, rq), (b.u, pr), (b.v, ps)] {
        if side == 0 {
            touching.push(index as usize);
        }
    }
    if ab == 0 || ba < 0 {
        conflicts.push(a.helper as usize);
    }
    if ba == 0 || ab < 0 {
        conflicts.push(b.helper as usize);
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

#[inline]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bvirt = x - a;
    let avirt = x - bvirt;
    let bround = b - bvirt;
    let around = a - avirt;
    (x, around + bround)
}

#[inline]
fn two_diff(a: f64, b: f64) -> (f64, f64) {
    let x = a - b;
    let bvirt = a - x;
    let avirt = x + bvirt;
    let bround = bvirt - b;
    let around = a - avirt;
    (x, around + bround)
}

#[inline]
fn two_prod(a: f64, b: f64) -> (f64, f64) {
    let x = a * b;
    let y = a.mul_add(b, -x);
    (x, y)
}

fn grow_expansion(e: &[f64], b: f64, out: &mut Vec<f64>) {
    out.clear();
    let mut q = b;
    for &en in e {
        let (q_new, h) = two_sum(q, en);
        q = q_new;
        if h != 0.0 {
            out.push(h);
        }
    }
    if q != 0.0 || out.is_empty() {
        out.push(q);
    }
}

fn expansion_sum(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut cur = a.to_vec();
    let mut next = Vec::with_capacity(a.len() + b.len());
    for &x in b {
        grow_expansion(&cur, x, &mut next);
        std::mem::swap(&mut cur, &mut next);
    }
    cur
}

fn two_comp_prod(a: (f64, f64), b: (f64, f64)) -> Vec<f64> {
    let terms = [
        two_prod(a.1, b.1),
        two_prod(a.1, b.0),
        two_prod(a.0, b.1),
        two_prod(a.0, b.0),
    ];
    let mut acc = vec![0.0];
    let mut tmp = Vec::with_capacity(16);
    for (hi, lo) in terms {
        if lo != 0.0 {
            grow_expansion(&acc, lo, &mut tmp);
            std::mem::swap(&mut acc, &mut tmp);
        }
        if hi != 0.0 {
            grow_expansion(&acc, hi, &mut tmp);
            std::mem::swap(&mut acc, &mut tmp);
        }
    }
    acc
}

/// Exact sign of `(b - a) x (c - a)` using a fast floating-point filter with
/// exact IEEE-754 expansion arithmetic fallback (Shewchuk's adaptive predicate).
#[inline]
fn orient2d_sign(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> i8 {
    let detleft = (b[0] - a[0]) * (c[1] - a[1]);
    let detright = (b[1] - a[1]) * (c[0] - a[0]);
    let det = detleft - detright;
    let detsum = detleft.abs() + detright.abs();
    const ERRBOUND_A: f64 = 3.3306690738754716e-16;
    if det.abs() > ERRBOUND_A * detsum {
        return if det > 0.0 { 1 } else { -1 };
    }
    orient2d_exact_sign(a, b, c)
}

#[cold]
fn orient2d_exact_sign(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> i8 {
    let dx1 = two_diff(b[0], a[0]);
    let dy1 = two_diff(b[1], a[1]);
    let dx2 = two_diff(c[0], a[0]);
    let dy2 = two_diff(c[1], a[1]);
    let left = two_comp_prod(dx1, dy2);
    let mut right = two_comp_prod(dy1, dx2);
    for v in &mut right {
        *v = -*v;
    }
    let sum = expansion_sum(&left, &right);
    for &v in sum.iter().rev() {
        if v > 0.0 {
            return 1;
        }
        if v < 0.0 {
            return -1;
        }
    }
    0
}

#[inline]
fn above(a: [f64; 2], b: [f64; 2]) -> bool {
    a[1] > b[1] || (a[1] == b[1] && a[0] < b[0])
}

#[derive(Clone, Copy)]
struct ActiveEdge {
    u: u32,
    v: u32,
    helper: u32,
    helper_is_merge: bool,
}

struct AvlNode {
    edge: ActiveEdge,
    left: u32,
    right: u32,
    height: u8,
}

const SWEEP_NIL: u32 = u32::MAX;

struct SweepTree {
    nodes: Vec<AvlNode>,
    free: Vec<u32>,
    root: u32,
}

impl SweepTree {
    fn new(cap: usize) -> Self {
        Self {
            nodes: Vec::with_capacity(cap),
            free: Vec::new(),
            root: SWEEP_NIL,
        }
    }

    #[inline]
    fn height(&self, n: u32) -> i32 {
        if n == SWEEP_NIL {
            0
        } else {
            self.nodes[n as usize].height as i32
        }
    }

    #[inline]
    fn update_height(&mut self, n: u32) {
        let l = self.height(self.nodes[n as usize].left);
        let r = self.height(self.nodes[n as usize].right);
        self.nodes[n as usize].height = (l.max(r) + 1) as u8;
    }

    fn rotate_right(&mut self, y: u32) -> u32 {
        let x = self.nodes[y as usize].left;
        let t2 = self.nodes[x as usize].right;
        self.nodes[x as usize].right = y;
        self.nodes[y as usize].left = t2;
        self.update_height(y);
        self.update_height(x);
        x
    }

    fn rotate_left(&mut self, x: u32) -> u32 {
        let y = self.nodes[x as usize].right;
        let t2 = self.nodes[y as usize].left;
        self.nodes[y as usize].left = x;
        self.nodes[x as usize].right = t2;
        self.update_height(x);
        self.update_height(y);
        y
    }

    fn balance(&mut self, n: u32) -> u32 {
        self.update_height(n);
        let bf =
            self.height(self.nodes[n as usize].left) - self.height(self.nodes[n as usize].right);
        if bf > 1 {
            let l = self.nodes[n as usize].left;
            if self.height(self.nodes[l as usize].left) < self.height(self.nodes[l as usize].right)
            {
                self.nodes[n as usize].left = self.rotate_left(l);
            }
            return self.rotate_right(n);
        }
        if bf < -1 {
            let r = self.nodes[n as usize].right;
            if self.height(self.nodes[r as usize].right) < self.height(self.nodes[r as usize].left)
            {
                self.nodes[n as usize].right = self.rotate_right(r);
            }
            return self.rotate_left(n);
        }
        n
    }

    #[inline]
    fn cmp_edges(a: ActiveEdge, b: ActiveEdge, pts: &[[f64; 2]]) -> std::cmp::Ordering {
        if a.u == b.u && a.v == b.v {
            return std::cmp::Ordering::Equal;
        }
        let au = pts[a.u as usize];
        let av = pts[a.v as usize];
        let bu = pts[b.u as usize];
        let bv = pts[b.v as usize];
        let a_horiz = au[1] == av[1];
        let b_horiz = bu[1] == bv[1];
        if a_horiz && b_horiz {
            return au[0].total_cmp(&bu[0]).then_with(|| a.u.cmp(&b.u));
        }
        if a_horiz {
            let s = orient2d_sign(bu, bv, au);
            return if s > 0 {
                std::cmp::Ordering::Greater
            } else if s < 0 {
                std::cmp::Ordering::Less
            } else if orient2d_sign(bu, bv, av) >= 0 {
                std::cmp::Ordering::Greater
            } else {
                std::cmp::Ordering::Less
            };
        }
        if b_horiz {
            let s = orient2d_sign(au, av, bu);
            return if s > 0 {
                std::cmp::Ordering::Less
            } else if s < 0 {
                std::cmp::Ordering::Greater
            } else if orient2d_sign(au, av, bv) >= 0 {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Greater
            };
        }
        if au[1] <= bu[1] {
            let s = orient2d_sign(bu, bv, au);
            if s != 0 {
                return if s > 0 {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Less
                };
            }
            let s2 = orient2d_sign(bu, bv, av);
            if s2 != 0 {
                return if s2 > 0 {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Less
                };
            }
        } else {
            let s = orient2d_sign(au, av, bu);
            if s != 0 {
                return if s > 0 {
                    std::cmp::Ordering::Less
                } else {
                    std::cmp::Ordering::Greater
                };
            }
            let s2 = orient2d_sign(au, av, bv);
            if s2 != 0 {
                return if s2 > 0 {
                    std::cmp::Ordering::Less
                } else {
                    std::cmp::Ordering::Greater
                };
            }
        }
        a.u.cmp(&b.u).then_with(|| a.v.cmp(&b.v))
    }

    fn alloc(&mut self, edge: ActiveEdge) -> u32 {
        let node = AvlNode {
            edge,
            left: SWEEP_NIL,
            right: SWEEP_NIL,
            height: 1,
        };
        if let Some(idx) = self.free.pop() {
            self.nodes[idx as usize] = node;
            idx
        } else {
            let idx = self.nodes.len() as u32;
            self.nodes.push(node);
            idx
        }
    }

    fn neighbours(&self, edge: ActiveEdge, pts: &[[f64; 2]]) -> [Option<ActiveEdge>; 2] {
        let mut result = [None, None];
        let mut cur = self.root;
        while cur != SWEEP_NIL {
            let node = &self.nodes[cur as usize];
            if Self::cmp_edges(edge, node.edge, pts).is_lt() {
                result[1] = Some(node.edge);
                cur = node.left;
            } else {
                result[0] = Some(node.edge);
                cur = node.right;
            }
        }
        result
    }

    fn insert(&mut self, edge: ActiveEdge, pts: &[[f64; 2]]) {
        self.root = self.insert_rec(self.root, edge, pts);
    }

    fn insert_rec(&mut self, n: u32, edge: ActiveEdge, pts: &[[f64; 2]]) -> u32 {
        if n == SWEEP_NIL {
            return self.alloc(edge);
        }
        match Self::cmp_edges(edge, self.nodes[n as usize].edge, pts) {
            std::cmp::Ordering::Less => {
                let l = self.insert_rec(self.nodes[n as usize].left, edge, pts);
                self.nodes[n as usize].left = l;
            }
            std::cmp::Ordering::Greater => {
                let r = self.insert_rec(self.nodes[n as usize].right, edge, pts);
                self.nodes[n as usize].right = r;
            }
            std::cmp::Ordering::Equal => {
                self.nodes[n as usize].edge = edge;
                return n;
            }
        }
        self.balance(n)
    }

    fn remove(&mut self, u: u32, v: u32, pts: &[[f64; 2]]) -> Option<ActiveEdge> {
        let key = ActiveEdge {
            u,
            v,
            helper: 0,
            helper_is_merge: false,
        };
        let mut removed = None;
        self.root = self.remove_rec(self.root, key, pts, &mut removed);
        removed
    }

    fn pop_min(&mut self, n: u32) -> (u32, ActiveEdge) {
        let l = self.nodes[n as usize].left;
        if l == SWEEP_NIL {
            let r = self.nodes[n as usize].right;
            let e = self.nodes[n as usize].edge;
            self.free.push(n);
            return (r, e);
        }
        let (new_l, e) = self.pop_min(l);
        self.nodes[n as usize].left = new_l;
        (self.balance(n), e)
    }

    fn remove_rec(
        &mut self,
        n: u32,
        key: ActiveEdge,
        pts: &[[f64; 2]],
        removed: &mut Option<ActiveEdge>,
    ) -> u32 {
        if n == SWEEP_NIL {
            return SWEEP_NIL;
        }
        match Self::cmp_edges(key, self.nodes[n as usize].edge, pts) {
            std::cmp::Ordering::Less => {
                let l = self.remove_rec(self.nodes[n as usize].left, key, pts, removed);
                self.nodes[n as usize].left = l;
            }
            std::cmp::Ordering::Greater => {
                let r = self.remove_rec(self.nodes[n as usize].right, key, pts, removed);
                self.nodes[n as usize].right = r;
            }
            std::cmp::Ordering::Equal => {
                *removed = Some(self.nodes[n as usize].edge);
                let l = self.nodes[n as usize].left;
                let r = self.nodes[n as usize].right;
                if l == SWEEP_NIL {
                    self.free.push(n);
                    return r;
                }
                if r == SWEEP_NIL {
                    self.free.push(n);
                    return l;
                }
                let (new_r, succ) = self.pop_min(r);
                self.nodes[n as usize].edge = succ;
                self.nodes[n as usize].right = new_r;
            }
        }
        self.balance(n)
    }

    fn find_left_of(&mut self, p: [f64; 2], pts: &[[f64; 2]]) -> Option<&mut ActiveEdge> {
        let mut cur = self.root;
        let mut best = SWEEP_NIL;
        while cur != SWEEP_NIL {
            let e = self.nodes[cur as usize].edge;
            let eu = pts[e.u as usize];
            let ev = pts[e.v as usize];
            let is_left = if eu[1] == ev[1] {
                ev[0] <= p[0]
            } else {
                orient2d_sign(eu, ev, p) > 0
            };
            if is_left {
                best = cur;
                cur = self.nodes[cur as usize].right;
            } else {
                cur = self.nodes[cur as usize].left;
            }
        }
        if best == SWEEP_NIL {
            None
        } else {
            Some(&mut self.nodes[best as usize].edge)
        }
    }
}

#[inline]
fn cmp_dir_ccw(origin: [f64; 2], a: [f64; 2], b: [f64; 2]) -> std::cmp::Ordering {
    let (dax, day) = (a[0] - origin[0], a[1] - origin[1]);
    let (dbx, dby) = (b[0] - origin[0], b[1] - origin[1]);
    let ha = if day > 0.0 || (day == 0.0 && dax > 0.0) {
        0u8
    } else {
        1u8
    };
    let hb = if dby > 0.0 || (dby == 0.0 && dbx > 0.0) {
        0u8
    } else {
        1u8
    };
    if ha != hb {
        return ha.cmp(&hb);
    }
    match orient2d_sign(origin, a, b) {
        1 => std::cmp::Ordering::Less,
        -1 => std::cmp::Ordering::Greater,
        _ => std::cmp::Ordering::Equal,
    }
}

/// Verify that `2 * (vertex_count + diagonal_count)` fits in `u32` (the half-edge
/// and CSR offset index type) before allocating any half-edge arrays.
fn checked_half_edge_count(
    vertex_count: usize,
    diagonal_count: usize,
) -> Result<usize, EngineError> {
    vertex_count
        .checked_add(diagonal_count)
        .and_then(|n| n.checked_mul(2))
        .filter(|&n| u32::try_from(n).is_ok())
        .ok_or_else(|| EngineError::new("half-edge count exceeds u32 index range"))
}

/// O(n log n) sweep-line monotone-partition triangulation for a simple polygon
/// with arbitrary disjoint holes. Every output triangle is wound with positive
/// 2D cross product (`cross2(a, b, c) > 0`), matching Earcut's convention for
/// both outer-ring input directions.
fn triangulate_sweep(points: &[[f64; 2]], ring_starts: &[usize]) -> Result<Vec<u32>, EngineError> {
    let n = points.len();
    if n < 3 || ring_starts.is_empty() {
        return Err(EngineError::new(
            "triangulator requires at least 3 vertices",
        ));
    }
    if n >= u32::MAX as usize {
        return Err(EngineError::new("outline vertex index exceeds u32 range"));
    }
    let mut prev_v = vec![0u32; n];
    let mut next_v = vec![0u32; n];

    // Normalize winding so board material lies strictly to the left (orient2d > 0)
    // of every directed boundary edge: outer ring positive area, holes negative area.
    for r in 0..ring_starts.len() {
        let start = ring_starts[r];
        let end = if r + 1 < ring_starts.len() {
            ring_starts[r + 1]
        } else {
            n
        };
        let len = end.saturating_sub(start);
        if len < 3 {
            return Err(EngineError::new("triangulation ring is too short"));
        }
        let o = points[start];
        let mut twice = 0.0;
        for i in 0..len {
            let a = points[start + i];
            let b = points[start + (i + 1) % len];
            twice += (a[0] - o[0]) * (b[1] - o[1]) - (b[0] - o[0]) * (a[1] - o[1]);
        }
        let reverse = (twice > 0.0) != (r == 0);
        for i in 0..len {
            let cur = (start + i) as u32;
            let p = (start + (i + len - 1) % len) as u32;
            let nx = (start + (i + 1) % len) as u32;
            if reverse {
                prev_v[cur as usize] = nx;
                next_v[cur as usize] = p;
            } else {
                prev_v[cur as usize] = p;
                next_v[cur as usize] = nx;
            }
        }
    }

    let mut order: Vec<u32> = (0..n as u32).collect();
    order.sort_unstable_by(|&a, &b| {
        let pa = points[a as usize];
        let pb = points[b as usize];
        pb[1]
            .total_cmp(&pa[1])
            .then_with(|| pa[0].total_cmp(&pb[0]))
    });

    let mut tree = SweepTree::new(256);
    let mut diagonals: Vec<(u32, u32)> = Vec::with_capacity(ring_starts.len() * 2);

    for &v in &order {
        let pv = prev_v[v as usize];
        let nv = next_v[v as usize];
        let pt_v = points[v as usize];
        let pt_p = points[pv as usize];
        let pt_n = points[nv as usize];

        let p_below = above(pt_v, pt_p);
        let n_below = above(pt_v, pt_n);

        if p_below && n_below {
            let turn = orient2d_sign(pt_p, pt_v, pt_n);
            if turn > 0 {
                tree.insert(
                    ActiveEdge {
                        u: v,
                        v: nv,
                        helper: v,
                        helper_is_merge: false,
                    },
                    points,
                );
            } else if turn < 0 {
                let left = tree.find_left_of(pt_v, points).ok_or_else(|| {
                    EngineError::new("sweep-line triangulator could not locate left boundary edge")
                })?;
                diagonals.push((v, left.helper));
                left.helper = v;
                left.helper_is_merge = false;
                tree.insert(
                    ActiveEdge {
                        u: v,
                        v: nv,
                        helper: v,
                        helper_is_merge: false,
                    },
                    points,
                );
            } else {
                return Err(EngineError::new(
                    "sweep-line triangulator encountered a degenerate foldback vertex",
                ));
            }
        } else if !p_below && !n_below {
            let turn = orient2d_sign(pt_p, pt_v, pt_n);
            if turn > 0 {
                let rem = tree.remove(pv, v, points).ok_or_else(|| {
                    EngineError::new("sweep-line triangulator lost active edge at end vertex")
                })?;
                if rem.helper_is_merge {
                    diagonals.push((v, rem.helper));
                }
            } else if turn < 0 {
                let rem = tree.remove(pv, v, points).ok_or_else(|| {
                    EngineError::new("sweep-line triangulator lost active edge at merge vertex")
                })?;
                if rem.helper_is_merge {
                    diagonals.push((v, rem.helper));
                }
                let left = tree.find_left_of(pt_v, points).ok_or_else(|| {
                    EngineError::new(
                        "sweep-line triangulator could not locate left boundary edge at merge",
                    )
                })?;
                if left.helper_is_merge {
                    diagonals.push((v, left.helper));
                }
                left.helper = v;
                left.helper_is_merge = true;
            } else {
                return Err(EngineError::new(
                    "sweep-line triangulator encountered a degenerate foldback vertex",
                ));
            }
        } else if !p_below && n_below {
            let rem = tree.remove(pv, v, points).ok_or_else(|| {
                EngineError::new("sweep-line triangulator lost active edge at regular vertex")
            })?;
            if rem.helper_is_merge {
                diagonals.push((v, rem.helper));
            }
            tree.insert(
                ActiveEdge {
                    u: v,
                    v: nv,
                    helper: v,
                    helper_is_merge: false,
                },
                points,
            );
        } else {
            let left = tree.find_left_of(pt_v, points).ok_or_else(|| {
                EngineError::new("sweep-line triangulator could not locate left edge")
            })?;
            if left.helper_is_merge {
                diagonals.push((v, left.helper));
            }
            left.helper = v;
            left.helper_is_merge = false;
        }
    }

    // Deduplicate diagonals and reject self-loops or duplicates of boundary edges.
    for pair in &mut diagonals {
        if pair.0 > pair.1 {
            std::mem::swap(&mut pair.0, &mut pair.1);
        }
    }
    diagonals.sort_unstable();
    diagonals.dedup();
    diagonals.retain(|&(u, v)| u != v && next_v[u as usize] != v && prev_v[u as usize] != v);

    let num_he = checked_half_edge_count(n, diagonals.len())?;
    let mut he_orig = Vec::with_capacity(num_he);
    let mut he_dest = Vec::with_capacity(num_he);
    let mut he_interior = Vec::with_capacity(num_he);
    for (i, &nx) in next_v.iter().enumerate() {
        let u = i as u32;
        he_orig.push(u);
        he_dest.push(nx);
        he_interior.push(true);
        he_orig.push(nx);
        he_dest.push(u);
        he_interior.push(false);
    }
    for &(u, v) in &diagonals {
        he_orig.push(u);
        he_dest.push(v);
        he_interior.push(true);
        he_orig.push(v);
        he_dest.push(u);
        he_interior.push(true);
    }

    let mut deg = vec![0u32; n];
    for &u in &he_orig {
        deg[u as usize] += 1;
    }
    let mut offsets = vec![0u32; n + 1];
    for i in 0..n {
        offsets[i + 1] = offsets[i] + deg[i];
    }
    let mut cursor = offsets[..n].to_vec();
    let mut outgoing = vec![0u32; num_he];
    for (h, &u) in he_orig.iter().enumerate() {
        let pos = cursor[u as usize] as usize;
        outgoing[pos] = h as u32;
        cursor[u as usize] += 1;
    }

    let mut he_next = vec![0u32; num_he];
    for v in 0..n {
        let slice = &mut outgoing[offsets[v] as usize..offsets[v + 1] as usize];
        if slice.len() > 2 {
            let origin = points[v];
            slice.sort_unstable_by(|&ha, &hb| {
                cmp_dir_ccw(
                    origin,
                    points[he_dest[ha as usize] as usize],
                    points[he_dest[hb as usize] as usize],
                )
            });
        }
        let len = slice.len();
        for k in 0..len {
            he_next[(slice[k] ^ 1) as usize] = slice[(k + len - 1) % len];
        }
    }

    let mut visited = vec![false; num_he];
    let expected_tris = n + 2 * ring_starts.len().saturating_sub(1);
    let mut indices = Vec::with_capacity(expected_tris.saturating_mul(3));
    let mut poly = Vec::new();
    let mut merged = Vec::new();
    let mut stack = Vec::new();

    for h0 in 0..num_he {
        if !he_interior[h0] || visited[h0] {
            continue;
        }
        poly.clear();
        let mut h = h0 as u32;
        let mut steps = 0usize;
        loop {
            if visited[h as usize] || steps > num_he {
                return Err(EngineError::new(
                    "sweep-line triangulator encountered a non-simple face cycle",
                ));
            }
            visited[h as usize] = true;
            poly.push(he_orig[h as usize]);
            h = he_next[h as usize];
            steps += 1;
            if h == h0 as u32 {
                break;
            }
        }
        let k = poly.len();
        if k < 3 {
            return Err(EngineError::new(
                "sweep-line triangulator produced a face with fewer than 3 vertices",
            ));
        }
        if k == 3 {
            indices.extend_from_slice(&[poly[0], poly[1], poly[2]]);
            continue;
        }
        let mut top_i = 0;
        let mut bot_i = 0;
        for i in 1..k {
            if above(points[poly[i] as usize], points[poly[top_i] as usize]) {
                top_i = i;
            }
            if above(points[poly[bot_i] as usize], points[poly[i] as usize]) {
                bot_i = i;
            }
        }
        if top_i == bot_i {
            return Err(EngineError::new(
                "sweep-line triangulator produced a degenerate monotone face",
            ));
        }

        merged.clear();
        merged.push((poly[top_i], true));
        let mut li = (top_i + 1) % k;
        let mut ri = (top_i + k - 1) % k;
        while li != bot_i || ri != bot_i {
            if li != bot_i
                && (ri == bot_i || above(points[poly[li] as usize], points[poly[ri] as usize]))
            {
                merged.push((poly[li], true));
                li = (li + 1) % k;
            } else {
                merged.push((poly[ri], false));
                ri = (ri + k - 1) % k;
            }
            if merged.len() > k {
                return Err(EngineError::new(
                    "sweep-line triangulator encountered a non-monotone face",
                ));
            }
        }
        merged.push((poly[bot_i], true));
        if merged.len() != k {
            return Err(EngineError::new(
                "sweep-line triangulator face merge length mismatch",
            ));
        }

        stack.clear();
        stack.push(merged[0]);
        stack.push(merged[1]);
        for &(u, u_left) in &merged[2..k - 1] {
            let (_, top_left) = *stack
                .last()
                .ok_or_else(|| EngineError::new("monotone triangulation stack underflow"))?;
            if u_left != top_left {
                let mut prev = stack
                    .pop()
                    .ok_or_else(|| EngineError::new("monotone triangulation stack underflow"))?
                    .0;
                let saved = prev;
                while let Some((w, _)) = stack.pop() {
                    if u_left {
                        indices.extend_from_slice(&[u, prev, w]);
                    } else {
                        indices.extend_from_slice(&[u, w, prev]);
                    }
                    prev = w;
                }
                stack.push((saved, top_left));
                stack.push((u, u_left));
            } else {
                let mut last = stack
                    .pop()
                    .ok_or_else(|| EngineError::new("monotone triangulation stack underflow"))?
                    .0;
                while let Some(&(w, _)) = stack.last() {
                    let s = orient2d_sign(
                        points[w as usize],
                        points[last as usize],
                        points[u as usize],
                    );
                    let inside = if u_left { s > 0 } else { s < 0 };
                    if !inside {
                        break;
                    }
                    if u_left {
                        indices.extend_from_slice(&[w, last, u]);
                    } else {
                        indices.extend_from_slice(&[w, u, last]);
                    }
                    last = stack
                        .pop()
                        .ok_or_else(|| EngineError::new("monotone triangulation stack underflow"))?
                        .0;
                }
                stack.push((last, u_left));
                stack.push((u, u_left));
            }
        }
        let u = merged[k - 1].0;
        let mut prev = stack
            .pop()
            .ok_or_else(|| EngineError::new("monotone triangulation stack underflow"))?
            .0;
        while let Some((w, _)) = stack.pop() {
            if orient2d_sign(
                points[u as usize],
                points[w as usize],
                points[prev as usize],
            ) > 0
            {
                indices.extend_from_slice(&[u, w, prev]);
            } else {
                indices.extend_from_slice(&[u, prev, w]);
            }
            prev = w;
        }
    }
    Ok(indices)
}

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
pub(crate) mod extrusion_tests {
    use super::*;
    use crate::topology::{OutlinePrimitive, SourceLocator, validate_primitives};

    #[test]
    fn collapsed_extra_cap_faces_are_never_silently_omitted() {
        let outline = [[-51.4, -27.0], [46.9, -27.0], [46.9, 31.7], [-51.4, 31.7]]
            .map(|[x, y]| Point2 { x, y });
        let report = validate_primitives(
            (0..4)
                .map(|i| OutlinePrimitive {
                    source: SourceLocator {
                        kind: "line".into(),
                        ordinal: i,
                        component_ordinal: None,
                        source_uuid: None,
                        source_path: Vec::new(),
                    },
                    shape: OutlineShape::Line {
                        start: outline[i],
                        end: outline[(i + 1) % 4],
                    },
                })
                .collect(),
        );
        let rings = polygonize_outline(&report).unwrap();
        let mut tri = triangulate(&rings, &report).unwrap();
        let start = tri.points.len() as u32;
        tri.points
            .extend([[-1.84, -23.500000000000004], [-4.38, -23.5], [-6.92, -23.5]]);
        tri.triangles.extend([start, start + 1, start + 2]);
        assert!(extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).is_err());
    }

    // =========================================================================
    // Old Earcut + linear inside_material reference algorithm (without limits)
    // kept in test code for differential verification and before/after timing.
    // =========================================================================
    fn inside_ring_linear(p: Point2, points: &[Point2]) -> bool {
        let mut inside = false;
        for i in 0..points.len() {
            let a = points[i];
            let b = points[(i + 1) % points.len()];
            if (a.y > p.y) != (b.y > p.y) {
                let x = (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x;
                if p.x < x {
                    inside = !inside;
                }
            }
        }
        inside
    }

    fn inside_material_linear(point: Point2, rings: &[Ring]) -> bool {
        inside_ring_linear(point, &rings[0].points)
            && !rings[1..]
                .iter()
                .any(|r| inside_ring_linear(point, &r.points))
    }

    fn triangulate_earcut_reference(
        rings: &[Ring],
        outline: &OutlineReport,
    ) -> Result<Triangulation, EngineError> {
        let count: usize = rings.iter().map(|r| r.points.len()).sum();
        let mut points = Vec::with_capacity(count);
        let mut holes = Vec::<u32>::with_capacity(rings.len().saturating_sub(1));
        let mut polygonized_area = 0.0;
        let mut exact_area = 0.0;
        let mut exact_cutouts = outline
            .contours
            .iter()
            .filter(|c| c.role == ContourRole::Cutout);
        for (i, ring) in rings.iter().enumerate() {
            if i > 0 {
                holes.push(u32::try_from(points.len()).unwrap());
            }
            polygonized_area += if i == 0 {
                ring.signed_area.abs()
            } else {
                -ring.signed_area.abs()
            };
            let contour = if i == 0 {
                outline
                    .contours
                    .iter()
                    .find(|c| c.role == ContourRole::Outer)
            } else {
                exact_cutouts.next()
            }
            .unwrap();
            exact_area += if i == 0 {
                contour.signed_area_mm2.abs()
            } else {
                -contour.signed_area_mm2.abs()
            };
            points.extend(ring.points.iter().map(|p| [p.x, p.y]));
        }
        let mut indices = Vec::<u32>::new();
        earcut::Earcut::<f64>::new().earcut(points.iter().copied(), &holes, &mut indices);
        if indices.is_empty() || !indices.len().is_multiple_of(3) {
            return Err(EngineError::new("Earcut malformed"));
        }
        let mut triangle_area = 0.0;
        for tri in indices.chunks_exact(3) {
            let (a, b, c) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            let signed_twice = cross2(points[a], points[b], points[c]);
            if !signed_twice.is_finite() || signed_twice == 0.0 {
                return Err(EngineError::new("Earcut degenerate"));
            }
            triangle_area += signed_twice.abs() * 0.5;
            let center = Point2 {
                x: (points[a][0] + points[b][0] + points[c][0]) / 3.0,
                y: (points[a][1] + points[b][1] + points[c][1]) / 3.0,
            };
            if !inside_material_linear(center, rings) {
                return Err(EngineError::new("Earcut outside material"));
            }
        }
        Ok(Triangulation {
            points,
            triangles: indices,
            exact_area_mm2: exact_area,
            polygonized_area_mm2: polygonized_area,
            triangle_area_mm2: triangle_area,
        })
    }

    fn mesh_metrics(mesh: &Mesh, require_watertight: bool, label: &str) -> (f64, f64) {
        use std::collections::HashMap;
        let mut volume6 = 0.0f64;
        let mut surface_area = 0.0f64;
        let mut edges: HashMap<([u32; 3], [u32; 3]), i32> = if require_watertight {
            HashMap::with_capacity(mesh.positions.len() / 3)
        } else {
            HashMap::new()
        };
        let key = |p: &[f32]| -> [u32; 3] {
            // Normalize -0.0 to +0.0 so coincident vertices share one key.
            let norm = |v: f32| {
                if v == 0.0 {
                    0.0f32.to_bits()
                } else {
                    v.to_bits()
                }
            };
            [norm(p[0]), norm(p[1]), norm(p[2])]
        };
        for tri in mesh.positions.chunks_exact(9) {
            let a = [tri[0] as f64, tri[1] as f64, tri[2] as f64];
            let b = [tri[3] as f64, tri[4] as f64, tri[5] as f64];
            let c = [tri[6] as f64, tri[7] as f64, tri[8] as f64];
            let bc = cross3(b, c);
            volume6 += a[0] * bc[0] + a[1] * bc[1] + a[2] * bc[2];
            let e1 = sub3(b, a);
            let e2 = sub3(c, a);
            let cr = cross3(e1, e2);
            surface_area += 0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();

            if require_watertight {
                let ka = key(&tri[0..3]);
                let kb = key(&tri[3..6]);
                let kc = key(&tri[6..9]);
                for (u, v) in [(ka, kb), (kb, kc), (kc, ka)] {
                    if u < v {
                        *edges.entry((u, v)).or_insert(0) += 1;
                    } else {
                        *edges.entry((v, u)).or_insert(0) -= 1;
                    }
                }
            }
        }
        if require_watertight {
            let open_edges: Vec<_> = edges.iter().filter(|&(_, &c)| c != 0).collect();
            assert_eq!(
                open_edges.len(),
                0,
                "{label}: extruded board shell must be a closed watertight surface (found {} unmatched directed edges, sample: {:?})",
                open_edges.len(),
                &open_edges[..open_edges.len().min(6)]
            );
        }
        (volume6 / 6.0, surface_area)
    }

    #[test]
    fn ring_sweep_matches_pairwise_crossings_on_integer_grid() {
        let mut seed = 73u64;
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((seed >> 32) % 9) as f64
        };
        for n in 4..=12 {
            for _ in 0..250 {
                let points: Vec<_> = (0..n).map(|_| [next(), next()]).collect();
                let ring = Ring {
                    points: points.iter().map(|&[x, y]| Point2 { x, y }).collect(),
                    role: ContourRole::Outer,
                    area_residual: 0.,
                    signed_area: (0..n)
                        .map(|i| cross2([0., 0.], points[i], points[(i + 1) % n]))
                        .sum::<f64>()
                        / 2.,
                };
                let mut invalid = false;
                for i in 0..n {
                    let a = points[i];
                    let b = points[(i + 1) % n];
                    // Integer products are exact. Check every nonincident
                    // vertex on this edge, including adjacent backtracking.
                    for j in 0..n {
                        if j == i || j == (i + 1) % n {
                            continue;
                        }
                        let c = points[j];
                        let d = points[(j + 1) % n];
                        invalid |= cross2(a, b, c) == 0.
                            && (0..2).all(|k| (c[k] - a[k]) * (c[k] - b[k]) <= 0.);
                        invalid |= cross2(a, b, c) * cross2(a, b, d) < 0.
                            && cross2(c, d, a) * cross2(c, d, b) < 0.;
                    }
                }
                let simple = ring_conflicts(&[ring], &points, "grid", &mut Vec::new())
                    .is_ok_and(|v| v.is_empty());
                assert_eq!(simple, !invalid, "{points:?}");
            }
        }
    }

    #[test]
    fn disjoint_cutout_check_requires_simple_order_and_strict_clearance() {
        let mut board = turned_board(2, 1, 0., 0, 2.54);
        for primitive in &mut board[4..] {
            if let OutlineShape::Circle { radius_mm, .. } = &mut primitive.shape {
                *radius_mm = 1.;
            }
        }
        let report = validate_primitives(board);
        let rings = polygonize_outline(&report).unwrap();
        let points: Vec<_> = rings
            .iter()
            .flat_map(|r| r.points.iter().map(|p| [p.x, p.y]))
            .collect();
        assert!(separate_cutouts(&rings, &points));
        let n = rings[1].points.len();
        let mut crossed = points.clone();
        // Walk every second vertex of the odd-sided hole. All local
        // turns have the expected sign despite the self-intersections.
        assert_eq!(n % 2, 1);
        for i in 0..n {
            crossed[4 + i] = points[4 + (2 * i) % n];
        }
        assert!(!separate_cutouts(&rings, &crossed));
        let mut touching = points.clone();
        let right = points[4..4 + n]
            .iter()
            .map(|p| p[0])
            .fold(f64::NEG_INFINITY, f64::max);
        let left = points[4 + n..]
            .iter()
            .map(|p| p[0])
            .fold(f64::INFINITY, f64::min);
        for p in &mut touching[4 + n..] {
            p[0] = right + (p[0] - left);
        }
        assert!(!separate_cutouts(&rings, &touching));
        let mut reversed = points.clone();
        reversed[4..4 + n].reverse();
        assert!(!separate_cutouts(&rings, &reversed));
        let mut skew = points;
        skew[0][0] += 0.1;
        assert!(!separate_cutouts(&rings, &skew));
    }

    fn packed_circle_chain(length: usize, fillers: usize) -> Vec<OutlinePrimitive> {
        let mut board = grid_board_primitives(fillers);
        board[..4].clone_from_slice(&poly_prims(
            &[(0., 0.), (900., 0.), (900., 900.), (0., 900.)],
            0,
        ));
        // Put each gap across one packed coordinate. Rotating a 23-gon
        // away from its right neighbour exposes its leftmost vertex.
        let x = |i: usize| 450. + 1000. * ((0.45 - 0.002 * i as f64) as f32 as f64);
        for i in 0..length {
            let right = if i == 0 { 899.99999 } else { x(i) - 0.0000025 };
            let left = x(i + 1) + 0.0000025;
            board.push(OutlinePrimitive {
                source: src(board.len()),
                shape: OutlineShape::Circle {
                    center: Point2 {
                        x: (right + left) / 2.,
                        y: 450.,
                    },
                    radius_mm: (right - left) / 2.,
                },
            });
        }
        board
    }

    fn block_rotations(board: &mut Vec<OutlinePrimitive>, index: usize, blockers: &[(f64, usize)]) {
        let OutlineShape::Circle { center, radius_mm } = board[index].shape else {
            unreachable!()
        };
        for &(phase, vertex) in blockers {
            let angle = TAU * (vertex as f64 + phase) / 23.;
            let x = center.x + radius_mm * angle.cos() + 0.000012;
            let y = center.y + radius_mm * angle.sin();
            let u = x + 0.02;
            let v = y + 0.02 * angle.sin().signum();
            board.extend(poly_prims(&[(x, y), (u, y), (u, v), (x, v)], board.len()));
        }
    }

    #[test]
    fn packed_circle_chain_preserves_compatible_half_step() {
        let mut board = packed_circle_chain(2, 0);
        // Only the half-step clears both the right wall and all six corners.
        block_rotations(
            &mut board,
            4,
            &[
                (0.25, 2),
                (0.75, 2),
                (0.125, 3),
                (0.375, 18),
                (0.625, 3),
                (0.875, 1),
            ],
        );
        assert_closed(&validate_primitives(board));
    }

    #[test]
    fn packed_circle_chain_can_move_the_first_circle_again() {
        let mut board = packed_circle_chain(2, 0);
        // The second circle needs its original phase, so the first must
        // clear the wall without using the half-step.
        block_rotations(
            &mut board,
            5,
            &[
                (0.5, 2),
                (0.25, 4),
                (0.75, 1),
                (0.125, 3),
                (0.375, 20),
                (0.625, 18),
                (0.875, 3),
            ],
        );
        assert_closed(&validate_primitives(board));
    }

    #[test]
    fn packed_circle_cycle_retries_from_the_failed_vertex() {
        // A=0 removes B's third colour, leaving an impossible two-colour triangle.
        let mut conflicts = vec![PhaseConflicts::new(); 4];
        for (i, k, j, l) in [
            (0, 0, 1, 2),
            (1, 0, 2, 0),
            (1, 1, 2, 1),
            (2, 0, 3, 0),
            (2, 1, 3, 1),
            (3, 0, 1, 0),
            (3, 1, 1, 1),
        ] {
            conflicts[i].entry(j).or_default()[l] |= 1 << k;
            conflicts[j].entry(i).or_default()[k] |= 1 << l;
        }
        for order in [[0, 1, 2, 3], [1, 0, 2, 3]] {
            let mut choices = [3, 7, 3, 3];
            assert!(choose_phases(&order, &mut choices, &conflicts));
            assert_eq!(choices[..2], [2, 4]);
            assert!(matches!(&choices[2..], [1, 2] | [2, 1]));
        }
    }

    fn annulus_report(circles: [(Point2, f64); 2]) -> OutlineReport {
        validate_primitives(
            circles
                .into_iter()
                .enumerate()
                .map(|(i, (center, radius_mm))| OutlinePrimitive {
                    source: src(i),
                    shape: OutlineShape::Circle { center, radius_mm },
                })
                .collect(),
        )
    }

    #[test]
    fn packed_circle_annuli_keep_clearance_in_both_orders() {
        let gap = 191.76002823282033 - 191.76001244780426;
        for (outer, inner, x, y) in [
            (3574.814700930001, 3574.8142836974876, 0., 0.),
            (4068.64185693, 4068.6410224649735, 0., 0.),
            (6014.81479193, 6014.814052832405, 0., 0.),
            (893.1940000643954, 893.193927833651, 0., 0.),
            // The chord budget alone would give these circles 665 and 664 samples.
            (893.3544739561419, 893.354353956142, 0., 0.),
            (1179.6139303268865, 1179.6138112678352, 0., 0.),
            (
                191.76002823282033,
                191.76001244780426,
                0.75 * gap,
                -0.25 * gap,
            ),
            (571.3634727708995, 571.3634150790218, 0., 0.),
            (969.3941835267469, 969.3941152832404, 0., 0.),
            (192.09610123187304, 192.09608313890192, 0., 0.),
            (893.1940000643954, 893.193927833651, 0.000008, -0.000006),
            (808.7006198102608, 808.7005588893526, 0.000003, 0.000002),
            (571.3634727708995, 571.3634150790218, 0.00002, -0.00001),
        ] {
            let mut circles = [(Point2 { x: 0., y: 0. }, outer), (Point2 { x, y }, inner)];
            let mut previous = None;
            for _ in 0..2 {
                let report = annulus_report(circles);
                assert!(report.is_valid(), "{:?}", report.diagnostics);
                let n = curve_segments(outer, TAU, report.join_tolerance_mm).unwrap();
                BOARD_PASSES.set(0);
                ANNULUS_PAIRS.set(0);
                let rings = polygonize_outline(&report)
                    .unwrap_or_else(|e| panic!("{outer} ({x}, {y}): {e}"));
                assert_eq!(BOARD_PASSES.get(), 1);
                assert!(ANNULUS_PAIRS.get() <= (PHASES.len() + 2) * n);
                assert_eq!(rings[0].points.len(), rings[1].points.len());
                assert!(rings[0].points.len() <= n + 1);
                for packed in [false, true] {
                    let point = |p: Point2| {
                        if packed {
                            pack_point([p.x, p.y], [0.; 2])
                        } else {
                            [p.x, p.y]
                        }
                    };
                    let count = rings[0].points.len();
                    for i in 0..count {
                        let j = (i + 1) % count;
                        let a = point(rings[0].points[i]);
                        let b = point(rings[0].points[j]);
                        for k in [i, j] {
                            assert!(orient2d_sign(a, b, point(rings[1].points[k])) > 0);
                        }
                        if !packed {
                            assert!(
                                outer - (a[0] + b[0]).hypot(a[1] + b[1]) * 0.5
                                    <= MAX_CHORD_ERROR_MM
                            );
                        }
                    }
                }
                let tri = triangulate(&rings, &report).unwrap();
                assert_triangulation_is_exact_manifold(&rings, &tri, "annulus");
                let mesh =
                    extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
                assert!(mesh_metrics(&mesh, true, "annulus").0 > 0.);
                if let Some(bytes) = previous {
                    assert!(mesh.bin == bytes, "{outer}: record order changed the mesh");
                }
                previous = Some(mesh.bin);
                circles.reverse();
            }
        }
    }

    #[test]
    fn packed_circle_annulus_skips_chords_for_coincident_samples() {
        let center = Point2 { x: 0., y: 0. };
        let report = annulus_report([(center, 1000.), (center, 999.9999975)]);
        assert!(report.is_valid());
        let n = curve_segments(1000., TAU, report.join_tolerance_mm).unwrap();
        ANNULUS_CHORD_TESTS.set(0);
        assert_closed(&report);
        assert!((1..=2 * n).contains(&ANNULUS_CHORD_TESTS.get()));
    }

    #[test]
    fn translated_thin_annuli_certify_only_complete_caps() {
        let center = Point2 {
            x: 900_000.,
            y: -900_000.,
        };
        for (outer, gap, offset) in [(2500., 0.00057220458984375, 0.), (9000., 0.009, 0.999)] {
            let inner_center = Point2 {
                x: center.x + 0.6 * gap * offset,
                y: center.y + 0.8 * gap * offset,
            };
            let mut circles = [(center, outer), (inner_center, outer - gap)];
            let mut previous = None;
            for _ in 0..2 {
                let report = annulus_report(circles);
                assert!(report.is_valid(), "{:?}", report.diagnostics);
                ANNULUS_PAIRS.set(0);
                let mut rings = polygonize_outline(&report).unwrap();
                let n = curve_segments(outer, TAU, report.join_tolerance_mm).unwrap();
                assert!(ANNULUS_PAIRS.get() <= (PHASES.len() + 2) * n);
                let tri = triangulate(&rings, &report).unwrap();
                assert!(check_boundary(&rings, &tri.triangles[3..]).is_err());
                let mesh =
                    extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
                assert!(mesh_metrics(&mesh, true, "translated annulus").0 > 0.);
                if let Some(bytes) = previous {
                    assert!(mesh.bin == bytes);
                }
                previous = Some(mesh.bin);
                circles.reverse();

                rings[0].signed_area += 0.001;
                let err = triangulate(&rings, &report).unwrap_err();
                assert!(err.to_string().contains("triangulated area does not match"));
            }
        }
    }

    #[test]
    fn packed_circle_cycle_rolls_back_a_conflicting_choice() {
        // Phase zero on A would force both B and C to their half-step,
        // but those half-steps collide. Restore their options before retrying A.
        let mut conflicts = vec![PhaseConflicts::new(); 3];
        for (i, k, j, l) in [(0, 0, 1, 0), (0, 0, 2, 0), (1, 1, 2, 1)] {
            conflicts[i].entry(j).or_default()[l] |= 1 << k;
            conflicts[j].entry(i).or_default()[k] |= 1 << l;
        }
        let mut choices = [0b11; 3];
        assert!(choose_phases(&[0, 1, 2], &mut choices, &conflicts));
        assert_eq!(choices, [0b10, 0b01, 0b01]);
    }

    #[test]
    fn packed_circle_phases_survive_record_order_and_blocked_neighbours() {
        // A's 3/4-step shares a packed vertex with B's 1/4-step. The latter
        // also touches C at its original phase. All analytic gaps are positive.
        let circles = [
            (800., 798.9999915395355, 1.),
            (800., 800.9999965395356, 1.),
            (792.8287787891633, 817.509803635479, 17.),
        ];
        let blockers = [
            (0., 2),
            (0.5, 1),
            (0.25, 3),
            (0.75, 1),
            (0.125, 2),
            (0.375, 2),
            (0.625, 2),
            (0.875, 2),
        ];
        let mut seed = 73u64;
        for (allowed_a, allowed_b, witness) in [
            (
                &[0.75][..],
                &[0.25, 0.75, 0.125, 0.375, 0.625, 0.875][..],
                [0.75, 0.75, 0.],
            ),
            (&[0.75], &[0.25, 0.875], [0.75, 0.875, 0.]),
            (&[0.75, 0.125], &[0.25], [0.125, 0.25, 0.5]),
        ] {
            let mut board = poly_prims(&[(0., 0.), (900., 0.), (900., 900.), (0., 900.)], 0);
            for (x, y, radius_mm) in circles {
                board.push(OutlinePrimitive {
                    source: src(board.len()),
                    shape: OutlineShape::Circle {
                        center: Point2 { x, y },
                        radius_mm,
                    },
                });
            }
            for (i, allowed) in [allowed_a, allowed_b].into_iter().enumerate() {
                let (cx, cy, _) = circles[i];
                for (phase, vertex) in blockers {
                    if allowed.contains(&phase) {
                        continue;
                    }
                    let angle = TAU * (vertex as f64 + phase) / 23.;
                    let x = cx + angle.cos();
                    let y = cy + angle.sin();
                    let (l, r, t) = (x + 0.000012, x + 0.013, y + 0.012);
                    board.extend(poly_prims(&[(l, y), (r, y), (r, t), (l, t)], board.len()));
                }
            }

            // Independently certify the supplied solution without phase selection.
            let report = validate_primitives(board.clone());
            let mut phases = vec![0.; board.len()];
            phases[4..7].copy_from_slice(&witness);
            let contours: Vec<_> = report.contours.iter().collect();
            let (rings, _) =
                sample_contours(&report, &contours, &vec![1; board.len()], &phases, None).unwrap();
            let packed: Vec<_> = rings
                .iter()
                .flat_map(|ring| {
                    ring.points
                        .iter()
                        .map(|p| pack_point([p.x, p.y], [450.; 2]))
                })
                .collect();
            assert!(
                ring_conflicts(&rings, &packed, "witness", &mut Vec::new())
                    .unwrap()
                    .is_empty()
            );

            for order in [
                [4, 5, 6],
                [5, 4, 6],
                [4, 6, 5],
                [5, 6, 4],
                [6, 4, 5],
                [6, 5, 4],
            ] {
                let mut permuted = board.clone();
                for (slot, index) in permuted[4..7].iter_mut().zip(order) {
                    slot.shape = board[index].shape.clone();
                }
                for shuffle in [false, true] {
                    if shuffle {
                        for i in (1..permuted.len()).rev() {
                            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                            permuted.swap(i, (seed >> 32) as usize % (i + 1));
                        }
                        for (i, primitive) in permuted.iter_mut().enumerate() {
                            primitive.source = src(i);
                        }
                    }
                    BOARD_PASSES.set(0);
                    assert_closed(&validate_primitives(permuted.clone()));
                    assert_eq!(BOARD_PASSES.get(), 2);
                }
            }
        }
    }

    #[test]
    fn packed_circle_chain_bounds_whole_board_passes() {
        for length in [1, 4, 8, 64, 128] {
            let report = validate_primitives(packed_circle_chain(length, 256 - length));
            BOARD_PASSES.set(0);
            assert_closed(&report);
            let passes = BOARD_PASSES.get();
            assert!(
                passes <= 2,
                "{length} linked holes required {passes} whole-board passes"
            );
        }
    }

    #[test]
    fn centered_circle_clears_all_four_packed_walls() {
        let board = |radius_mm| {
            let mut primitives = poly_prims(&[(0., 0.), (894., 0.), (894., 894.), (0., 894.)], 0);
            primitives.push(OutlinePrimitive {
                source: src(4),
                shape: OutlineShape::Circle {
                    center: Point2 { x: 447., y: 447. },
                    radius_mm,
                },
            });
            validate_primitives(primitives)
        };

        // With 470 samples, a half-step moves contact from the X walls to the Y walls.
        let report = board(446.99999);
        BOARD_PASSES.set(0);
        assert_closed(&report);
        assert_eq!(BOARD_PASSES.get(), 2);
        let rings = polygonize_outline(&report).unwrap();
        assert_eq!(rings[1].points.len(), 470);
        let wall = (447. * MM_TO_M) as f32;
        for p in &rings[1].points {
            for v in [p.x, p.y] {
                assert!((((v - 447.) * MM_TO_M) as f32).abs() < wall);
            }
        }
        for radius in [447., 447.00001] {
            let invalid = board(radius);
            assert!(!invalid.is_valid());
            assert!(board_shell(&invalid, 1.6).is_err());
        }
    }

    #[test]
    fn rounded_circle_vertex_on_straight_wall_can_move_by_rotation() {
        let mut board = poly_prims(&[(0., 0.), (900., 0.), (900., 900.), (0., 900.)], 0);
        board.push(OutlinePrimitive {
            source: src(4),
            shape: OutlineShape::Circle {
                center: Point2 {
                    x: 898.99999,
                    y: 450.,
                },
                radius_mm: 1.,
            },
        });
        let report = validate_primitives(board);
        assert!(report.is_valid());
        let contours = report.contours.iter().collect::<Vec<_>>();
        let (rings, _) = sample_contours(&report, &contours, &[1; 5], &[0.; 5], None).unwrap();
        let packed = rings
            .iter()
            .flat_map(|r| {
                r.points
                    .iter()
                    .map(|p| [p.x, p.y].map(|v| ((v - 450.) * MM_TO_M) as f32 as f64))
            })
            .collect::<Vec<_>>();
        assert!(!separate_cutouts(&rings, &packed));
        let hits = ring_conflicts(&rings, &packed, "f32", &mut Vec::new()).unwrap();
        assert!(!hits.is_empty() && hits.iter().all(|&i| i == 1), "{hits:?}");
        assert_closed(&report);
        let adjusted = polygonize_outline(&report).unwrap();
        assert_eq!(adjusted[1].points.len(), 23);
        assert!(adjusted[1].points.iter().all(|p| p.x < 899.99999));
        let mut tangent = report.primitives;
        tangent[4].shape = OutlineShape::Circle {
            center: Point2 { x: 899., y: 450. },
            radius_mm: 1.,
        };
        assert!(board_shell(&validate_primitives(tangent), 1.6).is_err());
    }
    fn src(ordinal: usize) -> SourceLocator {
        SourceLocator {
            kind: "test".into(),
            ordinal,
            component_ordinal: None,
            source_uuid: None,
            source_path: vec![ordinal],
        }
    }

    fn poly_prims(pts: &[(f64, f64)], base: usize) -> Vec<OutlinePrimitive> {
        (0..pts.len())
            .map(|i| OutlinePrimitive {
                source: src(base + i),
                shape: OutlineShape::Line {
                    start: Point2 {
                        x: pts[i].0,
                        y: pts[i].1,
                    },
                    end: Point2 {
                        x: pts[(i + 1) % pts.len()].0,
                        y: pts[(i + 1) % pts.len()].1,
                    },
                },
            })
            .collect()
    }

    fn slot_prims(
        cx: f64,
        cy: f64,
        half_straight: f64,
        radius: f64,
        angle: f64,
        base: usize,
    ) -> Vec<OutlinePrimitive> {
        let (ca, sa) = (angle.cos(), angle.sin());
        let rot = |lx: f64, ly: f64| Point2 {
            x: cx + lx * ca - ly * sa,
            y: cy + lx * sa + ly * ca,
        };
        let a = rot(-half_straight, -radius);
        let b = rot(half_straight, -radius);
        let m_right = rot(half_straight + radius, 0.0);
        let c = rot(half_straight, radius);
        let d = rot(-half_straight, radius);
        let m_left = rot(-half_straight - radius, 0.0);
        [
            OutlineShape::Line { start: a, end: b },
            OutlineShape::Arc {
                start: b,
                mid: m_right,
                end: c,
            },
            OutlineShape::Line { start: c, end: d },
            OutlineShape::Arc {
                start: d,
                mid: m_left,
                end: a,
            },
        ]
        .into_iter()
        .enumerate()
        .map(|(i, shape)| OutlinePrimitive {
            source: src(base + i),
            shape,
        })
        .collect()
    }

    /// Proves that `tri.triangles` forms an exact 2D manifold over `rings`:
    /// every directed ring boundary edge appears exactly once with interior orientation,
    /// and every interior edge is shared by two triangles in opposite directions.
    fn assert_triangulation_is_exact_manifold(rings: &[Ring], tri: &Triangulation, label: &str) {
        use std::collections::HashMap;
        let mut edge_counts: HashMap<(u32, u32), i32> = HashMap::with_capacity(tri.triangles.len());
        let mut add_edge = |u: u32, v: u32| {
            if u < v {
                *edge_counts.entry((u, v)).or_insert(0) += 1;
            } else {
                *edge_counts.entry((v, u)).or_insert(0) -= 1;
            }
        };
        for (tri_idx, t) in tri.triangles.chunks_exact(3).enumerate() {
            let (a, b, c) = (t[0], t[1], t[2]);
            let signed_twice = cross2(
                tri.points[a as usize],
                tri.points[b as usize],
                tri.points[c as usize],
            );
            assert!(
                signed_twice > 0.0,
                "{label}: triangle {tri_idx} [{a}, {b}, {c}] has non-positive winding ({signed_twice})"
            );
            add_edge(a, b);
            add_edge(b, c);
            add_edge(c, a);
        }
        // Subtract every ring's boundary edges oriented so interior is to the left
        // (outer ring positive signed_area, hole rings negative signed_area).
        let mut offset = 0u32;
        for (r_idx, ring) in rings.iter().enumerate() {
            let len = ring.points.len() as u32;
            let want_pos = r_idx == 0;
            let reverse = (ring.signed_area > 0.0) != want_pos;
            for i in 0..len {
                let u = offset + i;
                let v = offset + (i + 1) % len;
                // Opposite of interior orientation cancels the boundary edge!
                if reverse {
                    add_edge(u, v);
                } else {
                    add_edge(v, u);
                }
            }
            offset += len;
        }
        let unmatched = edge_counts.values().filter(|&&c| c != 0).count();
        assert_eq!(
            unmatched, 0,
            "{label}: 2D triangulation is not an exact manifold over ring boundaries ({unmatched} unmatched edges)"
        );
    }

    fn assert_shell_matches_earcut_reference(
        prims: Vec<OutlinePrimitive>,
        thickness: f64,
        label: &str,
    ) {
        let report = validate_primitives(prims);
        assert!(
            report.is_valid(),
            "{label}: invalid outline {:?}",
            report.diagnostics
        );
        let rings = polygonize_outline(&report).expect("polygonize");
        let new_tri = triangulate(&rings, &report).expect("new triangulate");
        assert_triangulation_is_exact_manifold(&rings, &new_tri, label);
        let old_tri =
            triangulate_earcut_reference(&rings, &report).expect("old earcut triangulate");
        assert!(
            (new_tri.exact_area_mm2 - old_tri.exact_area_mm2).abs() < 1e-10,
            "{label}: exact area mismatch"
        );
        assert!(
            (new_tri.polygonized_area_mm2 - old_tri.polygonized_area_mm2).abs() < 1e-10,
            "{label}: polygonized area mismatch"
        );
        assert!(
            (new_tri.triangle_area_mm2 - old_tri.triangle_area_mm2).abs()
                <= 1e-8 + old_tri.triangle_area_mm2 * 1e-9,
            "{label}: triangle area mismatch"
        );
        let new_mesh = extrude_shell(
            &rings,
            &new_tri.points,
            &new_tri.triangles,
            thickness,
            &report,
        )
        .expect("new extrude");
        let old_mesh = extrude_shell(
            &rings,
            &old_tri.points,
            &old_tri.triangles,
            thickness,
            &report,
        )
        .expect("old extrude");
        let (new_vol, new_area) = mesh_metrics(&new_mesh, true, label);
        // Earcut skips collinear boundary vertices on caps (leaving T-junctions
        // against wall quads), while our sweep-line triangulation preserves all
        // ring vertices so `new_mesh` is strictly watertight even with collinear edges.
        let (old_vol, old_area) = mesh_metrics(&old_mesh, false, label);
        let expected_vol = new_tri.polygonized_area_mm2 * thickness * 1e-9;
        assert!(
            (new_vol - old_vol).abs() <= 1e-12 + old_vol.abs() * 1e-5,
            "{label}: volume mismatch new={new_vol} old={old_vol}"
        );
        assert!(
            (new_vol - expected_vol).abs() <= 1e-12 + expected_vol.abs() * 1e-5,
            "{label}: volume vs area*thickness mismatch new={new_vol} expected={expected_vol}"
        );
        assert!(
            (new_area - old_area).abs() <= 1e-11 + old_area.abs() * 1e-5,
            "{label}: surface area mismatch new={new_area} old={old_area}"
        );
    }

    #[test]
    fn differential_randomized_board_shell_matches_earcut_reference() {
        struct Rng(u64);
        impl Rng {
            fn next_u64(&mut self) -> u64 {
                self.0 ^= self.0 << 13;
                self.0 ^= self.0 >> 7;
                self.0 ^= self.0 << 17;
                self.0
            }
            fn next_f64(&mut self) -> f64 {
                ((self.next_u64() >> 11) as f64) / ((1u64 << 53) as f64)
            }
        }
        let mut rng = Rng(0x1234_5678_9abc_def0);

        for case in 0..80 {
            let w = 60.0 + rng.next_f64() * 80.0;
            let h = 60.0 + rng.next_f64() * 80.0;
            let mut prims = Vec::new();
            match case % 4 {
                0 => prims.extend(poly_prims(&[(0., 0.), (w, 0.), (w, h), (0., h)], 0)),
                1 => {
                    // Concave U-shape outer contour.
                    prims.extend(poly_prims(
                        &[
                            (0., 0.),
                            (w, 0.),
                            (w, h),
                            (w * 0.72, h),
                            (w * 0.72, h * 0.45),
                            (w * 0.28, h * 0.45),
                            (w * 0.28, h),
                            (0., h),
                        ],
                        0,
                    ));
                }
                2 => {
                    // 48-sided regular polygon outer (> 32 edges, exercises outer edge BVH).
                    let cx = w * 0.5;
                    let cy = h * 0.5;
                    let r = w.min(h) * 0.48;
                    let pts: Vec<_> = (0..48)
                        .map(|k| {
                            let a = TAU * k as f64 / 48.0;
                            (cx + r * a.cos(), cy + r * a.sin())
                        })
                        .collect();
                    prims.extend(poly_prims(&pts, 0));
                }
                _ => {
                    // Subdivided rectangle with exact collinear points on all four sides.
                    let mut pts = Vec::new();
                    for k in 0..6 {
                        pts.push((if k == 0 { 0.0 } else { w * k as f64 / 6.0 }, 0.0));
                    }
                    for k in 0..6 {
                        pts.push((w, if k == 0 { 0.0 } else { h * k as f64 / 6.0 }));
                    }
                    for k in 0..6 {
                        pts.push((if k == 0 { w } else { w * (6 - k) as f64 / 6.0 }, h));
                    }
                    for k in 0..6 {
                        pts.push((0.0, if k == 0 { h } else { h * (6 - k) as f64 / 6.0 }));
                    }
                    prims.extend(poly_prims(&pts, 0));
                }
            }

            // Place non-overlapping cutouts in a jittered grid strictly inside the safe zone.
            let cols = 4;
            let rows = 3;
            let (safe_x0, safe_x1, safe_y0, safe_y1) = match case % 4 {
                1 => (4.0, w - 4.0, 4.0, h * 0.40),
                2 => (w * 0.26, w * 0.74, h * 0.26, h * 0.74),
                _ => (4.0, w - 4.0, 4.0, h - 4.0),
            };
            let cell_w = (safe_x1 - safe_x0) / cols as f64;
            let cell_h = (safe_y1 - safe_y0) / rows as f64;
            let max_r = (cell_w.min(cell_h) * 0.30).max(0.2);

            for r in 0..rows {
                for c in 0..cols {
                    if rng.next_u64().is_multiple_of(4) {
                        continue;
                    }
                    let cx = safe_x0 + (c as f64 + 0.35 + 0.3 * rng.next_f64()) * cell_w;
                    let cy = safe_y0 + (r as f64 + 0.35 + 0.3 * rng.next_f64()) * cell_h;
                    let rad = max_r * (0.25 + 0.55 * rng.next_f64());
                    let base = prims.len();
                    match (r * cols + c + case) % 4 {
                        0 => prims.push(OutlinePrimitive {
                            source: src(base),
                            shape: OutlineShape::Circle {
                                center: Point2 { x: cx, y: cy },
                                radius_mm: rad,
                            },
                        }),
                        1 => prims.extend(poly_prims(
                            &[
                                (cx - rad, cy - rad * 0.7),
                                (cx + rad, cy - rad * 0.7),
                                (cx + rad, cy + rad * 0.7),
                                (cx - rad, cy + rad * 0.7),
                            ],
                            base,
                        )),
                        2 => prims.extend(slot_prims(
                            cx,
                            cy,
                            rad * 0.5,
                            rad * 0.35,
                            rng.next_f64() * PI,
                            base,
                        )),
                        _ => {
                            // L-shaped concave cutout.
                            prims.extend(poly_prims(
                                &[
                                    (cx - rad, cy - rad),
                                    (cx + rad, cy - rad),
                                    (cx + rad, cy),
                                    (cx, cy),
                                    (cx, cy + rad),
                                    (cx - rad, cy + rad),
                                ],
                                base,
                            ));
                        }
                    }
                }
            }
            assert_shell_matches_earcut_reference(prims, 1.6, &format!("random shell {case}"));
        }
    }

    #[test]
    fn slots_cutouts_nearly_touching_collinear_and_tiny_features_match_reference() {
        // 1. Nearly touching square cutouts (3e-6 mm gap, just above the 2 * JOIN_TOLERANCE_MM parallel ambiguity band).
        let mut near_touch = poly_prims(&[(0., 0.), (30., 0.), (30., 20.), (0., 20.)], 0);
        for i in 0..8 {
            let x0 = 3.0 + i as f64 * (2.0 + 3e-6);
            let base = near_touch.len();
            near_touch.extend(poly_prims(
                &[(x0, 5.0), (x0 + 2.0, 5.0), (x0 + 2.0, 15.0), (x0, 15.0)],
                base,
            ));
        }
        assert_shell_matches_earcut_reference(near_touch, 1.6, "nearly touching squares (3e-6)");

        // 2. Collinear points on horizontal, vertical, and diagonal edges (outer + cutouts).
        let mut collinear = poly_prims(
            &[
                (0., 0.),
                (10., 0.),
                (20., 0.),
                (30., 0.),
                (40., 10.),
                (50., 20.),
                (50., 30.),
                (50., 40.),
                (25., 40.),
                (0., 40.),
                (0., 20.),
            ],
            0,
        );
        let base = collinear.len();
        collinear.extend(poly_prims(
            &[
                (10., 10.),
                (15., 10.),
                (20., 10.),
                (20., 15.),
                (20., 20.),
                (15., 20.),
                (10., 20.),
                (10., 15.),
            ],
            base,
        ));
        let base = collinear.len();
        collinear.extend(poly_prims(
            &[
                (26., 10.),
                (31., 10.),
                (36., 10.),
                (36., 15.),
                (36., 20.),
                (31., 20.),
                (26., 20.),
                (26., 15.),
            ],
            base,
        ));
        assert_shell_matches_earcut_reference(collinear, 1.6, "collinear outer and holes");

        // 3. Slots (horizontal, vertical, diagonal) + concave C-cutout + tiny 0.01 mm features.
        let mut mixed = poly_prims(&[(0., 0.), (80., 0.), (80., 60.), (0., 60.)], 0);
        for (cx, cy, hs, r, ang) in [
            (15., 15., 5.0, 1.2, 0.0),
            (35., 15., 4.0, 1.0, PI / 2.0),
            (55., 15., 4.5, 1.1, 0.65),
            (20., 45., 0.04, 0.015, 0.3),
        ] {
            let base = mixed.len();
            mixed.extend(slot_prims(cx, cy, hs, r, ang, base));
        }
        let base = mixed.len();
        mixed.push(OutlinePrimitive {
            source: src(base),
            shape: OutlineShape::Circle {
                center: Point2 { x: 10.0, y: 45.0 },
                radius_mm: 0.01,
            },
        });
        let base = mixed.len();
        mixed.extend(poly_prims(
            &[
                (40., 35.),
                (65., 35.),
                (65., 55.),
                (40., 55.),
                (40., 50.),
                (58., 50.),
                (58., 40.),
                (40., 40.),
            ],
            base,
        ));
        assert_shell_matches_earcut_reference(mixed, 1.6, "slots, C-cutout, tiny features");

        // 4. Translated board at large coordinate offset (100_000, 100_000).
        let o = 100_000.0;
        let mut translated =
            poly_prims(&[(o, o), (o + 20., o), (o + 20., o + 20.), (o, o + 20.)], 0);
        translated.push(OutlinePrimitive {
            source: src(4),
            shape: OutlineShape::Circle {
                center: Point2 {
                    x: o + 10.0,
                    y: o + 10.0,
                },
                radius_mm: 1.5,
            },
        });
        assert_shell_matches_earcut_reference(translated, 1.6, "translated (100000, 100000)");
    }

    fn turned_board(
        cols: usize,
        rows: usize,
        angle: f64,
        kind: usize,
        pitch: f64,
    ) -> Vec<OutlinePrimitive> {
        let (s, c) = angle.to_radians().sin_cos();
        let turn = |x: f64, y: f64| (x * c - y * s, x * s + y * c);
        let w = (cols + 1) as f64 * pitch;
        let h = (rows + 1) as f64 * pitch;
        let mut board = poly_prims(&[turn(0., 0.), turn(w, 0.), turn(w, h), turn(0., h)], 0);
        for i in 1..=cols {
            for j in 1..=rows {
                let (x, y) = (i as f64 * pitch, j as f64 * pitch);
                let (cx, cy) = turn(x, y);
                let base = board.len();
                match kind {
                    0 => board.push(OutlinePrimitive {
                        source: src(base),
                        shape: OutlineShape::Circle {
                            center: Point2 { x: cx, y: cy },
                            radius_mm: 0.5,
                        },
                    }),
                    1 => board.extend(slot_prims(cx, cy, 0.4, 0.3, angle.to_radians(), base)),
                    _ => board.extend(poly_prims(
                        &[
                            turn(x - 0.5, y - 0.5),
                            turn(x + 0.5, y - 0.5),
                            turn(x + 0.5, y + 0.5),
                            turn(x - 0.5, y + 0.5),
                        ],
                        base,
                    )),
                }
            }
        }
        board
    }

    pub(crate) fn assert_closed(report: &OutlineReport) {
        assert!(report.is_valid(), "{:?}", report.diagnostics);
        let rings = polygonize_outline(report).unwrap();
        let tri = triangulate(&rings, report).unwrap();
        assert_triangulation_is_exact_manifold(&rings, &tri, "cap");
        let mesh = extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, report).unwrap();
        assert!(mesh_metrics(&mesh, true, "shell").0 > 0.);
    }

    #[test]
    fn packed_flat_cap_retriangulates_without_losing_boundary_edges() {
        let report = validate_primitives(poly_prims(
            &[(0., 0.), (5., -1e-8), (10., 0.), (10., 10.), (0., 10.)],
            0,
        ));
        assert_closed(&report);
        let rings = polygonize_outline(&report).unwrap();
        let tri = triangulate(&rings, &report).unwrap();
        // The first three vertices become collinear in centred f32 metres.
        let fan = [0, 1, 2, 0, 2, 3, 0, 3, 4];
        check_boundary(&rings, &fan).unwrap();
        let mesh = extrude_shell(&rings, &tri.points, &fan, 1.6, &report).unwrap();
        assert_eq!(mesh.positions.len(), 16 * 9);
        assert!(mesh_metrics(&mesh, true, "packed fan").0 > 0.);
    }

    #[test]
    fn turned_hole_rows_and_grids_are_closed() {
        for (cols, rows, angle) in [(5, 1, 7.), (4, 2, 15.), (7, 1, 15.)] {
            assert_closed(&validate_primitives(turned_board(
                cols, rows, angle, 0, 2.54,
            )));
        }
    }

    #[test]
    fn seeded_turned_cutouts_are_closed() {
        let mut seed = 73u64;
        let mut next = |n: u64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((seed >> 32) % n) as usize
        };
        for i in 0..3000 {
            let cols = 1 + next(10);
            let rows = if next(2) == 0 { 1 } else { 1 + next(5) };
            let angle = [
                0.,
                7.,
                15.,
                30.,
                45.,
                60.,
                90.,
                135.,
                next(36000) as f64 / 100.,
            ][next(9)];
            let kind = next(3);
            let pitch = [2., 2.54, 3.5, 5.08][next(4)];
            eprintln!("case {i} {cols}x{rows} {angle} {kind} {pitch}");
            let report = validate_primitives(turned_board(cols, rows, angle, kind, pitch));
            assert_closed(&report);
            let rings = polygonize_outline(&report).unwrap();
            let tri = triangulate(&rings, &report).unwrap();
            let (s, c) = angle.to_radians().sin_cos();
            for x in 1..=cols {
                for y in 1..=rows {
                    let (x, y) = (x as f64 * pitch, y as f64 * pitch);
                    let center = [x * c - y * s, x * s + y * c];
                    for t in tri.triangles.chunks_exact(3) {
                        assert!(
                            (0..3).any(|k| orient2d_sign(
                                tri.points[t[k] as usize],
                                tri.points[t[(k + 1) % 3] as usize],
                                center
                            ) < 0),
                            "triangle covers a cutout"
                        );
                    }
                }
            }
        }
    }

    fn grid_board_primitives(num_holes: usize) -> Vec<OutlinePrimitive> {
        let side = (num_holes as f64).sqrt().ceil() as usize;
        let pitch = 1.0;
        let margin = 2.0;
        let width = side as f64 * pitch + 2.0 * margin;
        let height = side as f64 * pitch + 2.0 * margin;
        let mut prims = Vec::with_capacity(4 + num_holes);
        prims.extend(poly_prims(
            &[(0., 0.), (width, 0.), (width, height), (0., height)],
            0,
        ));
        let mut created = 0usize;
        'outer: for row in 0..side {
            for col in 0..side {
                if created >= num_holes {
                    break 'outer;
                }
                prims.push(OutlinePrimitive {
                    source: src(4 + created),
                    shape: OutlineShape::Circle {
                        center: Point2 {
                            x: margin + (col as f64 + 0.5) * pitch,
                            y: margin + (row as f64 + 0.5) * pitch,
                        },
                        radius_mm: 0.15,
                    },
                });
                created += 1;
            }
        }
        prims
    }

    #[test]
    fn exceeds_65535_polygon_vertices_and_former_vertex_budget() {
        // 8,500 circular holes -> 76,504 polygon points (> u16::MAX = 65,535),
        // 93,502 cap tris, 340,012 total tris, 1,020,036 mesh vertices (> old 1,000,000 limit).
        let prims = grid_board_primitives(8_500);
        let report = validate_primitives(prims);
        assert!(report.is_valid(), "{:?}", report.diagnostics);
        let rings = polygonize_outline(&report).unwrap();
        let tri = triangulate(&rings, &report).unwrap();
        assert!(tri.points.len() > u16::MAX as usize);
        assert!(tri.triangles.iter().any(|&idx| idx > u32::from(u16::MAX)));
        let mesh = extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
        assert!(mesh.positions.len() / 3 > 1_000_000);
        let (vol, _) = mesh_metrics(&mesh, true, "8500-hole");
        let expected_vol = tri.polygonized_area_mm2 * 1.6 * 1e-9;
        assert!((vol - expected_vol).abs() <= expected_vol * 1e-5);
    }

    #[test]
    fn triangulate_outputs_consistent_positive_winding_matching_earcut() {
        let mut square = [(0., 0.), (20., 0.), (20., 20.), (0., 20.)];
        for _ in 0..2 {
            assert_shell_matches_earcut_reference(poly_prims(&square, 0), 1.6, "square");
            square.reverse();
        }
    }

    #[test]
    fn l_board_with_round_and_rectangular_cutouts_preserves_area_and_winding() {
        let w = 73.00326973431693;
        let h = 80.34332671389713;
        let x = 43.80196184059016;
        let y = 32.13733068555885;
        let mut prims = poly_prims(&[(0., 0.), (w, 0.), (w, y), (x, y), (x, h), (0., h)], 0);
        prims.push(OutlinePrimitive {
            source: src(prims.len()),
            shape: OutlineShape::Circle {
                center: Point2 { x: 56., y: 6. },
                radius_mm: 1.5,
            },
        });
        prims.extend(poly_prims(
            &[(19., 19.), (22., 19.), (22., 20.), (19., 20.)],
            prims.len(),
        ));
        let report = validate_primitives(prims);
        assert!(report.is_valid(), "{:?}", report.diagnostics);
        let rings = polygonize_outline(&report).unwrap();
        let tri = triangulate(&rings, &report).unwrap();
        assert_eq!(tri.triangles.len() / 3, 40);
        let exact = w * y + x * (h - y) - PI * 1.5 * 1.5 - 3.;
        assert!((tri.exact_area_mm2 - exact).abs() < 1e-8);
        assert!((tri.triangle_area_mm2 - tri.polygonized_area_mm2).abs() < 1e-8);
        assert_triangulation_is_exact_manifold(&rings, &tri, "L board");
        let mesh = extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
        mesh_metrics(&mesh, true, "L board");
    }

    #[test]
    fn checked_half_edge_count_rejects_u32_overflow_without_allocating() {
        let max_pairs = u32::MAX as usize / 2;
        assert_eq!(
            checked_half_edge_count(max_pairs, 0).unwrap(),
            u32::MAX as usize - 1
        );
        assert_eq!(
            checked_half_edge_count(1_000_000_000, max_pairs - 1_000_000_000).unwrap(),
            u32::MAX as usize - 1
        );
        // Passes vertex count < u32::MAX, but 2 * (vertices + diagonals) exceeds u32::MAX.
        assert!(checked_half_edge_count(max_pairs + 1, 0).is_err());
        assert!(checked_half_edge_count(2_000_000_000, 500_000_000).is_err());
        assert!(checked_half_edge_count(u32::MAX as usize - 1, 0).is_err());
        // usize addition and multiplication overflow.
        assert!(checked_half_edge_count(usize::MAX, 1).is_err());
        assert!(checked_half_edge_count(usize::MAX / 2 + 1, 0).is_err());
    }

    #[test]
    #[ignore]
    fn benchmark_before_and_after_1k_5k_20k_holes() {
        use std::time::Instant;
        for &n in &[1_000usize, 5_000, 20_000] {
            let prims = grid_board_primitives(n);
            let t0 = Instant::now();
            let report = validate_primitives(prims.clone());
            assert!(report.is_valid(), "n={n}: {:?}", report.diagnostics);
            let t_topo = t0.elapsed();
            let rings = polygonize_outline(&report).unwrap();
            let t_poly = t0.elapsed();
            let tri = triangulate(&rings, &report).unwrap();
            let t_tri = t0.elapsed();
            let mesh = extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
            let t_total = t0.elapsed();
            let (vol, _) = mesh_metrics(&mesh, true, "8500-hole");
            let expected_vol = tri.polygonized_area_mm2 * 1.6 * 1e-9;
            assert!((vol - expected_vol).abs() <= expected_vol * 1e-5);
            eprintln!(
                "AFTER n={n}: topo={:.1}ms poly={:.1}ms tri={:.1}ms extrude={:.1}ms TOTAL={:.1}ms (pts={}, cap_tris={}, mesh_verts={})",
                t_topo.as_secs_f64() * 1000.0,
                (t_poly - t_topo).as_secs_f64() * 1000.0,
                (t_tri - t_poly).as_secs_f64() * 1000.0,
                (t_total - t_tri).as_secs_f64() * 1000.0,
                t_total.as_secs_f64() * 1000.0,
                tri.points.len(),
                tri.triangles.len() / 3,
                mesh.positions.len() / 3,
            );
            if n == 20_000 {
                assert!(
                    t_total.as_secs_f64() < 2.0,
                    "20,000 holes exceeded 2s bar: {:.3}s",
                    t_total.as_secs_f64()
                );
            }
        }
    }

    #[test]
    #[ignore]
    fn benchmark_old_algorithm_without_limits() {
        use crate::topology::{JOIN_TOLERANCE_MM, OutlineReport};
        use std::time::Instant;
        for &n in &[1_000usize, 5_000] {
            let prims = grid_board_primitives(n);
            let t0 = Instant::now();
            let report = crate::topology::tests_ref_validate_quadratic(OutlineReport {
                primitives: prims,
                contours: Vec::new(),
                bounds: None,
                diagnostics: Vec::new(),
                join_tolerance_mm: JOIN_TOLERANCE_MM,
            });
            assert!(report.is_valid());
            let t_topo = t0.elapsed();
            let rings = polygonize_outline(&report).unwrap();
            let t_poly = t0.elapsed();
            let tri = triangulate_earcut_reference(&rings, &report).unwrap();
            let t_tri = t0.elapsed();
            let _mesh = extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
            let t_total = t0.elapsed();
            eprintln!(
                "BEFORE (no limits) n={n}: topo={:.1}ms poly={:.1}ms earcut+linear_inside={:.1}ms extrude={:.1}ms TOTAL={:.1}ms",
                t_topo.as_secs_f64() * 1000.0,
                (t_poly - t_topo).as_secs_f64() * 1000.0,
                (t_tri - t_poly).as_secs_f64() * 1000.0,
                (t_total - t_tri).as_secs_f64() * 1000.0,
                t_total.as_secs_f64() * 1000.0,
            );
        }
    }
}
