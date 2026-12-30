//! Analytic contacts between lines, arcs and circles.

use super::*;

#[derive(Default)]
pub(super) struct Contacts {
    pub(super) points: Vec<Point2>,
    pub(super) overlap: bool,
    pub(super) ambiguous: bool,
}
fn same_circle(a: ArcData, b: ArcData) -> bool {
    near(a.center, b.center) && (a.radius - b.radius).abs() <= JOIN_TOLERANCE_MM
}
fn angular_intervals(a: ArcData) -> Vec<(f64, f64)> {
    if a.sweep.abs() >= TAU - 1e-12 {
        return vec![(0.0, TAU)];
    }
    let start = if a.sweep > 0.0 {
        a.start
    } else {
        a.start + a.sweep
    };
    let start = start.rem_euclid(TAU);
    let end = start + a.sweep.abs();
    if end <= TAU {
        vec![(start, end)]
    } else {
        vec![(start, TAU), (0.0, end - TAU)]
    }
}
pub(super) fn contacts(a: &OutlineShape, b: &OutlineShape) -> Contacts {
    match (a, b) {
        (OutlineShape::Line { start: a0, end: a1 }, OutlineShape::Line { start: b0, end: b1 }) => {
            line_line(*a0, *a1, *b0, *b1)
        }
        (OutlineShape::Line { start, end }, _) => {
            line_circle(*start, *end, circular(b).expect("validated curve"))
        }
        (_, OutlineShape::Line { start, end }) => {
            line_circle(*start, *end, circular(a).expect("validated curve"))
        }
        _ => {
            let ca = circular(a).expect("validated curve");
            let cb = circular(b).expect("validated curve");
            let mut hit = circle_circle(ca, cb);
            if let (true, Some(a), Some(b)) = (hit.overlap, endpoints(a), endpoints(b)) {
                // Compare both arcs in one frame. Reconstructing the shared
                // endpoint from two circumcentres can invent a tiny overlap.
                let interval = |(start, end): (Point2, Point2), sweep: f64| {
                    let angle =
                        |v: Point2| (v.y - ca.center.y).atan2(v.x - ca.center.x).rem_euclid(TAU);
                    if sweep > 0. {
                        (angle(start), angle(end))
                    } else {
                        (angle(end), angle(start))
                    }
                };
                let (a0, a1) = interval(a, ca.sweep);
                let (b0, b1) = interval(b, cb.sweep);
                let inside = |t: f64, l: f64, h: f64| {
                    if l < h {
                        l <= t && t < h
                    } else {
                        l <= t || t < h
                    }
                };
                hit.overlap = inside(a0, b0, b1) || inside(b0, a0, a1);
            }
            hit
        }
    }
}
pub(super) fn line_line(a: Point2, b: Point2, c: Point2, d: Point2) -> Contacts {
    let mut out = Contacts::default();
    let u = sub(b, a);
    let v = sub(d, c);
    let w = sub(c, a);
    let denominator = cross(u, v);
    let lu = length(u);
    let lv = length(v);
    if denominator.abs() <= 1e-12 * lu * lv {
        let t0 = dot(w, u) / dot(u, u);
        let t1 = dot(sub(d, a), u) / dot(u, u);
        let low = t0.min(t1).max(0.0);
        let high = t0.max(t1).min(1.0);
        if cross(w, u).abs() / lu <= JOIN_TOLERANCE_MM {
            if high > low {
                out.overlap = true;
            } else if high >= low - JOIN_TOLERANCE_MM / lu {
                out.points.push(add(a, mul(u, (low + high) / 2.0)));
            }
        } else if cross(w, u).abs() / lu <= JOIN_TOLERANCE_MM * 2.0
            && high >= low - JOIN_TOLERANCE_MM * 2.0 / lu
        {
            // Close infinite support lines do not imply contact between
            // finite segments whose projected intervals are distant.
            out.ambiguous = true;
        }
        return out;
    }
    let t = cross(w, v) / denominator;
    let s = cross(w, u) / denominator;
    if t >= -JOIN_TOLERANCE_MM / lu
        && t <= 1.0 + JOIN_TOLERANCE_MM / lu
        && s >= -JOIN_TOLERANCE_MM / lv
        && s <= 1.0 + JOIN_TOLERANCE_MM / lv
    {
        out.points.push(add(a, mul(u, t)));
    }
    out
}
pub(super) fn line_circle(start: Point2, end: Point2, arc: ArcData) -> Contacts {
    let mut out = Contacts::default();
    let u = sub(end, start);
    let len = length(u);
    let unit = mul(u, 1.0 / len);
    let q = sub(arc.center, start);
    let projection = dot(q, unit);
    let perpendicular = cross(q, unit).abs();
    let delta = arc.radius - perpendicular;
    if delta < -JOIN_TOLERANCE_MM {
        return out;
    }
    if delta.abs() <= JOIN_TOLERANCE_MM {
        let point = add(start, mul(unit, projection));
        if projection >= -JOIN_TOLERANCE_MM
            && projection <= len + JOIN_TOLERANCE_MM
            && arc.contains_point(point)
        {
            out.points.push(point);
            out.ambiguous = true;
        }
        return out;
    }
    let offset = ((arc.radius - perpendicular) * (arc.radius + perpendicular)).sqrt();
    for t in [projection - offset, projection + offset] {
        let point = add(start, mul(unit, t));
        if t >= -JOIN_TOLERANCE_MM && t <= len + JOIN_TOLERANCE_MM && arc.contains_point(point) {
            out.points.push(point);
        }
    }
    out
}
pub(super) fn circle_circle(a: ArcData, b: ArcData) -> Contacts {
    let mut out = Contacts::default();
    if same_circle(a, b) {
        let angular_tolerance = JOIN_TOLERANCE_MM / a.radius.min(b.radius);
        for (a0, a1) in angular_intervals(a) {
            for (b0, b1) in angular_intervals(b) {
                let low = a0.max(b0);
                let high = a1.min(b1);
                if high > low {
                    out.overlap = true;
                }
            }
        }
        for angle in [a.start, a.start + a.sweep, b.start, b.start + b.sweep] {
            if a.contains_angle(angle, angular_tolerance)
                && b.contains_angle(angle, angular_tolerance)
            {
                let point = a.point(angle);
                if !out.points.iter().any(|other| near(*other, point)) {
                    out.points.push(point);
                }
            }
        }
        return out;
    }
    let delta = sub(b.center, a.center);
    let d = length(delta);
    if d <= JOIN_TOLERANCE_MM {
        return out;
    }
    let outer = d - a.radius - b.radius;
    let inner = d - (a.radius - b.radius).abs();
    if outer > JOIN_TOLERANCE_MM || inner < -JOIN_TOLERANCE_MM {
        return out;
    }
    let along = (d * d + (a.radius - b.radius) * (a.radius + b.radius)) / (2.0 * d);
    let height2 = (a.radius - along) * (a.radius + along);
    if height2 < -JOIN_TOLERANCE_MM * a.radius {
        return out;
    }
    let unit = mul(delta, 1.0 / d);
    let base = add(a.center, mul(unit, along));
    let h = height2.max(0.0).sqrt();
    for sign in [-1.0, 1.0] {
        let point = add(base, mul(p(-unit.y, unit.x), h * sign));
        if a.contains_point(point)
            && b.contains_point(point)
            && !out.points.iter().any(|other| near(*other, point))
        {
            out.points.push(point);
        }
    }
    if (outer.abs() <= JOIN_TOLERANCE_MM || inner.abs() <= JOIN_TOLERANCE_MM)
        && !out.points.is_empty()
    {
        out.ambiguous = true;
    }
    out
}
