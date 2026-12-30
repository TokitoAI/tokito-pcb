//! Conservative physical Edge.Cuts validation, independent of drawing stroke.
//!
//! Units are millimetres. Joins use Euclidean distance <= 1e-6 mm, without
//! quantization or transitive welding. Positive signed area is clockwise in the
//! saved Y-down board frame. Curved area, bounds and containment are analytic.
//! This is an outline gate, not a CAD kernel, copper solver or triangulator.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point2 {
    pub x: f64,
    pub y: f64,
}

/// Ordinals are zero-based positions in the containing source list, excluding
/// its head atom. A UUID is preserved as text, never manufactured from an index.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SourceLocator {
    pub kind: String,
    pub ordinal: usize,
    pub component_ordinal: Option<usize>,
    /// Shared identity text prevents repeated diagnostic locators from copying
    /// an arbitrarily long source identity.
    pub source_uuid: Option<Arc<str>>,
    /// Nested source-list ordinals distinguish anonymous polygons and points.
    pub source_path: Vec<usize>,
}

pub const JOIN_TOLERANCE_MM: f64 = 1e-6;
const MAX_DIAGNOSTICS: usize = 200;
const MAX_COORDINATE_MM: f64 = 1e6;

#[derive(Clone, Debug, PartialEq)]
pub enum OutlineShape {
    Line {
        start: Point2,
        end: Point2,
    },
    Arc {
        start: Point2,
        mid: Point2,
        end: Point2,
    },
    Circle {
        center: Point2,
        radius_mm: f64,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct OutlinePrimitive {
    pub source: SourceLocator,
    pub shape: OutlineShape,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContourRole {
    Outer,
    Cutout,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ContourEdge {
    pub primitive_index: usize,
    pub reversed: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct OutlineContour {
    pub edges: Vec<ContourEdge>,
    pub role: ContourRole,
    /// Positive is clockwise in the source Y-down frame; no winding is forced.
    pub signed_area_mm2: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlineBounds {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutlineDiagnosticCode {
    MissingOutline,
    InvalidSource,
    UnsupportedPrimitive,
    DegeneratePrimitive,
    AmbiguousJoin,
    OpenContour,
    Branch,
    Intersection,
    Overlap,
    DisconnectedOuter,
    NestedIsland,
    AmbiguousContainment,
    WorkBudgetExceeded,
    DiagnosticsTruncated,
}

#[derive(Clone, Debug, PartialEq)]
pub struct OutlineDiagnostic {
    pub code: OutlineDiagnosticCode,
    pub source: Option<SourceLocator>,
    pub message: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct OutlineReport {
    pub primitives: Vec<OutlinePrimitive>,
    pub contours: Vec<OutlineContour>,
    pub bounds: Option<OutlineBounds>,
    pub diagnostics: Vec<OutlineDiagnostic>,
    pub join_tolerance_mm: f64,
}

impl OutlineReport {
    /// Assess endpoint chaining only; never repairs or certifies an outline.
    pub fn compare_chaining(
        &self,
        tolerance_mm: f64,
    ) -> Result<serde_json::Value, crate::io::EngineError> {
        if ![0.001, 0.01, 0.1].contains(&tolerance_mm) {
            return Err(crate::io::EngineError::new(
                "comparison tolerance must be 0.001, 0.01 or 0.1 mm",
            ));
        }
        let mut points = Vec::new();
        for (primitive, item) in self.primitives.iter().enumerate() {
            if let Some((start, end)) = endpoints(&item.shape) {
                points.push((primitive, false, start));
                points.push((primitive, true, end));
            }
        }
        let (peers, _, work, _) = match_endpoints(&points, tolerance_mm, true);
        let mut joins = Vec::new();
        let mut missing = Vec::new();
        let mut ambiguous = Vec::new();
        for (i, &state) in peers.iter().enumerate() {
            let endpoint = serde_json::json!({"primitiveIndex":points[i].0,"endpoint":if points[i].1 {"end"} else {"start"}});
            match state {
                PeerState::None => missing.push(endpoint),
                PeerState::Multiple => ambiguous.push(endpoint),
                PeerState::One(j) => {
                    if i < j && matches!(peers[j], PeerState::One(_)) {
                        joins.push(serde_json::json!({"a":endpoint,"b":{"primitiveIndex":points[j].0,"endpoint":if points[j].1 {"end"} else {"start"}},"gapMm":distance(points[i].2,points[j].2)}));
                    }
                }
            }
        }
        Ok(
            serde_json::json!({"schema":"tokito.outline-chaining-comparison.v1","toleranceMm":tolerance_mm,
            "strictToleranceMm":self.join_tolerance_mm,"endpointCount":points.len(),"uniqueJoinCandidates":joins,
            "unmatchedEndpoints":missing,"ambiguousEndpoints":ambiguous,
            "allEndpointsHaveUniqueMatch":!points.is_empty()&&missing.is_empty()&&ambiguous.is_empty(),
            "strictOutlineValid":self.is_valid(),"physicalOutlineValidated":false,"sourceCoordinatesChanged":false,
            "workSteps":work,"scope":"endpoint-distance compatibility only; not contour, intersection, area or mesh validation"}),
        )
    }
    pub fn is_valid(&self) -> bool {
        self.diagnostics.is_empty() && !self.contours.is_empty()
    }
    /// Unsupported source records may invalidate a previously built report.
    /// Keep primitives/diagnostics for inspection, but never publish certified
    /// derived geometry when the complete outline did not pass validation.
    pub fn discard_invalid_geometry(&mut self) {
        if !self.is_valid() {
            self.bounds = None;
            self.contours.clear();
        }
    }
    pub fn fail(
        &mut self,
        code: OutlineDiagnosticCode,
        source: Option<&SourceLocator>,
        message: &str,
    ) {
        if self.diagnostics.len() < MAX_DIAGNOSTICS {
            self.diagnostics.push(OutlineDiagnostic {
                code,
                source: source.cloned(),
                message: message.into(),
            });
        } else if self
            .diagnostics
            .last()
            .is_some_and(|d| d.code != OutlineDiagnosticCode::DiagnosticsTruncated)
        {
            self.diagnostics.push(OutlineDiagnostic {
                code: OutlineDiagnosticCode::DiagnosticsTruncated,
                source: None,
                message: "Further outline diagnostics omitted; validation failed.".into(),
            });
        }
    }
}

fn p(x: f64, y: f64) -> Point2 {
    Point2 { x, y }
}
fn sub(a: Point2, b: Point2) -> Point2 {
    p(a.x - b.x, a.y - b.y)
}
fn add(a: Point2, b: Point2) -> Point2 {
    p(a.x + b.x, a.y + b.y)
}
fn mul(a: Point2, b: f64) -> Point2 {
    p(a.x * b, a.y * b)
}
fn dot(a: Point2, b: Point2) -> f64 {
    a.x * b.x + a.y * b.y
}
fn cross(a: Point2, b: Point2) -> f64 {
    a.x * b.y - a.y * b.x
}
fn length(a: Point2) -> f64 {
    a.x.hypot(a.y)
}
fn distance(a: Point2, b: Point2) -> f64 {
    length(sub(a, b))
}
pub fn valid_point(a: Point2) -> bool {
    a.x.is_finite()
        && a.y.is_finite()
        && a.x.abs() <= MAX_COORDINATE_MM
        && a.y.abs() <= MAX_COORDINATE_MM
}
fn near(a: Point2, b: Point2) -> bool {
    distance(a, b) <= JOIN_TOLERANCE_MM
}

#[derive(Clone, Copy, Debug)]
struct ArcData {
    center: Point2,
    radius: f64,
    start: f64,
    sweep: f64,
}
impl ArcData {
    fn point(self, t: f64) -> Point2 {
        add(self.center, p(self.radius * t.cos(), self.radius * t.sin()))
    }
    fn contains_angle(self, angle: f64, tolerance: f64) -> bool {
        let d = if self.sweep > 0.0 {
            (angle - self.start).rem_euclid(TAU)
        } else {
            (self.start - angle).rem_euclid(TAU)
        };
        d <= self.sweep.abs() + tolerance || TAU - d <= tolerance
    }
    fn contains_point(self, point: Point2) -> bool {
        self.contains_angle(
            (point.y - self.center.y).atan2(point.x - self.center.x),
            JOIN_TOLERANCE_MM / self.radius,
        )
    }
    fn reversed(self) -> Self {
        Self {
            start: self.start + self.sweep,
            sweep: -self.sweep,
            ..self
        }
    }
}

fn arc_data(start: Point2, mid: Point2, end: Point2) -> Option<ArcData> {
    // Translate before squaring: global PCB coordinates must not destroy the
    // small circumcircle through cancellation of large squared values.
    let a = sub(mid, start);
    let b = sub(end, start);
    let scale = length(a).max(length(b));
    let det = 2.0 * cross(a, b);
    if scale <= JOIN_TOLERANCE_MM
        || distance(mid, end) <= JOIN_TOLERANCE_MM
        || distance(start, end) <= JOIN_TOLERANCE_MM
        || det.abs() <= scale * scale * 1e-12
    {
        return None;
    }
    let local = p(
        (dot(a, a) * b.y - dot(b, b) * a.y) / det,
        (a.x * dot(b, b) - b.x * dot(a, a)) / det,
    );
    let center = add(start, local);
    let radius = length(local);
    if !valid_point(center)
        || !radius.is_finite()
        || !(JOIN_TOLERANCE_MM..=MAX_COORDINATE_MM).contains(&radius)
    {
        return None;
    }
    let angle = |q: Point2| (q.y - center.y).atan2(q.x - center.x);
    let first = angle(start);
    let middle = (angle(mid) - first).rem_euclid(TAU);
    let finish = (angle(end) - first).rem_euclid(TAU);
    let sweep = if middle < finish {
        finish
    } else {
        finish - TAU
    };
    if sweep.abs() <= 1e-12 || (distance(center, mid) - radius).abs() > JOIN_TOLERANCE_MM {
        return None;
    }
    Some(ArcData {
        center,
        radius,
        start: first,
        sweep,
    })
}

/// Shared stable circle calculation for physical SVG, kept separate from the
/// frozen v0.1 drawing-inventory projection.
pub fn arc_parameters(
    start: Point2,
    mid: Point2,
    end: Point2,
) -> Option<(Point2, f64, f64, f64, f64)> {
    let arc = arc_data(start, mid, end)?;
    let angle = |q: Point2| (q.y - arc.center.y).atan2(q.x - arc.center.x);
    Some((arc.center, arc.radius, angle(start), angle(mid), angle(end)))
}

fn endpoints(shape: &OutlineShape) -> Option<(Point2, Point2)> {
    match *shape {
        OutlineShape::Line { start, end } | OutlineShape::Arc { start, end, .. } => {
            Some((start, end))
        }
        OutlineShape::Circle { .. } => None,
    }
}
fn circular(shape: &OutlineShape) -> Option<ArcData> {
    match *shape {
        OutlineShape::Arc { start, mid, end } => arc_data(start, mid, end),
        OutlineShape::Circle { center, radius_mm } => Some(ArcData {
            center,
            radius: radius_mm,
            start: 0.0,
            sweep: TAU,
        }),
        _ => None,
    }
}

mod contacts;
use contacts::contacts;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Aabb {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

impl Aabb {
    #[inline]
    pub fn from_point(pt: Point2) -> Self {
        Self {
            min_x: pt.x,
            min_y: pt.y,
            max_x: pt.x,
            max_y: pt.y,
        }
    }

    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self {
            min_x: self.min_x.min(other.min_x),
            min_y: self.min_y.min(other.min_y),
            max_x: self.max_x.max(other.max_x),
            max_y: self.max_y.max(other.max_y),
        }
    }

    #[inline]
    pub fn scale(self) -> f64 {
        self.min_x
            .abs()
            .max(self.max_x.abs())
            .max(self.min_y.abs())
            .max(self.max_y.abs())
    }

    #[inline]
    pub fn intersects(self, other: Self) -> bool {
        self.min_x <= other.max_x
            && self.max_x >= other.min_x
            && self.min_y <= other.max_y
            && self.max_y >= other.min_y
    }

    #[inline]
    pub fn min_dist_to_point(self, pt: Point2) -> f64 {
        let dx = if pt.x < self.min_x {
            self.min_x - pt.x
        } else if pt.x > self.max_x {
            pt.x - self.max_x
        } else {
            0.0
        };
        let dy = if pt.y < self.min_y {
            self.min_y - pt.y
        } else if pt.y > self.max_y {
            pt.y - self.max_y
        } else {
            0.0
        };
        dx.hypot(dy)
    }
}

struct BvhNode<B> {
    bounds: B,
    first: usize,
    count: usize,
}

pub(crate) struct Bvh2d<B = Aabb> {
    nodes: Vec<BvhNode<B>>,
    items: Vec<(B, usize)>,
}

pub(crate) trait Bounds: Copy {
    fn center(self) -> Point2;
    fn enclosing(items: &[(Self, usize)]) -> Self;
    fn tie_break(self) -> f64 {
        0.
    }
}

impl Bounds for Aabb {
    fn tie_break(self) -> f64 {
        self.max_x - self.min_x
    }
    fn center(self) -> Point2 {
        p(
            (self.min_x + self.max_x) * 0.5,
            (self.min_y + self.max_y) * 0.5,
        )
    }
    fn enclosing(items: &[(Self, usize)]) -> Self {
        items.iter().fold(items[0].0, |b, item| b.union(item.0))
    }
}

impl<B: Bounds> Bvh2d<B> {
    pub fn build(items: Vec<(B, usize)>) -> Self {
        let mut tree = Self {
            nodes: Vec::new(),
            items,
        };
        if !tree.items.is_empty() {
            tree.build_range(0, tree.items.len());
        }
        tree
    }

    fn build_range(&mut self, start: usize, end: usize) -> usize {
        let items = &mut self.items[start..end];
        let index = self.nodes.len();
        self.nodes.push(BvhNode {
            bounds: B::enclosing(items),
            first: start,
            count: items.len(),
        });
        if items.len() > 8 {
            let centers = items
                .iter()
                .fold(Aabb::from_point(items[0].0.center()), |b, item| {
                    b.union(Aabb::from_point(item.0.center()))
                });
            let split_x = centers.max_x - centers.min_x >= centers.max_y - centers.min_y;
            let coordinate = |b: B| if split_x { b.center().x } else { b.center().y };
            let mid = items.len() / 2;
            items.select_nth_unstable_by(mid, |a, b| {
                coordinate(a.0)
                    .total_cmp(&coordinate(b.0))
                    .then_with(|| a.0.tie_break().total_cmp(&b.0.tie_break()))
                    .then_with(|| a.1.cmp(&b.1))
            });
            self.build_range(start, start + mid);
            let right = self.build_range(start + mid, end);
            self.nodes[index].first = right;
            self.nodes[index].count = 0;
        }
        index
    }

    // A zero count denotes an internal node. Its left child follows it in preorder.
    fn query_until(
        &self,
        mut matches: impl FnMut(B) -> bool,
        stack: &mut Vec<usize>,
        mut visit: impl FnMut(usize) -> bool,
    ) {
        if self.nodes.is_empty() {
            return;
        }
        stack.clear();
        stack.push(0);
        while let Some(idx) = stack.pop() {
            let node = &self.nodes[idx];
            if !matches(node.bounds) {
                continue;
            }
            if node.count == 0 {
                stack.push(node.first);
                stack.push(idx + 1);
            } else {
                for &(b, id) in &self.items[node.first..node.first + node.count] {
                    if matches(b) && visit(id) {
                        return;
                    }
                }
            }
        }
    }
}

impl Bvh2d {
    /// Exact nearest neighbor excluding items matching `exclude`.
    /// On exact distance ties, prefers the smaller item index to match linear scan order.
    pub fn nearest_other(
        &self,
        pt: Point2,
        exclude: impl Fn(usize) -> bool,
        point_of: impl Fn(usize) -> Point2,
        stack: &mut Vec<(f64, usize)>,
    ) -> Option<(f64, usize)> {
        if self.nodes.is_empty() {
            return None;
        }
        stack.clear();
        stack.push((self.nodes[0].bounds.min_dist_to_point(pt), 0));
        let mut best: Option<(f64, usize)> = None;
        while let Some((node_dist, idx)) = stack.pop() {
            if let Some((best_dist, _)) = best
                && node_dist > best_dist * (1.0 + 1e-12) + 1e-15
            {
                continue;
            }
            let node = &self.nodes[idx];
            if node.count > 0 {
                let start = node.first;
                let end = start + node.count;
                for &(_, id) in &self.items[start..end] {
                    if exclude(id) {
                        continue;
                    }
                    let d = distance(pt, point_of(id));
                    let better = match best {
                        None => true,
                        Some((best_dist, best_id)) => {
                            d < best_dist || (d == best_dist && id < best_id)
                        }
                    };
                    if better {
                        best = Some((d, id));
                    }
                }
            } else {
                let left = idx + 1;
                let right = node.first;
                let dl = self.nodes[left].bounds.min_dist_to_point(pt);
                let dr = self.nodes[right].bounds.min_dist_to_point(pt);
                let limit = best.map_or(f64::INFINITY, |(b, _)| b * (1.0 + 1e-12) + 1e-15);
                // Push farther child first so closer child is popped first.
                if dl <= dr {
                    if dr <= limit {
                        stack.push((dr, right));
                    }
                    if dl <= limit {
                        stack.push((dl, left));
                    }
                } else {
                    if dl <= limit {
                        stack.push((dl, left));
                    }
                    if dr <= limit {
                        stack.push((dr, right));
                    }
                }
            }
        }
        best
    }
}

#[derive(Clone, Copy)]
enum PeerState {
    None,
    One(usize),
    Multiple,
}

// Each item occurs once in the tree. A second hit settles ambiguity, even
// when every line on the board shares the same endpoint.
fn match_endpoints(
    points: &[(usize, bool, Point2)],
    tol: f64,
    exclude_same_prim: bool,
) -> (Vec<PeerState>, Bvh2d, usize, usize) {
    let tree = Bvh2d::build(
        points
            .iter()
            .enumerate()
            .map(|(i, (_, _, pt))| (Aabb::from_point(*pt), i))
            .collect(),
    );
    let mut peers = vec![PeerState::None; points.len()];
    let mut stack = Vec::new();
    let mut work = 0;
    let mut boxes = 0;
    for (i, &(prim, _, pt)) in points.iter().enumerate() {
        tree.query_until(
            |b| {
                boxes += 1;
                b.min_dist_to_point(pt) <= tol
            },
            &mut stack,
            |j| {
                work += 1;
                if i == j || (exclude_same_prim && points[j].0 == prim) {
                    return false;
                }
                let gap = distance(pt, points[j].2);
                if !gap.is_finite() || gap > tol {
                    return false;
                }
                if matches!(peers[i], PeerState::None) {
                    peers[i] = PeerState::One(j);
                    false
                } else {
                    peers[i] = PeerState::Multiple;
                    true
                }
            },
        );
    }
    (peers, tree, work, boxes)
}

// A second, independent enclosure for curved features. Moving a band's
// origin by d changes every radius by at most d (triangle inequality).
#[derive(Clone, Copy)]
struct RadialBand {
    origin: Point2,
    min: f64,
    max: f64,
}

impl RadialBand {
    fn overlaps(self, other: Self) -> bool {
        let gap = (self.min - other.max).max(other.min - self.max);
        let d = distance(self.origin, other.origin);
        gap <= d && d <= self.max + other.max
    }

    // For translated arcs, distance between centres alone cannot
    // separate equal radii. Bound |p-o|² = |p-c|² + (c-o)·(2p-c-o)
    // over the primitive box. Intersect with the triangle inequality.
    fn relative_to(self, origin: Point2, bounds: Aabb) -> Self {
        let delta = sub(self.origin, origin);
        let d = length(delta);
        let lo = sub(
            sub(p(2. * bounds.min_x, 2. * bounds.min_y), self.origin),
            origin,
        );
        let hi = sub(
            sub(p(2. * bounds.max_x, 2. * bounds.max_y), self.origin),
            origin,
        );
        let x = [delta.x * lo.x, delta.x * hi.x];
        let y = [delta.y * lo.y, delta.y * hi.y];
        let min2 = self.min.max(0.).powi(2) + x[0].min(x[1]) + y[0].min(y[1]);
        let max2 = self.max.powi(2) + x[0].max(x[1]) + y[0].max(y[1]);
        let slack = 32. * f64::EPSILON * (self.max + d + bounds.scale()).powi(2);
        Self {
            origin,
            min: (self.min - d).max((min2 - slack).max(0.).sqrt()),
            max: (self.max + d).min((max2 + slack).max(0.).sqrt()),
        }
    }

    fn enclose(items: &[(OrientedBox, usize)]) -> Self {
        let origin = items[0].0.band.origin;
        let mut band = items[0].0.band;
        for (item, _) in &items[1..] {
            let child = item.band.relative_to(origin, item.project(p(1., 0.)));
            band.min = band.min.min(child.min);
            band.max = band.max.max(child.max);
        }
        band
    }
}

// Translations of the same semicircle are ordered graphs of x, even
// where radial padding swamps the clearance near a vertical tangent.
// Keep the range of centre heights for a homogeneous subtree. A vertical
// segment on that tangent can meet a graph only at its centre height.
#[derive(Clone, Copy, PartialEq)]
enum Profile {
    Semicircle { x: f64, radius: f64, upper: bool },
    Vertical { x: f64 },
}

#[derive(Clone, Copy)]
struct HeightRange {
    profile: Profile,
    low: f64,
    high: f64,
}

impl HeightRange {
    fn enclose(items: &[(OrientedBox, usize)]) -> Option<Self> {
        let mut range = items[0].0.heights?;
        for (item, _) in &items[1..] {
            let next = item.heights?;
            if next.profile != range.profile {
                return None;
            }
            range.low = range.low.min(next.low);
            range.high = range.high.max(next.high);
        }
        Some(range)
    }

    fn separated(self, other: Self) -> bool {
        use Profile::{Semicircle, Vertical};
        let gap = (self.low - other.high).max(other.low - self.high);
        // Each arc may extend by the endpoint angular tolerance.
        if gap <= 4. * JOIN_TOLERANCE_MM {
            return false;
        }
        match (self.profile, other.profile) {
            (Semicircle { x, radius, .. }, Vertical { x: line })
            | (Vertical { x: line }, Semicircle { x, radius, .. }) => {
                // Require exact tangency. FastTwoSum checks that subtracting
                // the smaller magnitude did not round an interior line out.
                let dx = line - x;
                dx.abs() == radius
                    && if line.abs() >= x.abs() {
                        line - dx == x
                    } else {
                        x + dx == line
                    }
            }
            (Semicircle { .. }, Semicircle { .. }) => self.profile == other.profile,
            _ => false,
        }
    }
}

// Long slot sides have overlapping XY boxes. Bound them in their own
// frame and enclose each subtree in the frame of its longest thin feature.
#[derive(Clone, Copy)]
struct OrientedBox {
    heights: Option<HeightRange>,
    center: Point2,
    axis: Point2,
    half: Point2,
    band: RadialBand,
}
impl OrientedBox {
    fn new(shape: &OutlineShape, bounds: Aabb, pad: f64) -> Self {
        let center = bounds.center();
        if let OutlineShape::Line { start, end } = *shape {
            let len = distance(start, end);
            return Self {
                center,
                heights: (start.x == end.x).then_some(HeightRange {
                    profile: Profile::Vertical { x: start.x },
                    low: start.y.min(end.y),
                    high: start.y.max(end.y),
                }),
                axis: p((end.x - start.x) / len, (end.y - start.y) / len),
                half: p(len * 0.5 + pad, pad),
                band: RadialBand {
                    origin: center,
                    min: 0.,
                    max: len * 0.5 + pad,
                },
            };
        }
        let arc = circular(shape).expect("validated curve");
        let heights = match *shape {
            OutlineShape::Arc { start, mid, end }
                if start.y == arc.center.y && end.y == arc.center.y && arc.sweep.abs() == PI =>
            {
                Some(HeightRange {
                    profile: Profile::Semicircle {
                        x: arc.center.x,
                        radius: arc.radius,
                        upper: mid.y < arc.center.y,
                    },
                    low: arc.center.y,
                    high: arc.center.y,
                })
            }
            _ => None,
        };
        Self {
            heights,
            band: RadialBand {
                origin: arc.center,
                min: arc.radius - pad,
                max: arc.radius + pad,
            },
            center,
            axis: p(1., 0.),
            half: p(
                (bounds.max_x - bounds.min_x) * 0.5 + pad,
                (bounds.max_y - bounds.min_y) * 0.5 + pad,
            ),
        }
    }

    fn project(self, axis: Point2) -> Aabb {
        let c = self.center;
        let u = c.x * axis.x + c.y * axis.y;
        let v = c.y * axis.x - c.x * axis.y;
        let cos = (self.axis.x * axis.x + self.axis.y * axis.y).abs();
        let sin = (self.axis.y * axis.x - self.axis.x * axis.y).abs();
        let du = self.half.x * cos + self.half.y * sin;
        let dv = self.half.x * sin + self.half.y * cos;
        Aabb {
            min_x: u - du,
            max_x: u + du,
            min_y: v - dv,
            max_y: v + dv,
        }
    }

    fn intersects(self, other: Self) -> bool {
        // Separating axes of both rectangles. The primitive padding also
        // covers roundoff when projecting large translated coordinates.
        if self
            .heights
            .zip(other.heights)
            .is_some_and(|(a, b)| a.separated(b))
        {
            return false;
        }
        self.band.overlaps(other.band)
            && self.project(self.axis).intersects(other.project(self.axis))
            && self
                .project(other.axis)
                .intersects(other.project(other.axis))
            && self.band.overlaps(
                other
                    .band
                    .relative_to(self.band.origin, other.project(p(1., 0.))),
            )
    }
}
impl Bounds for OrientedBox {
    fn tie_break(self) -> f64 {
        self.band.max
    }
    fn center(self) -> Point2 {
        self.center
    }
    fn enclosing(items: &[(Self, usize)]) -> Self {
        let thin = |b: Self| b.half.x - b.half.y;
        let axis = items
            .iter()
            .max_by(|a, b| thin(a.0).total_cmp(&thin(b.0)))
            .unwrap()
            .0
            .axis;
        let bounds = items.iter().fold(items[0].0.project(axis), |b, item| {
            b.union(item.0.project(axis))
        });
        let c = bounds.center();
        Self {
            heights: HeightRange::enclose(items),
            band: RadialBand::enclose(items),
            center: p(c.x * axis.x - c.y * axis.y, c.y * axis.x + c.x * axis.y),
            axis,
            half: p(
                (bounds.max_x - bounds.min_x) * 0.5,
                (bounds.max_y - bounds.min_y) * 0.5,
            ),
        }
    }
}

fn shape_aabb(shape: &OutlineShape) -> Aabb {
    match *shape {
        OutlineShape::Line { start, end } => Aabb {
            min_x: start.x.min(end.x),
            min_y: start.y.min(end.y),
            max_x: start.x.max(end.x),
            max_y: start.y.max(end.y),
        },
        OutlineShape::Circle { center, radius_mm } => Aabb {
            min_x: center.x - radius_mm,
            min_y: center.y - radius_mm,
            max_x: center.x + radius_mm,
            max_y: center.y + radius_mm,
        },
        OutlineShape::Arc { .. } => {
            let a = circular(shape).expect("validated curve");
            let mut b = Aabb::from_point(a.point(a.start))
                .union(Aabb::from_point(a.point(a.start + a.sweep)));
            for angle in [0.0, PI / 2.0, PI, 3.0 * PI / 2.0] {
                if a.contains_angle(angle, 0.0) {
                    b = b.union(Aabb::from_point(a.point(angle)));
                }
            }
            b
        }
    }
}

/// Validate physical outline primitives in a millimetre, Y-down frame.
pub fn validate_primitives(primitives: Vec<OutlinePrimitive>) -> OutlineReport {
    validate(OutlineReport {
        primitives,
        contours: Vec::new(),
        bounds: None,
        diagnostics: Vec::new(),
        join_tolerance_mm: JOIN_TOLERANCE_MM,
    })
}

#[doc(hidden)]
pub fn validate(report: OutlineReport) -> OutlineReport {
    let mut checked = validate_inner(report);
    checked.discard_invalid_geometry();
    checked
}

#[derive(Clone, Copy, Debug, Default)]
struct ValidationWorkCounts {
    endpoint_work: usize,
    endpoint_boxes: usize,
    contact_candidates: usize,
    contact_boxes: usize,
    containment_work: usize,
}

fn validate_inner(report: OutlineReport) -> OutlineReport {
    validate_inner_with_counts(report).0
}

fn validate_inner_with_counts(mut report: OutlineReport) -> (OutlineReport, ValidationWorkCounts) {
    let mut counts = ValidationWorkCounts::default();
    if report.primitives.is_empty() {
        report.fail(
            OutlineDiagnosticCode::MissingOutline,
            None,
            "No physical Edge.Cuts primitives found.",
        );
        return (report, counts);
    }
    // Source errors fail closed, never validate a subset of the board boundary.
    if !report.diagnostics.is_empty() {
        return (report, counts);
    }
    for i in 0..report.primitives.len() {
        let primitive = &report.primitives[i];
        let valid = match primitive.shape {
            OutlineShape::Line { start, end } => {
                valid_point(start) && valid_point(end) && distance(start, end) > JOIN_TOLERANCE_MM
            }
            OutlineShape::Arc { start, mid, end } => {
                valid_point(start)
                    && valid_point(mid)
                    && valid_point(end)
                    && arc_data(start, mid, end).is_some()
            }
            OutlineShape::Circle { center, radius_mm } => {
                valid_point(center)
                    && radius_mm.is_finite()
                    && radius_mm > JOIN_TOLERANCE_MM
                    && radius_mm <= MAX_COORDINATE_MM
            }
        };
        if !valid {
            let source = primitive.source.clone();
            report.fail(
                OutlineDiagnosticCode::DegeneratePrimitive,
                Some(&source),
                "Zero-length, non-finite, unbounded or unstable outline primitive.",
            );
        }
    }
    if !report.diagnostics.is_empty() {
        return (report, counts);
    }
    let mut endpoints_list = Vec::new();
    for (index, primitive) in report.primitives.iter().enumerate() {
        if let Some((a, b)) = endpoints(&primitive.shape) {
            endpoints_list.push((index, false, a));
            endpoints_list.push((index, true, b));
        }
    }
    let join_tol = report.join_tolerance_mm;
    let (peers, endpoint_bvh, endpoint_work, endpoint_boxes) =
        match_endpoints(&endpoints_list, join_tol, false);
    counts.endpoint_work = endpoint_work;
    counts.endpoint_boxes = endpoint_boxes;
    let mut nn_stack = Vec::new();
    for (i, &state) in peers.iter().enumerate() {
        let source = report.primitives[endpoints_list[i].0].source.clone();
        match state {
            PeerState::None => {
                if report.diagnostics.len() < MAX_DIAGNOSTICS {
                    let point = endpoints_list[i].2;
                    let prim = endpoints_list[i].0;
                    let nearest_hit = endpoint_bvh.nearest_other(
                        point,
                        |u| endpoints_list[u].0 == prim,
                        |u| endpoints_list[u].2,
                        &mut nn_stack,
                    );
                    let nearest_detail = nearest_hit
                        .map(|(gap, other)| {
                            format!(
                                " Nearest other primitive {} {} endpoint is {:.9} mm away.",
                                endpoints_list[other].0,
                                if endpoints_list[other].1 {
                                    "end"
                                } else {
                                    "start"
                                },
                                gap
                            )
                        })
                        .unwrap_or_else(|| " No other primitive endpoint exists.".to_owned());
                    let message = format!(
                        "Outline {} endpoint at ({:.9}, {:.9}) mm has no match within {:.9} mm.{} Source coordinates were not changed.",
                        if endpoints_list[i].1 { "end" } else { "start" },
                        point.x,
                        point.y,
                        report.join_tolerance_mm,
                        nearest_detail
                    );
                    report.fail(OutlineDiagnosticCode::OpenContour, Some(&source), &message);
                } else {
                    report.fail(OutlineDiagnosticCode::OpenContour, Some(&source), "");
                }
            }
            PeerState::Multiple => {
                report.fail(
                    OutlineDiagnosticCode::Branch,
                    Some(&source),
                    "An outline endpoint has multiple possible joins; no transitive welding performed.",
                );
            }
            PeerState::One(_) => {}
        }
    }
    if !report.diagnostics.is_empty() {
        return (report, counts);
    }
    let mut joins = vec![None; report.primitives.len() * 2];
    for (i, (edge, end, _)) in endpoints_list.iter().enumerate() {
        let PeerState::One(peer) = peers[i] else {
            unreachable!("validated unique endpoint peer");
        };
        let (other, other_end, _) = endpoints_list[peer];
        joins[edge * 2 + usize::from(*end)] = Some((other, other_end));
    }
    let primitive_bounds: Vec<Aabb> = report
        .primitives
        .iter()
        .map(|prim| shape_aabb(&prim.shape))
        .collect();
    let contact_tol = JOIN_TOLERANCE_MM.max(report.join_tolerance_mm);
    let primitive_obbs: Vec<OrientedBox> = report
        .primitives
        .iter()
        .zip(&primitive_bounds)
        .map(|(prim, b)| {
            OrientedBox::new(&prim.shape, *b, 4.0 * contact_tol + 1e-9 * b.scale() + 1e-9)
        })
        .collect();
    let primitive_bvh = Bvh2d::build(
        primitive_obbs
            .iter()
            .copied()
            .enumerate()
            .map(|(i, b)| (b, i))
            .collect(),
    );
    let mut stack = Vec::new();
    let mut hits = Vec::new();
    for i in 0..report.primitives.len() {
        if report
            .diagnostics
            .last()
            .is_some_and(|d| d.code == OutlineDiagnosticCode::DiagnosticsTruncated)
        {
            break;
        }
        hits.clear();
        primitive_bvh.query_until(
            |b| {
                counts.contact_boxes += 1;
                b.intersects(primitive_obbs[i])
            },
            &mut stack,
            |j| {
                if j > i {
                    hits.push(j);
                }
                false
            },
        );
        hits.sort_unstable();
        counts.contact_candidates += hits.len();
        for &j in &hits {
            let contact = contacts(&report.primitives[i].shape, &report.primitives[j].shape);
            let allowed = |point: Point2| {
                endpoints(&report.primitives[i].shape)
                    .zip(endpoints(&report.primitives[j].shape))
                    .is_some_and(|((a, b), (c, d))| {
                        [(a, false), (b, true)].iter().any(|(pa, ea)| {
                            [(c, false), (d, true)].iter().any(|(pb, eb)| {
                                distance(*pa, point) <= report.join_tolerance_mm
                                    && distance(*pb, point) <= report.join_tolerance_mm
                                    && joins[i * 2 + usize::from(*ea)] == Some((j, *eb))
                            })
                        })
                    })
            };
            let source = report.primitives[i].source.clone();
            if contact.overlap {
                report.fail(
                    OutlineDiagnosticCode::Overlap,
                    Some(&source),
                    "Outline primitives overlap or duplicate a positive-length boundary.",
                );
            } else if contact.ambiguous
                && (contact.points.is_empty() || contact.points.iter().any(|q| !allowed(*q)))
            {
                report.fail(
                    OutlineDiagnosticCode::AmbiguousJoin,
                    Some(&source),
                    "Near-tangent outline contact is ambiguous.",
                );
            } else if contact.points.iter().any(|q| !allowed(*q)) {
                report.fail(
                    OutlineDiagnosticCode::Intersection,
                    Some(&source),
                    "Outline primitives cross or touch outside a unique shared endpoint.",
                );
            }
        }
    }
    if !report.diagnostics.is_empty() {
        return (report, counts);
    }
    let mut used = vec![false; report.primitives.len()];
    for index in 0..report.primitives.len() {
        if used[index] {
            continue;
        }
        let mut edges = Vec::new();
        if endpoints(&report.primitives[index].shape).is_none() {
            used[index] = true;
            edges.push(ContourEdge {
                primitive_index: index,
                reversed: false,
            });
        } else {
            let mut current = index;
            let mut reversed = false;
            loop {
                if used[current] {
                    break;
                }
                used[current] = true;
                edges.push(ContourEdge {
                    primitive_index: current,
                    reversed,
                });
                let (next, enter_end) =
                    joins[current * 2 + usize::from(!reversed)].expect("validated endpoint");
                current = next;
                reversed = enter_end;
            }
            if current != index || reversed {
                report.fail(
                    OutlineDiagnosticCode::AmbiguousJoin,
                    None,
                    "Contour traversal did not close with consistent orientation.",
                );
                return (report, counts);
            }
        }
        let area_origin = sample_point(&report.primitives[edges[0].primitive_index].shape);
        let mut area = edges
            .iter()
            .map(|edge| {
                signed_area(
                    &report.primitives[edge.primitive_index].shape,
                    edge.reversed,
                    area_origin,
                )
            })
            .sum::<f64>();
        // A tolerance-connected contour includes short straight connections
        // between saved endpoints. Include their line integrals rather than
        // describing an open primitive sum as the exact enclosed area.
        if report.join_tolerance_mm > JOIN_TOLERANCE_MM {
            for k in 0..edges.len() {
                let a = &edges[k];
                let b = &edges[(k + 1) % edges.len()];
                if let Some(((a0, a1), (b0, b1))) =
                    endpoints(&report.primitives[a.primitive_index].shape)
                        .zip(endpoints(&report.primitives[b.primitive_index].shape))
                {
                    let end = if a.reversed { a0 } else { a1 };
                    let start = if b.reversed { b1 } else { b0 };
                    area += cross(sub(end, area_origin), sub(start, area_origin)) / 2.;
                }
            }
        }
        if !area.is_finite() || area.abs() <= JOIN_TOLERANCE_MM * JOIN_TOLERANCE_MM {
            report.fail(
                OutlineDiagnosticCode::DegeneratePrimitive,
                None,
                "Contour has zero or unstable enclosed area.",
            );
            return (report, counts);
        }
        report.contours.push(OutlineContour {
            edges,
            role: ContourRole::Outer,
            signed_area_mm2: area,
        });
    }
    let depths = contour_depths(&report, &mut counts.containment_work);
    if depths.iter().filter(|depth| **depth == 0).count() != 1 {
        report.fail(
            OutlineDiagnosticCode::DisconnectedOuter,
            None,
            "A physical board requires exactly one outer contour.",
        );
    }
    if depths.iter().any(|depth| *depth > 1) {
        report.fail(
            OutlineDiagnosticCode::NestedIsland,
            None,
            "Nested cutout islands are unsupported; outline fails closed.",
        );
    }
    if !report.diagnostics.is_empty() {
        return (report, counts);
    }
    for (contour, depth) in report.contours.iter_mut().zip(depths) {
        contour.role = if depth == 0 {
            ContourRole::Outer
        } else {
            ContourRole::Cutout
        };
    }
    let mut total_bounds: Option<Aabb> = None;
    for &b in &primitive_bounds {
        total_bounds = Some(match total_bounds {
            None => b,
            Some(acc) => acc.union(b),
        });
    }
    report.bounds = total_bounds.map(|b| OutlineBounds {
        min_x: b.min_x,
        min_y: b.min_y,
        max_x: b.max_x,
        max_y: b.max_y,
    });
    (report, counts)
}

fn signed_area(shape: &OutlineShape, reversed: bool, origin: Point2) -> f64 {
    let area = match *shape {
        OutlineShape::Line { start, end } => cross(sub(start, origin), sub(end, origin)) / 2.0,
        OutlineShape::Arc { start, mid, end } => {
            let a = arc_data(start, mid, end).expect("validated arc");
            cross(sub(start, origin), sub(end, origin)) / 2.0
                + a.radius * a.radius * sweep_minus_sin(a.sweep) / 2.0
        }
        OutlineShape::Circle { radius_mm, .. } => PI * radius_mm * radius_mm,
    };
    if reversed { -area } else { area }
}

fn sweep_minus_sin(angle: f64) -> f64 {
    if angle.abs() > 0.1 {
        return angle - angle.sin();
    }
    // The direct subtraction loses the area of shallow, large-radius arcs.
    // This convergent small-angle expression retains the circular segment.
    let square = angle * angle;
    angle
        * square
        * (1.0 / 6.0
            - square
                * (1.0 / 120.0
                    - square * (1.0 / 5040.0 - square * (1.0 / 362880.0 - square / 39916800.0))))
}
fn sample_point(shape: &OutlineShape) -> Point2 {
    match *shape {
        OutlineShape::Line { start, .. } | OutlineShape::Arc { start, .. } => start,
        OutlineShape::Circle { center, radius_mm } => p(center.x + radius_mm, center.y),
    }
}
// Each piece crosses [low.y, high.y) once. Signed radius selects the
// left or right half of a circle. Lines use the original endpoints.
struct Crossing {
    low: Point2,
    high: Point2,
    circle: Option<(Point2, f64)>,
    winding: i64,
}

impl Crossing {
    fn x(&self, y: f64) -> f64 {
        if y == self.low.y {
            return self.low.x;
        }
        if let Some((c, r)) = self.circle {
            let dy = y - c.y;
            c.x + ((r - dy) * (r + dy)).max(0.).sqrt().copysign(r)
        } else {
            self.low.x + (y - self.low.y) / (self.high.y - self.low.y) * (self.high.x - self.low.x)
        }
    }
}

fn contour_depths(report: &OutlineReport, work: &mut usize) -> Vec<i64> {
    let mut pieces = Vec::new();
    let mut queries = Vec::new();
    for (i, contour) in report.contours.iter().enumerate() {
        let sign = if contour.signed_area_mm2 > 0. { 1 } else { -1 };
        let mut top = sample_point(&report.primitives[contour.edges[0].primitive_index].shape);
        let mut emit = |a: Point2, b: Point2, circle| {
            if a.y == b.y {
                return;
            }
            let (low, high, winding) = if a.y < b.y {
                (a, b, sign)
            } else {
                (b, a, -sign)
            };
            if high.y > top.y {
                top = high;
            }
            pieces.push(Crossing {
                low,
                high,
                winding,
                circle,
            });
        };
        let ends = |e: ContourEdge| {
            endpoints(&report.primitives[e.primitive_index].shape)
                .map(|(a, b)| if e.reversed { (b, a) } else { (a, b) })
        };
        for (j, &edge) in contour.edges.iter().enumerate() {
            let shape = &report.primitives[edge.primitive_index].shape;
            let Some((start, end)) = ends(edge) else {
                let a = circular(shape).unwrap();
                let low = p(a.center.x, a.center.y - a.radius);
                let high = p(a.center.x, a.center.y + a.radius);
                emit(low, high, Some((a.center, a.radius)));
                emit(high, low, Some((a.center, -a.radius)));
                continue;
            };
            // A saved gap contributes its own short segment at the join,
            // never the height of a remote endpoint on the same chain.
            let prev = contour.edges[(j + contour.edges.len() - 1) % contour.edges.len()];
            emit(ends(prev).unwrap().1, start, None);
            if let Some(mut a) = circular(shape) {
                if edge.reversed {
                    a = a.reversed();
                }
                let mut cuts = [(0., start), (1., end), (0., start), (0., start)];
                let mut count = 2;
                for side in [-1., 1.] {
                    let angle = side * PI / 2.;
                    let t = ((angle - a.start) * a.sweep.signum()).rem_euclid(TAU) / a.sweep.abs();
                    if t > 0. && t < 1. {
                        cuts[count] = (t, p(a.center.x, a.center.y + side * a.radius));
                        count += 1;
                    }
                }
                cuts[..count].sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
                for pair in cuts[..count].windows(2) {
                    let middle = a.start + a.sweep * (pair[0].0 + pair[1].0) / 2.;
                    emit(
                        pair[0].1,
                        pair[1].1,
                        Some((a.center, a.radius.copysign(middle.cos()))),
                    );
                }
            } else {
                emit(start, end, None);
            }
        }
        // At maximum Y this contour has no active crossings of its own.
        queries.push((top, i));
    }
    queries.sort_unstable_by(|a, b| a.0.y.total_cmp(&b.0.y));
    let mut depths = vec![0; queries.len()];
    accumulate_depths(&queries, pieces.iter().collect(), &mut depths, work);
    depths
}

// Disjoint Y-monotone pieces spanning a whole slab stay in X order.
// A suffix sum answers each ray by binary search. Only pieces with an
// endpoint in the slab descend further, O(log n) slabs per piece.
fn accumulate_depths(
    queries: &[(Point2, usize)],
    pieces: Vec<&Crossing>,
    depths: &mut [i64],
    work: &mut usize,
) {
    let lo = queries[0].0.y;
    let hi = queries.last().unwrap().0.y;
    let (left, right) = queries.split_at(queries.len() / 2);
    let (mut lower, mut upper, mut spans) = (Vec::new(), Vec::new(), Vec::new());
    for edge in pieces {
        *work += 1;
        if edge.low.y > hi || edge.high.y <= lo {
            continue;
        }
        if edge.low.y <= lo && edge.high.y > hi {
            spans.push((edge, edge.winding));
        } else {
            if edge.low.y <= left.last().unwrap().0.y {
                lower.push(edge);
            }
            if edge.high.y > right[0].0.y {
                upper.push(edge);
            }
        }
    }
    if !spans.is_empty() {
        let mid = (lo + hi) * 0.5;
        spans.sort_unstable_by(|a, b| a.0.x(mid).total_cmp(&b.0.x(mid)));
        let mut sum = 0;
        for (_, w) in spans.iter_mut().rev() {
            sum += *w;
            *w = sum;
        }
        for &(q, i) in queries {
            let at = spans.partition_point(|(edge, _)| {
                *work += 1;
                edge.x(q.y) <= q.x
            });
            if let Some((_, w)) = spans.get(at) {
                depths[i] += w;
            }
        }
    }
    if !lower.is_empty() {
        accumulate_depths(left, lower, depths, work);
    }
    if !upper.is_empty() {
        accumulate_depths(right, upper, depths, work);
    }
}

#[cfg(test)]
fn edge_winding_contribution(q: Point2, edge: ContourEdge, primitives: &[OutlinePrimitive]) -> i32 {
    let mut winding = 0;
    match primitives[edge.primitive_index].shape {
        OutlineShape::Line { mut start, mut end } => {
            if edge.reversed {
                std::mem::swap(&mut start, &mut end);
            }
            if (start.y <= q.y && end.y > q.y) || (end.y <= q.y && start.y > q.y) {
                let x = start.x + (q.y - start.y) * (end.x - start.x) / (end.y - start.y);
                if x > q.x {
                    winding += if end.y > start.y { 1 } else { -1 };
                }
            }
        }
        _ => {
            let mut a = circular(&primitives[edge.primitive_index].shape).expect("validated curve");
            if edge.reversed {
                a = a.reversed();
            }
            // Split at exact vertical extrema into y-monotone circular
            // intervals. Half-open endpoint rule matches line crossings.
            let mut cuts = [0.0f64; 4];
            let mut n_cuts = 2;
            cuts[0] = 0.0;
            cuts[1] = 1.0;
            for angle in [PI / 2.0, 3.0 * PI / 2.0] {
                let distance = if a.sweep > 0.0 {
                    (angle - a.start).rem_euclid(TAU)
                } else {
                    (a.start - angle).rem_euclid(TAU)
                };
                let t = distance / a.sweep.abs();
                if t > 0.0 && t < 1.0 {
                    cuts[n_cuts] = t;
                    n_cuts += 1;
                }
            }
            cuts[..n_cuts].sort_by(f64::total_cmp);
            for interval in cuts[..n_cuts].windows(2) {
                let start = a.point(a.start + a.sweep * interval[0]);
                let end = a.point(a.start + a.sweep * interval[1]);
                if (start.y <= q.y && end.y > q.y) || (end.y <= q.y && start.y > q.y) {
                    let dy = q.y - a.center.y;
                    let dx = ((a.radius - dy) * (a.radius + dy)).max(0.0).sqrt();
                    let middle = a.start + a.sweep * (interval[0] + interval[1]) / 2.0;
                    let x = a.center.x + if middle.cos() >= 0.0 { dx } else { -dx };
                    if x > q.x {
                        winding += if end.y > start.y { 1 } else { -1 };
                    }
                }
            }
        }
    }
    winding
}

#[cfg(test)]
fn contour_contains(q: Point2, contour: &OutlineContour, primitives: &[OutlinePrimitive]) -> bool {
    contour
        .edges
        .iter()
        .map(|&e| edge_winding_contribution(q, e, primitives))
        .sum::<i32>()
        != 0
}

#[cfg(test)]
pub(crate) fn tests_ref_validate_quadratic(report: OutlineReport) -> OutlineReport {
    tests::validate_quadratic_reference(report)
}

#[cfg(test)]
mod tests;
