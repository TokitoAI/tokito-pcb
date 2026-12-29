//! Planar artwork for assembly visualization, in the shell's coordinate frame.

use super::{EngineError, MM_TO_M, Mesh, PhysicalBoardDocument, mesh_from_vectors};
use crate::document::{CoordinateFrame, Pad, Point2, source_local_to_board};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI};

pub(super) struct Primitive {
    pub mesh: Mesh,
    pub material: Value,
}

#[derive(Clone, Copy)]
enum Side {
    Front,
    Back,
}

impl Side {
    const BOTH: [Self; 2] = [Self::Front, Self::Back];

    fn layers(self) -> (&'static str, &'static str, &'static str) {
        match self {
            Self::Front => ("F.Cu", "F.Mask", "F.SilkS"),
            Self::Back => ("B.Cu", "B.Mask", "B.SilkS"),
        }
    }

    fn normal(self) -> f32 {
        match self {
            Self::Front => 1.0,
            Self::Back => -1.0,
        }
    }
}

#[derive(Default)]
struct Faces {
    positions: Vec<f32>,
    normals: Vec<f32>,
}

struct Plane {
    origin: (f64, f64),
    y: f32,
    normal: f32,
}

impl Plane {
    fn new(origin: (f64, f64), thickness: f64, side: Side, offset_mm: f64) -> Self {
        let normal = side.normal();
        Self {
            origin,
            y: ((thickness / 2.0 + offset_mm) * MM_TO_M) as f32 * normal,
            normal,
        }
    }

    fn fan(&self, faces: &mut Faces, center: Point2, rim: &[Point2]) {
        let project = |point: Point2| {
            [
                ((point.x - self.origin.0) * MM_TO_M) as f32,
                self.y,
                ((self.origin.1 - point.y) * MM_TO_M) as f32,
            ]
        };
        let center = project(center);
        for (a, b) in rim.iter().zip(rim.iter().cycle().skip(1)) {
            let mut a = project(*a);
            let mut b = project(*b);
            let area = (a[2] as f64 - center[2] as f64) * (b[0] as f64 - center[0] as f64)
                - (a[0] as f64 - center[0] as f64) * (b[2] as f64 - center[2] as f64);
            if !area.is_finite() || area == 0.0 {
                continue;
            }
            if area.signum() != f64::from(self.normal) {
                std::mem::swap(&mut a, &mut b);
            }
            for vertex in [center, a, b] {
                faces.positions.extend(vertex);
                faces.normals.extend([0.0, self.normal, 0.0]);
            }
        }
    }

    fn stroke(&self, faces: &mut Faces, start: Point2, end: Point2, width: f64) {
        let (dx, dy) = (end.x - start.x, end.y - start.y);
        let length = dx.hypot(dy);
        if !length.is_finite() || length == 0.0 || !width.is_finite() || width <= 0.0 {
            return;
        }
        let center = Point2 {
            x: start.x + dx / 2.0,
            y: start.y + dy / 2.0,
        };
        self.rounded_box(
            faces,
            center,
            -dy.atan2(dx).to_degrees(),
            length + width,
            width,
            width / 2.0,
        );
    }

    fn rounded_box(
        &self,
        faces: &mut Faces,
        center: Point2,
        angle: f64,
        width: f64,
        height: f64,
        radius: f64,
    ) {
        let hx = width / 2.0;
        let hy = height / 2.0;
        let mut rim = Vec::new();
        for (corner, (sx, sy)) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
            .into_iter()
            .enumerate()
        {
            let steps = if radius == 0.0 { 0 } else { 8 };
            for step in 0..=steps {
                let offset = if steps == 0 {
                    0.0
                } else {
                    step as f64 / steps as f64
                };
                let t = (corner as f64 + offset) * FRAC_PI_2;
                let local = Point2 {
                    x: sx * (hx - radius) + radius * t.cos(),
                    y: sy * (hy - radius) + radius * t.sin(),
                };
                let Some(point) = source_local_to_board(local, center, angle) else {
                    return;
                };
                rim.push(point);
            }
        }
        self.fan(faces, center, &rim);
    }

    fn pad(&self, faces: &mut Faces, pad: &Pad) -> Option<()> {
        if pad.drill.is_some() || pad.custom_primitive_count != 0 {
            return None;
        }
        let center = pad.board_position_mm?;
        let angle = pad.source_local_pose.effective_rotation_deg()?;
        let size = pad.size_mm?;
        let shortest = size.x.min(size.y);
        if !size.x.is_finite() || !size.y.is_finite() || shortest <= 0.0 {
            return None;
        }
        let radius = match pad.shape.as_deref()? {
            "rect" => 0.0,
            "circle" if size.x == size.y => size.x / 2.0,
            "oval" => shortest / 2.0,
            "roundrect" => shortest * pad.roundrect_ratio.filter(|r| (0.0..=0.5).contains(r))?,
            _ => return None,
        };
        self.rounded_box(faces, center, angle, size.x, size.y, radius);
        Some(())
    }
}

pub(super) fn collect(
    board: &PhysicalBoardDocument,
    origin: (f64, f64),
    thickness: f64,
) -> Result<Vec<Primitive>, EngineError> {
    let data = board.engineering();
    let poses: BTreeMap<_, _> = data
        .components
        .iter()
        .map(|component| (component.source.ordinal, component.source_board_pose))
        .collect();
    let mut pads = Faces::default();
    let mut tracks = Faces::default();
    let mut silk = Faces::default();
    for side in Side::BOTH {
        let (copper, mask, silkscreen) = side.layers();
        // Separate visualization surfaces to avoid depth fighting at overlaps.
        let pad_plane = Plane::new(origin, thickness, side, 0.012);
        let track_plane = Plane::new(origin, thickness, side, 0.006);
        let silk_plane = Plane::new(origin, thickness, side, 0.009);
        for pad in &data.pads {
            let on_layer = |layer: &str, wildcard: &str| {
                pad.layers
                    .iter()
                    .any(|name| name.as_str() == layer || name.as_str() == wildcard)
            };
            if on_layer(copper, "*.Cu") && on_layer(mask, "*.Mask") {
                let _ = pad_plane.pad(&mut pads, pad);
            }
        }
        for track in &data.track_segments {
            if track.layer.as_deref() == Some(copper)
                && let (Some(start), Some(end), Some(width)) =
                    (track.start_mm, track.end_mm, track.width_mm)
            {
                track_plane.stroke(&mut tracks, start, end, width);
            }
        }
        for graphic in &data.graphics {
            if graphic.hidden || graphic.layer.as_deref() != Some(silkscreen) {
                continue;
            }
            let transform = |point| match &graphic.frame {
                CoordinateFrame::Board => Some(point),
                CoordinateFrame::ComponentLocal { component_ordinal } => {
                    poses.get(component_ordinal)?.local_to_board(point)
                }
            };
            let (Some(start), Some(end)) = (graphic.start_mm.or(graphic.center_mm), graphic.end_mm)
            else {
                continue;
            };
            let mut stroke = |start, end| {
                if let (Some(start), Some(end), Some(width)) =
                    (transform(start), transform(end), graphic.stroke_width_mm)
                {
                    silk_plane.stroke(&mut silk, start, end, width);
                }
            };
            match graphic.kind.as_str() {
                "gr_line" | "fp_line" => stroke(start, end),
                "gr_rect" | "fp_rect"
                    if !matches!(graphic.fill.as_deref(), Some("solid" | "yes")) =>
                {
                    let b = Point2 {
                        x: end.x,
                        y: start.y,
                    };
                    let d = Point2 {
                        x: start.x,
                        y: end.y,
                    };
                    for (a, b) in [(start, b), (b, end), (end, d), (d, start)] {
                        stroke(a, b);
                    }
                }
                "gr_circle" | "fp_circle"
                    if !matches!(graphic.fill.as_deref(), Some("solid" | "yes")) =>
                {
                    let radius = (end.x - start.x).hypot(end.y - start.y);
                    let point = |index| {
                        let angle = f64::from(index) * 2.0 * PI / 48.0;
                        Point2 {
                            x: start.x + radius * angle.cos(),
                            y: start.y + radius * angle.sin(),
                        }
                    };
                    for index in 0..48 {
                        stroke(point(index), point(index + 1));
                    }
                }
                _ => {}
            }
        }
    }
    [
        (
            pads,
            "Exposed pad metal",
            [0.69, 0.51, 0.23, 1.0],
            0.83,
            0.34,
        ),
        (
            tracks,
            "Mask-covered traces",
            [0.018, 0.115, 0.049, 1.0],
            0.0,
            0.64,
        ),
        (silk, "Silkscreen", [0.84, 0.87, 0.81, 1.0], 0.0, 0.78),
    ]
    .into_iter()
    .filter(|(faces, ..)| !faces.positions.is_empty())
    .map(|(faces, name, color, metallic, roughness)| {
        Ok(Primitive {
            mesh: mesh_from_vectors(faces.positions, faces.normals)?,
            material: json!({
                "name": name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": color,
                    "metallicFactor": metallic,
                    "roughnessFactor": roughness
                }
            }),
        })
    })
    .collect()
}
