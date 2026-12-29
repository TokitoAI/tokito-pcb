//! Adapter from KiCad source records to the shared physical outline validator.

use crate::document::{CoordinateFrame, EngineeringData, Graphic};
pub use tokito_pcb_io::topology::*;

fn p(x: f64, y: f64) -> Point2 {
    Point2 { x, y }
}

fn transform(g: &Graphic, e: &EngineeringData, q: Option<Point2>) -> Option<Point2> {
    let q = q?;
    if !valid_point(q) {
        return None;
    }
    let q = match g.frame {
        CoordinateFrame::Board => q,
        CoordinateFrame::ComponentLocal { component_ordinal } => e
            .components
            .iter()
            .find(|c| c.source.ordinal == component_ordinal)?
            .source_board_pose
            .local_to_board(q)?,
    };
    valid_point(q).then_some(q)
}

pub(crate) fn from_engineering(engineering: &EngineeringData) -> OutlineReport {
    from_engineering_with_tolerance(engineering, JOIN_TOLERANCE_MM)
}

pub(crate) fn from_engineering_with_tolerance(
    engineering: &EngineeringData,
    tolerance_mm: f64,
) -> OutlineReport {
    let mut report = OutlineReport {
        primitives: Vec::new(),
        contours: Vec::new(),
        bounds: None,
        diagnostics: Vec::new(),
        join_tolerance_mm: tolerance_mm,
    };
    for pad in &engineering.pads {
        if pad.layers.iter().any(|layer| layer == "Edge.Cuts") {
            report.fail(
                OutlineDiagnosticCode::UnsupportedPrimitive,
                Some(&pad.source),
                "A pad on Edge.Cuts cannot be silently omitted from physical outline validation.",
            );
        }
    }
    for component in &engineering.components {
        for property in &component.properties {
            if property.layer.as_deref() == Some("Edge.Cuts") {
                report.fail(
                    OutlineDiagnosticCode::UnsupportedPrimitive,
                    Some(&property.source),
                    "A property on Edge.Cuts is not a supported physical boundary.",
                );
            }
        }
    }
    for zone in &engineering.zones {
        if zone.layers.iter().any(|layer| layer == "Edge.Cuts")
            || zone
                .boundary_polygons
                .iter()
                .chain(&zone.cached_fill_polygons)
                .any(|poly| poly.layer.as_deref() == Some("Edge.Cuts"))
        {
            report.fail(
                OutlineDiagnosticCode::UnsupportedPrimitive,
                Some(&zone.source),
                "A zone on Edge.Cuts is not a supported physical boundary.",
            );
        }
    }
    for graphic in engineering
        .graphics
        .iter()
        .filter(|g| g.layer.as_deref() == Some("Edge.Cuts"))
    {
        let start = transform(graphic, engineering, graphic.start_mm);
        let end = transform(graphic, engineering, graphic.end_mm);
        let shape = match graphic.kind.as_str() {
            "gr_line" | "fp_line" => start
                .zip(end)
                .map(|(start, end)| OutlineShape::Line { start, end }),
            "gr_arc" | "fp_arc" => start
                .zip(transform(graphic, engineering, graphic.mid_mm))
                .zip(end)
                .map(|((start, mid), end)| OutlineShape::Arc { start, mid, end }),
            "gr_circle" | "fp_circle" => transform(graphic, engineering, graphic.center_mm)
                .zip(end)
                .map(|(center, end)| OutlineShape::Circle {
                    center,
                    radius_mm: (center.x - end.x).hypot(center.y - end.y),
                }),
            "gr_rect" | "fp_rect" => {
                // Construct corners in the saved local frame, then transform
                // each corner. Rotated rectangles are not axis-aligned boxes.
                if let Some((a, b)) = graphic.start_mm.zip(graphic.end_mm) {
                    let corners = [a, p(b.x, a.y), b, p(a.x, b.y)];
                    let points = corners
                        .into_iter()
                        .map(|q| transform(graphic, engineering, Some(q)))
                        .collect::<Option<Vec<_>>>();
                    if let Some(points) = points {
                        for i in 0..4 {
                            report.primitives.push(OutlinePrimitive {
                                source: graphic.source.clone(),
                                shape: OutlineShape::Line {
                                    start: points[i],
                                    end: points[(i + 1) % 4],
                                },
                            });
                        }
                        continue;
                    }
                }
                None
            }
            "gr_poly" | "fp_poly" => {
                if let Some(poly) = &graphic.polygon
                    && poly.is_complete
                    && poly.points_mm.len() >= 3
                {
                    let points = poly
                        .points_mm
                        .iter()
                        .map(|q| transform(graphic, engineering, *q))
                        .collect::<Option<Vec<_>>>();
                    if let Some(mut points) = points {
                        if points.len() > 3 && points.first() == points.last() {
                            points.pop();
                        }
                        for i in 0..points.len() {
                            report.primitives.push(OutlinePrimitive {
                                source: graphic.source.clone(),
                                shape: OutlineShape::Line {
                                    start: points[i],
                                    end: points[(i + 1) % points.len()],
                                },
                            });
                        }
                        continue;
                    }
                }
                None
            }
            _ => {
                report.fail(OutlineDiagnosticCode::UnsupportedPrimitive,Some(&graphic.source),"Unsupported Edge.Cuts object remains in source inventory; outline cannot be certified.");
                continue;
            }
        };
        if let Some(shape) = shape {
            report.primitives.push(OutlinePrimitive {
                source: graphic.source.clone(),
                shape,
            });
        } else {
            report.fail(
                OutlineDiagnosticCode::InvalidSource,
                Some(&graphic.source),
                "Missing, malformed, unbounded or unsupported legacy outline coordinates/pose.",
            );
        }
    }
    validate(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn engineering(text: &str) -> EngineeringData {
        EngineeringData::from_source(&crate::parse_document(text.as_bytes()).unwrap())
    }
    #[test]
    fn saved_component_rectangle_uses_canonical_pose_without_second_flip() {
        let data = engineering(
            "(kicad_pcb (footprint x (layer B.Cu) (at 10 20 90) (fp_rect (start 0 0) (end 2 3) (stroke (width 9)) (layer Edge.Cuts))))",
        );
        let r = from_engineering(&data);
        assert!(r.is_valid(), "{:?}", r.diagnostics);
        assert_eq!(r.primitives.len(), 4);
        let b = r.bounds.unwrap();
        assert!(
            (b.min_x - 10.).abs() < 1e-12
                && (b.max_x - 13.).abs() < 1e-12
                && (b.min_y - 18.).abs() < 1e-12
                && (b.max_y - 20.).abs() < 1e-12
        );
        assert!(
            r.primitives
                .iter()
                .all(|primitive| primitive.source.component_ordinal.is_some())
        );
        assert!((r.contours[0].signed_area_mm2 - 6.).abs() < 1e-12);
    }
    #[test]
    fn unsupported_and_invalid_source_outline_never_validate_a_subset() {
        for fragment in [
            "(gr_curve (layer Edge.Cuts))",
            "(gr_arc (start 0 0) (end 1 0) (angle 90) (layer Edge.Cuts))",
            "(footprint x (at 0 0) (pad 1 smd circle (at 1 1) (size 1 1) (layers Edge.Cuts)))",
            "(footprint x (at 0 0) (property Reference R1 (layer Edge.Cuts)))",
            "(zone (layer Edge.Cuts))",
        ] {
            let data = engineering(&format!(
                "(kicad_pcb (gr_rect (start 0 0) (end 10 10) (layer Edge.Cuts)) {fragment})"
            ));
            let r = from_engineering(&data);
            assert!(!r.is_valid(), "{fragment}");
            assert!(r.diagnostics.iter().any(|d| d.source.is_some()));
        }
    }
    #[test]
    fn kicad_adapter_accepts_more_than_4096_primitives() {
        let mut circles = String::new();
        let side = 65usize; // 4,225 holes + 4 rect lines = 4,229 primitives > 4,096
        let w = side as f64 + 4.0;
        for row in 0..side {
            for col in 0..side {
                let cx = 2.5 + col as f64;
                let cy = 2.5 + row as f64;
                circles.push_str(&format!(
                    "(gr_circle (center {cx} {cy}) (end {} {cy}) (layer Edge.Cuts))",
                    cx + 0.15
                ));
            }
        }
        let data = engineering(&format!(
            "(kicad_pcb (gr_rect (start 0 0) (end {w} {w}) (layer Edge.Cuts)) {circles})"
        ));
        let r = from_engineering(&data);
        assert!(r.is_valid(), "{:?}", r.diagnostics);
        assert_eq!(r.primitives.len(), 4 + side * side);
        assert_eq!(r.contours.len(), 1 + side * side);
    }
}
