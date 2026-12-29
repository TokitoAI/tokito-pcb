//! Opt-in through holes for downstream mesh builders.
use crate::{EngineError, PhysicalBoardDocument, document::source_local_to_board, topology::*};

impl PhysicalBoardDocument {
    /// Build a checked physical outline with through vias, round pad holes and slots.
    ///
    /// Blind and micro vias do not span the slab. Imported drill offsets, intersecting
    /// contours and holes outside the board return an error. The saved outline
    /// and the 2D artwork are unchanged.
    pub fn drilled_outline(&self) -> Result<OutlineReport, EngineError> {
        if !self.outline.is_valid() {
            return Err(EngineError::new("drilling requires a valid board boundary"));
        }
        let mut report = OutlineReport {
            primitives: self.outline.primitives.clone(),
            contours: vec![],
            bounds: None,
            diagnostics: vec![],
            join_tolerance_mm: self.outline.join_tolerance_mm,
        };
        let initial = report.primitives.len();
        let mut holes = 0;
        let invalid = || EngineError::new("missing or invalid through-drill geometry");
        for via in &self.engineering.vias {
            if via.via_type.is_some() {
                continue;
            }
            if via.layers.len() != 2
                || !["F.Cu", "B.Cu"]
                    .iter()
                    .all(|layer| via.layers.iter().any(|s| s == layer))
            {
                return Err(EngineError::new("ambiguous through-via layer span"));
            }
            let center = via.source_pose.position_mm.ok_or_else(invalid)?;
            let radius_mm = via.drill_mm.filter(|d| *d > 0.).ok_or_else(invalid)? / 2.;
            report.primitives.push(OutlinePrimitive {
                source: via.source.clone(),
                shape: OutlineShape::Circle { center, radius_mm },
            });
            holes += 1;
        }
        for pad in &self.engineering.pads {
            let Some(drill) = &pad.drill else {
                if matches!(pad.pad_type.as_deref(), Some("thru_hole" | "np_thru_hole")) {
                    return Err(invalid());
                }
                continue;
            };
            if !matches!(pad.pad_type.as_deref(), Some("thru_hole" | "np_thru_hole")) {
                return Err(invalid());
            }
            let source = self
                .source_node(&pad.source)
                .and_then(|node| node.child("drill"));
            let mut center = pad.board_position_mm.ok_or_else(invalid)?;
            let pad_angle = pad.source_local_pose.effective_rotation_deg();
            if source.and_then(|node| node.child("offset")).is_some() {
                if self.tokito_document().is_none() {
                    return Err(EngineError::new("explicit drill offsets are unsupported"));
                }
                center = source_local_to_board(
                    drill.offset_mm.ok_or_else(invalid)?,
                    center,
                    pad_angle.ok_or_else(invalid)?,
                )
                .ok_or_else(invalid)?;
            }
            let (w, h) = match drill.shape.as_str() {
                "circle" => {
                    let d = drill.diameter_mm.ok_or_else(invalid)?;
                    (d, d)
                }
                "oval" => {
                    let p = drill.size_mm.ok_or_else(invalid)?;
                    (p.x, p.y)
                }
                _ => return Err(invalid()),
            };
            if !(w > 0. && h > 0.) {
                return Err(invalid());
            }
            let r = w.min(h) / 2.;
            let mut append = |shape| {
                report.primitives.push(OutlinePrimitive {
                    source: pad.source.clone(),
                    shape,
                })
            };
            if w == h {
                append(OutlineShape::Circle {
                    center,
                    radius_mm: r,
                });
            } else {
                let d = (w - h).abs() / 2.;
                let relative = match self
                    .tokito_document()
                    .and(source)
                    .and_then(|node| node.child("tokito_rotation"))
                {
                    Some(rotation) => {
                        crate::parse_number(rotation.value_at(1)).ok_or_else(invalid)?
                    }
                    None => 0.0,
                };
                let angle =
                    pad_angle.ok_or_else(invalid)? + relative + if h > w { 90. } else { 0. };
                let point = |x, y| {
                    source_local_to_board(Point2 { x, y }, center, angle).ok_or_else(invalid)
                };
                let (a, b, c, e) = (point(-d, -r)?, point(d, -r)?, point(d, r)?, point(-d, r)?);
                append(OutlineShape::Line { start: a, end: b });
                append(OutlineShape::Arc {
                    start: b,
                    mid: point(d + r, 0.)?,
                    end: c,
                });
                append(OutlineShape::Line { start: c, end: e });
                append(OutlineShape::Arc {
                    start: e,
                    mid: point(-d - r, 0.)?,
                    end: a,
                });
            }
            holes += 1;
        }
        let result = validate(report);
        if let Some(reason) = result.diagnostics.first() {
            return Err(EngineError::new(format!(
                "drilled outline: {:?}: {}",
                reason.code, reason.message
            )));
        }
        if !result.is_valid()
            || result.bounds != self.outline.bounds
            || result.contours.len() != self.outline.contours.len() + holes
            || result.contours.iter().any(|c| {
                c.role == ContourRole::Outer && c.edges.iter().any(|e| e.primitive_index >= initial)
            })
        {
            return Err(EngineError::new(
                "every through hole must form a distinct interior cutout",
            ));
        }
        Ok(result)
    }

    /// Select the drilled shell for subsequent GLB export. Apply any outline
    /// chaining settings first. Rebuilding the source outline discards the holes.
    pub fn with_through_drills(mut self) -> Result<Self, EngineError> {
        self.outline = self.drilled_outline()?;
        Ok(self)
    }
}

#[cfg(test)]
mod tests {
    use crate::*;
    fn board(items: &str) -> PhysicalBoardDocument {
        parse_board(
            format!(
                r#"(kicad_pcb (version 20240108) (general (thickness 1.6))
            (gr_rect (start 0 0)(end 20 12)(layer "Edge.Cuts")) {items})"#
            )
            .as_bytes(),
        )
        .unwrap()
    }
    #[test]
    fn through_holes_and_rotated_slots_are_cut_but_blind_vias_are_not() {
        let b = board(
            r#"(via (at 2 3)(size 1)(drill 0.4)(layers "F.Cu" "B.Cu"))
            (via blind (at 4 5)(size 1)(drill 0.4)(layers "F.Cu" "In1.Cu"))
            (footprint "Slot" (layer "F.Cu")(at 10 6)
              (pad "1" thru_hole oval (at 0 0 90)(size 4 2)(drill oval 3 1)(layers "*.Cu" "*.Mask")))"#,
        );
        let cut = b.with_through_drills().unwrap();
        assert_eq!(cut.outline().contours.len(), 3);
        let area: f64 = cut
            .outline()
            .contours
            .iter()
            .filter(|c| c.role == topology::ContourRole::Cutout)
            .map(|c| c.signed_area_mm2.abs())
            .sum();
        assert!((area - (2. + 0.29 * std::f64::consts::PI)).abs() < 1e-8);
        cut.export_glb(GlbExportOptions {
            allow_partial: true,
        })
        .unwrap();
    }
    #[test]
    fn imported_drill_offsets_remain_unsupported() {
        let b = board(
            r#"(footprint "P" (layer "F.Cu")(at 10 6)
            (pad "1" thru_hole circle (at 0 0)(size 3 3)(drill 1 (offset 0.25 0))(layers "*.Cu")))"#,
        );
        assert!(b.with_through_drills().is_err());
    }

    #[test]
    fn boundary_breakout_and_nested_holes_are_refused() {
        let via = |x, d| format!(r#"(via (at {x} 3)(size 3)(drill {d})(layers "F.Cu" "B.Cu"))"#);
        assert!(board(&via(0.1, 0.5)).drilled_outline().is_err());
        assert!(
            board(&(via(2., 1.) + &via(2., 0.5)))
                .drilled_outline()
                .is_err()
        );
    }
}
