use super::contacts::{circle_circle, line_circle, line_line};
use super::*;
use crate::io::board_shell::extrusion_tests::assert_closed;
fn source(index: usize) -> SourceLocator {
    SourceLocator {
        kind: "test".into(),
        ordinal: index,
        component_ordinal: None,
        source_uuid: None,
        source_path: vec![index],
    }
}
fn report(shapes: Vec<OutlineShape>) -> OutlineReport {
    validate_inner(OutlineReport {
        primitives: shapes
            .into_iter()
            .enumerate()
            .map(|(i, shape)| OutlinePrimitive {
                source: source(i),
                shape,
            })
            .collect(),
        contours: vec![],
        bounds: None,
        diagnostics: vec![],
        join_tolerance_mm: JOIN_TOLERANCE_MM,
    })
}
fn polygon(points: &[(f64, f64)]) -> Vec<OutlineShape> {
    (0..points.len())
        .map(|i| OutlineShape::Line {
            start: p(points[i].0, points[i].1),
            end: p(
                points[(i + 1) % points.len()].0,
                points[(i + 1) % points.len()].1,
            ),
        })
        .collect()
}
#[test]
fn shallow_arc_chord_does_not_erase_material() {
    let r = report(vec![
        OutlineShape::Arc {
            start: p(0., 0.),
            mid: p(5., 0.005),
            end: p(10., 0.),
        },
        OutlineShape::Line {
            start: p(10., 0.),
            end: p(0., 0.),
        },
    ]);
    assert_closed(&r);
}
fn polar(r: f64, t: f64) -> Point2 {
    p(r * t.cos(), r * t.sin())
}

#[test]
fn adjacent_arcs_share_exact_source_endpoint() {
    for parts in 3..=12 {
        let step = TAU / parts as f64;
        let at = |k: f64| polar(10., (k % parts as f64) * step);
        let shapes = (0..parts)
            .map(|i| {
                let t = i as f64;
                OutlineShape::Arc {
                    start: at(t),
                    mid: at(t + 0.5),
                    end: at(t + 1.),
                }
            })
            .collect();
        assert_closed(&report(shapes));
    }
}

#[test]
fn rounded_corner_ray_counts_saved_join_once() {
    for r in [0.5, 1., 2., 3., 5., 7., 10.] {
        let q = r / 2f64.sqrt();
        let mut shapes = polygon(&[(0., -20.), (30., -20.), (30., 0.), (30. - r, r), (0., r)]);
        shapes[2] = OutlineShape::Arc {
            start: p(30., 0.),
            mid: p(30. - r + q, q),
            end: p(30. - r, r),
        };
        shapes.push(OutlineShape::Circle {
            center: p(30. - r, 0.),
            radius_mm: 0.25,
        });
        assert_closed(&report(shapes.clone()));
        if let OutlineShape::Circle { center, .. } = shapes.last_mut().unwrap() {
            center.y = -0.25;
        }
        assert_closed(&report(shapes));
    }
}

#[test]
fn close_hole_inside_curved_boundary() {
    for (radius, gap) in [
        (0.002, 0.001),
        (1., 0.001),
        (1., 0.003),
        (1., 0.005),
        (1., 0.007),
        (1., 0.009),
    ] {
        let n = crate::io::board_shell::curve_segments(10., TAU, JOIN_TOLERANCE_MM).unwrap();
        assert_closed(&report(vec![
            OutlineShape::Circle {
                center: p(0., 0.),
                radius_mm: 10.,
            },
            OutlineShape::Circle {
                center: polar(10. - radius - gap, PI / n as f64),
                radius_mm: radius,
            },
        ]));
    }
}

#[test]
fn narrow_curved_slit_has_no_crossed_chords() {
    let arc = |r, a: f64, b: f64| OutlineShape::Arc {
        start: polar(r, a),
        mid: polar(r, (a + b) / 2.),
        end: polar(r, b),
    };
    let line = |a, b, t| OutlineShape::Line {
        start: polar(a, t),
        end: polar(b, t),
    };
    let r = report(vec![
        arc(30., 0., 1.8),
        line(30., 10., 1.8),
        arc(10., 1.8, 0.),
        line(10., 19.999, 0.),
        arc(19.999, 0., 1.5),
        line(19.999, 20.001, 1.5),
        arc(20.001, 1.5, 0.6),
        arc(20.001, 0.6, 0.),
        line(20.001, 30., 0.),
    ]);
    assert_closed(&r);
    let tri = crate::io::board_shell::triangulate(
        &crate::io::board_shell::polygonize_outline(&r).unwrap(),
        &r,
    )
    .unwrap();
    for t in [0.1, 0.3, 0.8, 1.3] {
        let q = polar(20., t);
        assert!(
            !tri.triangles.chunks_exact(3).any(|face| (0..3).all(|k| {
                let [x, y] = tri.points[face[k] as usize];
                let [u, v] = tri.points[face[(k + 1) % 3] as usize];
                (u - x) * (q.y - y) >= (v - y) * (q.x - x)
            })),
            "cap covers slit at {t}"
        );
    }
}

#[test]
fn packed_notch_cannot_overlap() {
    let r = report(polygon(&[
        (0., 0.),
        (900., 0.),
        (900., 900.),
        (853., 900.),
        (846., 880.),
        (840., 850.),
        (830., 800.),
        (830.59999, 803.),
        (840.59999, 853.),
        (845.99999, 880.),
        (846., 900.),
        (0., 900.),
    ]));
    assert!(r.is_valid(), "{:?}", r.diagnostics);
    let err = crate::io::board_shell::board_shell(&r, 1.6).unwrap_err();
    assert!(err.to_string().contains("f32"), "{err}");
}

#[test]
fn ray_through_a_saved_gap_crosses_the_local_join() {
    let mut shapes = polygon(&[(0., 0.), (20., 0.), (20., 10.), (20., 20.), (0., 20.)]);
    if let OutlineShape::Line { start, .. } = &mut shapes[2] {
        start.y += 5e-7;
    }
    shapes.push(OutlineShape::Circle {
        center: p(10., 9. + 2.5e-7),
        radius_mm: 1.,
    });
    assert_closed(&report(shapes));
}

#[test]
fn radial_bounds_cover_displaced_children() {
    let circle = |x, r| {
        let shape = OutlineShape::Circle {
            center: p(x, 0.),
            radius_mm: r,
        };
        OrientedBox::new(&shape, shape_aabb(&shape), 0.)
    };
    let band = RadialBand::enclose(&[(circle(0., 10.), 0), (circle(3., 8.), 1)]);
    assert!(band.overlaps(circle(0., 5.).band));
    assert!(band.overlaps(circle(0., 11.).band));
}

fn comb(n: usize, rounded: bool) -> Vec<OutlineShape> {
    let mut points = vec![(0., 0.), (2. * n as f64, 0.)];
    for i in (0..n).rev() {
        let x = 2. * i as f64;
        points.extend([(x + 2., 10.), (x + 1., 10.), (x + 1., 2.), (x, 2.)]);
    }
    let mut shapes = polygon(&points);
    for i in 0..n {
        let x = 2. * (n - 1 - i) as f64;
        let edge = &mut shapes[4 * i + 2];
        if rounded {
            *edge = OutlineShape::Arc {
                start: p(x + 2., 10.),
                mid: p(x + 1.5, 10.5),
                end: p(x + 1., 10.),
            };
        } else if let OutlineShape::Line { start, .. } = edge {
            start.y += 2e-7;
        }
        shapes.push(OutlineShape::Circle {
            center: p(x + 1.5, 5.),
            radius_mm: 0.2,
        });
    }
    shapes
}

fn slot_stack(n: usize, kind: &str) -> Vec<OutlineShape> {
    let mut shapes = polygon(&[(-300., -300.), (300., -300.), (300., 300.), (-300., 300.)]);
    for i in 0..n {
        let offset = i as f64 * 0.03;
        let r = 100. + offset;
        if kind == "U" {
            let b = r - 0.01;
            shapes.extend(polygon(&[
                (-r, r),
                (-r, -r),
                (r, -r),
                (r, r),
                (b, r),
                (b, -b),
                (-b, -b),
                (-b, r),
            ]));
            continue;
        }
        let (r, y, a, b) = if kind == "C" {
            (r, 0., 0.3, TAU - 0.3)
        } else {
            (100., offset, PI / 4., 3. * PI / 4.)
        };
        let at = |r, t| add(polar(r, t), p(0., y));
        let arc = |r, a: f64, b: f64| OutlineShape::Arc {
            start: at(r, a),
            mid: at(r, (a + b) / 2.),
            end: at(r, b),
        };
        shapes.extend([
            arc(r, a, b),
            OutlineShape::Line {
                start: at(r, b),
                end: at(r + 0.01, b),
            },
            arc(r + 0.01, b, a),
            OutlineShape::Line {
                start: at(r + 0.01, a),
                end: at(r, a),
            },
        ]);
    }
    shapes
}

#[test]
fn semicircle_pruning_preserves_crossings_and_tangencies() {
    let arc = |x: f64, y: f64, r: f64| OutlineShape::Arc {
        start: p(x - r.abs(), y),
        mid: p(x, y + r),
        end: p(x + r.abs(), y),
    };
    let bounds = |shape: &OutlineShape| OrientedBox::new(shape, shape_aabb(shape), 5e-6);
    let a = arc(0., 0., 1000.);
    for b in [
        arc(0., 0., 1000.),
        arc(0., 1., -1000.),
        arc(0.01, 1., 1000.),
        arc(0., 1., 999.99),
        OutlineShape::Line {
            start: p(1000., -1.),
            end: p(1000., 1.),
        },
        OutlineShape::Line {
            start: p(999.999, 1.),
            end: p(999.999, 2.),
        },
    ] {
        let hit = contacts(&a, &b);
        assert!(hit.overlap || !hit.points.is_empty(), "{b:?}");
        assert!(bounds(&a).intersects(bounds(&b)), "{b:?}");
        assert!(bounds(&b).intersects(bounds(&a)), "{b:?}");
    }
}

#[test]
fn tight_semicircle_stack_prunes_contacts() {
    let r = 1000.;
    let mut previous = None;
    for n in [128, 256, 512, 1024] {
        let mut shapes = polygon(&[
            (-1100., -100.),
            (1100., -100.),
            (1100., 1100.),
            (-1100., 1100.),
        ]);
        for i in 0..n {
            let y = i as f64 * 0.00003;
            let z = y + 0.00001;
            shapes.extend([
                OutlineShape::Arc {
                    start: p(-r, y),
                    mid: p(0., y + r),
                    end: p(r, y),
                },
                OutlineShape::Line {
                    start: p(r, y),
                    end: p(r, z),
                },
                OutlineShape::Arc {
                    start: p(r, z),
                    mid: p(0., z + r),
                    end: p(-r, z),
                },
                OutlineShape::Line {
                    start: p(-r, z),
                    end: p(-r, y),
                },
            ]);
        }
        let (report, c) = report_with_counts(shapes);
        assert!(report.is_valid(), "{:?}", report.diagnostics.first());
        eprintln!("tight stack {n}: {c:?}");
        if let Some((boxes, candidates)) = previous {
            assert!(
                c.contact_boxes <= 3 * boxes && c.contact_candidates <= 3 * candidates,
                "{n}: {c:?}"
            );
        }
        previous = Some((c.contact_boxes, c.contact_candidates));
    }
}

#[test]
fn combs_and_slots_scale_by_counted_work() {
    let mut failures = Vec::new();
    for kind in ["round", "gap", "C", "U", "stack"] {
        let mut prev = None;
        for n in [256, 512, 1024] {
            let shapes = match kind {
                "round" | "gap" => comb(n, kind == "round"),
                _ => slot_stack(n, kind),
            };
            let (r, c) = report_with_counts(shapes);
            assert!(r.is_valid(), "{kind} {:?}", r.diagnostics.first());
            eprintln!("{kind} {n} {c:?}");
            let work = [c.containment_work, c.contact_boxes];
            if let Some(old) = prev {
                for (new, old) in work.into_iter().zip(old) {
                    if new > 3 * old {
                        failures.push((kind, n, old, new));
                    }
                }
            }
            prev = Some(work);
        }
    }
    assert!(failures.is_empty(), "{failures:?}");
}

#[test]
fn bow_tie_is_not_a_physical_board() {
    let r = report(polygon(&[(0., 0.), (10., 10.), (0., 10.), (10., 0.)]));
    assert!(!r.is_valid());
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code == OutlineDiagnosticCode::Intersection)
    );
}
#[test]
fn rectangle_and_hole_have_physical_bounds() {
    let mut shapes = polygon(&[(0., 0.), (10., 0.), (10., 8.), (0., 8.)]);
    shapes.push(OutlineShape::Circle {
        center: p(5., 4.),
        radius_mm: 1.,
    });
    let r = report(shapes);
    assert!(r.is_valid(), "{:?}", r.diagnostics);
    assert_eq!(r.contours.len(), 2);
    assert_eq!(r.contours[1].role, ContourRole::Cutout);
    assert_eq!(
        r.bounds,
        Some(OutlineBounds {
            min_x: 0.,
            min_y: 0.,
            max_x: 10.,
            max_y: 8.
        })
    );
    assert_eq!(r.contours[0].signed_area_mm2, 80.);
}
#[test]
fn chaining_comparison_keeps_strict_refusal_and_reports_ambiguity() {
    let r = report(vec![
        OutlineShape::Line {
            start: p(0., 0.),
            end: p(1., 0.),
        },
        OutlineShape::Line {
            start: p(1.005, 0.),
            end: p(0.005, 0.),
        },
    ]);
    assert!(!r.is_valid());
    let tight = r.compare_chaining(0.001).unwrap();
    assert_eq!(tight["allEndpointsHaveUniqueMatch"], false);
    let standard = r.compare_chaining(0.01).unwrap();
    assert_eq!(standard["allEndpointsHaveUniqueMatch"], true);
    assert_eq!(standard["strictOutlineValid"], false);
    assert_eq!(standard["physicalOutlineValidated"], false);
    assert_eq!(standard["sourceCoordinatesChanged"], false);
    assert!(r.compare_chaining(f64::NAN).is_err());
    assert!(r.compare_chaining(1.).is_err());
    let ambiguous = report(vec![
        OutlineShape::Line {
            start: p(0., 0.),
            end: p(1., 0.),
        },
        OutlineShape::Line {
            start: p(1.005, 0.),
            end: p(0.005, 0.),
        },
        OutlineShape::Line {
            start: p(1.006, 0.),
            end: p(0.006, 0.),
        },
    ]);
    let c = ambiguous.compare_chaining(0.01).unwrap();
    assert_eq!(c["allEndpointsHaveUniqueMatch"], false);
    assert!(!c["ambiguousEndpoints"].as_array().unwrap().is_empty());
}
#[test]
fn open_endpoint_diagnostic_measures_gap_without_repairing_source() {
    let shapes = vec![
        OutlineShape::Line {
            start: p(0., 0.),
            end: p(10., 0.),
        },
        OutlineShape::Line {
            start: p(10.0002, 0.),
            end: p(10., 8.),
        },
        OutlineShape::Line {
            start: p(10., 8.),
            end: p(0., 8.),
        },
        OutlineShape::Line {
            start: p(0., 8.),
            end: p(0., 0.),
        },
    ];
    let r = report(shapes.clone());
    assert!(!r.is_valid());
    let gaps: Vec<_> = r
        .diagnostics
        .iter()
        .filter(|d| d.code == OutlineDiagnosticCode::OpenContour)
        .collect();
    assert_eq!(gaps.len(), 2);
    assert!(
        gaps.iter()
            .all(|d| d.message.contains("0.000200000 mm away"))
    );
    assert!(
        gaps.iter()
            .all(|d| d.message.contains("Source coordinates were not changed"))
    );
    assert_eq!(
        r.primitives
            .iter()
            .map(|p| p.shape.clone())
            .collect::<Vec<_>>(),
        shapes
    );
}
#[test]
fn complementary_arcs_form_a_circle() {
    let r = report(vec![
        OutlineShape::Arc {
            start: p(-2., 0.),
            mid: p(0., -2.),
            end: p(2., 0.),
        },
        OutlineShape::Arc {
            start: p(2., 0.),
            mid: p(0., 2.),
            end: p(-2., 0.),
        },
    ]);
    assert!(r.is_valid(), "{:?}", r.diagnostics);
    assert!((r.contours[0].signed_area_mm2 - 4. * PI).abs() < 1e-10);
}
#[test]
fn duplicate_arc_and_line_overlap_fail() {
    let a = OutlineShape::Arc {
        start: p(-2., 0.),
        mid: p(0., -2.),
        end: p(2., 0.),
    };
    assert!(!report(vec![a.clone(), a]).is_valid());
    let r = line_line(p(0., 0.), p(10., 0.), p(2., 0.), p(8., 0.));
    assert!(r.overlap);
}
#[test]
fn translated_arc_keeps_small_radius() {
    let a = arc_data(p(100000., 100002.), p(100002., 100000.), p(100000., 99998.)).unwrap();
    assert!((a.radius - 2.).abs() < 1e-10);
    assert_eq!(a.center, p(100000., 100000.));
}
#[test]
fn disconnected_and_nested_contours_fail() {
    let c = |center, radius_mm| OutlineShape::Circle { center, radius_mm };
    assert!(!report(vec![c(p(0., 0.), 2.), c(p(10., 0.), 2.)]).is_valid());
    let r = report(vec![c(p(0., 0.), 8.), c(p(0., 0.), 4.), c(p(0., 0.), 1.)]);
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code == OutlineDiagnosticCode::NestedIsland)
    );
}
#[test]
fn tangent_hole_and_crossing_curves_fail() {
    assert!(
        !report(vec![
            OutlineShape::Circle {
                center: p(0., 0.),
                radius_mm: 5.
            },
            OutlineShape::Circle {
                center: p(4., 0.),
                radius_mm: 1.
            }
        ])
        .is_valid()
    );
    assert!(
        !report(vec![
            OutlineShape::Circle {
                center: p(0., 0.),
                radius_mm: 3.
            },
            OutlineShape::Circle {
                center: p(3., 0.),
                radius_mm: 3.
            }
        ])
        .is_valid()
    );
}
#[test]
fn arc_and_line_contacts_are_analytic() {
    let a = arc_data(p(-2., 0.), p(0., 2.), p(2., 0.)).unwrap();
    let hits = line_circle(p(-3., 1.), p(3., 1.), a);
    assert_eq!(hits.points.len(), 2);
    for q in hits.points {
        assert!((q.x.abs() - 3f64.sqrt()).abs() < 1e-12);
    }
}
#[test]
fn zero_and_unbounded_primitives_fail() {
    assert!(
        !report(vec![OutlineShape::Line {
            start: p(0., 0.),
            end: p(0., 0.)
        }])
        .is_valid()
    );
    assert!(
        !report(vec![OutlineShape::Circle {
            center: p(1e7, 0.),
            radius_mm: 1.
        }])
        .is_valid()
    );
}

#[test]
fn tiny_translated_contour_keeps_physical_area() {
    let origin = 100000.0;
    let side = 0.001;
    let r = report(polygon(&[
        (origin, origin),
        (origin + side, origin),
        (origin + side, origin + side),
        (origin, origin + side),
    ]));
    assert!(r.is_valid(), "{:?}", r.diagnostics);
    let actual_side = (origin + side) - origin;
    assert!(
        (r.contours[0].signed_area_mm2 - actual_side * actual_side).abs() < 1e-14,
        "{}",
        r.contours[0].signed_area_mm2
    );
}

#[test]
fn sub_join_tolerance_overlap_is_still_overlap() {
    let contact = line_line(
        p(0., 0.),
        p(1., 0.),
        p(1. - JOIN_TOLERANCE_MM / 2., 0.),
        p(2., 0.),
    );
    assert!(
        contact.overlap,
        "A join tolerance cannot authorize positive length overlap"
    );
    let a = ArcData {
        center: p(0., 0.),
        radius: 1.,
        start: 0.,
        sweep: PI,
    };
    let b = ArcData {
        center: p(0., 0.),
        radius: 1.,
        start: PI - JOIN_TOLERANCE_MM / 2.,
        sweep: PI,
    };
    assert!(
        circle_circle(a, b).overlap,
        "Angular overlap cannot be hidden by join tolerance"
    );
}

#[test]
fn curved_contour_ray_through_join_vertex_keeps_winding() {
    let r = report(vec![
        OutlineShape::Arc {
            start: p(-2., 0.),
            mid: p(0., -2.),
            end: p(2., 0.),
        },
        OutlineShape::Arc {
            start: p(2., 0.),
            mid: p(0., 2.),
            end: p(-2., 0.),
        },
    ]);
    assert!(r.is_valid());
    assert!(contour_contains(p(0., 0.), &r.contours[0], &r.primitives));
    assert!(!contour_contains(p(3., 0.), &r.contours[0], &r.primitives));
}

#[test]
fn large_open_primitive_set_diagnoses_without_work_budget_refusal() {
    let shapes = (0..1100)
        .map(|i| OutlineShape::Line {
            start: p(f64::from(i) * 2., 0.),
            end: p(f64::from(i) * 2. + 1., 0.),
        })
        .collect();
    let r = report(shapes);
    assert!(!r.is_valid());
    assert!(
        !r.diagnostics
            .iter()
            .any(|d| d.code == OutlineDiagnosticCode::WorkBudgetExceeded)
    );
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code == OutlineDiagnosticCode::OpenContour)
    );
    assert!(r.diagnostics.len() <= MAX_DIAGNOSTICS + 1);
}

#[test]
fn shallow_arc_area_does_not_cancel_sine() {
    let shape = OutlineShape::Arc {
        start: p(0., 0.),
        mid: p(0.5, 1e-6),
        end: p(1., 0.),
    };
    let a = circular(&shape).unwrap();
    let expected = a.radius * a.radius * a.sweep.powi(3) / 12.;
    let area = signed_area(&shape, false, p(0., 0.));
    assert!((area - expected).abs() < 1e-16, "{area} != {expected}");
}

// =========================================================================
// Reference O(n^2) topology validator (old algorithm, without limits)
// kept in test code for differential verification and before/after timing.
// =========================================================================
pub(crate) fn validate_quadratic_reference(mut report: OutlineReport) -> OutlineReport {
    if report.primitives.is_empty() {
        report.fail(
            OutlineDiagnosticCode::MissingOutline,
            None,
            "No physical Edge.Cuts primitives found.",
        );
        report.discard_invalid_geometry();
        return report;
    }
    if !report.diagnostics.is_empty() {
        report.discard_invalid_geometry();
        return report;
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
        report.discard_invalid_geometry();
        return report;
    }
    let mut endpoints_list = Vec::new();
    for (index, primitive) in report.primitives.iter().enumerate() {
        if let Some((a, b)) = endpoints(&primitive.shape) {
            endpoints_list.push((index, false, a));
            endpoints_list.push((index, true, b));
        }
    }
    let mut neighbours = vec![Vec::new(); endpoints_list.len()];
    let mut nearest = vec![None::<(f64, usize)>; endpoints_list.len()];
    for i in 0..endpoints_list.len() {
        for j in i + 1..endpoints_list.len() {
            let gap = distance(endpoints_list[i].2, endpoints_list[j].2);
            if endpoints_list[i].0 != endpoints_list[j].0 {
                if nearest[i].is_none_or(|(best, _)| gap < best) {
                    nearest[i] = Some((gap, j));
                }
                if nearest[j].is_none_or(|(best, _)| gap < best) {
                    nearest[j] = Some((gap, i));
                }
            }
            if gap <= report.join_tolerance_mm {
                neighbours[i].push(j);
                neighbours[j].push(i);
            }
        }
    }
    for (i, peers) in neighbours.iter().enumerate() {
        let source = report.primitives[endpoints_list[i].0].source.clone();
        if peers.is_empty() {
            let point = endpoints_list[i].2;
            let nearest_detail = nearest[i]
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
        } else if peers.len() > 1 {
            report.fail(
                OutlineDiagnosticCode::Branch,
                Some(&source),
                "An outline endpoint has multiple possible joins; no transitive welding performed.",
            );
        }
    }
    if !report.diagnostics.is_empty() {
        report.discard_invalid_geometry();
        return report;
    }
    let mut joins = vec![None; report.primitives.len() * 2];
    for (i, (edge, end, _)) in endpoints_list.iter().enumerate() {
        let (other, other_end, _) = endpoints_list[neighbours[i][0]];
        joins[edge * 2 + usize::from(*end)] = Some((other, other_end));
    }
    for i in 0..report.primitives.len() {
        for j in i + 1..report.primitives.len() {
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
        report.discard_invalid_geometry();
        return report;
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
                report.discard_invalid_geometry();
                return report;
            }
        }
        let area_origin = sample_point(&report.primitives[edges[0].primitive_index].shape);
        let area = edges
            .iter()
            .map(|edge| {
                signed_area(
                    &report.primitives[edge.primitive_index].shape,
                    edge.reversed,
                    area_origin,
                )
            })
            .sum::<f64>();
        if !area.is_finite() || area.abs() <= JOIN_TOLERANCE_MM * JOIN_TOLERANCE_MM {
            report.fail(
                OutlineDiagnosticCode::DegeneratePrimitive,
                None,
                "Contour has zero or unstable enclosed area.",
            );
            report.discard_invalid_geometry();
            return report;
        }
        report.contours.push(OutlineContour {
            edges,
            role: ContourRole::Outer,
            signed_area_mm2: area,
        });
    }
    let mut depths = Vec::new();
    for i in 0..report.contours.len() {
        let edge = report.contours[i].edges[0];
        let q = sample_point(&report.primitives[edge.primitive_index].shape);
        let mut depth = 0;
        for j in 0..report.contours.len() {
            if i != j && contour_contains(q, &report.contours[j], &report.primitives) {
                depth += 1;
            }
        }
        depths.push(depth);
    }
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
        report.discard_invalid_geometry();
        return report;
    }
    for (contour, depth) in report.contours.iter_mut().zip(depths) {
        contour.role = if depth == 0 {
            ContourRole::Outer
        } else {
            ContourRole::Cutout
        };
    }
    let mut bounds = None;
    for primitive in &report.primitives {
        let b = shape_aabb(&primitive.shape);
        let acc = bounds.get_or_insert(OutlineBounds {
            min_x: b.min_x,
            min_y: b.min_y,
            max_x: b.max_x,
            max_y: b.max_y,
        });
        acc.min_x = acc.min_x.min(b.min_x);
        acc.min_y = acc.min_y.min(b.min_y);
        acc.max_x = acc.max_x.max(b.max_x);
        acc.max_y = acc.max_y.max(b.max_y);
    }
    report.bounds = bounds;
    report
}

fn compare_chaining_quadratic(rep: &OutlineReport, tolerance_mm: f64) -> serde_json::Value {
    let mut points = Vec::new();
    for (primitive, item) in rep.primitives.iter().enumerate() {
        if let Some((start, end)) = endpoints(&item.shape) {
            points.push((primitive, false, start));
            points.push((primitive, true, end));
        }
    }
    let mut peers = vec![Vec::new(); points.len()];
    for i in 0..points.len() {
        for j in i + 1..points.len() {
            if points[i].0 != points[j].0 && distance(points[i].2, points[j].2) <= tolerance_mm {
                peers[i].push(j);
                peers[j].push(i);
            }
        }
    }
    let mut joins = Vec::new();
    let mut missing = Vec::new();
    let mut ambiguous = Vec::new();
    for (i, candidates) in peers.iter().enumerate() {
        let endpoint = serde_json::json!({"primitiveIndex":points[i].0,"endpoint":if points[i].1 {"end"} else {"start"}});
        if candidates.is_empty() {
            missing.push(endpoint);
        } else if candidates.len() != 1 {
            ambiguous.push(endpoint);
        } else {
            let j = candidates[0];
            if i < j && peers[j].len() == 1 {
                joins.push(serde_json::json!({"a":endpoint,"b":{"primitiveIndex":points[j].0,"endpoint":if points[j].1 {"end"} else {"start"}},"gapMm":distance(points[i].2,points[j].2)}));
            }
        }
    }
    serde_json::json!({
        "uniqueJoinCandidates": joins,
        "unmatchedEndpoints": missing,
        "ambiguousEndpoints": ambiguous,
        "allEndpointsHaveUniqueMatch": !points.is_empty() && missing.is_empty() && ambiguous.is_empty()
    })
}

fn slot_shapes(cx: f64, cy: f64, half_straight: f64, radius: f64, angle: f64) -> Vec<OutlineShape> {
    let (ca, sa) = (angle.cos(), angle.sin());
    let rot = |lx: f64, ly: f64| p(cx + lx * ca - ly * sa, cy + lx * sa + ly * ca);
    let a = rot(-half_straight, -radius);
    let b = rot(half_straight, -radius);
    let m_right = rot(half_straight + radius, 0.0);
    let c = rot(half_straight, radius);
    let d = rot(-half_straight, radius);
    let m_left = rot(-half_straight - radius, 0.0);
    vec![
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
}

fn assert_reports_match(shapes: Vec<OutlineShape>, label: &str) {
    let make = |s: Vec<OutlineShape>| OutlineReport {
        primitives: s
            .into_iter()
            .enumerate()
            .map(|(i, shape)| OutlinePrimitive {
                source: source(i),
                shape,
            })
            .collect(),
        contours: Vec::new(),
        bounds: None,
        diagnostics: Vec::new(),
        join_tolerance_mm: JOIN_TOLERANCE_MM,
    };
    let fast = validate(make(shapes.clone()));
    let slow = validate_quadratic_reference(make(shapes));
    assert_eq!(
        fast.is_valid(),
        slow.is_valid(),
        "{label}: validity mismatch"
    );
    assert_eq!(
        fast.diagnostics, slow.diagnostics,
        "{label}: diagnostics mismatch"
    );
    assert_eq!(fast.bounds, slow.bounds, "{label}: bounds mismatch");
    assert_eq!(
        fast.contours.len(),
        slow.contours.len(),
        "{label}: contour count mismatch"
    );
    for (fc, sc) in fast.contours.iter().zip(&slow.contours) {
        assert_eq!(fc.role, sc.role, "{label}: role mismatch");
        assert_eq!(fc.edges, sc.edges, "{label}: edges mismatch");
        assert!(
            (fc.signed_area_mm2 - sc.signed_area_mm2).abs() < 1e-12,
            "{label}: area mismatch"
        );
    }
    for tol in [0.001, 0.01, 0.1] {
        let fast_c = fast.compare_chaining(tol).unwrap();
        let slow_c = compare_chaining_quadratic(&slow, tol);
        for key in [
            "uniqueJoinCandidates",
            "unmatchedEndpoints",
            "ambiguousEndpoints",
            "allEndpointsHaveUniqueMatch",
        ] {
            assert_eq!(fast_c[key], slow_c[key], "{label} tol={tol} key={key}");
        }
    }
}

#[test]
fn differential_randomized_topology_matches_quadratic_reference() {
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
    let mut rng = Rng(0x5eed_cafe_1234_5678);

    for case in 0..120 {
        let mut shapes = Vec::new();
        let w = 40.0 + rng.next_f64() * 60.0;
        let h = 40.0 + rng.next_f64() * 60.0;
        // Alternate outer shapes: rectangle, collinear-subdivided polygon, concave notch, many-sided polygon (>32 edges).
        match case % 4 {
            0 => shapes.extend(polygon(&[(0., 0.), (w, 0.), (w, h), (0., h)])),
            1 => {
                // Subdivided outer edges (collinear vertices).
                let mut pts = Vec::new();
                for k in 0..5 {
                    pts.push((w * k as f64 / 5.0, 0.0));
                }
                for k in 0..5 {
                    pts.push((w, h * k as f64 / 5.0));
                }
                for k in 0..5 {
                    pts.push((w * (5 - k) as f64 / 5.0, h));
                }
                for k in 0..5 {
                    pts.push((0.0, h * (5 - k) as f64 / 5.0));
                }
                shapes.extend(polygon(&pts));
            }
            2 => {
                // Concave L-notch outer.
                shapes.extend(polygon(&[
                    (0., 0.),
                    (w, 0.),
                    (w, h * 0.4),
                    (w * 0.6, h * 0.4),
                    (w * 0.6, h),
                    (0., h),
                ]));
            }
            _ => {
                // 48-edge regular polygon (> EDGE_BVH_THRESHOLD) to exercise indexed contour_contains.
                let cx = w * 0.5;
                let cy = h * 0.5;
                let r = w.min(h) * 0.48;
                let pts: Vec<_> = (0..48)
                    .map(|k| {
                        let a = TAU * k as f64 / 48.0;
                        (cx + r * a.cos(), cy + r * a.sin())
                    })
                    .collect();
                shapes.extend(polygon(&pts));
            }
        }

        // Add 5..25 random holes/slots/cutouts; ~40% of cases intentionally trigger invalid conditions.
        let hole_count = 5 + (rng.next_u64() as usize % 20);
        for h_idx in 0..hole_count {
            let cx = 2.0 + rng.next_f64() * (w - 4.0);
            let cy = 2.0 + rng.next_f64() * (h - 4.0);
            let r = 0.2 + rng.next_f64() * 2.5;
            match h_idx % 3 {
                0 => shapes.push(OutlineShape::Circle {
                    center: p(cx, cy),
                    radius_mm: r,
                }),
                1 => shapes.extend(polygon(&[
                    (cx - r, cy - r * 0.6),
                    (cx + r, cy - r * 0.6),
                    (cx + r, cy + r * 0.6),
                    (cx - r, cy + r * 0.6),
                ])),
                _ => shapes.extend(slot_shapes(cx, cy, r * 0.8, r * 0.4, rng.next_f64() * PI)),
            }
        }

        // Inject specific invalid defects on selected cases.
        match case % 12 {
            3 => {
                // Open contour gap
                if let Some(OutlineShape::Line { end, .. }) = shapes.get_mut(0) {
                    end.x += 0.005;
                }
            }
            5 => {
                // Hole outside board
                shapes.push(OutlineShape::Circle {
                    center: p(w + 10.0, h + 10.0),
                    radius_mm: 1.0,
                });
            }
            7 => {
                // Nested island inside cutout
                shapes.push(OutlineShape::Circle {
                    center: p(w * 0.25, h * 0.25),
                    radius_mm: 3.0,
                });
                shapes.push(OutlineShape::Circle {
                    center: p(w * 0.25, h * 0.25),
                    radius_mm: 1.0,
                });
            }
            9 => {
                // Touching holes (tangent)
                shapes.push(OutlineShape::Circle {
                    center: p(10.0, 10.0),
                    radius_mm: 1.0,
                });
                shapes.push(OutlineShape::Circle {
                    center: p(12.0, 10.0),
                    radius_mm: 1.0,
                });
            }
            11 => {
                // Self-crossing bow-tie cutout
                shapes.extend(polygon(&[(5., 5.), (8., 8.), (5., 8.), (8., 5.)]));
            }
            _ => {}
        }

        assert_reports_match(shapes, &format!("random case {case}"));
    }
}

#[test]
fn nearly_touching_holes_slots_collinear_and_tiny_features_match_reference() {
    // Nearly touching holes: 2e-6 mm gap is valid; 0.5e-6 mm gap is rejected.
    for (gap, expect_valid) in [(2e-6, true), (0.5e-6, false)] {
        let mut shapes = polygon(&[(0., 0.), (20., 0.), (20., 20.), (0., 20.)]);
        shapes.push(OutlineShape::Circle {
            center: p(5.0, 10.0),
            radius_mm: 1.0,
        });
        shapes.push(OutlineShape::Circle {
            center: p(7.0 + gap, 10.0),
            radius_mm: 1.0,
        });
        assert_reports_match(shapes.clone(), &format!("near-touch gap={gap}"));
        assert_eq!(report(shapes).is_valid(), expect_valid);
    }

    // Tiny features (0.01 mm hole + 0.05 mm slot) and rotated slots.
    let mut shapes = polygon(&[(0., 0.), (50., 0.), (50., 50.), (0., 50.)]);
    shapes.push(OutlineShape::Circle {
        center: p(10., 10.),
        radius_mm: 0.01,
    });
    shapes.extend(slot_shapes(20., 20., 0.03, 0.01, 0.7));
    shapes.extend(slot_shapes(30., 30., 2.0, 0.5, 0.0));
    shapes.extend(slot_shapes(35., 15., 1.5, 0.4, PI / 2.0));
    assert_reports_match(shapes.clone(), "tiny features and slots");
    assert!(report(shapes).is_valid());
}

#[test]
fn exceeds_former_4096_primitive_and_pair_work_limits() {
    let side = 70usize; // 4,900 circular holes + 4 outer lines = 4,904 primitives > 4,096
    let w = side as f64 + 4.0;
    let mut shapes = polygon(&[(0., 0.), (w, 0.), (w, w), (0., w)]);
    for row in 0..side {
        for col in 0..side {
            shapes.push(OutlineShape::Circle {
                center: p(2.5 + col as f64, 2.5 + row as f64),
                radius_mm: 0.15,
            });
        }
    }
    assert!(shapes.len() > 4096);
    let r = report(shapes);
    assert!(r.is_valid(), "{:?}", r.diagnostics);
    assert_eq!(r.contours.len(), 1 + side * side);
}

fn report_with_counts(shapes: Vec<OutlineShape>) -> (OutlineReport, ValidationWorkCounts) {
    let (mut checked, counts) = validate_inner_with_counts(OutlineReport {
        primitives: shapes
            .into_iter()
            .enumerate()
            .map(|(i, shape)| OutlinePrimitive {
                source: source(i),
                shape,
            })
            .collect(),
        contours: Vec::new(),
        bounds: None,
        diagnostics: Vec::new(),
        join_tolerance_mm: JOIN_TOLERANCE_MM,
    });
    checked.discard_invalid_geometry();
    (checked, counts)
}

fn star_lines(n: usize) -> Vec<OutlineShape> {
    (0..n)
        .map(|i| {
            let a = i as f64 / n as f64 * TAU;
            OutlineShape::Line {
                start: p(0.0, 0.0),
                end: p(50.0 * a.cos(), 50.0 * a.sin()),
            }
        })
        .collect()
}

fn identical_lines(n: usize) -> Vec<OutlineShape> {
    vec![
        OutlineShape::Line {
            start: p(0.0, 0.0),
            end: p(50.0, 0.0),
        };
        n
    ]
}

#[test]
fn separated_endpoint_clusters_prune_square_corners() {
    let mut shapes = star_lines(40000);
    for shape in &mut shapes[..20000] {
        if let OutlineShape::Line { start, .. } = shape {
            *start = p(0.9e-6, 0.9e-6);
        }
    }
    let (r, c) = report_with_counts(shapes);
    assert!(!r.is_valid());
    assert!(c.endpoint_work < 400000);
    assert!(c.endpoint_boxes < 5_000_000, "{c:?}");
    let mut r = r;
    for prim in &mut r.primitives[..20000] {
        if let OutlineShape::Line { start, .. } = &mut prim.shape {
            *start = p(0.0009, 0.0009);
        }
    }
    assert!(
        r.compare_chaining(0.001).unwrap()["workSteps"]
            .as_u64()
            .unwrap()
            < 400000
    );
}

#[test]
fn curved_slots_and_nested_circles_prune_radially() {
    for n in [625, 1250, 2500] {
        let mut shapes = polygon(&[(-5., -5.), (200., -5.), (200., 200.), (-5., 200.)]);
        let mut circles = Vec::new();
        for i in 0..n {
            let r = 50. + i as f64 * 0.03;
            let at = |r: f64, t: f64| p(r * t.cos(), r * t.sin());
            let a = 75f64.to_radians();
            let b = r + 0.01;
            shapes.extend([
                OutlineShape::Arc {
                    start: at(r, 0.),
                    mid: at(r, a / 2.),
                    end: at(r, a),
                },
                OutlineShape::Line {
                    start: at(r, a),
                    end: at(b, a),
                },
                OutlineShape::Arc {
                    start: at(b, a),
                    mid: at(b, a / 2.),
                    end: at(b, 0.),
                },
                OutlineShape::Line {
                    start: at(b, 0.),
                    end: at(r, 0.),
                },
            ]);
            circles.push(OutlineShape::Circle {
                center: p(0., 0.),
                radius_mm: r,
            });
        }
        let (r, c) = report_with_counts(shapes);
        assert!(c.contact_boxes < 500 * n, "{n} {c:?}");
        assert_closed(&r);
        circles.reverse();
        let (r, c) = report_with_counts(circles);
        assert!(c.containment_work < 100 * n, "{c:?}");
        assert!(!r.is_valid());
        assert!(c.contact_boxes < 100 * n, "{n} {c:?}");
    }
}

#[test]
fn comb_with_and_without_holes_batches_rays() {
    for turned in [true, false] {
        let rotate = |x: f64, y: f64| if turned { (-y, x) } else { (x, y) };
        let mut points = vec![rotate(0., 0.), rotate(10000., 0.)];
        let mut holes = Vec::new();
        for i in (0..5000).rev() {
            let x = i as f64 * 2.;
            points.extend([
                rotate(x + 2., 10.),
                rotate(x + 1., 10.),
                rotate(x + 1., 2.),
                rotate(x, 2.),
            ]);
            let (x, y) = rotate(x + 1.5, 5.);
            holes.push(OutlineShape::Circle {
                center: p(x, y),
                radius_mm: 0.2,
            });
        }
        let mut shapes = polygon(&points);
        assert_closed(&report(shapes.clone()));
        shapes.extend(holes);
        let (r, c) = report_with_counts(shapes);
        assert!(c.containment_work < 1000000, "{c:?}");
        assert_closed(&r);
    }
}

fn parallel_diagonal_slots_board(num_slots: usize, angle_deg: f64) -> Vec<OutlineShape> {
    let angle = angle_deg.to_radians();
    let extent = 60.0 + num_slots as f64 * 0.015;
    let mut shapes = polygon(&[
        (-extent, -extent),
        (extent, -extent),
        (extent, extent),
        (-extent, extent),
    ]);
    for k in 0..num_slots {
        let offset = (k as f64 - (num_slots as f64 - 1.) * 0.5) * 0.03;
        shapes.extend(slot_shapes(
            -offset * angle.sin(),
            offset * angle.cos(),
            49.995,
            0.005,
            angle,
        ));
    }
    shapes
}

#[test]
fn coincident_endpoints_match_base_and_stay_linear_at_40k() {
    // Differential match with quadratic reference on small star, identical lines,
    //    and non-identical endpoints clustered within JOIN_TOLERANCE_MM.
    assert_reports_match(star_lines(16), "star-16");
    assert_reports_match(identical_lines(16), "identical-16");
    let jittered_small: Vec<OutlineShape> = (0..16)
        .map(|i| {
            let a = TAU * i as f64 / 16.0;
            OutlineShape::Line {
                start: p(i as f64 * 1e-9, (i % 3) as f64 * 1e-9),
                end: p(20.0 * a.cos(), 20.0 * a.sin()),
            }
        })
        .collect();
    assert_reports_match(jittered_small, "jittered-star-16");

    for n in [500, 40_000] {
        for (shapes, ambiguous) in [(star_lines(n), n), (identical_lines(n), 2 * n)] {
            let (report, counts) = report_with_counts(shapes);
            assert!(
                report
                    .diagnostics
                    .iter()
                    .any(|d| d.code == OutlineDiagnosticCode::Branch)
            );
            assert!(counts.endpoint_work <= 8 * n);
            let cmp = report.compare_chaining(0.001).unwrap();
            assert_eq!(
                cmp["ambiguousEndpoints"].as_array().unwrap().len(),
                ambiguous
            );
            assert_eq!(
                cmp["unmatchedEndpoints"].as_array().unwrap().len(),
                2 * n - ambiguous
            );
            assert!(cmp["workSteps"].as_u64().unwrap() <= 8 * n as u64);
        }
    }
    // Non-identical endpoints clustered within JOIN_TOLERANCE_MM also exit early in O(n log n).
    let nj = 4_000usize;
    let jittered: Vec<OutlineShape> = (0..nj)
        .map(|i| {
            let a = TAU * i as f64 / nj as f64;
            OutlineShape::Line {
                start: p(i as f64 * 1e-11, (i % 7) as f64 * 1e-11),
                end: p(50.0 * a.cos(), 50.0 * a.sin()),
            }
        })
        .collect();
    let (r_jit, c_jit) = report_with_counts(jittered);
    assert!(!r_jit.is_valid());
    assert!(
        c_jit.endpoint_work <= 30 * (2 * nj),
        "jittered-4k endpoint work should stay linear, got {}",
        c_jit.endpoint_work
    );
}

#[test]
fn parallel_diagonal_slots_stay_linear_at_any_angle_and_preserve_contacts() {
    // Work-count regression: 256 parallel slots (100 mm x 0.01 mm, 0.03 mm pitch)
    //    at 45, 30 and 7 degrees must have linear candidate pairs (vs 262,404 at 699953d).
    for angle_deg in [45.0, 30.0, 7.0] {
        for n in [16, 32, 100] {
            assert_closed(&report(parallel_diagonal_slots_board(n, angle_deg)));
        }
        let shapes = parallel_diagonal_slots_board(256, angle_deg);
        let prim_count = shapes.len();
        let (r, counts) = report_with_counts(shapes);
        assert!(r.is_valid(), "angle={angle_deg}: {:?}", r.diagnostics);
        assert_eq!(r.contours.len(), 1 + 256);
        assert_closed(&r);
        assert!(
            counts.contact_candidates <= 20 * prim_count,
            "angle={angle_deg}: quadratic candidate blow-up: {} candidates for {prim_count} primitives",
            counts.contact_candidates
        );
    }

    // Contact-set equivalence vs quadratic reference on diagonal slots (valid and invalid).
    for angle_deg in [45.0, 30.0, 7.0] {
        let valid_slots = parallel_diagonal_slots_board(24, angle_deg);
        assert_reports_match(
            valid_slots.clone(),
            &format!("diag-slots-valid-{angle_deg}"),
        );

        // Inject a crossing slot perpendicular to the parallel stack.
        let mut crossing = valid_slots.clone();
        crossing.extend(slot_shapes(
            0.0,
            0.0,
            5.0,
            0.05,
            (angle_deg + 90.0).to_radians(),
        ));
        assert_reports_match(crossing, &format!("diag-slots-crossing-{angle_deg}"));

        // Inject an overlapping parallel slot on top of slot 0.
        let mut overlapping = valid_slots.clone();
        overlapping.extend(valid_slots[4..8].iter().cloned());
        assert_reports_match(overlapping, &format!("diag-slots-overlap-{angle_deg}"));

        // Inject a near-tangent parallel line within 0.5e-6 mm of a slot edge.
        let mut near_tangent = valid_slots;
        let rad = angle_deg.to_radians();
        let (nx, ny) = (-rad.sin(), rad.cos());
        if let OutlineShape::Line { start, end } = near_tangent[4] {
            let shift = 0.5e-6;
            let a = p(start.x + nx * shift, start.y + ny * shift);
            let b = p(end.x + nx * shift, end.y + ny * shift);
            let c = p(b.x + nx * 0.01, b.y + ny * 0.01);
            let d = p(a.x + nx * 0.01, a.y + ny * 0.01);
            near_tangent.extend(polygon(&[(a.x, a.y), (b.x, b.y), (c.x, c.y), (d.x, d.y)]));
        }
        assert_reports_match(
            near_tangent,
            &format!("diag-slots-near-tangent-{angle_deg}"),
        );
    }
}

#[test]
fn cutout_join_gap_does_not_cause_false_nested_island_for_disjoint_circle() {
    // A ray from the circle exits through a 0.5 nm gap in the disjoint cutout.
    let mut shapes = polygon(&[(0., 0.), (20., 0.), (20., 20.), (0., 20.)]);
    shapes.extend(polygon(&[(10., 5.), (15., 5.), (15., 10.), (10., 10.)]));
    if let OutlineShape::Line { start, .. } = &mut shapes[5] {
        start.y += 0.0000005;
    }
    shapes.push(OutlineShape::Circle {
        center: p(4., 5.00000025),
        radius_mm: 1.,
    });
    let (report, _) = report_with_counts(shapes);
    assert!(report.is_valid(), "{:?}", report.diagnostics);
    assert_eq!(report.contours.len(), 3);
}

#[test]
#[ignore]
fn benchmark_parallel_diagonal_slots_45_30_7_deg() {
    use std::time::Instant;
    for &angle_deg in &[45.0, 30.0, 7.0] {
        for &num_slots in &[256usize, 1_000, 5_000] {
            let shapes = parallel_diagonal_slots_board(num_slots, angle_deg);
            let prims = shapes.len();
            let t0 = Instant::now();
            let (r, counts) = report_with_counts(shapes);
            assert_closed(&r);
            let elapsed = t0.elapsed();
            assert!(
                r.is_valid(),
                "angle={angle_deg} n={num_slots}: {:?}",
                r.diagnostics
            );
            assert_eq!(r.contours.len(), 1 + num_slots);
            eprintln!(
                "SLOTS angle={angle_deg:>4.1} deg n={num_slots:>5} prims={prims:>5} candidates={:>7} ({:.2}x prims) time={:.2} ms",
                counts.contact_candidates,
                counts.contact_candidates as f64 / prims as f64,
                elapsed.as_secs_f64() * 1000.0,
            );
        }
    }
}

#[test]
#[ignore]
fn benchmark_coincident_endpoints_40k() {
    use std::time::Instant;
    let vm_hwm = || {
        std::fs::read_to_string("/proc/self/status")
            .ok()
            .and_then(|s| {
                s.lines()
                    .find(|l| l.starts_with("VmHWM"))
                    .map(str::to_owned)
            })
            .unwrap_or_else(|| "VmHWM: n/a".into())
    };
    for (name, shapes) in [
        ("star-40k", star_lines(40_000)),
        ("identical-40k", identical_lines(40_000)),
    ] {
        let t0 = Instant::now();
        let (r, counts) = report_with_counts(shapes);
        let t_val = t0.elapsed();
        let t1 = Instant::now();
        let cmp = r.compare_chaining(0.01).unwrap();
        let t_cmp = t1.elapsed();
        eprintln!(
            "ENDPOINTS {name}: valid={} diags={} val={:.2}ms (work={}) cmp={:.2}ms (work={}) {}",
            r.is_valid(),
            r.diagnostics.len(),
            t_val.as_secs_f64() * 1000.0,
            counts.endpoint_work,
            t_cmp.as_secs_f64() * 1000.0,
            cmp["workSteps"],
            vm_hwm(),
        );
    }
}
