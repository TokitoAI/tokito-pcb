use super::sweep::checked_half_edge_count;
use super::*;
use crate::io::topology::{OutlinePrimitive, SourceLocator, validate_primitives};

#[test]
fn collapsed_extra_cap_faces_are_never_silently_omitted() {
    let outline =
        [[-51.4, -27.0], [46.9, -27.0], [46.9, 31.7], [-51.4, 31.7]].map(|[x, y]| Point2 { x, y });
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
            let rings =
                polygonize_outline(&report).unwrap_or_else(|e| panic!("{outer} ({x}, {y}): {e}"));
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
                            outer - (a[0] + b[0]).hypot(a[1] + b[1]) * 0.5 <= MAX_CHORD_ERROR_MM
                        );
                    }
                }
            }
            let tri = triangulate(&rings, &report).unwrap();
            assert_triangulation_is_exact_manifold(&rings, &tri, "annulus");
            let mesh = extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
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
            let mesh = extrude_shell(&rings, &tri.points, &tri.triangles, 1.6, &report).unwrap();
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
    let old_tri = triangulate_earcut_reference(&rings, &report).expect("old earcut triangulate");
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
    let mut translated = poly_prims(&[(o, o), (o + 20., o), (o + 20., o + 20.), (o, o + 20.)], 0);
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
    use crate::io::topology::{JOIN_TOLERANCE_MM, OutlineReport};
    use std::time::Instant;
    for &n in &[1_000usize, 5_000] {
        let prims = grid_board_primitives(n);
        let t0 = Instant::now();
        let report = crate::io::topology::tests_ref_validate_quadratic(OutlineReport {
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
