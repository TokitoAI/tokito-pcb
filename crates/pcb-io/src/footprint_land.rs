//! Independent worst-case land geometry for symmetric opposed terminals.
//! All inputs represent measured full spans or explicit per-edge allowances.
//! Named profiles are available only for documented terminal families and
//! pitch ranges. Solved geometry is a candidate, not a qualification result.

use serde::Deserialize;

const MAX_NM: i64 = 100_000_000;

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Span {
    pub min_nm: i64,
    pub max_nm: i64,
}

impl Span {
    fn valid(self) -> bool {
        self.min_nm > 0 && self.min_nm <= self.max_nm && self.max_nm <= MAX_NM
    }
}

/// Explicit inputs to the IPC-7351B RSS equations for opposed terminals.
/// Full dimensional tolerance ranges are not per-edge process errors.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Ipc7351bRss {
    pub outer_span: Span,
    pub inner_gap: Span,
    pub terminal_width: Span,
    pub toe_nm: i64,
    pub heel_nm: i64,
    pub side_nm: i64,
    pub fabrication_tolerance_nm: i64,
    pub placement_tolerance_nm: i64,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum IpcDensity {
    Least,
    Nominal,
    Most,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GullwingDensityProfile {
    pub toe_nm: i64,
    pub heel_nm: i64,
    pub side_nm: i64,
    pub courtyard_margin_nm: i64,
}

/// IPC-7351B table 3-2, gullwing leads with pitch strictly above 0.625 mm.
/// Public cross-reference: KiCad footprint-library issue 2732. Do not
/// extrapolate these values to lower pitches or to other terminal types.
pub fn gullwing_density_profile(
    pitch_nm: i64,
    density: IpcDensity,
) -> Result<GullwingDensityProfile, &'static str> {
    if !(625_001..=MAX_NM).contains(&pitch_nm) {
        return Err("IPC gullwing density profile requires pitch above 0.625 mm");
    }
    let (toe_nm, heel_nm, side_nm, courtyard_margin_nm) = match density {
        IpcDensity::Least => (150_000, 250_000, 10_000, 100_000),
        IpcDensity::Nominal => (350_000, 350_000, 30_000, 250_000),
        IpcDensity::Most => (550_000, 450_000, 50_000, 500_000),
    };
    Ok(GullwingDensityProfile {
        toe_nm,
        heel_nm,
        side_nm,
        courtyard_margin_nm,
    })
}

/// Measured gullwing leads with a named fillet profile, never with manual
/// overrides. Tolerances and minimum fabricated gap remain explicit.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct IpcGullwingOpposedLand {
    pub density: IpcDensity,
    pub outer_span: Span,
    pub inner_gap: Span,
    pub terminal_width: Span,
    pub fabrication_tolerance_nm: i64,
    pub placement_tolerance_nm: i64,
    pub max_body_size_nm: [i64; 2],
    pub min_copper_gap_nm: i64,
}

impl IpcGullwingOpposedLand {
    pub fn solve(
        self,
        count: u16,
        pitch_nm: i64,
    ) -> Result<(LandGeometry, Vec<i64>), &'static str> {
        let profile = gullwing_density_profile(pitch_nm, self.density)?;
        IpcOpposedLand {
            dimensions: Ipc7351bRss {
                outer_span: self.outer_span,
                inner_gap: self.inner_gap,
                terminal_width: self.terminal_width,
                toe_nm: profile.toe_nm,
                heel_nm: profile.heel_nm,
                side_nm: profile.side_nm,
                fabrication_tolerance_nm: self.fabrication_tolerance_nm,
                placement_tolerance_nm: self.placement_tolerance_nm,
            },
            max_body_size_nm: self.max_body_size_nm,
            min_copper_gap_nm: self.min_copper_gap_nm,
            courtyard_margin_nm: profile.courtyard_margin_nm,
        }
        .solve(Some((count, pitch_nm)))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IpcLandSpan {
    pub outer_nm: i64,
    pub gap_nm: i64,
    pub width_nm: i64,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct IpcOpposedLand {
    pub dimensions: Ipc7351bRss,
    pub max_body_size_nm: [i64; 2],
    pub min_copper_gap_nm: i64,
    pub courtyard_margin_nm: i64,
}

impl IpcOpposedLand {
    pub fn solve(self, rows: Option<(u16, i64)>) -> Result<(LandGeometry, Vec<i64>), &'static str> {
        let spans = solve_ipc7351b_rss(self.dimensions)?;
        if !self
            .max_body_size_nm
            .into_iter()
            .all(|v| (1..=MAX_NM).contains(&v))
            || !(0..=MAX_NM).contains(&self.courtyard_margin_nm)
            || !(1..=MAX_NM).contains(&self.min_copper_gap_nm)
        {
            return Err("invalid IPC body, courtyard or copper gap bounds");
        }
        let half_up = |v| (v + 1) / 2;
        let inner = spans.gap_nm / 2;
        let mut outer = half_up(spans.outer_nm);
        outer += (outer - inner) % 2;
        let width = half_up(spans.width_nm);
        let worst_edge = half_up(self.dimensions.fabrication_tolerance_nm);
        if 2 * (inner - worst_edge) < self.min_copper_gap_nm {
            return Err("IPC opposed lands violate the minimum fabricated copper gap");
        }
        let offsets = if let Some((count, pitch)) = rows {
            if !(2..=256).contains(&count) || !(1..=MAX_NM).contains(&pitch) {
                return Err("IPC lead row count or pitch out of bounds");
            }
            let span = i64::from(count - 1) * pitch;
            if span > MAX_NM || span % 2 != 0 {
                return Err("IPC lead row must fit and be centered on the nanometre grid");
            }
            if pitch - 2 * (width + worst_edge) < self.min_copper_gap_nm {
                return Err("IPC adjacent leads violate the minimum fabricated copper gap");
            }
            (0..count)
                .map(|i| i64::from(i) * pitch - span / 2)
                .collect()
        } else {
            vec![0]
        };
        let body = self.max_body_size_nm.map(half_up);
        let placement = half_up(self.dimensions.placement_tolerance_nm);
        let half = [
            (outer + worst_edge).max(body[0] + placement),
            (width + offsets.last().copied().unwrap_or_default() + worst_edge)
                .max(body[1] + placement),
        ]
        .map(|v| v + self.courtyard_margin_nm);
        if half.iter().any(|&v| v > MAX_NM / 2) {
            return Err("IPC courtyard exceeds supported bounds");
        }
        Ok((
            LandGeometry {
                inner_edge_nm: inner,
                outer_edge_nm: outer,
                half_width_nm: width,
                courtyard_half_size_nm: half,
            },
            offsets,
        ))
    }
}

/// Evaluate Zmax, Gmin and Xmax from explicitly sourced package dimensions,
/// solder fillet goals, and process tolerances. This is not a density-profile
/// lookup or manufacturing approval.
pub fn solve_ipc7351b_rss(spec: Ipc7351bRss) -> Result<IpcLandSpan, &'static str> {
    let Ipc7351bRss {
        outer_span,
        inner_gap,
        terminal_width,
        toe_nm,
        heel_nm,
        side_nm,
        fabrication_tolerance_nm,
        placement_tolerance_nm,
    } = spec;
    if ![outer_span, inner_gap, terminal_width]
        .into_iter()
        .all(Span::valid)
        || inner_gap.max_nm >= outer_span.min_nm
        || ![toe_nm, heel_nm, side_nm]
            .into_iter()
            .all(|v| (-MAX_NM..=MAX_NM).contains(&v))
        || ![fabrication_tolerance_nm, placement_tolerance_nm]
            .into_iter()
            .all(|v| (0..=MAX_NM).contains(&v))
    {
        return Err("invalid IPC dimensional or process bounds");
    }
    let rss_nm = |span: Span| {
        let squared = (span.max_nm - span.min_nm).pow(2)
            + fabrication_tolerance_nm.pow(2)
            + placement_tolerance_nm.pow(2);
        let floor = squared.isqrt();
        floor + i64::from(floor * floor != squared)
    };
    let outer_nm = outer_span.min_nm + 2 * toe_nm + rss_nm(outer_span);
    let gap_nm = inner_gap.max_nm - 2 * heel_nm - rss_nm(inner_gap);
    let width_nm = terminal_width.min_nm + 2 * side_nm + rss_nm(terminal_width);
    if !(1..=MAX_NM).contains(&outer_nm)
        || !(1..outer_nm).contains(&gap_nm)
        || !(1..=MAX_NM).contains(&width_nm)
    {
        return Err("IPC land dimensions collapse, overlap or exceed bounds");
    }
    Ok(IpcLandSpan {
        outer_nm,
        gap_nm,
        width_nm,
    })
}

#[cfg(test)]
mod ipc_rss_tests {
    use super::*;

    #[test]
    fn named_gullwing_densities_use_distinct_fillet_goals() {
        let profile = |density| gullwing_density_profile(800_000, density).unwrap();
        let least = profile(IpcDensity::Least);
        let nominal = profile(IpcDensity::Nominal);
        let most = profile(IpcDensity::Most);
        assert_eq!(
            [least.toe_nm, nominal.toe_nm, most.toe_nm],
            [150_000, 350_000, 550_000]
        );
        assert_eq!(
            [least.heel_nm, nominal.heel_nm, most.heel_nm],
            [250_000, 350_000, 450_000]
        );
        assert_eq!(
            [least.side_nm, nominal.side_nm, most.side_nm],
            [10_000, 30_000, 50_000]
        );
        assert_eq!(
            [
                least.courtyard_margin_nm,
                nominal.courtyard_margin_nm,
                most.courtyard_margin_nm
            ],
            [100_000, 250_000, 500_000]
        );
        assert!(gullwing_density_profile(625_000, IpcDensity::Nominal).is_err());
        assert!(gullwing_density_profile(MAX_NM + 1, IpcDensity::Most).is_err());
    }

    #[test]
    fn full_range_rss_and_signed_fillet_goals_are_independent_per_axis() {
        let span = |min_nm, max_nm| Span { min_nm, max_nm };
        let input = Ipc7351bRss {
            outer_span: span(6_000, 6_300),
            inner_gap: span(3_700, 4_000),
            terminal_width: span(500, 600),
            toe_nm: 70,
            heel_nm: 80,
            side_nm: -10,
            fabrication_tolerance_nm: 400,
            placement_tolerance_nm: 1_200,
        };
        assert_eq!(
            solve_ipc7351b_rss(input),
            Ok(IpcLandSpan {
                outer_nm: 7_440,
                gap_nm: 2_540,
                width_nm: 1_749
            })
        );
        assert!(
            solve_ipc7351b_rss(Ipc7351bRss {
                heel_nm: 2_000,
                ..input
            })
            .is_err()
        );
        assert!(
            solve_ipc7351b_rss(Ipc7351bRss {
                inner_gap: span(3_700, 6_001),
                ..input
            })
            .is_err()
        );
    }
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct OpposedTerminals {
    pub outer_span: Span,
    pub inner_gap: Span,
    pub terminal_width: Span,
    pub max_body_size_nm: [i64; 2],
    pub toe_nm: i64,
    pub heel_nm: i64,
    pub side_nm: i64,
    pub fabrication_edge_error_nm: i64,
    pub placement_axis_error_nm: i64,
    pub min_copper_gap_nm: i64,
    pub courtyard_margin_nm: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LandGeometry {
    pub inner_edge_nm: i64,
    pub outer_edge_nm: i64,
    pub half_width_nm: i64,
    pub courtyard_half_size_nm: [i64; 2],
}

/// Measured outer and inner terminal edges, in positive distance from the
/// footprint origin on the row's outward axis.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct PerimeterRow {
    pub edge: PerimeterEdge,
    pub inner_edge: Span,
    pub outer_edge: Span,
    pub terminal_width: Span,
    pub first_center_nm: i64,
    pub pitch_nm: i64,
    pub pins: Vec<String>,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PerimeterEdge {
    Left,
    Right,
    Top,
    Bottom,
}

#[derive(Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct RectangularLand {
    pub pin: String,
    pub center_nm: [i64; 2],
    pub half_size_nm: [i64; 2],
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct PerimeterAllowances {
    pub toe_nm: i64,
    pub heel_nm: i64,
    pub side_nm: i64,
    pub fabrication_edge_error_nm: i64,
    pub placement_axis_error_nm: i64,
    pub min_copper_gap_nm: i64,
}

/// One pair of opposing rows, listed in increasing tangential coordinate.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct IpcPerimeterAxis {
    pub dimensions: Ipc7351bRss,
    pub first_center_nm: i64,
    pub pitch_nm: i64,
    pub negative_pins: Vec<String>,
    pub positive_pins: Vec<String>,
}

/// Four-sided land pattern with independently supplied X and Y fillet goals.
/// Dimensions are still explicit; no package-family density table is implied.
pub fn solve_ipc_perimeter(
    x: &IpcPerimeterAxis,
    y: &IpcPerimeterAxis,
    exposed: Option<RectangularLand>,
    min_copper_gap_nm: i64,
) -> Result<Vec<RectangularLand>, &'static str> {
    if !(1..=MAX_NM).contains(&min_copper_gap_nm) {
        return Err("invalid IPC perimeter copper gap");
    }
    let mut pads = Vec::new();
    for (axis, horizontal) in [(x, true), (y, false)] {
        let count = axis.negative_pins.len();
        if count == 0
            || count != axis.positive_pins.len()
            || !(1..=MAX_NM).contains(&axis.pitch_nm)
            || !(-MAX_NM..=MAX_NM).contains(&axis.first_center_nm)
            || pads.len() + 2 * count + usize::from(exposed.is_some()) > 512
        {
            return Err("invalid IPC perimeter row dimensions or pin count");
        }
        let span = solve_ipc7351b_rss(axis.dimensions)?;
        let inner = span.gap_nm / 2;
        let mut outer = (span.outer_nm + 1) / 2;
        outer += (outer - inner).rem_euclid(2);
        let center = (outer + inner) / 2;
        let radial = (outer - inner) / 2;
        let tangent = (span.width_nm + 1) / 2;
        for (sign, pins) in [(-1, &axis.negative_pins), (1, &axis.positive_pins)] {
            for (i, pin) in pins.iter().enumerate() {
                let along = axis.first_center_nm + i as i64 * axis.pitch_nm;
                let (center_nm, half_size_nm) = if horizontal {
                    ([sign * center, along], [radial, tangent])
                } else {
                    ([along, sign * center], [tangent, radial])
                };
                pads.push(RectangularLand {
                    pin: pin.clone(),
                    center_nm,
                    half_size_nm,
                });
            }
        }
    }
    pads.extend(exposed);
    let fabrication = (x
        .dimensions
        .fabrication_tolerance_nm
        .max(y.dimensions.fabrication_tolerance_nm)
        + 1)
        / 2;
    validate_perimeter_lands(&pads, fabrication, min_copper_gap_nm)?;
    Ok(pads)
}

#[cfg(test)]
#[test]
fn ipc_four_rows_keep_axis_geometry_and_check_global_clearance() {
    let span = |v| Span {
        min_nm: v,
        max_nm: v,
    };
    let axis = |outer, gap, width, negative, positive| IpcPerimeterAxis {
        dimensions: Ipc7351bRss {
            outer_span: span(outer),
            inner_gap: span(gap),
            terminal_width: span(width),
            toe_nm: 0,
            heel_nm: 0,
            side_nm: 0,
            fabrication_tolerance_nm: 0,
            placement_tolerance_nm: 0,
        },
        first_center_nm: 0,
        pitch_nm: 1_000,
        negative_pins: vec![String::from(negative)],
        positive_pins: vec![String::from(positive)],
    };
    let x = axis(6_000, 4_000, 400, "1", "3");
    let y = axis(8_000, 6_000, 600, "2", "4");
    let pads = solve_ipc_perimeter(&x, &y, None, 100).unwrap();
    assert_eq!(pads[0].center_nm, [-2_500, 0]);
    assert_eq!(pads[0].half_size_nm, [500, 200]);
    assert_eq!(pads[2].center_nm, [0, -3_500]);
    assert_eq!(pads[2].half_size_nm, [300, 500]);
    let exposed = RectangularLand {
        pin: "EP".into(),
        center_nm: [0, 0],
        half_size_nm: [1_950, 1_000],
    };
    assert!(solve_ipc_perimeter(&x, &y, Some(exposed), 100).is_err());
    let mut corner_x = x;
    let mut corner_y = y;
    corner_x.first_center_nm = 3_500;
    corner_y.first_center_nm = -2_500;
    assert!(solve_ipc_perimeter(&corner_x, &corner_y, None, 100).is_err());
}

/// Front view (X right, Y down). Tangential coordinates increase with Y
/// on left/right rows and with X on top/bottom rows.
pub fn solve_perimeter(
    rows: &[PerimeterRow],
    exposed: Option<RectangularLand>,
    process: PerimeterAllowances,
) -> Result<Vec<RectangularLand>, &'static str> {
    let fabrication = process.fabrication_edge_error_nm;
    if rows.is_empty()
        || rows.len() > 4
        || ![
            process.toe_nm,
            process.heel_nm,
            process.side_nm,
            fabrication,
            process.placement_axis_error_nm,
        ]
        .into_iter()
        .all(|v| (0..=MAX_NM).contains(&v))
        || !(1..=MAX_NM).contains(&process.min_copper_gap_nm)
    {
        return Err("invalid perimeter process bounds");
    }
    let mut pads = Vec::new();
    let mut edges = [false; 4];
    let error = fabrication + process.placement_axis_error_nm;
    for row in rows {
        let edge = row.edge as usize;
        if std::mem::replace(&mut edges[edge], true)
            || ![row.inner_edge, row.outer_edge, row.terminal_width]
                .into_iter()
                .all(Span::valid)
            || row.inner_edge.max_nm >= row.outer_edge.min_nm
            || !(-MAX_NM..=MAX_NM).contains(&row.first_center_nm)
            || !(1..=MAX_NM).contains(&row.pitch_nm)
            || row.pins.is_empty()
            || row.pins.len() > 511
            || pads.len() + row.pins.len() + usize::from(exposed.is_some()) > 512
        {
            return Err("invalid perimeter row bounds or duplicate edge");
        }
        let inner = row.inner_edge.min_nm - process.heel_nm - error;
        let mut outer = row.outer_edge.max_nm + process.toe_nm + error;
        outer += (outer - inner).rem_euclid(2);
        let center = (outer + inner) / 2;
        let radial = (outer - inner) / 2;
        let tangent = (row.terminal_width.max_nm + 1) / 2 + process.side_nm + error;
        for (index, pin) in row.pins.iter().enumerate() {
            let along = row.first_center_nm + index as i64 * row.pitch_nm;
            let (xy, size) = match row.edge {
                PerimeterEdge::Left => ([-center, along], [radial, tangent]),
                PerimeterEdge::Right => ([center, along], [radial, tangent]),
                PerimeterEdge::Top => ([along, -center], [tangent, radial]),
                PerimeterEdge::Bottom => ([along, center], [tangent, radial]),
            };
            pads.push(RectangularLand {
                pin: pin.clone(),
                center_nm: xy,
                half_size_nm: size,
            });
        }
    }
    pads.extend(exposed);
    validate_perimeter_lands(&pads, fabrication, process.min_copper_gap_nm)?;
    Ok(pads)
}

fn validate_perimeter_lands(
    pads: &[RectangularLand],
    fabrication: i64,
    min_copper_gap_nm: i64,
) -> Result<(), &'static str> {
    let mut pins = std::collections::BTreeSet::new();
    for (index, pad) in pads.iter().enumerate() {
        if pad.pin.trim().is_empty()
            || !pins.insert(pad.pin.as_str())
            || (0..2).any(|axis| {
                !(1..=MAX_NM).contains(&pad.half_size_nm[axis])
                    || !(-MAX_NM..=MAX_NM).contains(&pad.center_nm[axis])
                    || pad.center_nm[axis].abs() + pad.half_size_nm[axis] + fabrication > MAX_NM
            })
        {
            return Err("invalid perimeter land bounds or duplicate pin");
        }
        for other in &pads[..index] {
            let gap = [0, 1].map(|axis| {
                ((pad.center_nm[axis] - other.center_nm[axis]).abs()
                    - pad.half_size_nm[axis]
                    - other.half_size_nm[axis]
                    - 2 * fabrication)
                    .max(0)
            });
            if i128::from(gap[0]).pow(2) + i128::from(gap[1]).pow(2)
                < i128::from(min_copper_gap_nm).pow(2)
            {
                return Err("perimeter lands violate the minimum fabricated copper gap");
            }
        }
    }
    Ok(())
}

/// Two aligned rows of opposed leads; the X axis runs across the rows.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct OpposedLeadRows {
    pub terminals: OpposedTerminals,
    pub leads_per_row: u16,
    pub pitch_nm: i64,
}

impl OpposedLeadRows {
    /// Derive one pair's land dimensions and the exact row center offsets.
    pub fn solve(self) -> Result<(LandGeometry, Vec<i64>), &'static str> {
        if !(2..=256).contains(&self.leads_per_row) || !(1..=MAX_NM).contains(&self.pitch_nm) {
            return Err("lead row count or pitch is out of bounds");
        }
        let span = i64::from(self.leads_per_row - 1) * self.pitch_nm;
        if span % 2 != 0 || span > MAX_NM {
            return Err("lead row must fit and be exactly centered on the nanometre grid");
        }
        let mut land = self.terminals.solve()?;
        let edge_error = self.terminals.fabrication_edge_error_nm;
        if self.pitch_nm - 2 * (land.half_width_nm + edge_error) < self.terminals.min_copper_gap_nm
        {
            return Err("adjacent leads violate the minimum fabricated copper gap");
        }
        let half = span / 2;
        land.courtyard_half_size_nm[1] = land.courtyard_half_size_nm[1]
            .max(half + land.half_width_nm + edge_error + self.terminals.courtyard_margin_nm);
        if land.courtyard_half_size_nm[1] > MAX_NM / 2 {
            return Err("derived lead-row courtyard exceeds supported bounds");
        }
        let offsets = (0..self.leads_per_row)
            .map(|index| i64::from(index) * self.pitch_nm - half)
            .collect();
        Ok((land, offsets))
    }
}

impl OpposedTerminals {
    pub fn solve(self) -> Result<LandGeometry, &'static str> {
        if ![self.outer_span, self.inner_gap, self.terminal_width]
            .into_iter()
            .all(Span::valid)
            || self.inner_gap.max_nm >= self.outer_span.min_nm
            || !self
                .max_body_size_nm
                .into_iter()
                .all(|v| (1..=MAX_NM).contains(&v))
            || ![
                self.toe_nm,
                self.heel_nm,
                self.side_nm,
                self.fabrication_edge_error_nm,
                self.placement_axis_error_nm,
                self.courtyard_margin_nm,
            ]
            .into_iter()
            .all(|v| (0..=MAX_NM).contains(&v))
            || !(1..=MAX_NM).contains(&self.min_copper_gap_nm)
        {
            return Err("inconsistent package ranges or out-of-range process inputs");
        }
        let error = self.fabrication_edge_error_nm + self.placement_axis_error_nm;
        let ceil_half = |value: i64| (value + 1) / 2;
        let inner = self.inner_gap.min_nm / 2 - self.heel_nm - error;
        let mut outer = ceil_half(self.outer_span.max_nm) + self.toe_nm + error;
        // Keep both center and size representable in the KiCad writer's
        // integer-nanometre grid without rounding an edge inward.
        outer += (outer - inner).rem_euclid(2);
        let width = ceil_half(self.terminal_width.max_nm) + self.side_nm + error;
        if 2 * (inner - self.fabrication_edge_error_nm) < self.min_copper_gap_nm {
            return Err("required land allowances violate the minimum fabricated copper gap");
        }
        let half = [
            outer.max(ceil_half(self.max_body_size_nm[0]) + self.placement_axis_error_nm),
            width.max(ceil_half(self.max_body_size_nm[1]) + self.placement_axis_error_nm),
        ]
        .map(|v| v + self.fabrication_edge_error_nm + self.courtyard_margin_nm);
        if half.iter().any(|&v| v > MAX_NM / 2) {
            return Err("derived courtyard exceeds supported bounds");
        }
        Ok(LandGeometry {
            inner_edge_nm: inner,
            outer_edge_nm: outer,
            half_width_nm: width,
            courtyard_half_size_nm: half,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uses_worst_case_spans_and_refuses_overlapping_lands() {
        let mut package = OpposedTerminals {
            outer_span: Span {
                min_nm: 1_500_000,
                max_nm: 1_700_001,
            },
            inner_gap: Span {
                min_nm: 700_001,
                max_nm: 900_000,
            },
            terminal_width: Span {
                min_nm: 750_000,
                max_nm: 850_001,
            },
            max_body_size_nm: [1_700_001, 850_001],
            toe_nm: 150_000,
            heel_nm: 50_000,
            side_nm: 25_000,
            fabrication_edge_error_nm: 25_000,
            placement_axis_error_nm: 50_000,
            min_copper_gap_nm: 150_000,
            courtyard_margin_nm: 250_000,
        };
        assert_eq!(
            package.solve().unwrap(),
            LandGeometry {
                inner_edge_nm: 225_000,
                outer_edge_nm: 1_075_002,
                half_width_nm: 525_001,
                courtyard_half_size_nm: [1_350_002, 800_001],
            }
        );
        package.min_copper_gap_nm = 400_001;
        assert!(package.solve().is_err());
    }
}
