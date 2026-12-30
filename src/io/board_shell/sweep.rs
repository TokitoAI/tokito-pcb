//! Sweep-line monotone partition and triangulation.

use super::*;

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
pub(super) fn checked_half_edge_count(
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
pub(super) fn triangulate_sweep(
    points: &[[f64; 2]],
    ring_starts: &[usize],
) -> Result<Vec<u32>, EngineError> {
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

// Shamos-Hoey sweep. Order events by decreasing Y then increasing X,
// including horizontal edges in that symbolic order. Any first crossing
// must be between neighbours after an insertion or deletion. Drop one
// conflicting edge to keep the active set ordered and find independent
// conflicts in this pass. Each edge enters and leaves at most once.
pub(super) fn ring_conflicts(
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
