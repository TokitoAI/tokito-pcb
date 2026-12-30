//! Adaptive orientation predicates for near-collinear points.

#[inline]
pub(super) fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bvirt = x - a;
    let avirt = x - bvirt;
    let bround = b - bvirt;
    let around = a - avirt;
    (x, around + bround)
}

#[inline]
pub(super) fn two_diff(a: f64, b: f64) -> (f64, f64) {
    let x = a - b;
    let bvirt = a - x;
    let avirt = x + bvirt;
    let bround = bvirt - b;
    let around = a - avirt;
    (x, around + bround)
}

#[inline]
pub(super) fn two_prod(a: f64, b: f64) -> (f64, f64) {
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
pub(super) fn orient2d_sign(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> i8 {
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
