//! Primal-dual interior-point solver for second-order cone programs, with all
//! storage fixed at compile time (no heap, no recursion).
//!
//! Problem form (the CVXOPT `coneqp` convention with P = 0):
//!
//! ```text
//!   minimize    c' x
//!   subject to  G x + s = h,   s in K = R+^l  x  Q^{q1} x ... x Q^{qk}
//!               A x = b
//! ```
//!
//! Q^q is the second-order cone `{(t, v) : ||v|| <= t}`. The method is
//! Mehrotra predictor-corrector with Nesterov-Todd scaling, started from the
//! CVXOPT least-squares initial point. Each iteration forms the reduced normal
//! matrix `H = G' W^-2 G` from per-cone sparse blocks, factors it with Cholesky
//! and eliminates the equality constraints through a small Schur complement.
//!
//! Besides general sparse blocks, the solver accepts *prefix* cone blocks: each
//! row `r` is `scale_r * (alpha + beta j)` on columns `base[comp_r] + j` for
//! `j < k`. Condensed trajectory constraints (position and velocity at node
//! `k` as functions of controls `0..k`) have exactly this form, and it lets
//! `G x`, `G' z` and the normal matrix be formed with prefix/suffix sums in
//! O(N) and O(N^2) instead of O(N^2) and O(N^3).

use math3d::sqrt;

pub const NV_MAX: usize = 132;
pub const M_MAX: usize = 512;
pub const P_MAX: usize = 6;
pub const BLOCK_MAX: usize = 256;
pub const RUN_MAX: usize = 1024;
pub const VAL_MAX: usize = 12_288;
pub const SOC_DIM_MAX: usize = 8;
/// Maximum length of the prefix-structured column runs.
pub const PREFIX_LEN_MAX: usize = 64;
pub const PREFIX_BLOCK_MAX: usize = 128;
const STATIC_REG: f64 = 1e-9;
const REFINE_STEPS: usize = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolveStatus {
    Optimal,
    PrimalInfeasible,
    DualInfeasible,
    MaxIterations,
    NumericalError,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuildError {
    Capacity,
    OrthantAfterCone,
    BadDimension,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub max_iter: usize,
    pub feastol: f64,
    pub abstol: f64,
    pub reltol: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            max_iter: 40,
            feastol: 1e-7,
            abstol: 1e-7,
            reltol: 1e-6,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolveInfo {
    pub status: SolveStatus,
    pub iterations: usize,
    pub primal_cost: f64,
    pub dual_cost: f64,
    pub primal_residual: f64,
    pub dual_residual: f64,
    pub gap: f64,
}

/// Contiguous column range `[start, start + len)` of a block's support.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Run {
    pub start: u16,
    pub len: u16,
}

impl Run {
    pub const fn new(start: usize, len: usize) -> Run {
        Run {
            start: start as u16,
            len: len as u16,
        }
    }
    pub const fn col(c: usize) -> Run {
        Run::new(c, 1)
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Block {
    dim: usize,
    row: usize,
    run_start: usize,
    n_runs: usize,
    sup_len: usize,
    val_start: usize,
    soc: bool,
    /// Index into `prefix` when this is a prefix-structured cone.
    prefix: Option<usize>,
}

#[derive(Clone, Copy, Debug)]
struct PrefixBlock {
    k: usize,
    alpha: f64,
    beta: f64,
    comp: [i8; SOC_DIM_MAX],
    scale: [f64; SOC_DIM_MAX],
}

const PREFIX_EMPTY: PrefixBlock = PrefixBlock {
    k: 0,
    alpha: 0.0,
    beta: 0.0,
    comp: [-1; SOC_DIM_MAX],
    scale: [0.0; SOC_DIM_MAX],
};

/// Fixed-capacity SOCP instance and solver workspace.
pub struct Socp {
    n: usize,
    m: usize,
    p: usize,
    l: usize,
    n_soc: usize,
    n_blocks: usize,
    n_runs: usize,
    n_val: usize,
    blocks: [Block; BLOCK_MAX],
    runs: [Run; RUN_MAX],
    prefix: [PrefixBlock; PREFIX_BLOCK_MAX],
    n_prefix: usize,
    prefix_base: [usize; 3],
    prefix_len: usize,
    // Normal-matrix accumulators per component pair (a, b) and k.
    pt: [[[[f64; PREFIX_LEN_MAX + 1]; 3]; 3]; 3],
    val: [f64; VAL_MAX],
    c: [f64; NV_MAX],
    h: [f64; M_MAX],
    a: [[f64; NV_MAX]; P_MAX],
    b: [f64; P_MAX],

    // Iterates.
    x: [f64; NV_MAX],
    y: [f64; P_MAX],
    s: [f64; M_MAX],
    z: [f64; M_MAX],

    // Nesterov-Todd scaling: orthant rows store w_i; SOC rows store the unit
    // hyperbolic vector v of W = beta (2 v v' - J), with beta in `beta`.
    w: [f64; M_MAX],
    beta: [f64; BLOCK_MAX],
    lambda: [f64; M_MAX],

    // Factorizations.
    hmat: [[f64; NV_MAX]; NV_MAX],
    yh: [[f64; NV_MAX]; P_MAX],
    schur: [[f64; P_MAX]; P_MAX],

    // Directions and scratch.
    rx: [f64; NV_MAX],
    ry: [f64; P_MAX],
    rz: [f64; M_MAX],
    dx: [f64; NV_MAX],
    dy: [f64; P_MAX],
    dz: [f64; M_MAX],
    ds: [f64; M_MAX],
    dsa: [f64; M_MAX],
    dza: [f64; M_MAX],
    tm1: [f64; M_MAX],
    tm2: [f64; M_MAX],
    tn1: [f64; NV_MAX],
    blk: [f64; SOC_DIM_MAX * NV_MAX],
    // Saved right-hand side and solution for iterative refinement.
    kx: [f64; NV_MAX],
    ky: [f64; P_MAX],
    kz: [f64; M_MAX],
    sx: [f64; NV_MAX],
    sy: [f64; P_MAX],
    sz: [f64; M_MAX],
}

impl Socp {
    pub const fn new() -> Self {
        Socp {
            n: 0,
            m: 0,
            p: 0,
            l: 0,
            n_soc: 0,
            n_blocks: 0,
            n_runs: 0,
            n_val: 0,
            blocks: [Block {
                dim: 0,
                row: 0,
                run_start: 0,
                n_runs: 0,
                sup_len: 0,
                val_start: 0,
                soc: false,
                prefix: None,
            }; BLOCK_MAX],
            runs: [Run { start: 0, len: 0 }; RUN_MAX],
            prefix: [PREFIX_EMPTY; PREFIX_BLOCK_MAX],
            n_prefix: 0,
            prefix_base: [0; 3],
            prefix_len: 0,
            pt: [[[[0.0; PREFIX_LEN_MAX + 1]; 3]; 3]; 3],
            val: [0.0; VAL_MAX],
            c: [0.0; NV_MAX],
            h: [0.0; M_MAX],
            a: [[0.0; NV_MAX]; P_MAX],
            b: [0.0; P_MAX],
            x: [0.0; NV_MAX],
            y: [0.0; P_MAX],
            s: [0.0; M_MAX],
            z: [0.0; M_MAX],
            w: [0.0; M_MAX],
            beta: [0.0; BLOCK_MAX],
            lambda: [0.0; M_MAX],
            hmat: [[0.0; NV_MAX]; NV_MAX],
            yh: [[0.0; NV_MAX]; P_MAX],
            schur: [[0.0; P_MAX]; P_MAX],
            rx: [0.0; NV_MAX],
            ry: [0.0; P_MAX],
            rz: [0.0; M_MAX],
            dx: [0.0; NV_MAX],
            dy: [0.0; P_MAX],
            dz: [0.0; M_MAX],
            ds: [0.0; M_MAX],
            dsa: [0.0; M_MAX],
            dza: [0.0; M_MAX],
            tm1: [0.0; M_MAX],
            tm2: [0.0; M_MAX],
            tn1: [0.0; NV_MAX],
            blk: [0.0; SOC_DIM_MAX * NV_MAX],
            kx: [0.0; NV_MAX],
            ky: [0.0; P_MAX],
            kz: [0.0; M_MAX],
            sx: [0.0; NV_MAX],
            sy: [0.0; P_MAX],
            sz: [0.0; M_MAX],
        }
    }

    /// Start a new problem with `n` variables.
    pub fn reset(&mut self, n: usize) -> Result<(), BuildError> {
        if n > NV_MAX {
            return Err(BuildError::Capacity);
        }
        self.n = n;
        self.m = 0;
        self.p = 0;
        self.l = 0;
        self.n_soc = 0;
        self.n_blocks = 0;
        self.n_runs = 0;
        self.n_val = 0;
        self.n_prefix = 0;
        self.prefix_len = 0;
        self.c[..n].fill(0.0);
        Ok(())
    }

    pub fn set_cost(&mut self, j: usize, v: f64) {
        self.c[j] = v;
    }

    /// Add one cone block of `G x + s = h`: `h.len()` rows whose nonzeros lie
    /// in the column `runs` (disjoint); `values` is row-major
    /// `dim x total_run_length`, columns in run order. Orthant blocks
    /// (`soc == false`) have one row and must precede all cone blocks.
    pub fn add_block(
        &mut self,
        soc: bool,
        runs: &[Run],
        values: &[f64],
        h: &[f64],
    ) -> Result<(), BuildError> {
        let dim = h.len();
        let len: usize = runs.iter().map(|r| r.len as usize).sum();
        if dim == 0
            || (!soc && dim != 1)
            || dim > SOC_DIM_MAX
            || values.len() != dim * len
            || len > NV_MAX
        {
            return Err(BuildError::BadDimension);
        }
        if !soc && self.n_soc > 0 {
            return Err(BuildError::OrthantAfterCone);
        }
        if self.n_blocks >= BLOCK_MAX
            || self.m + dim > M_MAX
            || self.n_runs + runs.len() > RUN_MAX
            || self.n_val + values.len() > VAL_MAX
        {
            return Err(BuildError::Capacity);
        }
        for (i, r) in runs.iter().enumerate() {
            if r.len == 0 || r.start as usize + r.len as usize > self.n {
                return Err(BuildError::BadDimension);
            }
            for q in &runs[..i] {
                let disjoint = r.start + r.len <= q.start || q.start + q.len <= r.start;
                if !disjoint {
                    return Err(BuildError::BadDimension);
                }
            }
        }
        self.blocks[self.n_blocks] = Block {
            dim,
            row: self.m,
            run_start: self.n_runs,
            n_runs: runs.len(),
            sup_len: len,
            val_start: self.n_val,
            soc,
            prefix: None,
        };
        self.runs[self.n_runs..self.n_runs + runs.len()].copy_from_slice(runs);
        self.val[self.n_val..self.n_val + values.len()].copy_from_slice(values);
        self.h[self.m..self.m + dim].copy_from_slice(h);
        self.n_blocks += 1;
        self.n_runs += runs.len();
        self.n_val += values.len();
        self.m += dim;
        if soc {
            self.n_soc += 1;
        } else {
            self.l += 1;
        }
        Ok(())
    }

    /// Declare the three column runs `[base_c, base_c + len)` that prefix
    /// blocks refer to. Must be called before adding prefix blocks.
    pub fn set_prefix_layout(&mut self, bases: [usize; 3], len: usize) -> Result<(), BuildError> {
        if len > PREFIX_LEN_MAX || bases.iter().any(|&b| b + len > self.n) {
            return Err(BuildError::BadDimension);
        }
        for a in 0..3 {
            for b in 0..a {
                let disjoint = bases[a] + len <= bases[b] || bases[b] + len <= bases[a];
                if !disjoint {
                    return Err(BuildError::BadDimension);
                }
            }
        }
        self.prefix_base = bases;
        self.prefix_len = len;
        Ok(())
    }

    /// Add a prefix-structured second-order cone block: row `r` of `G` is
    /// `scale[r] * (alpha + beta j)` on columns `base[comp[r]] + j`, `j < k`
    /// (`comp[r] < 0` means the row has no `x` dependence).
    pub fn add_prefix_cone(
        &mut self,
        k: usize,
        alpha: f64,
        beta: f64,
        comp: &[i8],
        scale: &[f64],
        h: &[f64],
    ) -> Result<(), BuildError> {
        let dim = h.len();
        if !(2..=SOC_DIM_MAX).contains(&dim)
            || comp.len() != dim
            || scale.len() != dim
            || k == 0
            || k > self.prefix_len
        {
            return Err(BuildError::BadDimension);
        }
        if comp.iter().any(|&c| c > 2) {
            return Err(BuildError::BadDimension);
        }
        if self.n_blocks >= BLOCK_MAX || self.n_prefix >= PREFIX_BLOCK_MAX || self.m + dim > M_MAX {
            return Err(BuildError::Capacity);
        }
        let mut pb = PREFIX_EMPTY;
        pb.k = k;
        pb.alpha = alpha;
        pb.beta = beta;
        pb.comp[..dim].copy_from_slice(comp);
        pb.scale[..dim].copy_from_slice(scale);
        self.prefix[self.n_prefix] = pb;
        self.blocks[self.n_blocks] = Block {
            dim,
            row: self.m,
            soc: true,
            prefix: Some(self.n_prefix),
            ..Block::default()
        };
        self.h[self.m..self.m + dim].copy_from_slice(h);
        self.n_prefix += 1;
        self.n_blocks += 1;
        self.m += dim;
        self.n_soc += 1;
        Ok(())
    }

    /// Add one equality row `row . x = b` (dense, length `n`).
    pub fn add_equality(&mut self, row: &[f64], b: f64) -> Result<(), BuildError> {
        if self.p >= P_MAX {
            return Err(BuildError::Capacity);
        }
        if row.len() != self.n {
            return Err(BuildError::BadDimension);
        }
        self.a[self.p][..self.n].copy_from_slice(row);
        self.b[self.p] = b;
        self.p += 1;
        Ok(())
    }

    pub fn num_vars(&self) -> usize {
        self.n
    }
    pub fn num_rows(&self) -> usize {
        self.m
    }
    pub fn x(&self) -> &[f64] {
        &self.x[..self.n]
    }
    /// Cone slack `s = h - G x` at the solution.
    pub fn s(&self) -> &[f64] {
        &self.s[..self.m]
    }

    // ---- linear operators -------------------------------------------------

    /// out = G v
    fn g_mul(&self, v: &[f64], out: &mut [f64]) {
        // Prefix sums S0(k) = sum_{j<k} v_j and S1(k) = sum_{j<k} j v_j per run.
        let len = self.prefix_len;
        let mut s0 = [[0.0; PREFIX_LEN_MAX + 1]; 3];
        let mut s1 = [[0.0; PREFIX_LEN_MAX + 1]; 3];
        if self.n_prefix > 0 {
            for c in 0..3 {
                let base = self.prefix_base[c];
                for j in 0..len {
                    s0[c][j + 1] = s0[c][j] + v[base + j];
                    s1[c][j + 1] = s1[c][j] + j as f64 * v[base + j];
                }
            }
        }
        for blk in &self.blocks[..self.n_blocks] {
            if let Some(pi) = blk.prefix {
                let pb = &self.prefix[pi];
                for r in 0..blk.dim {
                    let c = pb.comp[r];
                    out[blk.row + r] = if c < 0 {
                        0.0
                    } else {
                        let c = c as usize;
                        pb.scale[r] * (pb.alpha * s0[c][pb.k] + pb.beta * s1[c][pb.k])
                    };
                }
                continue;
            }
            let runs = &self.runs[blk.run_start..blk.run_start + blk.n_runs];
            for r in 0..blk.dim {
                let vals = &self.val
                    [blk.val_start + r * blk.sup_len..blk.val_start + (r + 1) * blk.sup_len];
                let mut acc = 0.0;
                let mut off = 0;
                for run in runs {
                    let (st, ln) = (run.start as usize, run.len as usize);
                    acc += dot_fast(&vals[off..off + ln], &v[st..st + ln]);
                    off += ln;
                }
                out[blk.row + r] = acc;
            }
        }
    }

    /// out += G' u
    fn gt_mul_add(&self, u: &[f64], out: &mut [f64]) {
        let len = self.prefix_len;
        let mut p0 = [[0.0; PREFIX_LEN_MAX + 1]; 3];
        let mut p1 = [[0.0; PREFIX_LEN_MAX + 1]; 3];
        for blk in &self.blocks[..self.n_blocks] {
            if let Some(pi) = blk.prefix {
                let pb = &self.prefix[pi];
                for r in 0..blk.dim {
                    let c = pb.comp[r];
                    if c >= 0 {
                        let w = u[blk.row + r] * pb.scale[r];
                        p0[c as usize][pb.k] += w * pb.alpha;
                        p1[c as usize][pb.k] += w * pb.beta;
                    }
                }
                continue;
            }
            let runs = &self.runs[blk.run_start..blk.run_start + blk.n_runs];
            for r in 0..blk.dim {
                let ur = u[blk.row + r];
                if ur == 0.0 {
                    continue;
                }
                let vals = &self.val
                    [blk.val_start + r * blk.sup_len..blk.val_start + (r + 1) * blk.sup_len];
                let mut off = 0;
                for run in runs {
                    let (st, ln) = (run.start as usize, run.len as usize);
                    for (o, &gv) in out[st..st + ln].iter_mut().zip(&vals[off..off + ln]) {
                        *o += gv * ur;
                    }
                    off += ln;
                }
            }
        }
        if self.n_prefix > 0 {
            // Column j collects every block with k > j: suffix sums over k.
            for c in 0..3 {
                let base = self.prefix_base[c];
                let (mut r0, mut r1) = (0.0, 0.0);
                for j in (0..len).rev() {
                    r0 += p0[c][j + 1];
                    r1 += p1[c][j + 1];
                    out[base + j] += r0 + r1 * j as f64;
                }
            }
        }
    }

    // ---- cone algebra -----------------------------------------------------

    fn degree(&self) -> f64 {
        (self.l + self.n_soc) as f64
    }

    /// Largest alpha such that `v + alpha * d` stays in the cone (may be inf).
    fn max_step(&self, v: &[f64], d: &[f64]) -> f64 {
        let mut alpha = f64::INFINITY;
        for blk in &self.blocks[..self.n_blocks] {
            let o = blk.row;
            if !blk.soc {
                if d[o] < 0.0 {
                    alpha = alpha.min(-v[o] / d[o]);
                }
                continue;
            }
            let k = blk.dim;
            let (x0, d0) = (v[o], d[o]);
            let mut x1x1 = 0.0;
            let mut d1d1 = 0.0;
            let mut x1d1 = 0.0;
            for i in 1..k {
                x1x1 += v[o + i] * v[o + i];
                d1d1 += d[o + i] * d[o + i];
                x1d1 += v[o + i] * d[o + i];
            }
            let qa = d0 * d0 - d1d1;
            let qb = 2.0 * (x0 * d0 - x1d1);
            let qc = (x0 * x0 - x1x1).max(0.0);
            let root = smallest_positive_root(qa, qb, qc);
            // Guard the linear condition t + alpha * dt >= 0 as well.
            let lin = if d0 < 0.0 { -x0 / d0 } else { f64::INFINITY };
            alpha = alpha.min(root).min(lin);
        }
        alpha
    }

    /// Shift `v` so it lies strictly inside the cone, CVXOPT style.
    fn push_into_cone(&self, v: &mut [f64]) {
        let mut t = f64::NEG_INFINITY;
        for blk in &self.blocks[..self.n_blocks] {
            let o = blk.row;
            if !blk.soc {
                t = t.max(-v[o]);
            } else {
                let mut nrm = 0.0;
                for i in 1..blk.dim {
                    nrm += v[o + i] * v[o + i];
                }
                t = t.max(sqrt(nrm) - v[o]);
            }
        }
        let mut scale = 0.0;
        for &vi in &v[..self.m] {
            scale += vi * vi;
        }
        let scale = sqrt(scale).max(1.0);
        if t >= -1e-8 * scale {
            let shift = 1.0 + t;
            for blk in &self.blocks[..self.n_blocks] {
                v[blk.row] += shift;
            }
        }
    }

    /// Compute Nesterov-Todd scaling at (s, z) and lambda = W z.
    fn compute_scaling(&mut self) -> bool {
        for bi in 0..self.n_blocks {
            let blk = self.blocks[bi];
            let o = blk.row;
            if !blk.soc {
                let (s, z) = (self.s[o], self.z[o]);
                if !(s > 0.0 && z > 0.0) {
                    return false;
                }
                self.w[o] = sqrt(s / z);
                self.lambda[o] = sqrt(s * z);
                continue;
            }
            let k = blk.dim;
            let sn = soc_jnorm(&self.s[o..o + k]);
            let zn = soc_jnorm(&self.z[o..o + k]);
            if !(sn > 0.0 && zn > 0.0) {
                return false;
            }
            let mut sz = 0.0;
            for i in 0..k {
                sz += (self.s[o + i] / sn) * (self.z[o + i] / zn);
            }
            // Scaling point wbar = (s/|s|_J + J z/|z|_J) / (2 gamma); the matrix
            // W = beta (2 v v' - J) uses the "half-angle" vector
            // v = (wbar + e) / sqrt(2 (wbar_0 + 1)).
            let gamma = sqrt(0.5 * (1.0 + sz));
            let w0 = (self.s[o] / sn + self.z[o] / zn) / (2.0 * gamma);
            let scale = 1.0 / sqrt(2.0 * (w0 + 1.0));
            self.w[o] = (w0 + 1.0) * scale;
            for i in 1..k {
                self.w[o + i] = (self.s[o + i] / sn - self.z[o + i] / zn) / (2.0 * gamma) * scale;
            }
            self.beta[bi] = sqrt(sn / zn);
        }
        // lambda = W z for the cones.
        for bi in 0..self.n_blocks {
            let blk = self.blocks[bi];
            if blk.soc {
                let o = blk.row;
                let k = blk.dim;
                let mut tmp = [0.0; SOC_DIM_MAX];
                tmp[..k].copy_from_slice(&self.z[o..o + k]);
                soc_apply_w(&self.w[o..o + k], self.beta[bi], &mut tmp[..k], false);
                self.lambda[o..o + k].copy_from_slice(&tmp[..k]);
            }
        }
        true
    }

    /// In-place `v <- W v` (inverse = false) or `v <- W^-1 v` (inverse = true).
    fn apply_scaling(&self, v: &mut [f64], inverse: bool) {
        for (bi, blk) in self.blocks[..self.n_blocks].iter().enumerate() {
            let o = blk.row;
            if !blk.soc {
                if inverse {
                    v[o] /= self.w[o];
                } else {
                    v[o] *= self.w[o];
                }
            } else {
                soc_apply_w(
                    &self.w[o..o + blk.dim],
                    self.beta[bi],
                    &mut v[o..o + blk.dim],
                    inverse,
                );
            }
        }
    }

    fn set_identity_scaling(&mut self) {
        for bi in 0..self.n_blocks {
            let blk = self.blocks[bi];
            let o = blk.row;
            self.w[o] = 1.0;
            if blk.soc {
                for i in 1..blk.dim {
                    self.w[o + i] = 0.0;
                }
                self.beta[bi] = 1.0;
            }
        }
    }

    // ---- KKT system -------------------------------------------------------

    /// Form and factor H = G' W^-2 G and the equality Schur complement.
    fn factor(&mut self) -> bool {
        let n = self.n;
        for row in self.hmat[..n].iter_mut() {
            row[..n].fill(0.0);
        }
        if self.n_prefix > 0 {
            self.accumulate_prefix_blocks();
        }
        for bi in 0..self.n_blocks {
            let blk = self.blocks[bi];
            if blk.prefix.is_some() {
                continue;
            }
            let len = blk.sup_len;
            let k = blk.dim;
            // blk = W^-1 G_b, stored row-major k x len.
            self.blk[..k * len].copy_from_slice(&self.val[blk.val_start..blk.val_start + k * len]);
            if !blk.soc {
                let inv = 1.0 / self.w[blk.row];
                for v in &mut self.blk[..len] {
                    *v *= inv;
                }
            } else {
                let o = blk.row;
                let mut col = [0.0; SOC_DIM_MAX];
                for j in 0..len {
                    for r in 0..k {
                        col[r] = self.blk[r * len + j];
                    }
                    soc_apply_w(&self.w[o..o + k], self.beta[bi], &mut col[..k], true);
                    for r in 0..k {
                        self.blk[r * len + j] = col[r];
                    }
                }
            }
            // H += M' M, run pair by run pair, writing the lower triangle with
            // contiguous inner loops.
            let runs = &self.runs[blk.run_start..blk.run_start + blk.n_runs];
            let mut o1 = 0;
            for (i1, r1) in runs.iter().enumerate() {
                let (s1, l1) = (r1.start as usize, r1.len as usize);
                let mut o2 = 0;
                for r2 in &runs[..=i1] {
                    let (s2, l2) = (r2.start as usize, r2.len as usize);
                    for r in 0..k {
                        let mrow = &self.blk[r * len..(r + 1) * len];
                        if s1 == s2 {
                            for a in 0..l1 {
                                let ma = mrow[o1 + a];
                                let hrow = &mut self.hmat[s1 + a][s1..=s1 + a];
                                for (hv, &mb) in hrow.iter_mut().zip(&mrow[o1..=o1 + a]) {
                                    *hv += ma * mb;
                                }
                            }
                        } else if s1 > s2 {
                            for a in 0..l1 {
                                let ma = mrow[o1 + a];
                                let hrow = &mut self.hmat[s1 + a][s2..s2 + l2];
                                for (hv, &mb) in hrow.iter_mut().zip(&mrow[o2..o2 + l2]) {
                                    *hv += ma * mb;
                                }
                            }
                        } else {
                            for b in 0..l2 {
                                let mb = mrow[o2 + b];
                                let hrow = &mut self.hmat[s2 + b][s1..s1 + l1];
                                for (hv, &ma) in hrow.iter_mut().zip(&mrow[o1..o1 + l1]) {
                                    *hv += ma * mb;
                                }
                            }
                        }
                    }
                    o2 += l2;
                }
                o1 += l1;
            }
        }
        // Tiny static regularization keeps the factorization defined when the
        // scaling becomes extreme; iterative refinement removes its effect.
        for i in 0..n {
            self.hmat[i][i] += STATIC_REG;
        }
        if !cholesky(&mut self.hmat, n) {
            return false;
        }
        // Schur complement S = A H^-1 A'.
        let p = self.p;
        for e in 0..p {
            self.yh[e][..n].copy_from_slice(&self.a[e][..n]);
            chol_solve(&self.hmat, n, &mut self.yh[e]);
        }
        for i in 0..p {
            for j in 0..=i {
                let mut acc = 0.0;
                for k in 0..n {
                    acc += self.a[i][k] * self.yh[j][k];
                }
                self.schur[i][j] = acc;
            }
        }
        cholesky_small(&mut self.schur, p)
    }

    /// Add the prefix blocks' share of H. For a block, G_b = E (x) c' with
    /// E[r][comp_r] = scale_r and c_j = alpha + beta j (j < k), so
    /// G_b' W^-2 G_b = (E' W^-2 E) (x) c c'. Entries of c c' are
    /// alpha^2 + alpha beta (i + j) + beta^2 i j, so per component pair only
    /// three sums over k matter; suffix sums over k fill H in O(len^2).
    fn accumulate_prefix_blocks(&mut self) {
        let len = self.prefix_len;
        for a in 0..3 {
            for b in 0..3 {
                for t in 0..3 {
                    self.pt[a][b][t][..=len].fill(0.0);
                }
            }
        }
        for bi in 0..self.n_blocks {
            let blk = self.blocks[bi];
            let Some(pi) = blk.prefix else { continue };
            let pb = self.prefix[pi];
            let d = blk.dim;
            let o = blk.row;
            // M = W^-1 E, d x 3.
            let mut mcol = [[0.0; SOC_DIM_MAX]; 3];
            for (c, col) in mcol.iter_mut().enumerate() {
                for r in 0..d {
                    if pb.comp[r] == c as i8 {
                        col[r] = pb.scale[r];
                    }
                }
                soc_apply_w(&self.w[o..o + d], self.beta[bi], &mut col[..d], true);
            }
            let (a2, ab, b2) = (pb.alpha * pb.alpha, pb.alpha * pb.beta, pb.beta * pb.beta);
            for a in 0..3 {
                for b in 0..=a {
                    let mut kab = 0.0;
                    for r in 0..d {
                        kab += mcol[a][r] * mcol[b][r];
                    }
                    if kab != 0.0 {
                        self.pt[a][b][0][pb.k] += kab * a2;
                        self.pt[a][b][1][pb.k] += kab * ab;
                        self.pt[a][b][2][pb.k] += kab * b2;
                    }
                }
            }
        }
        for a in 0..3 {
            for b in 0..=a {
                // Suffix sums: S_t(m) = sum_{k >= m} T_t(k).
                let mut suf = [[0.0; PREFIX_LEN_MAX + 2]; 3];
                for t in 0..3 {
                    for m in (1..=len).rev() {
                        suf[t][m] = suf[t][m + 1] + self.pt[a][b][t][m];
                    }
                }
                let (ba, bb) = (self.prefix_base[a], self.prefix_base[b]);
                for i in 0..len {
                    for j in 0..len {
                        let (row, col) = if a == b {
                            if j > i {
                                continue;
                            }
                            (ba + i, bb + j)
                        } else if ba > bb {
                            (ba + i, bb + j)
                        } else {
                            // Store in the lower triangle.
                            (bb + j, ba + i)
                        };
                        let m = i.max(j) + 1;
                        let (fi, fj) = (i as f64, j as f64);
                        self.hmat[row][col] +=
                            suf[0][m] + suf[1][m] * (fi + fj) + suf[2][m] * fi * fj;
                    }
                }
            }
        }
    }

    /// Solve `[0 A' G'; A 0 0; G 0 -W^2] [dx; dy; dz] = [bx; by; bz]` with the
    /// right-hand side in `dx`, `dy`, `dz` (overwritten by the solution), using
    /// iterative refinement on the unreduced system.
    fn solve_kkt(&mut self) {
        let (n, m, p) = (self.n, self.m, self.p);
        self.kx[..n].copy_from_slice(&self.dx[..n]);
        self.ky[..p].copy_from_slice(&self.dy[..p]);
        self.kz[..m].copy_from_slice(&self.dz[..m]);
        self.solve_reduced();
        for _ in 0..REFINE_STEPS {
            self.sx[..n].copy_from_slice(&self.dx[..n]);
            self.sy[..p].copy_from_slice(&self.dy[..p]);
            self.sz[..m].copy_from_slice(&self.dz[..m]);
            // Residual of the unreduced system at the current solution.
            let mut rxv = [0.0; NV_MAX];
            for j in 0..n {
                let mut acc = 0.0;
                for i in 0..p {
                    acc += self.a[i][j] * self.sy[i];
                }
                rxv[j] = acc;
            }
            let sz = self.sz;
            self.gt_mul_add(&sz, &mut rxv);
            let mut ryv = [0.0; P_MAX];
            for i in 0..p {
                let mut acc = 0.0;
                for j in 0..n {
                    acc += self.a[i][j] * self.sx[j];
                }
                ryv[i] = acc;
            }
            let sx = self.sx;
            let mut gx = [0.0; M_MAX];
            self.g_mul(&sx, &mut gx);
            let mut w2z = sz;
            self.apply_scaling(&mut w2z, false);
            self.apply_scaling(&mut w2z, false);
            let mut worst: f64 = 0.0;
            for j in 0..n {
                self.dx[j] = self.kx[j] - rxv[j];
                worst = worst.max(self.dx[j].abs());
            }
            for i in 0..p {
                self.dy[i] = self.ky[i] - ryv[i];
                worst = worst.max(self.dy[i].abs());
            }
            for i in 0..m {
                self.dz[i] = self.kz[i] - (gx[i] - w2z[i]);
                worst = worst.max(self.dz[i].abs());
            }
            if worst == 0.0 {
                self.dx[..n].copy_from_slice(&self.sx[..n]);
                self.dy[..p].copy_from_slice(&self.sy[..p]);
                self.dz[..m].copy_from_slice(&self.sz[..m]);
                break;
            }
            self.solve_reduced();
            for j in 0..n {
                self.dx[j] += self.sx[j];
            }
            for i in 0..p {
                self.dy[i] += self.sy[i];
            }
            for i in 0..m {
                self.dz[i] += self.sz[i];
            }
        }
    }

    fn solve_reduced(&mut self) {
        let n = self.n;
        let m = self.m;
        let p = self.p;
        // r1 = bx + G' W^-2 bz
        self.tm1[..m].copy_from_slice(&self.dz[..m]);
        self.apply_scaling_tm1(true);
        self.apply_scaling_tm1(true);
        self.tn1[..n].copy_from_slice(&self.dx[..n]);
        let tm1 = self.tm1;
        let mut tn1 = self.tn1;
        self.gt_mul_add(&tm1, &mut tn1);
        // v = H^-1 r1
        chol_solve(&self.hmat, n, &mut tn1);
        // S dy = A v - by
        let mut rhs = [0.0; P_MAX];
        for i in 0..p {
            let mut acc = 0.0;
            for k in 0..n {
                acc += self.a[i][k] * tn1[k];
            }
            rhs[i] = acc - self.dy[i];
        }
        chol_solve_small(&self.schur, p, &mut rhs);
        // dx = v - Y dy
        for k in 0..n {
            let mut acc = tn1[k];
            for i in 0..p {
                acc -= self.yh[i][k] * rhs[i];
            }
            self.dx[k] = acc;
        }
        self.dy[..p].copy_from_slice(&rhs[..p]);
        // dz = W^-2 (G dx - bz)
        let dx = self.dx;
        let mut gdx = self.tm2;
        self.g_mul(&dx, &mut gdx);
        for i in 0..m {
            self.tm1[i] = gdx[i] - self.dz[i];
        }
        self.apply_scaling_tm1(true);
        self.apply_scaling_tm1(true);
        self.dz[..m].copy_from_slice(&self.tm1[..m]);
        self.tn1 = tn1;
    }

    fn apply_scaling_tm1(&mut self, inverse: bool) {
        let mut t = self.tm1;
        self.apply_scaling(&mut t, inverse);
        self.tm1 = t;
    }

    // ---- main loop --------------------------------------------------------

    pub fn solve(&mut self, settings: &Settings) -> SolveInfo {
        let n = self.n;
        let m = self.m;
        let p = self.p;
        let mut info = SolveInfo {
            status: SolveStatus::MaxIterations,
            iterations: 0,
            primal_cost: f64::NAN,
            dual_cost: f64::NAN,
            primal_residual: f64::NAN,
            dual_residual: f64::NAN,
            gap: f64::NAN,
        };
        if m == 0 {
            info.status = SolveStatus::NumericalError;
            return info;
        }

        let norm_c = norm(&self.c[..n]).max(1.0);
        let norm_bh =
            sqrt(dot(&self.b[..p], &self.b[..p]) + dot(&self.h[..m], &self.h[..m])).max(1.0);

        // Initial point: KKT system with W = I, rhs (-c, b, h).
        self.set_identity_scaling();
        if !self.factor() {
            info.status = SolveStatus::NumericalError;
            return info;
        }
        for j in 0..n {
            self.dx[j] = -self.c[j];
        }
        self.dy[..p].copy_from_slice(&self.b[..p]);
        self.dz[..m].copy_from_slice(&self.h[..m]);
        self.solve_kkt();
        self.x[..n].copy_from_slice(&self.dx[..n]);
        self.y[..p].copy_from_slice(&self.dy[..p]);
        for i in 0..m {
            self.s[i] = -self.dz[i];
            self.z[i] = self.dz[i];
        }
        let mut s = self.s;
        self.push_into_cone(&mut s);
        self.s = s;
        let mut z = self.z;
        self.push_into_cone(&mut z);
        self.z = z;

        let deg = self.degree();
        for iter in 0..=settings.max_iter {
            // Residuals.
            // rx = A'y + G'z + c
            for j in 0..n {
                let mut acc = self.c[j];
                for i in 0..p {
                    acc += self.a[i][j] * self.y[i];
                }
                self.rx[j] = acc;
            }
            let zc = self.z;
            let mut rx = self.rx;
            self.gt_mul_add(&zc, &mut rx);
            self.rx = rx;
            // ry = A x - b
            for i in 0..p {
                let mut acc = -self.b[i];
                for j in 0..n {
                    acc += self.a[i][j] * self.x[j];
                }
                self.ry[i] = acc;
            }
            // rz = G x + s - h
            let xc = self.x;
            let mut rz = self.rz;
            self.g_mul(&xc, &mut rz);
            for i in 0..m {
                rz[i] += self.s[i] - self.h[i];
            }
            self.rz = rz;

            let gap = dot(&self.s[..m], &self.z[..m]);
            let pcost = dot(&self.c[..n], &self.x[..n]);
            let dcost = -dot(&self.h[..m], &self.z[..m]) - dot(&self.b[..p], &self.y[..p]);
            let pres = sqrt(dot(&self.ry[..p], &self.ry[..p]) + dot(&self.rz[..m], &self.rz[..m]))
                / norm_bh;
            let dres = norm(&self.rx[..n]) / norm_c;
            info.iterations = iter;
            info.primal_cost = pcost;
            info.dual_cost = dcost;
            info.primal_residual = pres;
            info.dual_residual = dres;
            info.gap = gap;

            let relgap = if pcost < 0.0 {
                gap / -pcost
            } else if dcost > 0.0 {
                gap / dcost
            } else {
                f64::INFINITY
            };
            if pres <= settings.feastol
                && dres <= settings.feastol
                && (gap <= settings.abstol || relgap <= settings.reltol)
            {
                info.status = SolveStatus::Optimal;
                return info;
            }
            // Infeasibility certificates (approximate, from diverging iterates).
            let hz_by = dot(&self.h[..m], &self.z[..m]) + dot(&self.b[..p], &self.y[..p]);
            if hz_by < 0.0 {
                let mut gtz = [0.0; NV_MAX];
                self.gt_mul_add(&zc, &mut gtz);
                for j in 0..n {
                    for i in 0..p {
                        gtz[j] += self.a[i][j] * self.y[i];
                    }
                }
                if norm(&gtz[..n]) / -hz_by <= settings.feastol * 10.0 && iter > 3 {
                    info.status = SolveStatus::PrimalInfeasible;
                    return info;
                }
            }
            if pcost < 0.0 {
                let mut gx = [0.0; M_MAX];
                self.g_mul(&xc, &mut gx);
                let mut r = 0.0;
                for i in 0..m {
                    let v = gx[i] + self.s[i];
                    r += v * v;
                }
                for i in 0..p {
                    let mut acc = 0.0;
                    for j in 0..n {
                        acc += self.a[i][j] * self.x[j];
                    }
                    r += acc * acc;
                }
                if sqrt(r) / -pcost <= settings.feastol * 10.0 && iter > 3 {
                    info.status = SolveStatus::DualInfeasible;
                    return info;
                }
            }
            if iter == settings.max_iter {
                break;
            }
            if !(pres.is_finite() && dres.is_finite() && gap.is_finite()) {
                info.status = SolveStatus::NumericalError;
                return info;
            }

            if !self.compute_scaling() || !self.factor() {
                info.status = SolveStatus::NumericalError;
                return info;
            }
            let mu = gap / deg;

            // Predictor (affine) and corrector directions.
            let mut sigma = 0.0;
            for pass in 0..2 {
                // ds_target = -lambda o lambda [- (W^-1 dsa) o (W dza) + sigma mu e]
                let mut target = [0.0; M_MAX];
                self.cone_prod(&self.lambda, &self.lambda, &mut target);
                for v in &mut target[..m] {
                    *v = -*v;
                }
                if pass == 1 {
                    let mut a1 = self.dsa;
                    self.apply_scaling(&mut a1, true);
                    let mut a2 = self.dza;
                    self.apply_scaling(&mut a2, false);
                    let mut pr = [0.0; M_MAX];
                    self.cone_prod(&a1, &a2, &mut pr);
                    for i in 0..m {
                        target[i] -= pr[i];
                    }
                    for blk in &self.blocks[..self.n_blocks] {
                        target[blk.row] += sigma * mu;
                    }
                }
                // v = lambda \ target
                let mut v = [0.0; M_MAX];
                self.cone_div(&self.lambda, &target, &mut v);
                // bz = -rz - W v
                let mut wv = v;
                self.apply_scaling(&mut wv, false);
                for j in 0..n {
                    self.dx[j] = -self.rx[j];
                }
                for i in 0..p {
                    self.dy[i] = -self.ry[i];
                }
                for i in 0..m {
                    self.dz[i] = -self.rz[i] - wv[i];
                }
                self.solve_kkt();
                // ds = W (v - W dz)
                let mut wdz = self.dz;
                self.apply_scaling(&mut wdz, false);
                for i in 0..m {
                    self.ds[i] = v[i] - wdz[i];
                }
                let mut ds = self.ds;
                self.apply_scaling(&mut ds, false);
                self.ds = ds;

                let s_cur = self.s;
                let z_cur = self.z;
                let step = self
                    .max_step(&s_cur, &self.ds)
                    .min(self.max_step(&z_cur, &self.dz));
                if pass == 0 {
                    let alpha = step.min(1.0);
                    let mut gap_aff = 0.0;
                    for i in 0..m {
                        gap_aff +=
                            (self.s[i] + alpha * self.ds[i]) * (self.z[i] + alpha * self.dz[i]);
                    }
                    let ratio = (gap_aff / gap).clamp(0.0, 1.0);
                    sigma = ratio * ratio * ratio;
                    self.dsa = self.ds;
                    self.dza = self.dz;
                } else {
                    let alpha = (0.99 * step).min(1.0);
                    for j in 0..n {
                        self.x[j] += alpha * self.dx[j];
                    }
                    for i in 0..p {
                        self.y[i] += alpha * self.dy[i];
                    }
                    for i in 0..m {
                        self.s[i] += alpha * self.ds[i];
                        self.z[i] += alpha * self.dz[i];
                    }
                }
            }
        }
        info
    }

    /// out = u o v (Jordan product per cone).
    fn cone_prod(&self, u: &[f64], v: &[f64], out: &mut [f64]) {
        for blk in &self.blocks[..self.n_blocks] {
            let o = blk.row;
            if !blk.soc {
                out[o] = u[o] * v[o];
                continue;
            }
            let k = blk.dim;
            let mut d = 0.0;
            for i in 0..k {
                d += u[o + i] * v[o + i];
            }
            for i in 1..k {
                out[o + i] = u[o] * v[o + i] + v[o] * u[o + i];
            }
            out[o] = d;
        }
    }

    /// out = l \ v, i.e. the solution of l o out = v.
    fn cone_div(&self, l: &[f64], v: &[f64], out: &mut [f64]) {
        for blk in &self.blocks[..self.n_blocks] {
            let o = blk.row;
            if !blk.soc {
                out[o] = v[o] / l[o];
                continue;
            }
            let k = blk.dim;
            let l0 = l[o];
            let mut l1l1 = 0.0;
            let mut l1v1 = 0.0;
            for i in 1..k {
                l1l1 += l[o + i] * l[o + i];
                l1v1 += l[o + i] * v[o + i];
            }
            let det = l0 * l0 - l1l1;
            let u0 = (l0 * v[o] - l1v1) / det;
            out[o] = u0;
            for i in 1..k {
                out[o + i] = (v[o + i] - u0 * l[o + i]) / l0;
            }
        }
    }
}

impl Default for Socp {
    fn default() -> Self {
        Socp::new()
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut acc = 0.0;
    for i in 0..a.len() {
        acc += a[i] * b[i];
    }
    acc
}

fn norm(a: &[f64]) -> f64 {
    sqrt(dot(a, a))
}

/// sqrt(t^2 - ||v||^2) computed as sqrt((t - ||v||)(t + ||v||)).
fn soc_jnorm(x: &[f64]) -> f64 {
    let mut nv = 0.0;
    for &xi in &x[1..] {
        nv += xi * xi;
    }
    let nv = sqrt(nv);
    let prod = (x[0] - nv) * (x[0] + nv);
    if prod > 0.0 && x[0] > 0.0 {
        sqrt(prod)
    } else {
        0.0
    }
}

/// Apply the NT scaling of one SOC (vector `wb` = v, beta) to `v` in place.
/// W = beta (2 w w' - J), W^-1 = (2 J w w' J - J) / beta.
fn soc_apply_w(wb: &[f64], beta: f64, v: &mut [f64], inverse: bool) {
    let k = v.len();
    if !inverse {
        let mut t = 0.0;
        for i in 0..k {
            t += wb[i] * v[i];
        }
        v[0] = beta * (2.0 * wb[0] * t - v[0]);
        for i in 1..k {
            v[i] = beta * (2.0 * wb[i] * t + v[i]);
        }
    } else {
        let mut t = wb[0] * v[0];
        for i in 1..k {
            t -= wb[i] * v[i];
        }
        v[0] = (2.0 * wb[0] * t - v[0]) / beta;
        for i in 1..k {
            v[i] = (-2.0 * wb[i] * t + v[i]) / beta;
        }
    }
}

/// Smallest strictly positive root of a t^2 + b t + c (c > 0), or +inf.
fn smallest_positive_root(a: f64, b: f64, c: f64) -> f64 {
    let scale = a.abs().max(b.abs()).max(c.abs());
    if scale == 0.0 {
        return f64::INFINITY;
    }
    if a.abs() <= 1e-14 * scale {
        return if b < 0.0 { -c / b } else { f64::INFINITY };
    }
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 {
        return f64::INFINITY;
    }
    let sq = sqrt(disc);
    let q = if b >= 0.0 {
        -0.5 * (b + sq)
    } else {
        -0.5 * (b - sq)
    };
    let mut best = f64::INFINITY;
    let r1 = q / a;
    if r1 > 0.0 {
        best = r1;
    }
    if q != 0.0 {
        let r2 = c / q;
        if r2 > 0.0 && r2 < best {
            best = r2;
        }
    }
    best
}

/// Dot product with eight independent partial sums: fixed summation order
/// (deterministic) while letting the compiler pipeline and vectorize.
#[inline]
fn dot_fast(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    let mut acc = [0.0f64; 8];
    let (ca, ra) = a.as_chunks::<8>();
    let (cb, rb) = b.as_chunks::<8>();
    for (x, y) in ca.iter().zip(cb) {
        for l in 0..8 {
            acc[l] += x[l] * y[l];
        }
    }
    let mut tail = 0.0;
    for (x, y) in ra.iter().zip(rb) {
        tail += x * y;
    }
    ((acc[0] + acc[4]) + (acc[1] + acc[5])) + ((acc[2] + acc[6]) + (acc[3] + acc[7])) + tail
}

/// In-place lower Cholesky of the leading n x n block (lower triangle used).
fn cholesky(a: &mut [[f64; NV_MAX]; NV_MAX], n: usize) -> bool {
    for j in 0..n {
        let d = a[j][j] - dot_fast(&a[j][..j], &a[j][..j]);
        if !d.is_finite() || d <= 0.0 {
            return false;
        }
        let d = sqrt(d);
        a[j][j] = d;
        let inv = 1.0 / d;
        for i in j + 1..n {
            let (head, tail) = a.split_at_mut(i);
            let rj = &head[j];
            let ri = &mut tail[0];
            ri[j] = (ri[j] - dot_fast(&ri[..j], &rj[..j])) * inv;
        }
    }
    true
}

fn chol_solve(l: &[[f64; NV_MAX]; NV_MAX], n: usize, b: &mut [f64; NV_MAX]) {
    for i in 0..n {
        b[i] = (b[i] - dot_fast(&l[i][..i], &b[..i])) / l[i][i];
    }
    // Backward substitution with L', column-oriented so rows are read contiguously.
    for i in (0..n).rev() {
        b[i] /= l[i][i];
        let bi = b[i];
        let row = &l[i][..i];
        for k in 0..i {
            b[k] -= row[k] * bi;
        }
    }
}

fn cholesky_small(a: &mut [[f64; P_MAX]; P_MAX], n: usize) -> bool {
    for j in 0..n {
        let mut d = a[j][j];
        for k in 0..j {
            d -= a[j][k] * a[j][k];
        }
        if !d.is_finite() || d <= 0.0 {
            return false;
        }
        let d = sqrt(d);
        a[j][j] = d;
        for i in j + 1..n {
            let mut acc = a[i][j];
            for k in 0..j {
                acc -= a[i][k] * a[j][k];
            }
            a[i][j] = acc / d;
        }
    }
    true
}

fn chol_solve_small(l: &[[f64; P_MAX]; P_MAX], n: usize, b: &mut [f64; P_MAX]) {
    for i in 0..n {
        let mut acc = b[i];
        for k in 0..i {
            acc -= l[i][k] * b[k];
        }
        b[i] = acc / l[i][i];
    }
    for i in (0..n).rev() {
        let mut acc = b[i];
        for k in i + 1..n {
            acc -= l[k][i] * b[k];
        }
        b[i] = acc / l[i][i];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::boxed::Box;

    #[test]
    fn small_lp() {
        // min -x0 - x1  s.t. x0 + 2 x1 <= 4, 3 x0 + x1 <= 6, x >= 0  -> (1.6, 1.2)
        let mut s = Box::new(Socp::new());
        s.reset(2).unwrap();
        s.set_cost(0, -1.0);
        s.set_cost(1, -1.0);
        s.add_block(false, &[Run::new(0, 2)], &[1.0, 2.0], &[4.0])
            .unwrap();
        s.add_block(false, &[Run::new(0, 2)], &[3.0, 1.0], &[6.0])
            .unwrap();
        s.add_block(false, &[Run::col(0)], &[-1.0], &[0.0]).unwrap();
        s.add_block(false, &[Run::col(1)], &[-1.0], &[0.0]).unwrap();
        let info = s.solve(&Settings::default());
        assert_eq!(info.status, SolveStatus::Optimal);
        assert!((s.x()[0] - 1.6).abs() < 1e-6 && (s.x()[1] - 1.2).abs() < 1e-6);
    }

    #[test]
    fn socp_with_equalities() {
        // min t s.t. ||(y, w)|| <= t, y = 1, w = 2  ->  t = sqrt(5)
        let mut s = Box::new(Socp::new());
        s.reset(3).unwrap();
        s.set_cost(0, 1.0);
        s.add_block(
            true,
            &[Run::new(0, 3)],
            &[-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0],
            &[0.0; 3],
        )
        .unwrap();
        s.add_equality(&[0.0, 1.0, 0.0], 1.0).unwrap();
        s.add_equality(&[0.0, 0.0, 1.0], 2.0).unwrap();
        let info = s.solve(&Settings::default());
        assert_eq!(info.status, SolveStatus::Optimal);
        assert!((s.x()[0] - 5f64.sqrt()).abs() < 1e-6);
    }

    #[test]
    fn projection_onto_disc_boundary() {
        // min x + y s.t. ||(x, y)|| <= 1  ->  (-1/sqrt2, -1/sqrt2)
        let mut s = Box::new(Socp::new());
        s.reset(2).unwrap();
        s.set_cost(0, 1.0);
        s.set_cost(1, 1.0);
        s.add_block(
            true,
            &[Run::new(0, 2)],
            &[0.0, 0.0, -1.0, 0.0, 0.0, -1.0],
            &[1.0, 0.0, 0.0],
        )
        .unwrap();
        let info = s.solve(&Settings::default());
        assert_eq!(info.status, SolveStatus::Optimal);
        let r = 0.5f64.sqrt();
        assert!((s.x()[0] + r).abs() < 1e-6 && (s.x()[1] + r).abs() < 1e-6);
    }

    #[test]
    fn detects_primal_infeasibility() {
        // x <= -1 and x >= 1
        let mut s = Box::new(Socp::new());
        s.reset(1).unwrap();
        s.set_cost(0, 1.0);
        s.add_block(false, &[Run::col(0)], &[1.0], &[-1.0]).unwrap();
        s.add_block(false, &[Run::col(0)], &[-1.0], &[-1.0])
            .unwrap();
        let info = s.solve(&Settings::default());
        assert_eq!(info.status, SolveStatus::PrimalInfeasible, "{info:?}");
    }

    #[test]
    fn rejects_bad_structure() {
        let mut s = Box::new(Socp::new());
        s.reset(2).unwrap();
        s.add_block(
            true,
            &[Run::new(0, 2)],
            &[-1.0, 0.0, 0.0, -1.0],
            &[0.0, 0.0],
        )
        .unwrap();
        assert_eq!(
            s.add_block(false, &[Run::col(0)], &[1.0], &[0.0]),
            Err(BuildError::OrthantAfterCone)
        );
        assert_eq!(
            s.add_block(true, &[Run::col(5)], &[1.0], &[0.0]),
            Err(BuildError::BadDimension)
        );
        assert_eq!(
            s.add_block(true, &[Run::new(0, 2), Run::col(1)], &[0.0; 3], &[0.0]),
            Err(BuildError::BadDimension)
        );
    }
}
