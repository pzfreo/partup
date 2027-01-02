//! Bounded, dependency-tracked incremental prefix cache for Partdown builds.
//!
//! Reuses unchanged feature prefixes `(version, first, hole, following[0..k])`
//! across successive edits in long-lived workflows (editors, agents, servers)
//! while verifying exact IR equality, `named` operand completeness, non-empty
//! solid state, and terminal-fallback boundaries. Falls back to a fresh build
//! whenever validity or dependency equivalence is uncertain.

use crate::ir::{Boolean, Motion, Operation, SweepFeature, ThroughHole, Topology};
use crate::{Compiled, LanguageVersion, Model, Result};
use springrep::{
    geom::{Curve, Surface},
    topo::Brep,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

/// Default maximum number of cached prefix checkpoints retained in an [`IncrementalCache`].
pub const DEFAULT_MAX_ENTRIES: usize = 64;
/// Default approximate memory ceiling (64 MiB) for cached B-rep checkpoints.
pub const DEFAULT_MAX_BYTES: usize = 64 * 1024 * 1024;

/// Execution and cache-reuse counters recorded for the most recent compilation.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct BuildStats {
    /// Total modeling steps in the compiled part (`1` for initial stock + `following.len()`).
    pub total_steps: usize,
    /// Prefix steps satisfied directly from cached checkpoints without re-executing geometry.
    pub reused_steps: usize,
    /// Geometry steps actually executed during this compilation (including any support queries).
    pub executed_steps: usize,
    /// Intermediate `SupportCache` prefix queries answered directly from the incremental cache.
    pub support_cache_hits: usize,
    /// Intermediate `SupportCache` prefix queries that required executing at least one step.
    pub support_cache_misses: usize,
    /// True when the build bypassed incremental caching and ran fresh (for example,
    /// sculpt, limb, or mesh stock).
    pub fallback_fresh: bool,
    /// Number of prefix checkpoints currently retained in the cache after this compile.
    pub cache_entries: usize,
    /// Approximate heap memory (in bytes) retained by cached checkpoints after this compile.
    pub retained_bytes: usize,
}

/// Distinguishes whether a cached checkpoint came from a terminal-only fallback,
/// a fallback executed only because trailing operations skipped a terminal-only
/// fallback, or a scope-independent step valid in both positions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum CheckpointScope {
    Any,
    TerminalOnly,
    NonTerminalOnly,
}

pub(crate) struct PrefixHit {
    pub(crate) prefix_len: usize,
    pub(crate) from_prior_compile: bool,
    pub(crate) scope: CheckpointScope,
    pub(crate) solid: Brep,
    pub(crate) named: BTreeMap<String, Brep>,
    pub(crate) feature_kinds: BTreeMap<String, Boolean>,
    pub(crate) topology: Option<Topology>,
    pub(crate) warnings: Vec<(Option<usize>, String)>,
}

struct CacheEntry {
    key_hash: u64,
    scope: CheckpointScope,
    version: LanguageVersion,
    first: SweepFeature,
    hole: Option<ThroughHole>,
    ops: Vec<Operation>,
    solid: Brep,
    named: BTreeMap<String, Brep>,
    feature_kinds: BTreeMap<String, Boolean>,
    topology: Option<Topology>,
    warnings: Vec<(Option<usize>, String)>,
    approx_bytes: usize,
    last_used: u64,
    created_gen: u64,
}

/// Bounded LRU prefix cache for repeated compilations of edited Partdown designs.
///
/// Owned by the caller (no global state). Each entry stores the exact resolved IR
/// prefix `(LanguageVersion, first, hole, following[0..k])` alongside its built B-rep,
/// retained named operands, and optional topology so parameter changes, language
/// version changes, placement edits, feature renames, and edited sibling files
/// automatically invalidate affected suffixes with zero hash-collision ambiguity.
pub struct IncrementalCache {
    max_entries: usize,
    max_bytes: usize,
    retained_bytes: usize,
    tick: u64,
    compile_gen: u64,
    entries: Vec<CacheEntry>,
    stats: BuildStats,
    /// Tracks whether the current compilation fell back to a fresh build at any point.
    current_fallback: bool,
    /// Geometry steps executed during the current compilation.
    current_executed: usize,
    /// Deepest prefix (in steps, `1 + prefix_len`) reused from a prior compilation.
    current_prior_reused: usize,
    current_support_hits: usize,
    current_support_misses: usize,
    finished: bool,
}

impl std::fmt::Debug for IncrementalCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("IncrementalCache")
            .field("max_entries", &self.max_entries)
            .field("max_bytes", &self.max_bytes)
            .field("entries", &self.entries.len())
            .field("retained_bytes", &self.retained_bytes)
            .field("last_stats", &self.stats)
            .finish()
    }
}

impl Default for IncrementalCache {
    fn default() -> Self {
        Self::new()
    }
}

impl IncrementalCache {
    /// Create a new cache with default bounds (`64` entries, `64 MiB`).
    pub fn new() -> Self {
        Self::with_limits(DEFAULT_MAX_ENTRIES, DEFAULT_MAX_BYTES)
    }

    /// Create a new cache with explicit entry-count and approximate byte limits.
    pub fn with_limits(max_entries: usize, max_bytes: usize) -> Self {
        Self {
            max_entries,
            max_bytes,
            retained_bytes: 0,
            tick: 0,
            compile_gen: 0,
            entries: Vec::new(),
            stats: BuildStats::default(),
            current_fallback: false,
            current_executed: 0,
            current_prior_reused: 0,
            current_support_hits: 0,
            current_support_misses: 0,
            finished: true,
        }
    }

    /// Remove all cached checkpoints and reset retained memory to zero.
    pub fn clear(&mut self) {
        self.entries.clear();
        self.retained_bytes = 0;
        self.stats = BuildStats::default();
    }

    /// Number of cached prefix checkpoints currently retained.
    pub fn entries(&self) -> usize {
        self.entries.len()
    }

    /// Approximate heap memory (in bytes) retained by cached checkpoints.
    pub fn retained_bytes(&self) -> usize {
        self.retained_bytes
    }

    /// Statistics recorded for the most recent compilation performed through this cache.
    pub fn last_stats(&self) -> &BuildStats {
        &self.stats
    }

    /// Compile an in-memory Partdown part while reusing unchanged feature prefixes.
    pub fn compile(
        &mut self,
        part: &crate::ast::Part,
        overrides: &BTreeMap<String, f64>,
    ) -> Result<Compiled> {
        crate::eval::compile_with_cache(part, overrides, self)
    }

    /// Compile a Partdown part with sibling file resolution while reusing unchanged prefixes.
    pub fn compile_at(
        &mut self,
        part: &crate::ast::Part,
        overrides: &BTreeMap<String, f64>,
        source: &Path,
    ) -> Result<Compiled> {
        crate::eval::compile_at_with_cache(part, overrides, source, self)
    }

    /// Compile an in-memory part without short-circuiting on failing design checks,
    /// reusing unchanged feature prefixes.
    pub fn compile_report(
        &mut self,
        part: &crate::ast::Part,
        overrides: &BTreeMap<String, f64>,
    ) -> Result<Compiled> {
        crate::eval::compile_report_with_cache(part, overrides, self)
    }

    /// Compile a part with sibling file resolution without short-circuiting on
    /// failing design checks, reusing unchanged feature prefixes.
    pub fn compile_at_report(
        &mut self,
        part: &crate::ast::Part,
        overrides: &BTreeMap<String, f64>,
        source: &Path,
    ) -> Result<Compiled> {
        crate::eval::compile_at_report_with_cache(part, overrides, source, self)
    }

    /// Compile a part with sibling file resolution and explicit [`crate::CompileOptions`]
    /// without short-circuiting on failing design checks, reusing unchanged prefixes.
    pub fn compile_at_report_with_options(
        &mut self,
        part: &crate::ast::Part,
        overrides: &BTreeMap<String, f64>,
        source: &Path,
        options: crate::CompileOptions,
    ) -> Result<Compiled> {
        crate::eval::compile_at_report_with_cache_options(part, overrides, source, options, self)
    }

    pub(crate) fn begin_compile(&mut self) {
        self.compile_gen += 1;
        self.current_fallback = false;
        self.current_executed = 0;
        self.current_prior_reused = 0;
        self.current_support_hits = 0;
        self.current_support_misses = 0;
        self.finished = false;
        self.stats = BuildStats::default();
    }

    pub(crate) fn ensure_finished(&mut self) {
        if !self.finished {
            self.finish_compile(0);
        }
    }

    pub(crate) fn record_executed(&mut self, steps: usize) {
        self.current_executed += steps;
    }

    pub(crate) fn record_support_query(&mut self, hit: bool) {
        if hit {
            self.current_support_hits += 1;
        } else {
            self.current_support_misses += 1;
        }
    }

    pub(crate) fn record_fallback_fresh(&mut self) {
        self.current_fallback = true;
    }

    pub(crate) fn finish_compile(&mut self, total_steps: usize) {
        self.finished = true;
        let reused_steps = if self.current_fallback {
            0
        } else if total_steps > 0 {
            self.current_prior_reused.min(total_steps)
        } else {
            self.current_prior_reused
        };
        self.stats = BuildStats {
            total_steps,
            reused_steps,
            executed_steps: self.current_executed,
            support_cache_hits: self.current_support_hits,
            support_cache_misses: self.current_support_misses,
            fallback_fresh: self.current_fallback,
            cache_entries: self.entries.len(),
            retained_bytes: self.retained_bytes,
        };
    }

    /// Find the longest valid cached prefix `0..=k` (`k <= m.following.len()`) whose
    /// resolved IR matches `m` exactly, satisfies all `needed` operand names defined in
    /// `0..k`, and respects terminal/non-terminal fallback scope boundaries.
    pub(crate) fn lookup_longest(
        &mut self,
        m: &Model,
        version: LanguageVersion,
        hashes: &[u64],
        needed: &BTreeSet<&str>,
    ) -> Option<PrefixHit> {
        if self.entries.is_empty() {
            return None;
        }
        // Search from longest prefix down to 0 so we reuse as much work as possible.
        for k in (0..=m.following.len()).rev() {
            let target_hash = hashes[k];
            let is_terminal = k == m.following.len();
            let mut found_idx = None;
            for (idx, entry) in self.entries.iter().enumerate() {
                let scope_ok = match entry.scope {
                    CheckpointScope::Any => true,
                    CheckpointScope::TerminalOnly => is_terminal,
                    CheckpointScope::NonTerminalOnly => !is_terminal,
                };
                if !scope_ok
                    || entry.key_hash != target_hash
                    || entry.ops.len() != k
                    || entry.version != version
                    || entry.first != m.first
                    || entry.hole != m.hole
                    || entry.ops.as_slice() != &m.following[..k]
                {
                    continue;
                }
                // Verify every feature defined in this prefix that downstream ops need
                // is actually present in `entry.named`.
                if !prefix_has_needed(m, k, needed, &entry.named) {
                    continue;
                }
                found_idx = Some(idx);
                break;
            }
            if let Some(idx) = found_idx {
                self.tick += 1;
                let from_prior = self.entries[idx].created_gen < self.compile_gen;
                if from_prior {
                    self.current_prior_reused = self.current_prior_reused.max(1 + k);
                }
                let entry = &mut self.entries[idx];
                entry.last_used = self.tick;
                return Some(PrefixHit {
                    prefix_len: k,
                    from_prior_compile: from_prior,
                    scope: entry.scope,
                    solid: entry.solid.clone(),
                    named: entry.named.clone(),
                    feature_kinds: entry.feature_kinds.clone(),
                    topology: entry.topology.clone(),
                    warnings: entry.warnings.clone(),
                });
            }
        }
        None
    }

    /// Insert or refresh a checkpoint for prefix `0..=prefix_len`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn store(
        &mut self,
        version: LanguageVersion,
        m: &Model,
        prefix_len: usize,
        key_hash: u64,
        solid: &Brep,
        named: &BTreeMap<String, Brep>,
        feature_kinds: &BTreeMap<String, Boolean>,
        topology: Option<Topology>,
        warnings: &[(Option<usize>, String)],
        scope: CheckpointScope,
    ) {
        if self.max_entries == 0 || self.max_bytes == 0 || solid.solid_ids().next().is_none() {
            return;
        }
        let ops = &m.following[..prefix_len];
        let approx_bytes = estimate_entry_bytes(&m.first, ops, solid, named);
        if approx_bytes > self.max_bytes {
            return;
        }
        self.tick += 1;
        // Update an existing entry only when both IR prefix AND fallback scope match,
        // so terminal-only and non-terminal fallback states never overwrite each other.
        for entry in &mut self.entries {
            if entry.key_hash == key_hash
                && entry.scope == scope
                && entry.ops.len() == prefix_len
                && entry.version == version
                && entry.first == m.first
                && entry.hole == m.hole
                && entry.ops.as_slice() == ops
            {
                let mut merged_named = entry.named.clone();
                for (k, v) in named {
                    merged_named.entry(k.clone()).or_insert_with(|| v.clone());
                }
                for (k, &v) in feature_kinds {
                    entry.feature_kinds.entry(k.clone()).or_insert(v);
                }
                let merged_bytes = estimate_entry_bytes(&m.first, ops, &entry.solid, &merged_named);
                if merged_bytes <= self.max_bytes {
                    self.retained_bytes = self
                        .retained_bytes
                        .saturating_sub(entry.approx_bytes)
                        .saturating_add(merged_bytes);
                    entry.named = merged_named;
                    entry.approx_bytes = merged_bytes;
                } else {
                    // Incoming `named` already fits within `max_bytes`; prefer the newly
                    // requested operand set over silently dropping it.
                    self.retained_bytes = self
                        .retained_bytes
                        .saturating_sub(entry.approx_bytes)
                        .saturating_add(approx_bytes);
                    entry.named = named.clone();
                    entry.approx_bytes = approx_bytes;
                }
                if entry.topology.is_none() && topology.is_some() {
                    entry.topology = topology;
                }
                entry.warnings = warnings.to_vec();
                entry.created_gen = self.compile_gen;
                entry.last_used = self.tick;
                self.evict_over_budget();
                return;
            }
        }
        self.entries.push(CacheEntry {
            key_hash,
            scope,
            version,
            first: m.first.clone(),
            hole: m.hole.clone(),
            ops: ops.to_vec(),
            solid: solid.clone(),
            named: named.clone(),
            feature_kinds: feature_kinds.clone(),
            topology,
            warnings: warnings.to_vec(),
            approx_bytes,
            last_used: self.tick,
            created_gen: self.compile_gen,
        });
        self.retained_bytes = self.retained_bytes.saturating_add(approx_bytes);
        self.evict_over_budget();
    }

    /// Attach a freshly computed [`Topology`] to an already-cached exact checkpoint.
    pub(crate) fn attach_topology(
        &mut self,
        version: LanguageVersion,
        m: &Model,
        prefix_len: usize,
        scope: CheckpointScope,
        topo: &Topology,
    ) {
        if self.entries.is_empty() {
            return;
        }
        let ops = &m.following[..prefix_len];
        let key_hash = compute_prefix_hash(version, &m.first, &m.hole, ops);
        for entry in &mut self.entries {
            if entry.key_hash == key_hash
                && entry.scope == scope
                && entry.ops.len() == prefix_len
                && entry.version == version
                && entry.first == m.first
                && entry.hole == m.hole
                && entry.ops.as_slice() == ops
            {
                if entry.topology.is_none() {
                    entry.topology = Some(topo.clone());
                }
                self.tick += 1;
                entry.last_used = self.tick;
                break;
            }
        }
    }

    fn evict_over_budget(&mut self) {
        while self.entries.len() > self.max_entries || self.retained_bytes > self.max_bytes {
            let Some((victim_idx, _)) = self
                .entries
                .iter()
                .enumerate()
                .min_by_key(|(_, e)| e.last_used)
            else {
                break;
            };
            let removed = self.entries.swap_remove(victim_idx);
            self.retained_bytes = self.retained_bytes.saturating_sub(removed.approx_bytes);
        }
    }
}

fn prefix_has_needed(
    m: &Model,
    prefix_len: usize,
    needed: &BTreeSet<&str>,
    named: &BTreeMap<String, Brep>,
) -> bool {
    if needed.contains(m.first.feature.as_str()) && !named.contains_key(&m.first.feature) {
        return false;
    }
    for op in &m.following[..prefix_len] {
        let fname = op.feature_name();
        if !fname.is_empty() && needed.contains(fname) && !named.contains_key(fname) {
            return false;
        }
    }
    true
}

/// Deterministic FNV-1a 64-bit hasher for canonical IR debug/byte streams.
/// Used strictly as a fast bucket filter; cache hits always verify exact IR equality.
struct Fnv64(u64);

impl Fnv64 {
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0000_0100_0000_01b3;

    fn new() -> Self {
        Self(Self::OFFSET)
    }

    fn write_bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(Self::PRIME);
        }
    }

    fn finish(&self) -> u64 {
        self.0
    }
}

impl std::fmt::Write for Fnv64 {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        self.write_bytes(s.as_bytes());
        Ok(())
    }
}

fn hash_motion(h: &mut Fnv64, motion: &Motion) {
    use std::fmt::Write;
    match motion {
        Motion::StepStock(bytes, frame) => {
            h.write_bytes(b"StepStock:");
            h.write_bytes(&(bytes.len() as u64).to_le_bytes());
            h.write_bytes(bytes);
            let _ = write!(h, ";{frame:?};");
        }
        Motion::StepStockScaled {
            data: bytes,
            origin: frame,
            scale,
        } => {
            h.write_bytes(b"StepStockScaled:");
            h.write_bytes(&(bytes.len() as u64).to_le_bytes());
            h.write_bytes(bytes);
            let _ = write!(h, ";{frame:?};{scale:?};");
        }
        Motion::StepSheet {
            data: bytes,
            origin: frame,
            scale,
            thick_front,
            thick_back,
        } => {
            h.write_bytes(b"StepSheet:");
            h.write_bytes(&(bytes.len() as u64).to_le_bytes());
            h.write_bytes(bytes);
            h.write_bytes(&thick_front.to_bits().to_le_bytes());
            h.write_bytes(&thick_back.to_bits().to_le_bytes());
            let _ = write!(h, ";{frame:?};{scale:?};");
        }
        Motion::SewGrid {
            rows,
            periodic_plot,
        } => {
            h.write_bytes(b"SewGrid:");
            h.write_bytes(&[u8::from(*periodic_plot)]);
            h.write_bytes(&(rows.len() as u64).to_le_bytes());
            for row in rows {
                h.write_bytes(&(row.len() as u64).to_le_bytes());
                for pt in row {
                    for v in pt {
                        h.write_bytes(&v.to_bits().to_le_bytes());
                    }
                }
            }
            h.write_bytes(b";");
        }
        Motion::CurvedSkin {
            rows,
            thick_front,
            thick_back,
        } => {
            h.write_bytes(b"CurvedSkin:");
            h.write_bytes(&(rows.len() as u64).to_le_bytes());
            for row in rows {
                h.write_bytes(&(row.len() as u64).to_le_bytes());
                for pt in row {
                    for v in pt {
                        h.write_bytes(&v.to_bits().to_le_bytes());
                    }
                }
            }
            h.write_bytes(&thick_front.to_bits().to_le_bytes());
            h.write_bytes(&thick_back.to_bits().to_le_bytes());
            h.write_bytes(b";");
        }
        Motion::CurvedSurfaceCut { rows, toward } => {
            h.write_bytes(b"CurvedSurfaceCut:");
            h.write_bytes(&(rows.len() as u64).to_le_bytes());
            for row in rows {
                h.write_bytes(&(row.len() as u64).to_le_bytes());
                for pt in row {
                    for v in pt {
                        h.write_bytes(&v.to_bits().to_le_bytes());
                    }
                }
            }
            for v in toward {
                h.write_bytes(&v.to_bits().to_le_bytes());
            }
            h.write_bytes(b";");
        }
        Motion::StepFile(bytes, placement) => {
            h.write_bytes(b"StepFile:");
            h.write_bytes(&(bytes.len() as u64).to_le_bytes());
            h.write_bytes(bytes);
            let _ = write!(h, ";{placement:?};");
        }
        Motion::Mesh(facets) => {
            h.write_bytes(b"Mesh:");
            h.write_bytes(&(facets.len() as u64).to_le_bytes());
            for tri in facets {
                for pt in tri {
                    for v in pt {
                        h.write_bytes(&v.to_bits().to_le_bytes());
                    }
                }
            }
            h.write_bytes(b";");
        }
        Motion::Imported(sub) => {
            h.write_bytes(b"Imported:");
            hash_model_ir(h, sub);
            h.write_bytes(b";");
        }
        Motion::ImportedScaled {
            model: sub,
            origin,
            scale,
        } => {
            h.write_bytes(b"ImportedScaled:");
            hash_model_ir(h, sub);
            let _ = write!(h, ";{origin:?};{scale:?};");
        }
        Motion::Wrap { target, placement } => {
            h.write_bytes(b"Wrap:");
            match target {
                crate::ir::WrapTarget::Named { feature, role } => {
                    let _ = write!(h, "Named:{feature:?}:{role:?};");
                }
                crate::ir::WrapTarget::Labels { feature, labels } => {
                    let _ = write!(h, "Labels:{feature:?}:{labels:?};");
                }
                crate::ir::WrapTarget::Near { feature, point } => {
                    let _ = write!(h, "Near:{feature:?}:");
                    for v in point {
                        h.write_bytes(&v.to_bits().to_le_bytes());
                    }
                    h.write_bytes(b";");
                }
                _ => {
                    let _ = write!(h, "{target:?};");
                }
            }
            if let Some(f) = placement {
                h.write_bytes(b"Frame:");
                for v in f.origin.iter().chain(&f.x).chain(&f.z) {
                    h.write_bytes(&v.to_bits().to_le_bytes());
                }
            }
            h.write_bytes(b";");
        }
        _ => {
            let _ = write!(h, "m={motion:?};");
        }
    }
}

fn hash_sweep(h: &mut Fnv64, f: &SweepFeature) {
    use std::fmt::Write;
    let _ = write!(
        h,
        "sweep={:?};{:?};{:?};{:?};{:?};{:?};{:?};{};{:?};{:?};",
        f.feature,
        f.sketch,
        f.profile,
        f.section,
        f.plane,
        f.base,
        f.height,
        f.sweep_dir,
        f.op,
        f.support
    );
    hash_motion(h, &f.motion);
}

pub(crate) fn model_ir_hash(m: &Model) -> u64 {
    let mut h = Fnv64::new();
    hash_model_ir(&mut h, m);
    h.finish()
}

fn hash_model_ir(h: &mut Fnv64, m: &Model) {
    use std::fmt::Write;
    hash_sweep(h, &m.first);
    let _ = write!(h, "hole={:?};n={};", m.hole, m.following.len());
    for op in &m.following {
        hash_op(h, op);
    }
}

fn hash_base(
    h: &mut Fnv64,
    version: LanguageVersion,
    first: &SweepFeature,
    hole: &Option<ThroughHole>,
) {
    use std::fmt::Write;
    let _ = write!(h, "v={};", version as u8);
    hash_sweep(h, first);
    let _ = write!(h, "hole={hole:?};");
}

fn hash_op(h: &mut Fnv64, op: &Operation) {
    use std::fmt::Write;
    match op {
        Operation::Sweep(f) => {
            h.write_bytes(b"OpSweep:");
            hash_sweep(h, f);
        }
        Operation::CutTool {
            name,
            tool,
            pose,
            op,
        } => {
            let _ = write!(h, "OpCutTool:{name:?};{pose:?};{op:?};");
            hash_model_ir(h, tool);
        }
        _ => {
            let _ = write!(h, "op={op:?};");
        }
    }
}

pub(crate) fn prefix_hashes(
    version: LanguageVersion,
    first: &SweepFeature,
    hole: &Option<ThroughHole>,
    ops: &[Operation],
) -> Vec<u64> {
    let mut out = Vec::with_capacity(ops.len() + 1);
    let mut h = Fnv64::new();
    hash_base(&mut h, version, first, hole);
    out.push(h.finish());
    for op in ops {
        hash_op(&mut h, op);
        out.push(h.finish());
    }
    out
}

fn compute_prefix_hash(
    version: LanguageVersion,
    first: &SweepFeature,
    hole: &Option<ThroughHole>,
    ops: &[Operation],
) -> u64 {
    let mut h = Fnv64::new();
    hash_base(&mut h, version, first, hole);
    for op in ops {
        hash_op(&mut h, op);
    }
    h.finish()
}

fn estimate_brep_bytes(b: &Brep) -> usize {
    let mut total = std::mem::size_of::<Brep>();
    for fid in b.face_ids() {
        let f = b.face(fid);
        total += 512 + f.loops.len() * 64 + f.names.len() * 48;
        match &f.surface {
            Surface::Nurbs(n) => {
                let (uk, vk) = n.knots();
                total += n.control_points().len() * 32
                    + uk.len() * 8
                    + vk.len() * 8
                    + n.weights().map_or(0, |w| w.len() * 8);
            }
            Surface::Extrusion(_) | Surface::Revolution(_) => total += 256,
            _ => {}
        }
    }
    for eid in b.edge_ids() {
        let e = b.edge(eid);
        total += 256;
        match &e.curve {
            Some(Curve::BSpline(s)) => {
                total += s.control_points().len() * 24 + s.knots().len() * 8;
            }
            Some(Curve::Nurbs(n)) => {
                total += n.control_points().len() * 32 + n.knots().len() * 8;
            }
            _ => {}
        }
    }
    total += b.vertex_ids().count() * 64;
    total
}

fn estimate_motion_bytes(motion: &Motion) -> usize {
    match motion {
        Motion::StepStock(bytes, _)
        | Motion::StepStockScaled { data: bytes, .. }
        | Motion::StepSheet { data: bytes, .. }
        | Motion::StepFile(bytes, _) => bytes.len(),
        Motion::Mesh(facets) => facets.len() * std::mem::size_of::<[[f64; 3]; 3]>(),
        Motion::SewGrid { rows, .. }
        | Motion::CurvedSkin { rows, .. }
        | Motion::CurvedSurfaceCut { rows, .. } => {
            rows.iter().map(|r| r.len()).sum::<usize>() * std::mem::size_of::<[f64; 3]>()
        }
        Motion::Imported(m) | Motion::ImportedScaled { model: m, .. } => estimate_model_ir_bytes(m),
        _ => 256,
    }
}

fn estimate_model_ir_bytes(m: &Model) -> usize {
    let mut total = std::mem::size_of::<Model>() + estimate_motion_bytes(&m.first.motion);
    for op in &m.following {
        total += estimate_op_bytes(op);
    }
    total
}

fn estimate_op_bytes(op: &Operation) -> usize {
    match op {
        Operation::Sweep(f) => {
            std::mem::size_of::<SweepFeature>() + estimate_motion_bytes(&f.motion)
        }
        Operation::CutTool { tool, .. } => estimate_model_ir_bytes(tool),
        _ => std::mem::size_of::<Operation>() + 128,
    }
}

fn estimate_entry_bytes(
    first: &SweepFeature,
    ops: &[Operation],
    solid: &Brep,
    named: &BTreeMap<String, Brep>,
) -> usize {
    let mut total = std::mem::size_of::<CacheEntry>()
        + std::mem::size_of::<SweepFeature>()
        + estimate_motion_bytes(&first.motion)
        + estimate_brep_bytes(solid);
    for op in ops {
        total += estimate_op_bytes(op);
    }
    for (k, b) in named {
        total += k.len() + estimate_brep_bytes(b);
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::{EdgeSet, Plane, Section};
    use springrep::{
        math::{Frame, Vec2, Vec3},
        profile::Profile,
        sweep::extrude,
    };

    fn test_box(w: f64, d: f64, h: f64, name: &str) -> Brep {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
        extrude(&Profile::rect(Vec2::ZERO, w, d), &frame, h, name).unwrap()
    }

    fn dummy_model(ops: Vec<Operation>) -> Model {
        Model {
            first: SweepFeature {
                feature: "stock".into(),
                sketch: "s".into(),
                profile: "p".into(),
                section: Section::Rectangle {
                    width: 20.,
                    depth: 10.,
                    bore: None,
                },
                plane: Plane::Xy,
                base: 0.,
                height: 6.,
                sweep_dir: 0,
                motion: Motion::Linear,
                op: Boolean::Add,
                support: None,
            },
            following: ops,
            name: String::new(),
            metadata: Default::default(),
            hole: None,
            frames: Default::default(),
            frame_sets: Default::default(),
            parameters: vec![],
            topology: Default::default(),
            evaluated: None,
            pmi: Default::default(),
            checks: vec![],
        }
    }

    fn dummy_fillet(name: &str) -> Operation {
        Operation::EdgeFinish {
            along: None,
            stop_at_ends: false,
            name: name.into(),
            edges: vec![EdgeSet::Near([10., 0., 6.])],
            radius: 0.5,
            fillet: true,
        }
    }

    #[test]
    fn terminal_and_non_terminal_scopes_stay_isolated() {
        let mut cache = IncrementalCache::new();
        let one_op = dummy_model(vec![dummy_fillet("f1")]);
        let two_ops = dummy_model(vec![dummy_fillet("f1"), dummy_fillet("f2")]);

        let term_solid = test_box(10., 10., 5., "term");
        let non_term_solid = test_box(20., 10., 5., "non_term");
        let empty_named = BTreeMap::new();
        let empty_kinds = BTreeMap::new();
        let needed: BTreeSet<&str> = BTreeSet::new();

        cache.begin_compile();
        let h1 = prefix_hashes(
            LanguageVersion::V2,
            &one_op.first,
            &one_op.hole,
            &one_op.following,
        );
        cache.store(
            LanguageVersion::V2,
            &one_op,
            1,
            h1[1],
            &term_solid,
            &empty_named,
            &empty_kinds,
            None,
            &[],
            CheckpointScope::TerminalOnly,
        );
        cache.finish_compile(2);

        // Non-terminal lookup (2 ops, prefix k=1) must NOT hit TerminalOnly.
        cache.begin_compile();
        let h2 = prefix_hashes(
            LanguageVersion::V2,
            &two_ops.first,
            &two_ops.hole,
            &two_ops.following,
        );
        assert!(
            cache
                .lookup_longest(&two_ops, LanguageVersion::V2, &h2, &needed)
                .is_none()
        );
        // Storing NonTerminalOnly for prefix k=1 keeps both distinct without corrupting TerminalOnly.
        cache.store(
            LanguageVersion::V2,
            &two_ops,
            1,
            h2[1],
            &non_term_solid,
            &empty_named,
            &empty_kinds,
            None,
            &[],
            CheckpointScope::NonTerminalOnly,
        );
        cache.finish_compile(3);

        // Terminal lookup hits term_solid (volume 500), non-terminal lookup hits non_term_solid (1000).
        cache.begin_compile();
        let hit_term = cache
            .lookup_longest(&one_op, LanguageVersion::V2, &h1, &needed)
            .unwrap();
        assert_eq!(hit_term.scope, CheckpointScope::TerminalOnly);
        assert!((springrep::measure::volume(&hit_term.solid) - 500.0).abs() < 1e-6);

        let hit_non = cache
            .lookup_longest(&two_ops, LanguageVersion::V2, &h2, &needed)
            .unwrap();
        assert_eq!(hit_non.scope, CheckpointScope::NonTerminalOnly);
        assert!((springrep::measure::volume(&hit_non.solid) - 1000.0).abs() < 1e-6);
    }

    #[test]
    fn in_place_store_merges_feature_kinds_and_replaces_named_over_budget() {
        let m = dummy_model(vec![]);
        let solid = test_box(10., 10., 5., "stock");
        let tool_a = test_box(4., 4., 4., "a");
        let tool_b = test_box(4., 4., 4., "b");
        let hashes = prefix_hashes(LanguageVersion::V2, &m.first, &m.hole, &m.following);

        let named_a = BTreeMap::from([("a".into(), tool_a)]);
        let named_b = BTreeMap::from([("b".into(), tool_b)]);
        let single_bytes = estimate_entry_bytes(&m.first, &[], &solid, &named_a);
        let both_bytes = {
            let mut both = named_a.clone();
            both.extend(named_b.clone());
            estimate_entry_bytes(&m.first, &[], &solid, &both)
        };
        assert!(both_bytes > single_bytes);

        // Budget fits either named_a or named_b, but not both merged.
        let mut cache = IncrementalCache::with_limits(8, single_bytes + 64);
        cache.begin_compile();
        cache.store(
            LanguageVersion::V2,
            &m,
            0,
            hashes[0],
            &solid,
            &named_a,
            &BTreeMap::from([("a".into(), Boolean::Cut)]),
            None,
            &[],
            CheckpointScope::Any,
        );
        cache.finish_compile(1);

        // In-place update with named_b replaces named (instead of dropping b) and preserves feature_kinds["a"].
        cache.begin_compile();
        cache.store(
            LanguageVersion::V2,
            &m,
            0,
            hashes[0],
            &solid,
            &named_b,
            &BTreeMap::new(),
            None,
            &[],
            CheckpointScope::Any,
        );
        cache.finish_compile(1);

        assert_eq!(cache.entries.len(), 1);
        assert!(cache.entries[0].named.contains_key("b"));
        assert_eq!(cache.entries[0].feature_kinds.get("a"), Some(&Boolean::Cut));
        assert!(cache.retained_bytes() <= single_bytes + 64);
    }

    #[test]
    fn step_file_payload_is_accounted_in_byte_estimate() {
        let bytes: std::sync::Arc<[u8]> = vec![b'A'; 4096].into();
        let motion = Motion::StepFile(bytes, None);
        assert_eq!(estimate_motion_bytes(&motion), 4096);
    }
}
