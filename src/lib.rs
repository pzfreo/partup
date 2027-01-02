//! Independent Partdown front end with per-file language selection.

pub use ir::{CheckResult, Model, Parameter, Requirements, Section};
pub use partup_ir as ir;
#[derive(Debug, Clone, PartialEq)]
pub struct Blank {
    pub name: String,
    pub parameters: Vec<Parameter>,
    /// World-axis extents at default parameter values, in mm.
    pub dimensions: [f64; 3],
}

const EXPERIMENTAL_DISABLED: &str = "PartUp extension requires the Cargo feature `experimental`";

mod assembly;
pub mod ast;
mod audit;
mod brep_analysis;
mod cache;
mod capacity;
mod distance;
mod error;
mod eval;
mod heal;
mod parser;
mod step;
mod stl;
mod threads;
pub use assembly::{
    Assembly, AssemblyBaseline, AssemblyContract, AssemblyIntegrationReport, AssemblyMass,
    AssemblyOptions, COMPONENT_PMI_EXPORT_WARNING, CheckContract, CollisionPair, ComponentCache,
    ComponentContract, ComponentMass, ComponentOverride, ContractParameter, FrameDrift,
    InterfaceChange, JointContract, PassedParameter, PhysicsDecl, PhysicsKind, PlacedComponentInfo,
    Relationship, compile_assembly, compile_assembly_pose, compile_assembly_pose_report,
    compile_assembly_report, compile_assembly_report_with_options, compile_assembly_with,
    compile_assembly_with_options, inspect_assembly_contract, inspect_assembly_poses,
    integrate_assembly, integrate_assembly_with_options, is_assembly, validate_override_key,
};
pub use audit::{
    AuditOptions, AuditReport, AuditSeverity, AuditWarning, SolidTopology, TopologySummary,
    WallMeasurement,
};
pub use brep_analysis::{BlendChain, CavityPairing, CoaxialSegment, CoaxialStack};
pub use cache::{BuildStats, DEFAULT_MAX_BYTES, DEFAULT_MAX_ENTRIES, IncrementalCache};
pub use distance::{
    DistanceKind, DistanceQueryReport, EXACT_TIE_TOLERANCE_MM, EdgeDistanceHit, FaceDistanceHit,
    QueryStatus,
};
pub use error::{Error, ErrorKind, Location, NearestEdge, NearestFace, Result, SelectorCandidate};
pub use eval::{
    CompileOptions, check_preamble, compile, compile_at, compile_at_report,
    compile_at_report_with_options, compile_at_with_options, compile_report, evaluate, evaluate_at,
};
pub use heal::{
    HealMetrics, HealOptions, HealReport, ImportDiagnostics, heal_step, verify_step_roundtrip,
};
pub use parser::{DocumentHeader, DocumentKind, LanguageVersion, document_header, parse};
pub use step::{UuidPolicy, export_ap242, export_ap242_with_uuids, export_step};
pub use stl::{
    DEFAULT_MAX_STL_TRIANGLES, LoadedStl, StlExport, StlLoadOptions, StlOptions, audit_stl,
    audit_stl_with_options, load_stl, load_stl_with_options,
};
#[cfg(feature = "ap242")]
mod ap242;

/// A nonfatal build diagnostic attached to an optional source byte offset.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BuildWarning {
    pub message: String,
    pub byte: Option<usize>,
}

/// An evaluated Partdown model paired with its built B-rep solid so callers can
/// inspect, render, and export without rebuilding geometry from scratch.
pub struct Compiled {
    model: Model,
    solid: springrep::topo::Brep,
    warnings: Vec<BuildWarning>,
}

impl std::fmt::Debug for Compiled {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Compiled")
            .field("model", &self.model)
            .field("warnings", &self.warnings)
            .finish_non_exhaustive()
    }
}

impl Compiled {
    pub(crate) fn new(
        model: Model,
        solid: springrep::topo::Brep,
        warnings: Vec<BuildWarning>,
    ) -> Self {
        Self {
            model,
            solid,
            warnings,
        }
    }

    /// Nonfatal build warnings emitted during compilation (for example, a
    /// disjoint sketch cut that left the stock unchanged).
    pub fn warnings(&self) -> &[BuildWarning] {
        &self.warnings
    }

    /// Borrow the evaluated Partdown IR model.
    pub fn model(&self) -> &Model {
        &self.model
    }

    /// Consume the compiled result and return only the evaluated IR model.
    pub fn into_model(self) -> Model {
        self.model
    }

    pub(crate) fn into_parts_and_warnings(
        self,
    ) -> (Model, springrep::topo::Brep, Vec<BuildWarning>) {
        (self.model, self.solid, self.warnings)
    }

    pub(crate) fn solid(&self) -> &springrep::topo::Brep {
        &self.solid
    }

    /// Export STEP (or AP242 when semantic PMI or STEP metadata is present) from the cached B-rep.
    pub fn export_step(&self) -> Result<String> {
        step::export_step_from(&self.model, &self.solid)
    }

    #[doc(hidden)]
    pub fn export_step_with_uuids(&self, policy: &UuidPolicy) -> Result<String> {
        step::export_step_from_with_uuids(&self.model, &self.solid, policy)
    }

    #[doc(hidden)]
    pub fn uses_ap242_for_step(&self) -> bool {
        step::will_export_ap242(&self.model, &self.solid)
    }

    /// Export geometry-only AP214 STEP from the cached B-rep (omitting any
    /// semantic AP242 PMI declarations).
    pub fn export_ap214(&self) -> Result<String> {
        step::export_ap214_from(&self.model, &self.solid)
    }

    /// Export AP242 STEP with the default UUID policy from the cached B-rep.
    pub fn export_ap242(&self) -> Result<String> {
        step::export_ap242_from(&self.model, &self.solid, &UuidPolicy::default())
    }

    /// Export AP242 STEP with an explicit UUID policy from the cached B-rep.
    pub fn export_ap242_with_uuids(&self, policy: &UuidPolicy) -> Result<String> {
        step::export_ap242_from(&self.model, &self.solid, policy)
    }

    /// Export binary STL at default watertight tessellation quality from the cached B-rep.
    pub fn export_stl(&self) -> Result<StlExport> {
        stl::export_brep_stl(&self.solid, &self.model.name, &StlOptions::default())
    }

    /// Export binary or ASCII STL with custom tessellation options from the cached B-rep.
    pub fn export_stl_with(&self, options: &StlOptions) -> Result<StlExport> {
        stl::export_brep_stl(&self.solid, &self.model.name, options)
    }

    /// Tessellate once for repeated views of this solid. The returned
    /// preview owns its mesh and remains a snapshot if the design changes.
    pub fn prepare_preview(&self) -> Result<crate::Preview> {
        crate::render::tessellate_model_with_fallback(&self.model, &self.solid)
    }

    /// Render a deterministic orthographic PNG preview from the cached B-rep.
    pub fn render_png(&self) -> Result<Vec<u8>> {
        render::render_model_with(&self.model, &self.solid, &RenderOptions::default())
    }

    /// Render a deterministic orthographic PNG preview with view/clip options from the cached B-rep.
    pub fn render_png_with(&self, options: &RenderOptions) -> Result<Vec<u8>> {
        render::render_model_with(&self.model, &self.solid, options)
    }

    /// Render a deterministic orthographic PNG preview with view/clip options, returning fallback warnings.
    pub fn render_png_report(&self, options: &RenderOptions) -> Result<RenderOutput> {
        render::render_model_report(&self.model, &self.solid, options)
    }

    /// Compute cross-section areas and 2D extents along a principal axis from the cached B-rep.
    pub fn slice_profile(&self, axis: ClipAxis, count: usize) -> Result<Vec<CrossSection>> {
        render::slice_profile(&self.solid, axis, count)
    }

    /// Compute cross-section areas along a principal axis, returning any fallback warnings.
    pub fn slice_profile_report(
        &self,
        axis: ClipAxis,
        count: usize,
    ) -> Result<(Vec<CrossSection>, Vec<String>)> {
        render::slice_profile_report(&self.solid, axis, count)
    }

    /// Inspect analytic surfaces (planes, cylinders, cones, tori) of the cached B-rep.
    pub fn inspect(&self, options: &InspectOptions) -> InspectReport {
        inspect::inspect_brep(&self.solid, options)
    }

    /// Run an exact, read-only point-to-edge / point-to-face distance query
    /// over the trimmed B-rep without authoring snap or extension tolerances (#274).
    pub fn exact_distance(
        &self,
        point: [f64; 3],
        radius_mm: f64,
        kind: DistanceKind,
    ) -> DistanceQueryReport {
        distance::query_exact_distance(&self.solid, point, radius_mm, kind)
    }

    /// Measure minimum solid wall thickness without running a full audit or STEP export.
    pub fn measure_min_wall(&self) -> Option<WallMeasurement> {
        audit::measure_min_wall(&self.solid)
    }

    /// Compute exact Euler-Poincaré topology (`genus`, `voids`, `shells`, `per_solid`).
    pub fn topology(&self) -> TopologySummary {
        audit::topology_of(&self.solid)
    }

    /// Audit the compiled solid for validity, thin walls, suspect fillets,
    /// sliver faces, vanished finishes, and mesh/edge gaps.
    pub fn audit(&self, options: &AuditOptions) -> AuditReport {
        audit::audit_brep_with_lazy_step(
            &self.solid,
            Some(&self.model),
            None,
            || self.export_step().ok().map(String::into_bytes),
            false,
            options,
        )
    }

    /// Verify exported STEP bytes against this compiled solid by auditing both
    /// the built B-rep and the STEP round-trip read-back and checking that
    /// `(solids, voids)` topology is preserved across export.
    pub fn verify_step_roundtrip(
        &self,
        bytes: &[u8],
    ) -> Result<(bool, AuditReport, Option<HealMetrics>)> {
        heal::verify_brep_step_roundtrip(&self.solid, bytes, &self.model.name)
    }

    /// Survey recognized manufacturing features, repeated patterns, and AP242 PMI
    /// in plain engineering terms.
    #[cfg(feature = "survey")]
    pub fn survey(&self) -> Result<SurveyReport> {
        let step_data = self.export_step()?;
        survey::survey_step_bytes(step_data.as_bytes(), &self.model.name)
    }
}

pub fn parse_blank(source: &str) -> Result<Blank> {
    let model =
        evaluate(&parse(source)?, &Default::default()).map_err(|e| e.resolve_byte(source))?;
    if !model.following.is_empty()
        || model.first.motion != ir::Motion::Linear
        || model.hole.is_some()
        || !model.pmi.is_empty()
        || !matches!(model.first.section, Section::Rectangle { bore: None, .. })
    {
        return Err(Error::model("expected plain rectangular blank"));
    }
    Ok(Blank {
        name: model.name.clone(),
        parameters: model.parameters.clone(),
        dimensions: model.dimensions(),
    })
}
mod inspect;
pub use inspect::{
    ConeInfo, CylinderInfo, DiffReport, EdgeInfo, InspectOptions, InspectReport, LoadedStep,
    PlaneGroup, SolidRef, SurfaceChange, SurfaceCounts, TorusInfo, diff_solids, load_step,
    parse_surface_sense, render_diff_report,
};
mod render;
pub use render::{
    ClipAxis, ClipPlane, CrossSection, Cutout, DEFAULT_SLICE_COUNT, Preview, PreviewMesh,
    RenderFocus, RenderOptions, RenderOutput, RenderView, parse_slice_spec, render_png,
    render_png_with,
};
#[cfg(feature = "survey")]
mod survey;
#[cfg(feature = "survey")]
pub use survey::{
    PmiDiffItem, PmiDiffReport, PmiReviewItem, RankedDiffReport, RankedDifference, SurveyDatum,
    SurveyFaceAccounting, SurveyFeature, SurveyHoleGroup, SurveyHoleSummary, SurveyPattern,
    SurveyPmiItem, SurveyPmiSummary, SurveyReport, diff_step_bytes_ranked, survey_step_bytes,
    survey_step_bytes_part,
};
