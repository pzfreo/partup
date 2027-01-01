//! Canonical CLI command metadata, grouped usage rendering, shell completions
//! (`bash`, `zsh`, `fish`, `powershell`), and dynamic `--set` parameter completion.

use crate::cli_style::{Style, did_you_mean_suffix};
use std::{collections::BTreeMap, fmt::Write as _, fs, path::Path};

/// Maximum file size (2 MiB) read during shell parameter tab-completion so
/// huge files or FIFOs can never stall or OOM an interactive shell prompt.
const MAX_COMPLETE_FILE_BYTES: u64 = 2 * 1024 * 1024;

pub const SHELLS: &[&str] = &["bash", "zsh", "fish", "powershell"];

pub const BUILD_FORMATS: &[&str] = &["step", "stl"];

pub const SENSES: &[&str] = &["concave", "convex"];

pub const VIEWS: &[&str] = &[
    "iso",
    "iso-back",
    "iso-bottom",
    "front",
    "back",
    "right",
    "left",
    "top",
    "bottom",
    "sheet",
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Group {
    Author,
    Inspect,
    Agents,
    Reference,
}

impl Group {
    const ALL: &[Self] = &[Self::Author, Self::Inspect, Self::Agents, Self::Reference];

    fn heading(self) -> &'static str {
        match self {
            Self::Author => "Author & Build",
            Self::Inspect => "Inspect & Verify",
            Self::Agents => "Agents & Automation",
            Self::Reference => "Reference & Shell",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ValueKind {
    None,
    Path,
    View,
    Format,
    Sense,
    Example,
    ParamSet,
    Pose,
    Number,
    String,
}

#[derive(Debug, Clone, Copy)]
pub struct FlagSpec {
    pub long: &'static str,
    pub short: Option<&'static str>,
    pub value: ValueKind,
    pub description: &'static str,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PositionalKind {
    None,
    PartOrAsm,
    PartAsmOrStep,
    AnyModelWithStl,
    StepOnly,
    TwoModelsWithStl,
    NewFile,
    ExampleName,
    DocsTopics,
    ShellName,
}

#[derive(Debug, Clone, Copy)]
pub struct CommandSpec {
    pub name: &'static str,
    pub group: Group,
    pub summary: &'static str,
    pub positional: PositionalKind,
    pub flags: &'static [FlagSpec],
}

const FLAG_JSON: FlagSpec = FlagSpec {
    long: "--json",
    short: None,
    value: ValueKind::None,
    description: "Emit structured JSON output",
};
const FLAG_COMPACT: FlagSpec = FlagSpec {
    long: "--compact",
    short: None,
    value: ValueKind::None,
    description: "With --json, emit token-lean output",
};
const FLAG_FORCE: FlagSpec = FlagSpec {
    long: "--force",
    short: None,
    value: ValueKind::None,
    description: "Replace an existing output file",
};
const FLAG_WATCH: FlagSpec = FlagSpec {
    long: "--watch",
    short: Some("-w"),
    value: ValueKind::None,
    description: "Rebuild automatically when files change",
};
const FLAG_SET: FlagSpec = FlagSpec {
    long: "--set",
    short: None,
    value: ValueKind::ParamSet,
    description: "Override a parameter (NAME=VALUE)",
};
const FLAG_POSE: FlagSpec = FlagSpec {
    long: "--pose",
    short: None,
    value: ValueKind::Pose,
    description: "Activate a declared assembly pose (or `all` on check)",
};
const FLAG_MAX_IMPORT_BYTES: FlagSpec = FlagSpec {
    long: "--max-import-bytes",
    short: None,
    value: ValueKind::Number,
    description: "Maximum byte size for imported STEP/STL files",
};
const FLAG_MAX_TRIANGLES: FlagSpec = FlagSpec {
    long: "--max-triangles",
    short: None,
    value: ValueKind::Number,
    description: "Maximum triangle count for STL files (default 5000000)",
};
const FLAG_OUTPUT: FlagSpec = FlagSpec {
    long: "--output",
    short: Some("-o"),
    value: ValueKind::Path,
    description: "Output file path",
};
const FLAG_VIEW: FlagSpec = FlagSpec {
    long: "--view",
    short: None,
    value: ValueKind::View,
    description: "Camera preset (iso, front, top, sheet, ...)",
};
const FLAG_CLIP: FlagSpec = FlagSpec {
    long: "--clip",
    short: None,
    value: ValueKind::String,
    description: "Section clip [+-]x|y|z[=mm]",
};
const FLAG_CUTOUT: FlagSpec = FlagSpec {
    long: "--cutout",
    short: None,
    value: ValueKind::String,
    description: "Subtractive 3/4 quadrant or 7/8 octant cutaway e.g. +x,-y",
};
const FLAG_FOCUS: FlagSpec = FlagSpec {
    long: "--focus",
    short: None,
    value: ValueKind::String,
    description: "Close-up center X,Y,Z (requires --radius)",
};
const FLAG_RADIUS: FlagSpec = FlagSpec {
    long: "--radius",
    short: None,
    value: ValueKind::Number,
    description: "Search or framing radius in mm",
};
const FLAG_BOX: FlagSpec = FlagSpec {
    long: "--box",
    short: None,
    value: ValueKind::String,
    description: "Explicit framing box X0,Y0,Z0,X1,Y1,Z1",
};
const FLAG_EDGES: FlagSpec = FlagSpec {
    long: "--edges",
    short: None,
    value: ValueKind::None,
    description: "Include B-rep feature edges",
};
const FLAG_NO_EDGES: FlagSpec = FlagSpec {
    long: "--no-edges",
    short: None,
    value: ValueKind::None,
    description: "Hide B-rep feature-edge overlays",
};
const FLAG_HIDDEN_LINES: FlagSpec = FlagSpec {
    long: "--hidden-lines",
    short: None,
    value: ValueKind::None,
    description: "Draw occluded feature edges as dashed lines",
};
const FLAG_LINE_ART: FlagSpec = FlagSpec {
    long: "--line-art",
    short: None,
    value: ValueKind::None,
    description: "White-background technical line-art mode",
};
const FLAG_GRID: FlagSpec = FlagSpec {
    long: "--grid",
    short: None,
    value: ValueKind::None,
    description: "Draw calibrated orthographic grid and scale bar",
};
const FLAG_MM_PER_PX: FlagSpec = FlagSpec {
    long: "--mm-per-px",
    short: None,
    value: ValueKind::Number,
    description: "Lock exact orthographic scale in mm per pixel",
};
const FLAG_EXPLODE: FlagSpec = FlagSpec {
    long: "--explode",
    short: None,
    value: ValueKind::Number,
    description: "Exploded-view separation factor for assemblies (0..=10)",
};
const FLAG_COLOR_BY_SOLID: FlagSpec = FlagSpec {
    long: "--color-by-solid",
    short: None,
    value: ValueKind::None,
    description: "Colour uncolored disconnected solids distinctly",
};
const FLAG_MIN_WALL: FlagSpec = FlagSpec {
    long: "--min-wall",
    short: None,
    value: ValueKind::Number,
    description: "Minimum wall thickness threshold in mm",
};
const FLAG_MIN_FILLET: FlagSpec = FlagSpec {
    long: "--min-fillet",
    short: None,
    value: ValueKind::Number,
    description: "Minimum fillet radius threshold in mm",
};
const FLAG_MAX_SOLIDS: FlagSpec = FlagSpec {
    long: "--max-solids",
    short: None,
    value: ValueKind::Number,
    description: "Maximum allowed disconnected solid count",
};
const FLAG_ASSEMBLY: FlagSpec = FlagSpec {
    long: "--assembly",
    short: None,
    value: ValueKind::None,
    description: "Treat input as a multi-solid assembly during audit",
};
const FLAG_MAX_CACHE_MB: FlagSpec = FlagSpec {
    long: "--max-cache-mb",
    short: None,
    value: ValueKind::Number,
    description: "In-memory cache budget in MiB",
};
const FLAG_SOCKET: FlagSpec = FlagSpec {
    long: "--socket",
    short: None,
    value: ValueKind::Path,
    description: "Daemon Unix socket path",
};
const FLAG_LIMIT: FlagSpec = FlagSpec {
    long: "--limit",
    short: None,
    value: ValueKind::Number,
    description: "Maximum items returned per list (0 = unlimited)",
};
const FLAG_OUT: FlagSpec = FlagSpec {
    long: "--out",
    short: None,
    value: ValueKind::String,
    description: "Additional multi-view render output VIEW:PATH (repeatable; supports lineart)",
};
const FLAG_INFO: FlagSpec = FlagSpec {
    long: "--info",
    short: None,
    value: ValueKind::None,
    description: "Include geometry dimensions, bbox, volume, and topology summary",
};
const FLAG_AUDIT: FlagSpec = FlagSpec {
    long: "--audit",
    short: None,
    value: ValueKind::None,
    description: "Also run geometric quality audit",
};

const NEW_FLAGS: &[FlagSpec] = &[
    FlagSpec {
        long: "--v3",
        short: None,
        value: ValueKind::None,
        description: "Generate a Partdown 3 starter file or STEP wrapper",
    },
    FlagSpec {
        long: "--from",
        short: None,
        value: ValueKind::Example,
        description: "Initialize from a bundled example",
    },
    FlagSpec {
        long: "--stubs",
        short: None,
        value: ValueKind::None,
        description: "Generate missing .part stubs from an assembly contract",
    },
    FlagSpec {
        long: "--wrap",
        short: None,
        value: ValueKind::Path,
        description: "Wrap a sibling .step/.stp file with mounting and bore/shaft frames",
    },
    FLAG_FORCE,
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
];

const CHECK_FLAGS: &[FlagSpec] = &[
    FLAG_POSE,
    FLAG_WATCH,
    FLAG_MIN_WALL,
    FLAG_MAX_SOLIDS,
    FLAG_AUDIT,
    FLAG_MIN_FILLET,
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_SET,
];

const BUILD_FLAGS: &[FlagSpec] = &[
    FLAG_OUTPUT,
    FlagSpec {
        long: "--format",
        short: None,
        value: ValueKind::Format,
        description: "Output format (step or stl)",
    },
    FlagSpec {
        long: "--stl",
        short: None,
        value: ValueKind::Path,
        description: "Also write STL alongside STEP in one pass",
    },
    FlagSpec {
        long: "--mesh-tol",
        short: None,
        value: ValueKind::Number,
        description: "Chordal deflection tolerance in mm for STL",
    },
    FlagSpec {
        long: "--ascii",
        short: None,
        value: ValueKind::None,
        description: "Emit ASCII STL instead of binary STL",
    },
    FLAG_FORCE,
    FLAG_WATCH,
    FlagSpec {
        long: "--verify",
        short: None,
        value: ValueKind::None,
        description: "Round-trip audit exported STEP file",
    },
    FLAG_AUDIT,
    FLAG_INFO,
    FLAG_MIN_WALL,
    FLAG_MIN_FILLET,
    FLAG_MAX_SOLIDS,
    FlagSpec {
        long: "--render",
        short: None,
        value: ValueKind::Path,
        description: "Also write a PNG preview from the built B-rep",
    },
    FLAG_OUT,
    FLAG_VIEW,
    FLAG_CLIP,
    FLAG_CUTOUT,
    FLAG_FOCUS,
    FLAG_RADIUS,
    FLAG_BOX,
    FLAG_EDGES,
    FLAG_NO_EDGES,
    FLAG_HIDDEN_LINES,
    FLAG_LINE_ART,
    FLAG_GRID,
    FLAG_MM_PER_PX,
    FLAG_EXPLODE,
    FLAG_COLOR_BY_SOLID,
    FlagSpec {
        long: "--ap242",
        short: None,
        value: ValueKind::None,
        description: "Export AP242 even without semantic PMI",
    },
    FlagSpec {
        long: "--no-uuids",
        short: None,
        value: ValueKind::None,
        description: "Omit stable AP242 identifiers",
    },
    FlagSpec {
        long: "--uuid-namespace",
        short: None,
        value: ValueKind::String,
        description: "UUID namespace (selects AP242)",
    },
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_POSE,
    FLAG_SET,
];

const RENDER_FLAGS: &[FlagSpec] = &[
    FLAG_OUTPUT,
    FLAG_OUT,
    FLAG_POSE,
    FLAG_FORCE,
    FLAG_WATCH,
    FLAG_VIEW,
    FLAG_CLIP,
    FLAG_CUTOUT,
    FLAG_FOCUS,
    FLAG_RADIUS,
    FLAG_BOX,
    FLAG_EDGES,
    FLAG_NO_EDGES,
    FLAG_HIDDEN_LINES,
    FLAG_LINE_ART,
    FLAG_GRID,
    FLAG_MM_PER_PX,
    FLAG_EXPLODE,
    FLAG_COLOR_BY_SOLID,
    FLAG_INFO,
    FLAG_AUDIT,
    FLAG_MIN_WALL,
    FLAG_MIN_FILLET,
    FLAG_MAX_SOLIDS,
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_SET,
];

const INFO_FLAGS: &[FlagSpec] = &[
    FlagSpec {
        long: "--slices",
        short: None,
        value: ValueKind::String,
        description: "Sample cross-sections along AXIS[:COUNT]",
    },
    FLAG_POSE,
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_SET,
];

const INSPECT_FLAGS: &[FlagSpec] = &[
    FlagSpec {
        long: "--planes",
        short: None,
        value: ValueKind::None,
        description: "Include grouped planar faces",
    },
    FlagSpec {
        long: "--cylinders",
        short: None,
        value: ValueKind::None,
        description: "Include cylindrical faces",
    },
    FlagSpec {
        long: "--cones",
        short: None,
        value: ValueKind::None,
        description: "Include conical faces",
    },
    FlagSpec {
        long: "--tori",
        short: None,
        value: ValueKind::None,
        description: "Include toroidal faces",
    },
    FLAG_EDGES,
    FlagSpec {
        long: "--faces",
        short: None,
        value: ValueKind::None,
        description: "With --exact, restrict query to trimmed faces",
    },
    FlagSpec {
        long: "--exact",
        short: None,
        value: ValueKind::None,
        description: "Exact trimmed point-to-edge/face distance query",
    },
    FlagSpec {
        long: "--stacks",
        short: None,
        value: ValueKind::None,
        description: "Include coaxial stepped-bore and shaft stacks",
    },
    FlagSpec {
        long: "--blends",
        short: None,
        value: ValueKind::None,
        description: "Include tangent constant-radius fillet chains",
    },
    FlagSpec {
        long: "--cavities",
        short: None,
        value: ValueKind::None,
        description: "Include boss/wall over cavity pairings",
    },
    FlagSpec {
        long: "--contract",
        short: None,
        value: ValueKind::None,
        description: "Extract assembly interface contract",
    },
    FlagSpec {
        long: "--near",
        short: None,
        value: ValueKind::String,
        description: "Filter geometry near X,Y,Z (requires --radius)",
    },
    FLAG_RADIUS,
    FlagSpec {
        long: "--min-radius",
        short: None,
        value: ValueKind::Number,
        description: "Keep only cylinders/cones/tori/stacks/blends with radius >= MM (minor radius for tori)",
    },
    FlagSpec {
        long: "--min-area",
        short: None,
        value: ValueKind::Number,
        description: "Keep only planes/cylinders/cones/tori with area >= MM2",
    },
    FlagSpec {
        long: "--sense",
        short: None,
        value: ValueKind::Sense,
        description: "Keep only curved analytic faces/stacks/blends with sense concave or convex",
    },
    FLAG_LIMIT,
    FLAG_INFO,
    FLAG_AUDIT,
    FLAG_MIN_WALL,
    FLAG_MIN_FILLET,
    FLAG_MAX_SOLIDS,
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_POSE,
    FLAG_SET,
];

const SURVEY_FLAGS: &[FlagSpec] = &[
    FlagSpec {
        long: "--part",
        short: None,
        value: ValueKind::Number,
        description: "0-based part index in multi-part STEP",
    },
    FLAG_LIMIT,
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_SET,
];

const AUDIT_FLAGS: &[FlagSpec] = &[
    FLAG_POSE,
    FLAG_ASSEMBLY,
    FLAG_MIN_WALL,
    FLAG_MIN_FILLET,
    FLAG_MAX_SOLIDS,
    FlagSpec {
        long: "--strict",
        short: None,
        value: ValueKind::None,
        description: "Exit non-zero if any warning or check fails",
    },
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_SET,
];

const HEAL_FLAGS: &[FlagSpec] = &[
    FLAG_OUTPUT,
    FLAG_FORCE,
    FlagSpec {
        long: "--tolerance",
        short: None,
        value: ValueKind::Number,
        description: "Initial sewing tolerance in mm",
    },
    FlagSpec {
        long: "--max-move",
        short: None,
        value: ValueKind::Number,
        description: "Maximum allowed displacement in mm",
    },
    FlagSpec {
        long: "--strict",
        short: None,
        value: ValueKind::None,
        description: "Exit non-zero if fatal defects remain",
    },
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
];

const DIFF_FLAGS: &[FlagSpec] = &[
    FlagSpec {
        long: "--render",
        short: None,
        value: ValueKind::Path,
        description: "Write visual geometric diff PNG",
    },
    FLAG_VIEW,
    FLAG_CLIP,
    FLAG_CUTOUT,
    FLAG_FOCUS,
    FLAG_RADIUS,
    FLAG_BOX,
    FLAG_EDGES,
    FLAG_NO_EDGES,
    FLAG_HIDDEN_LINES,
    FLAG_GRID,
    FLAG_MM_PER_PX,
    FLAG_FORCE,
    FLAG_LIMIT,
    FLAG_JSON,
    FLAG_COMPACT,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
    FLAG_SET,
];

const MCP_FLAGS: &[FlagSpec] = &[FLAG_MAX_CACHE_MB, FLAG_MAX_IMPORT_BYTES, FLAG_MAX_TRIANGLES];

const SESSION_FLAGS: &[FlagSpec] = &[
    FLAG_SOCKET,
    FLAG_MAX_CACHE_MB,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
];

const DAEMON_FLAGS: &[FlagSpec] = &[
    FLAG_SOCKET,
    FlagSpec {
        long: "--idle-secs",
        short: None,
        value: ValueKind::Number,
        description: "Exit after N idle seconds",
    },
    FLAG_MAX_CACHE_MB,
    FLAG_MAX_IMPORT_BYTES,
    FLAG_MAX_TRIANGLES,
];

const DOCS_FLAGS: &[FlagSpec] = &[FLAG_JSON, FLAG_COMPACT];

pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec {
        name: "new",
        group: Group::Author,
        summary: "Scaffold a starter .part, assembly --stubs, or COTS STEP --wrap",
        positional: PositionalKind::NewFile,
        flags: NEW_FLAGS,
    },
    CommandSpec {
        name: "check",
        group: Group::Author,
        summary: "Validate a design, run declared checks, and show dimensions (--watch)",
        positional: PositionalKind::PartOrAsm,
        flags: CHECK_FLAGS,
    },
    CommandSpec {
        name: "build",
        group: Group::Author,
        summary: "Write STEP and/or STL files with optional PNG preview (--watch)",
        positional: PositionalKind::PartOrAsm,
        flags: BUILD_FLAGS,
    },
    CommandSpec {
        name: "render",
        group: Group::Author,
        summary: "Write a PNG preview (.part, .asm, .step, .stl) (--watch)",
        positional: PositionalKind::AnyModelWithStl,
        flags: RENDER_FLAGS,
    },
    CommandSpec {
        name: "info",
        group: Group::Inspect,
        summary: "Inspect parameters, ranges, bounds and geometry (.part, .asm, .step, .stl)",
        positional: PositionalKind::AnyModelWithStl,
        flags: INFO_FLAGS,
    },
    CommandSpec {
        name: "inspect",
        group: Group::Inspect,
        summary: "Summarize analytic B-rep surfaces (.step, .stl, .part, .asm)",
        positional: PositionalKind::AnyModelWithStl,
        flags: INSPECT_FLAGS,
    },
    CommandSpec {
        name: "survey",
        group: Group::Inspect,
        summary: "Survey recognized features, patterns and AP242 PMI",
        positional: PositionalKind::PartAsmOrStep,
        flags: SURVEY_FLAGS,
    },
    CommandSpec {
        name: "audit",
        group: Group::Inspect,
        summary: "Warn about thin walls, suspect fillets, slivers, and solid gaps",
        positional: PositionalKind::AnyModelWithStl,
        flags: AUDIT_FLAGS,
    },
    CommandSpec {
        name: "heal",
        group: Group::Inspect,
        summary: "Opt-in geometric/topological STEP repair with before/after audit",
        positional: PositionalKind::StepOnly,
        flags: HEAL_FLAGS,
    },
    CommandSpec {
        name: "diff",
        group: Group::Inspect,
        summary: "Compare geometry, ranked features and PMI of two files",
        positional: PositionalKind::TwoModelsWithStl,
        flags: DIFF_FLAGS,
    },
    CommandSpec {
        name: "mcp",
        group: Group::Agents,
        summary: "Native stdio MCP server with warm incremental B-rep/STEP caches",
        positional: PositionalKind::None,
        flags: MCP_FLAGS,
    },
    CommandSpec {
        name: "session",
        group: Group::Agents,
        summary: "Persistent JSONL session worker (stdio or --socket to a daemon)",
        positional: PositionalKind::None,
        flags: SESSION_FLAGS,
    },
    CommandSpec {
        name: "daemon",
        group: Group::Agents,
        summary: "Local Unix-socket daemon keeping warm incremental caches",
        positional: PositionalKind::None,
        flags: DAEMON_FLAGS,
    },
    CommandSpec {
        name: "example",
        group: Group::Reference,
        summary: "List bundled designs or print their source",
        positional: PositionalKind::ExampleName,
        flags: &[],
    },
    CommandSpec {
        name: "docs",
        group: Group::Reference,
        summary: "Show canonical Partdown 2/3 syntax reference by topic (or `cheatsheet`)",
        positional: PositionalKind::DocsTopics,
        flags: DOCS_FLAGS,
    },
    CommandSpec {
        name: "completions",
        group: Group::Reference,
        summary: "Generate shell completion scripts (bash, zsh, fish, powershell)",
        positional: PositionalKind::ShellName,
        flags: &[],
    },
];

pub fn command_names() -> impl Iterator<Item = &'static str> {
    COMMANDS
        .iter()
        .map(|c| c.name)
        .chain(std::iter::once("help"))
}

pub fn flags_for(cmd: &str) -> Vec<&'static str> {
    let mut out = vec!["--help", "-h"];
    if let Some(spec) = COMMANDS.iter().find(|c| c.name == cmd) {
        for flag in spec.flags {
            out.push(flag.long);
            if let Some(short) = flag.short {
                out.push(short);
            }
        }
    }
    out
}

pub fn format_usage(style: Style) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "{}  |  Partdown 2 and Partdown 3 preview to STEP\n",
        style.bold("PartUp")
    );
    let _ = writeln!(out, "{} partup <command> [options]", style.bold("Usage:"));
    for &group in Group::ALL {
        let _ = writeln!(out, "\n{}", style.bold_cyan(group.heading()));
        for cmd in COMMANDS.iter().filter(|c| c.group == group) {
            let name = style.bold(&format!("{:<12}", cmd.name));
            let _ = writeln!(out, "  {name} {}", cmd.summary);
        }
    }
    let _ = writeln!(out, "\n{}", style.bold_cyan("Quick start"));
    let _ = writeln!(out, "  partup new bracket.part");
    let _ = writeln!(out, "  partup check bracket.part --watch");
    let _ = writeln!(
        out,
        "  partup build bracket.part --set width=60 -o wide.step"
    );
    let _ = writeln!(out, "  partup completions zsh");
    let _ = write!(
        out,
        "\nUse {} for options, or {} for the version.",
        style.bold("partup <command> --help"),
        style.bold("--version")
    );
    out
}

pub fn generate_completion(
    shell: &str,
    examples: &[&str],
    docs_topics: &[&str],
) -> Result<String, String> {
    match shell.trim().to_ascii_lowercase().as_str() {
        "bash" => Ok(generate_bash(examples, docs_topics)),
        "zsh" => Ok(generate_zsh(examples, docs_topics)),
        "fish" => Ok(generate_fish(examples, docs_topics)),
        "powershell" | "pwsh" => Ok(generate_powershell(examples, docs_topics)),
        other => {
            let suggestion = did_you_mean_suffix(other, SHELLS.iter().copied());
            Err(format!(
                "unsupported shell '{other}'{suggestion}. Supported shells: {}",
                SHELLS.join(", ")
            ))
        }
    }
}

fn generate_bash(examples: &[&str], docs_topics: &[&str]) -> String {
    let mut s = String::new();
    let cmds = command_names().collect::<Vec<_>>().join(" ");
    let views = VIEWS.join(" ");
    let formats = BUILD_FORMATS.join(" ");
    let senses = SENSES.join(" ");
    let exs = examples.join(" ");
    let topics = docs_topics.join(" ");
    let shells = SHELLS.join(" ");

    let _ = writeln!(
        s,
        "# Bash completion for partup (generated by `partup completions bash`)\n\
         # Install: eval \"$(partup completions bash)\"\n\
         \n\
         _partup_find_input_file() {{\n\
             local i w\n\
             for ((i = 2; i < ${{#COMP_WORDS[@]}}; i++)); do\n\
                 [[ $i -eq $COMP_CWORD ]] && continue\n\
                 w=\"${{COMP_WORDS[i]}}\"\n\
                 case \"$w\" in\n\
                     -*) continue ;;\n\
                     *.part|*.asm|*.part.txt|*.asm.txt)\n\
                         if [[ -f \"$w\" ]]; then\n\
                             printf '%s' \"$w\"\n\
                             return 0\n\
                         fi\n\
                         ;;\n\
                 esac\n\
             done\n\
             return 1\n\
         }}\n\
         \n\
         _partup_complete_files() {{\n\
             local mode=\"$1\" cur=\"$2\" item\n\
             COMPREPLY=()\n\
             while IFS= read -r item; do\n\
                 if [[ -d \"$item\" ]]; then\n\
                     COMPREPLY+=(\"$item\")\n\
                     continue\n\
                 fi\n\
                 case \"$mode\" in\n\
                     all)\n\
                         COMPREPLY+=(\"$item\")\n\
                         ;;\n\
                     part)\n\
                         case \"$item\" in\n\
                             *.part|*.asm|*.part.txt|*.asm.txt) COMPREPLY+=(\"$item\") ;;\n\
                         esac\n\
                         ;;\n\
                     model)\n\
                         case \"$item\" in\n\
                             *.part|*.asm|*.part.txt|*.asm.txt|*.step|*.stp) COMPREPLY+=(\"$item\") ;;\n\
                         esac\n\
                         ;;\n\
                     model_stl)\n\
                         case \"$item\" in\n\
                             *.part|*.asm|*.part.txt|*.asm.txt|*.step|*.stp|*.stl) COMPREPLY+=(\"$item\") ;;\n\
                         esac\n\
                         ;;\n\
                     step)\n\
                         case \"$item\" in\n\
                             *.step|*.stp) COMPREPLY+=(\"$item\") ;;\n\
                         esac\n\
                         ;;\n\
                 esac\n\
             done < <(compgen -f -- \"$cur\")\n\
         }}\n\
         \n\
         _partup_completions() {{\n\
             local cur prev cmd item\n\
             cur=\"${{COMP_WORDS[COMP_CWORD]}}\"\n\
             prev=\"${{COMP_WORDS[COMP_CWORD-1]}}\"\n\
             if [[ $COMP_CWORD -eq 1 ]]; then\n\
                 COMPREPLY=( $(compgen -W \"{cmds} --help -h --version -V\" -- \"$cur\") )\n\
                 return 0\n\
             fi\n\
             cmd=\"${{COMP_WORDS[1]}}\"\n\
             case \"$prev\" in\n\
                 --view)\n\
                     COMPREPLY=( $(compgen -W \"{views}\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;\n\
                 --format)\n\
                     COMPREPLY=( $(compgen -W \"{formats}\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;\n\
                 --sense)\n\
                     COMPREPLY=( $(compgen -W \"{senses}\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;\n\
                 --from)\n\
                     COMPREPLY=( $(compgen -W \"{exs}\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;\n\
                 --wrap)\n\
                     _partup_complete_files step \"$cur\"\n\
                     return 0\n\
                     ;;\n\
                 --set)\n\
                     local src\n\
                     COMPREPLY=()\n\
                     src=\"$(_partup_find_input_file)\"\n\
                     if [[ -n \"$src\" ]]; then\n\
                         compopt -o nospace 2>/dev/null\n\
                         while IFS= read -r item; do\n\
                             [[ \"$item\" == \"$cur\"* ]] && COMPREPLY+=(\"$item\")\n\
                         done < <(partup __complete-params \"$src\" --names-only 2>/dev/null)\n\
                     fi\n\
                     return 0\n\
                     ;;\n\
                 --pose)\n\
                     local src extra\n\
                     COMPREPLY=()\n\
                     src=\"$(_partup_find_input_file)\"\n\
                     extra=()\n\
                     [[ \"$cmd\" == \"check\" ]] && extra=(--include-all)\n\
                     if [[ -n \"$src\" ]]; then\n\
                         while IFS= read -r item; do\n\
                             [[ \"$item\" == \"$cur\"* ]] && COMPREPLY+=(\"$item\")\n\
                         done < <(partup __complete-poses \"$src\" --names-only \"${{extra[@]}}\" 2>/dev/null)\n\
                     elif [[ \"$cmd\" == \"check\" ]]; then\n\
                         COMPREPLY=( $(compgen -W \"all\" -- \"$cur\") )\n\
                     fi\n\
                     return 0\n\
                     ;;\n\
                 -o|--output|--stl|--render|--socket)\n\
                     _partup_complete_files all \"$cur\"\n\
                     return 0\n\
                     ;;\n\
                 --mesh-tol|--clip|--cutout|--focus|--radius|--box|--mm-per-px|--explode|--slices|--near|--min-radius|--min-area|--limit|--out|--part|--min-wall|--min-fillet|--max-solids|--tolerance|--max-move|--max-import-bytes|--max-triangles|--max-cache-mb|--idle-secs|--uuid-namespace)\n\
                     COMPREPLY=()\n\
                     return 0\n\
                     ;;\n\
             esac\n\
             case \"$cmd\" in\n\
                 help)\n\
                     COMPREPLY=( $(compgen -W \"{cmds}\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;\n\
                 example)\n\
                     COMPREPLY=( $(compgen -W \"{exs} --help -h\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;\n\
                 docs)\n\
                     COMPREPLY=( $(compgen -W \"{topics} --json --compact --help -h\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;\n\
                 completions)\n\
                     COMPREPLY=( $(compgen -W \"{shells} --help -h\" -- \"$cur\") )\n\
                     return 0\n\
                     ;;"
    );

    for cmd in COMMANDS {
        if matches!(cmd.name, "example" | "docs" | "completions") {
            continue;
        }
        let mut flag_words = vec!["--help", "-h"];
        for f in cmd.flags {
            flag_words.push(f.long);
            if let Some(short) = f.short {
                flag_words.push(short);
            }
        }
        let flags_str = flag_words.join(" ");
        let _ = writeln!(
            s,
            "        {})\n\
             if [[ \"$cur\" == -* ]]; then\n\
                 COMPREPLY=( $(compgen -W \"{flags_str}\" -- \"$cur\") )\n\
             else",
            cmd.name
        );
        match cmd.positional {
            PositionalKind::PartOrAsm => {
                let _ = writeln!(s, "                _partup_complete_files part \"$cur\"");
            }
            PositionalKind::PartAsmOrStep => {
                let _ = writeln!(s, "                _partup_complete_files model \"$cur\"");
            }
            PositionalKind::AnyModelWithStl | PositionalKind::TwoModelsWithStl => {
                let _ = writeln!(
                    s,
                    "                _partup_complete_files model_stl \"$cur\""
                );
            }
            PositionalKind::StepOnly => {
                let _ = writeln!(s, "                _partup_complete_files step \"$cur\"");
            }
            PositionalKind::NewFile => {
                let _ = writeln!(s, "                _partup_complete_files all \"$cur\"");
            }
            PositionalKind::None
            | PositionalKind::ExampleName
            | PositionalKind::DocsTopics
            | PositionalKind::ShellName => {
                let _ = writeln!(
                    s,
                    "                COMPREPLY=( $(compgen -W \"{flags_str}\" -- \"$cur\") )"
                );
            }
        }
        let _ = writeln!(s, "            fi\n            return 0\n            ;;");
    }

    let _ = writeln!(
        s,
        "    esac\n\
         }}\n\
         complete -F _partup_completions partup"
    );
    s
}

fn zsh_escape(s: &str) -> String {
    s.replace('\'', "'\\''")
        .replace('[', "\\[")
        .replace(']', "\\]")
        .replace(':', "\\:")
}

fn generate_zsh(examples: &[&str], docs_topics: &[&str]) -> String {
    let mut s = String::new();
    let views = VIEWS.join(" ");
    let formats = BUILD_FORMATS.join(" ");
    let senses = SENSES.join(" ");
    let exs = examples.join(" ");
    let topics = docs_topics.join(" ");
    let shells = SHELLS.join(" ");

    let _ = writeln!(
        s,
        "#compdef partup\n\
         # Zsh completion for partup (generated by `partup completions zsh`)\n\
         # Install: eval \"$(partup completions zsh)\"\n\
         #   or save to a directory in $fpath as _partup\n\
         \n\
         _partup_params() {{\n\
             local w src name desc\n\
             local -a items\n\
             for w in \"${{words[@]:1}}\"; do\n\
                 case \"$w\" in\n\
                     -*) continue ;;\n\
                     *.part|*.asm|*.part.txt|*.asm.txt)\n\
                         if [[ -f \"$w\" ]]; then\n\
                             src=\"$w\"\n\
                             break\n\
                         fi\n\
                         ;;\n\
                 esac\n\
             done\n\
             if [[ -z \"$src\" ]]; then\n\
                 _message 'NAME=VALUE'\n\
                 return 0\n\
             fi\n\
             while IFS=$'\\t' read -r name desc; do\n\
                 [[ -n \"$name\" ]] && items+=(\"${{name}}:${{desc}}\")\n\
             done < <(partup __complete-params \"$src\" 2>/dev/null)\n\
             if (( ${{#items[@]}} > 0 )); then\n\
                 _describe -t params 'parameter' items -S ''\n\
             else\n\
                 _message 'NAME=VALUE'\n\
             fi\n\
         }}\n\
         \n\
         _partup_poses() {{\n\
             local w src name desc\n\
             local -a items extra\n\
             for w in \"${{words[@]:1}}\"; do\n\
                 case \"$w\" in\n\
                     -*) continue ;;\n\
                     *.asm|*.asm.txt)\n\
                         if [[ -f \"$w\" ]]; then\n\
                             src=\"$w\"\n\
                             break\n\
                         fi\n\
                         ;;\n\
                 esac\n\
             done\n\
             [[ \"$words[1]\" == \"check\" ]] && extra=(--include-all)\n\
             if [[ -z \"$src\" ]]; then\n\
                 if [[ \"$words[1]\" == \"check\" ]]; then\n\
                     items+=('all:Check default and all declared poses')\n\
                     _describe -t poses 'pose' items\n\
                 else\n\
                     _message 'POSE'\n\
                 fi\n\
                 return 0\n\
             fi\n\
             while IFS=$'\\t' read -r name desc; do\n\
                 [[ -n \"$name\" ]] && items+=(\"${{name}}:${{desc}}\")\n\
             done < <(partup __complete-poses \"$src\" \"${{extra[@]}}\" 2>/dev/null)\n\
             if (( ${{#items[@]}} > 0 )); then\n\
                 _describe -t poses 'pose' items\n\
             else\n\
                 _message 'POSE'\n\
             fi\n\
         }}\n\
         \n\
         _partup() {{\n\
             local -a commands\n\
             commands=("
    );
    for cmd in COMMANDS {
        let _ = writeln!(s, "        '{}:{}'", cmd.name, zsh_escape(cmd.summary));
    }
    let _ = writeln!(s, "        'help:Show help for a command'");
    let _ = writeln!(
        s,
        "    )\n\
         \n\
             _arguments -C \\\n\
                 '(-h --help)'{{-h,--help}}'[Show help]' \\\n\
                 '(-V --version)'{{-V,--version}}'[Show version]' \\\n\
                 '1:command:->cmd' \\\n\
                 '*::arg:->args'\n\
         \n\
             case $state in\n\
                 cmd)\n\
                     _describe -t commands 'partup command' commands\n\
                     ;;\n\
                 args)\n\
                     case $words[1] in\n\
                         help)\n\
                             _describe -t commands 'partup command' commands\n\
                             ;;\n\
                         example)\n\
                             _arguments '(-h --help)'{{-h,--help}}'[Show help]' '1:example:({exs})'\n\
                             ;;\n\
                         docs)\n\
                             _arguments '(-h --help)'{{-h,--help}}'[Show help]' '--json[Emit JSON output]' '--compact[With --json, emit token-lean output]' '*:topic:({topics})'\n\
                             ;;\n\
                         completions)\n\
                             _arguments '(-h --help)'{{-h,--help}}'[Show help]' '1:shell:({shells})'\n\
                             ;;"
    );

    for cmd in COMMANDS {
        if matches!(cmd.name, "example" | "docs" | "completions") {
            continue;
        }
        let _ = writeln!(s, "                        {})", cmd.name);
        let _ = writeln!(s, "                            _arguments \\");
        let _ = writeln!(
            s,
            "                                '(-h --help)'{{-h,--help}}'[Show help]' \\"
        );
        for f in cmd.flags {
            let desc = zsh_escape(f.description);
            let repeat = if matches!(f.long, "--set" | "--clip" | "--cutout" | "--out") {
                "*"
            } else {
                ""
            };
            let val_spec = match f.value {
                ValueKind::None => String::new(),
                ValueKind::Path => ":file:_files".to_owned(),
                ValueKind::View => format!(":view:({views})"),
                ValueKind::Format => format!(":format:({formats})"),
                ValueKind::Sense => format!(":sense:({senses})"),
                ValueKind::Example => format!(":example:({exs})"),
                ValueKind::ParamSet => ":param:_partup_params".to_owned(),
                ValueKind::Pose => ":pose:_partup_poses".to_owned(),
                ValueKind::Number => ":number: ".to_owned(),
                ValueKind::String => ":value: ".to_owned(),
            };
            if let Some(short) = f.short {
                let _ = writeln!(
                    s,
                    "                                '({short} {})'{repeat}{{{short},{}}}'[{desc}]{val_spec}' \\",
                    f.long, f.long
                );
            } else {
                let _ = writeln!(
                    s,
                    "                                '{repeat}{}[{desc}]{val_spec}' \\",
                    f.long
                );
            }
        }
        match cmd.positional {
            PositionalKind::PartOrAsm => {
                let _ = writeln!(
                    s,
                    "                                '1:design:_files -g \"*.(part|asm|part.txt|asm.txt)\"'"
                );
            }
            PositionalKind::PartAsmOrStep => {
                let _ = writeln!(
                    s,
                    "                                '1:model:_files -g \"*.(part|asm|part.txt|asm.txt|step|stp)\"'"
                );
            }
            PositionalKind::AnyModelWithStl => {
                let _ = writeln!(
                    s,
                    "                                '1:model:_files -g \"*.(part|asm|part.txt|asm.txt|step|stp|stl)\"'"
                );
            }
            PositionalKind::StepOnly => {
                let _ = writeln!(
                    s,
                    "                                '1:step file:_files -g \"*.(step|stp)\"'"
                );
            }
            PositionalKind::TwoModelsWithStl => {
                let _ = writeln!(
                    s,
                    "                                '1:first model:_files -g \"*.(part|asm|part.txt|asm.txt|step|stp|stl)\"' \\\n\
                                                     '2:second model:_files -g \"*.(part|asm|part.txt|asm.txt|step|stp|stl)\"'"
                );
            }
            PositionalKind::NewFile => {
                let _ = writeln!(s, "                                '1:output file:_files'");
            }
            PositionalKind::None
            | PositionalKind::ExampleName
            | PositionalKind::DocsTopics
            | PositionalKind::ShellName => {
                let _ = writeln!(s, "                                '*: : '");
            }
        }
        let _ = writeln!(s, "                            ;;");
    }

    let _ = writeln!(
        s,
        "                    esac\n\
                     ;;\n\
             esac\n\
         }}\n\
         \n\
         if [[ \"${{funcstack[1]}}\" == \"_partup\" ]]; then\n\
             _partup \"$@\"\n\
         elif (( $+functions[compdef] )); then\n\
             compdef _partup partup\n\
         fi"
    );
    s
}

fn fish_escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('\'', "\\'")
}

fn generate_fish(examples: &[&str], docs_topics: &[&str]) -> String {
    let mut s = String::new();
    let views = VIEWS.join(" ");
    let formats = BUILD_FORMATS.join(" ");
    let senses = SENSES.join(" ");
    let exs = examples.join(" ");
    let topics = docs_topics.join(" ");
    let shells = SHELLS.join(" ");

    let _ = writeln!(
        s,
        "# Fish completion for partup (generated by `partup completions fish`)\n\
         # Install: partup completions fish | source\n\
         #   or: partup completions fish > ~/.config/fish/completions/partup.fish\n\
         \n\
         function __partup_complete_params\n\
             set -l tokens (commandline -xp 2>/dev/null; or commandline -opc)\n\
             if test (count $tokens) -ge 3\n\
                 for raw in $tokens[3..-1]\n\
                     set -l tok (string trim -c \"\\\"'\" -- $raw)\n\
                     if string match -qr '\\.(part|asm)(\\.txt)?$' -- $tok; and test -f $tok\n\
                         partup __complete-params $tok 2>/dev/null\n\
                         return 0\n\
                     end\n\
                 end\n\
             end\n\
         end\n\
         \n\
         function __partup_complete_poses\n\
             set -l tokens (commandline -xp 2>/dev/null; or commandline -opc)\n\
             set -l extra\n\
             if test (count $tokens) -ge 2; and test \"$tokens[2]\" = \"check\"\n\
                 set extra --include-all\n\
             end\n\
             if test (count $tokens) -ge 3\n\
                 for raw in $tokens[3..-1]\n\
                     set -l tok (string trim -c \"\\\"'\" -- $raw)\n\
                     if string match -qr '\\.asm(\\.txt)?$' -- $tok; and test -f $tok\n\
                         partup __complete-poses $tok $extra 2>/dev/null\n\
                         return 0\n\
                     end\n\
                 end\n\
             end\n\
             if test (count $extra) -gt 0\n\
                 printf 'all\\tCheck default and all declared poses\\n'\n\
             end\n\
         end\n\
         \n\
         complete -c partup -f\n\
         complete -c partup -n '__fish_use_subcommand' -s h -l help -d 'Show help'\n\
         complete -c partup -n '__fish_use_subcommand' -s V -l version -d 'Show version'"
    );

    for cmd in COMMANDS {
        let _ = writeln!(
            s,
            "complete -c partup -n '__fish_use_subcommand' -a '{}' -d '{}'",
            cmd.name,
            fish_escape(cmd.summary)
        );
    }
    let _ = writeln!(
        s,
        "complete -c partup -n '__fish_use_subcommand' -a 'help' -d 'Show help for a command'"
    );

    // Subcommand-specific completions.
    let help_cmds = command_names().collect::<Vec<_>>().join(" ");
    let _ = writeln!(
        s,
        "complete -c partup -n '__fish_seen_subcommand_from help' -a '{help_cmds}'\n\
         complete -c partup -n '__fish_seen_subcommand_from example' -a '{exs}'\n\
         complete -c partup -n '__fish_seen_subcommand_from docs' -a '{topics}'\n\
         complete -c partup -n '__fish_seen_subcommand_from completions' -a '{shells}'"
    );

    for cmd in COMMANDS {
        let cond = format!("__fish_seen_subcommand_from {}", cmd.name);
        let _ = writeln!(
            s,
            "complete -c partup -n '{cond}' -s h -l help -d 'Show help'"
        );
        match cmd.positional {
            PositionalKind::PartOrAsm
            | PositionalKind::PartAsmOrStep
            | PositionalKind::AnyModelWithStl
            | PositionalKind::StepOnly
            | PositionalKind::TwoModelsWithStl
            | PositionalKind::NewFile => {
                let _ = writeln!(s, "complete -c partup -n '{cond}' -F");
            }
            _ => {}
        }
        for f in cmd.flags {
            let long = f.long.trim_start_matches('-');
            let short_part = f
                .short
                .map(|sh| format!(" -s {}", sh.trim_start_matches('-')))
                .unwrap_or_default();
            let desc = fish_escape(f.description);
            let value_part = match f.value {
                ValueKind::None => String::new(),
                ValueKind::Path => " -r -F".to_owned(),
                ValueKind::View => format!(" -x -a '{views}'"),
                ValueKind::Format => format!(" -x -a '{formats}'"),
                ValueKind::Sense => format!(" -x -a '{senses}'"),
                ValueKind::Example => format!(" -x -a '{exs}'"),
                ValueKind::ParamSet => " -x -a '(__partup_complete_params)'".to_owned(),
                ValueKind::Pose => " -x -a '(__partup_complete_poses)'".to_owned(),
                ValueKind::Number | ValueKind::String => " -x".to_owned(),
            };
            let _ = writeln!(
                s,
                "complete -c partup -n '{cond}'{short_part} -l {long}{value_part} -d '{desc}'"
            );
        }
    }
    s
}

fn ps_escape(s: &str) -> String {
    s.replace('\'', "''")
}

fn generate_powershell(examples: &[&str], docs_topics: &[&str]) -> String {
    let mut s = String::new();
    let views = VIEWS
        .iter()
        .map(|v| format!("'{v}'"))
        .collect::<Vec<_>>()
        .join(", ");
    let formats = BUILD_FORMATS
        .iter()
        .map(|f| format!("'{f}'"))
        .collect::<Vec<_>>()
        .join(", ");
    let senses = SENSES
        .iter()
        .map(|v| format!("'{v}'"))
        .collect::<Vec<_>>()
        .join(", ");
    let exs = examples
        .iter()
        .map(|e| format!("'{}'", ps_escape(e)))
        .collect::<Vec<_>>()
        .join(", ");
    let topics = docs_topics
        .iter()
        .map(|t| format!("'{}'", ps_escape(t)))
        .collect::<Vec<_>>()
        .join(", ");
    let shells = SHELLS
        .iter()
        .map(|sh| format!("'{sh}'"))
        .collect::<Vec<_>>()
        .join(", ");

    let _ = writeln!(
        s,
        "# PowerShell completion for partup (generated by `partup completions powershell`)\n\
         # Install: partup completions powershell | Out-String | Invoke-Expression\n\
         \n\
         Register-ArgumentCompleter -Native -CommandName partup -ScriptBlock {{\n\
             param($wordToComplete, $commandAst, $cursorPosition)\n\
             $elements = @($commandAst.CommandElements)\n\
             $tokens = @($elements | ForEach-Object {{\n\
                 if ($_ -is [System.Management.Automation.Language.StringConstantExpressionAst]) {{ $_.Value }} else {{ $_.ToString() }}\n\
             }})\n\
             $commands = @("
    );
    for cmd in COMMANDS {
        let _ = writeln!(
            s,
            "        @{{ Name = '{}'; Desc = '{}' }}",
            cmd.name,
            ps_escape(cmd.summary)
        );
    }
    let _ = writeln!(
        s,
        "        @{{ Name = 'help'; Desc = 'Show help for a command' }}\n\
             )\n\
             $topLevel = @($commands) + @(\n\
                 @{{ Name = '--help'; Desc = 'Show help' }},\n\
                 @{{ Name = '-h'; Desc = 'Show help' }},\n\
                 @{{ Name = '--version'; Desc = 'Show version' }},\n\
                 @{{ Name = '-V'; Desc = 'Show version' }}\n\
             )\n\
             if ($tokens.Count -le 2 -and ($tokens.Count -eq 1 -or $wordToComplete -ne '')) {{\n\
                 $topLevel | Where-Object {{ $_.Name -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_.Name, $_.Name, 'ParameterValue', $_.Desc)\n\
                 }}\n\
                 return\n\
             }}\n\
             $cmd = $tokens[1]\n\
             $prev = ''\n\
             for ($i = 0; $i -lt $elements.Count; $i++) {{\n\
                 if ($elements[$i].Extent.EndOffset -lt $cursorPosition) {{\n\
                     $prev = $tokens[$i]\n\
                 }}\n\
             }}\n\
             if ($cmd -eq 'help' -and -not $wordToComplete.StartsWith('-')) {{\n\
                 $commands | Where-Object {{ $_.Name -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_.Name, $_.Name, 'ParameterValue', $_.Desc)\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($prev -eq '--view') {{\n\
                 @({views}) | Where-Object {{ $_ -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', \"View preset $_\")\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($prev -eq '--format') {{\n\
                 @({formats}) | Where-Object {{ $_ -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', \"Output format $_\")\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($prev -eq '--sense') {{\n\
                 @({senses}) | Where-Object {{ $_ -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', \"Surface sense $_\")\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($prev -eq '--from' -or ($cmd -eq 'example' -and -not $wordToComplete.StartsWith('-'))) {{\n\
                 @({exs}) | Where-Object {{ $_ -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', \"Bundled example $_\")\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($cmd -eq 'docs' -and -not $wordToComplete.StartsWith('-')) {{\n\
                 @({topics}) | Where-Object {{ $_ -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', \"Docs topic $_\")\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($cmd -eq 'completions' -and -not $wordToComplete.StartsWith('-')) {{\n\
                 @({shells}) | Where-Object {{ $_ -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', \"Shell $_\")\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($prev -eq '--set' -and $tokens.Count -ge 3) {{\n\
                 $src = $tokens[2..($tokens.Count - 1)] | Where-Object {{\n\
                     $_ -match '\\.(part|asm)(\\.txt)?$' -and (Test-Path -LiteralPath $_ -PathType Leaf)\n\
                 }} | Select-Object -First 1\n\
                 if ($src) {{\n\
                     & partup __complete-params $src 2>$null | ForEach-Object {{\n\
                         $parts = $_ -split \"`t\", 2\n\
                         $name = $parts[0]\n\
                         $desc = if ($parts.Count -gt 1) {{ $parts[1] }} else {{ 'Parameter' }}\n\
                         if ($name -like \"$wordToComplete*\") {{\n\
                             [System.Management.Automation.CompletionResult]::new($name, $name, 'ParameterValue', $desc)\n\
                         }}\n\
                     }}\n\
                 }}\n\
                 return\n\
             }}\n\
             if ($prev -eq '--pose') {{\n\
                 $src = if ($tokens.Count -ge 3) {{\n\
                     $tokens[2..($tokens.Count - 1)] | Where-Object {{\n\
                         $_ -match '\\.asm(\\.txt)?$' -and (Test-Path -LiteralPath $_ -PathType Leaf)\n\
                     }} | Select-Object -First 1\n\
                 }} else {{ $null }}\n\
                 if ($src) {{\n\
                     $extra = if ($cmd -eq 'check') {{ @('--include-all') }} else {{ @() }}\n\
                     & partup __complete-poses $src @extra 2>$null | ForEach-Object {{\n\
                         $parts = $_ -split \"`t\", 2\n\
                         $name = $parts[0]\n\
                         $desc = if ($parts.Count -gt 1) {{ $parts[1] }} else {{ 'Pose' }}\n\
                         if ($name -like \"$wordToComplete*\") {{\n\
                             [System.Management.Automation.CompletionResult]::new($name, $name, 'ParameterValue', $desc)\n\
                         }}\n\
                     }}\n\
                 }} elseif ($cmd -eq 'check' -and 'all' -like \"$wordToComplete*\") {{\n\
                     [System.Management.Automation.CompletionResult]::new('all', 'all', 'ParameterValue', 'Check default and all declared poses')\n\
                 }}\n\
                 return\n\
             }}\n\
             $flagsByCmd = @{{"
    );

    for cmd in COMMANDS {
        let mut entries = vec![
            "@{ Name = '--help'; Desc = 'Show help' }".to_owned(),
            "@{ Name = '-h'; Desc = 'Show help' }".to_owned(),
        ];
        for f in cmd.flags {
            entries.push(format!(
                "@{{ Name = '{}'; Desc = '{}' }}",
                f.long,
                ps_escape(f.description)
            ));
            if let Some(short) = f.short {
                entries.push(format!(
                    "@{{ Name = '{short}'; Desc = '{}' }}",
                    ps_escape(f.description)
                ));
            }
        }
        let _ = writeln!(s, "        '{}' = @({})", cmd.name, entries.join(", "));
    }

    let _ = writeln!(
        s,
        "    }}\n\
             if ($flagsByCmd.ContainsKey($cmd) -and $wordToComplete.StartsWith('-')) {{\n\
                 $flagsByCmd[$cmd] | Where-Object {{ $_.Name -like \"$wordToComplete*\" }} | ForEach-Object {{\n\
                     [System.Management.Automation.CompletionResult]::new($_.Name, $_.Name, 'ParameterName', $_.Desc)\n\
                 }}\n\
             }}\n\
         }}"
    );
    s
}

fn sanitize_completion_desc(text: &str) -> String {
    text.chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect::<String>()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
}

fn format_simple_expr(expr: &partup::ast::Expr) -> Option<String> {
    use partup::ast::ExprKind;
    match &expr.kind {
        ExprKind::Number(n) => Some(format!("{n}")),
        ExprKind::Quantity(n, unit) => Some(format!("{n} {unit:?}").to_ascii_lowercase()),
        // The parser retains both readings; part completions have no evaluated
        // lexical environment, so treat this as any other unresolved expression.
        ExprKind::RateOrDivision { .. } => None,
        ExprKind::Negate(inner) => format_simple_expr(inner).map(|s| format!("-{s}")),
        _ => None,
    }
}

/// Extract parameter completions (`name=`, description) from a `.part` or `.asm` file
/// without building 3D geometry. Returns empty vec on any IO, size, or parse error so
/// shell tab-completion never disrupts the user's prompt.
pub fn extract_param_completions(path: &Path) -> Vec<(String, String)> {
    let Ok(meta) = fs::metadata(path) else {
        return Vec::new();
    };
    if !meta.is_file() || meta.len() > MAX_COMPLETE_FILE_BYTES {
        return Vec::new();
    }
    let Ok(source) = fs::read_to_string(path) else {
        return Vec::new();
    };
    let Ok(header) = partup::document_header(&source) else {
        return Vec::new();
    };
    if header.kind == partup::DocumentKind::Assembly {
        let Ok(contract) = partup::inspect_assembly_contract(
            &source,
            path,
            &BTreeMap::new(),
            &BTreeMap::new(),
            partup::CompileOptions {
                max_import_bytes: Some(MAX_COMPLETE_FILE_BYTES),
                ..Default::default()
            },
        ) else {
            return Vec::new();
        };
        return contract
            .parameters
            .into_iter()
            .map(|p| {
                let mut desc = format!("{} = {}", p.kind.as_str(), p.default);
                if p.bounded {
                    let _ = write!(desc, " ({}..{})", p.range[0], p.range[1]);
                }
                let label = sanitize_completion_desc(&p.label);
                if !label.is_empty() {
                    let _ = write!(desc, " {label}");
                }
                (format!("{}=", p.name), desc)
            })
            .collect();
    }

    let Ok(part) = partup::parse(&source) else {
        return Vec::new();
    };
    use partup::ast::{BindingKind, Statement};
    let mut out = Vec::new();
    for b in part
        .bindings
        .iter()
        .chain(part.history.iter().filter_map(|s| match s {
            Statement::Parameter(b) => Some(b.as_ref()),
            _ => None,
        }))
    {
        if let BindingKind::Parameter { kind, range, label } = &b.kind {
            let mut desc = kind.as_str().to_owned();
            if let Some(def) = format_simple_expr(&b.value) {
                let _ = write!(desc, " = {def}");
            }
            if let Some([lo, hi]) = range
                && let (Some(lo_s), Some(hi_s)) = (format_simple_expr(lo), format_simple_expr(hi))
            {
                let _ = write!(desc, " ({lo_s}..{hi_s})");
            }
            let clean_label = sanitize_completion_desc(label);
            if !clean_label.is_empty() {
                let _ = write!(desc, " {clean_label}");
            }
            out.push((format!("{}=", b.name), desc));
        }
    }
    out
}

pub fn print_param_completions(path: &Path, names_only: bool) {
    for (name_eq, desc) in extract_param_completions(path) {
        if names_only {
            println!("{name_eq}");
        } else {
            println!("{name_eq}\t{desc}");
        }
    }
}

/// Extract declared assembly pose completions (`name`, description) without reading
/// sibling files or building 3D geometry.
pub fn extract_pose_completions(path: &Path, include_all: bool) -> Vec<(String, String)> {
    let mut out = Vec::new();
    let Ok(meta) = fs::metadata(path) else {
        return out;
    };
    if !meta.is_file() || meta.len() > MAX_COMPLETE_FILE_BYTES {
        return out;
    }
    let Ok(source) = fs::read_to_string(path) else {
        return out;
    };
    let Ok(header) = partup::document_header(&source) else {
        return out;
    };
    if header.kind != partup::DocumentKind::Assembly {
        return out;
    }
    if include_all {
        out.push((
            "all".to_owned(),
            "Check default and all declared poses".to_owned(),
        ));
    }
    let Ok(poses) = partup::inspect_assembly_poses(&source) else {
        return out;
    };
    for (name, coords) in poses {
        let desc = coords
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(", ");
        out.push((name, sanitize_completion_desc(&desc)));
    }
    out
}

pub fn print_pose_completions(path: &Path, names_only: bool, include_all: bool) {
    for (name, desc) in extract_pose_completions(path, include_all) {
        if names_only {
            println!("{name}");
        } else {
            println!("{name}\t{desc}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generates_all_shells_with_commands_and_dynamic_params() {
        let examples = ["blank", "jig"];
        let topics = ["cheatsheet", "sketch", "fillet"];
        for &shell in SHELLS {
            let script = generate_completion(shell, &examples, &topics).unwrap();
            assert!(!script.is_empty(), "empty completion for {shell}");
            assert!(
                script.contains("__complete-params"),
                "{shell} missing dynamic param completion"
            );
            for cmd in COMMANDS {
                assert!(
                    script.contains(cmd.name),
                    "{shell} completion missing command '{}'",
                    cmd.name
                );
            }
            assert!(script.contains("jig"), "{shell} missing example");
            assert!(script.contains("cheatsheet"), "{shell} missing docs topic");
            assert!(script.contains("iso-bottom"), "{shell} missing view preset");
        }
        let err = generate_completion("tcsh", &examples, &topics).unwrap_err();
        assert!(err.contains("unsupported shell 'tcsh'"));
        let err_typo = generate_completion("fsh", &examples, &topics).unwrap_err();
        assert!(err_typo.contains("did you mean 'fish'?"));
    }

    #[test]
    fn grouped_usage_lists_all_commands() {
        let plain = format_usage(Style::plain());
        for cmd in COMMANDS {
            assert!(plain.contains(cmd.name), "USAGE missing '{}'", cmd.name);
        }
        assert!(plain.contains("Author & Build"));
        assert!(plain.contains("Inspect & Verify"));
        assert!(plain.contains("Agents & Automation"));
        assert!(plain.contains("Reference & Shell"));
    }
}
