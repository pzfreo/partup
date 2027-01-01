mod common;
use partup::{AssemblyOptions, ComponentCache, compile_assembly, integrate_assembly_with_options};
use std::collections::BTreeMap;

#[test]
fn v2_derived_arguments_and_frames() {
    derived_arguments_and_frames(2);
}
#[test]
fn v3_derived_arguments_and_frames() {
    derived_arguments_and_frames(3);
}
fn derived_arguments_and_frames(version: u8) {
    let dir = common::TempDir::new("assembly-scalars");
    dir.write(
        "block.part",
        format!(
            r#"partdown {version} part "Block" {{
            param height: length = 3 mm
            let twice = 2 * height
            sketch stock on xy {{ body = rect(4,2) }}
            solid = extrude(stock,height)
            frame anchor = place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])
        }}"#
        ),
    );
    let source = format!(
        r#"partdown {version} assembly "Blocks" {{
            use a = part("block.part",height: 5 mm)
            let length = a.twice
            use b = part("block.part",height: length)
            frame distant = place(origin:[3 * a.twice,0,0],z:[0,0,1])
            joint fix = fixed(distant,b.anchor,same_way:true)
        }}"#
    );
    let path = dir.write("blocks.asm", &source);
    let ordinary = compile_assembly(&source, &path).unwrap();
    let coordinated = integrate_assembly_with_options(
        &source,
        &path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut ComponentCache::new(),
        &AssemblyOptions::default(),
    )
    .unwrap()
    .assembly;
    for assembly in [ordinary, coordinated] {
        // The second instance has twice the first height and is translated
        // by three times that height, so the two boxes have no overlap.
        let m = &assembly.measurements;
        assert_eq!(m.solids, 2);
        common::assert_close(m.volume, 8. * (5. + 10.), 1e-7);
        assert_eq!(m.bbox_min, [-2., -1., 0.]);
        assert_eq!(m.bbox_max, [32., 1., 10.]);
        assert!(
            assembly
                .verify_step_roundtrip(assembly.export_step().unwrap().as_bytes())
                .unwrap()
                .0
        );
    }
}

#[test]
fn source_order_and_lazy_errors() {
    let dir = common::TempDir::new("assembly-scalar-errors");
    dir.write(
        "pin.part",
        r#"partdown 3 part "Pin" {
        param h = 2 mm in 1..4 mm
        let reach = h * 2
        sketch stock on xy { body = rect(2,2) }
        solid = extrude(stock,h)
        frame anchor = place(origin:[0,0,0],z:[0,0,1])
    }"#,
    );
    let path = dir.join("check.asm");
    let check = |body: &str| {
        let source = format!("partdown 3 assembly \"Check\" {{ {body} }}");
        compile_assembly(&source, &path)
    };
    assert!(
        check(r#"use omitted = part("absent.part",copies:0) use pin = part("pin.part")"#).is_ok()
    );
    for (body, expected) in [
        (
            r#"let reach = pin.reach use pin = part("pin.part")"#,
            "unknown binding",
        ),
        (
            r#"use pin = part("pin.part") let reach = pin.missing"#,
            "unknown binding",
        ),
        (r#"use pin = part("pin.part") let pin = 2"#, "duplicate"),
        (
            r#"use pin = part("pin.part",h:8 mm) let reach = pin.reach"#,
            "outside range",
        ),
        (
            r#"use pin = part("pin.part",h:4 deg) let reach = pin.reach"#,
            "override h",
        ),
        (
            r#"use omitted = part("absent.part",copies:0) let reach = omitted.reach use pin = part("pin.part")"#,
            "absent.part",
        ),
    ] {
        let error = check(body).err().expect("expected invalid assembly");
        assert!(error.to_string().contains(expected), "{error}");
    }
    let source = r#"partdown 3 assembly "Copy" {
        use pin = part("pin.part")
        use a = part("pin.part",copies:2,h:pin.reach)
        frame left = place(origin:[-10,0,0],z:[0,0,1])
        frame right = place(origin:[10,0,0],z:[0,0,1])
        joint first = fixed(left,a[0].anchor,same_way:true)
        joint second = fixed(right,a[1].anchor,same_way:true)
    }"#;
    let asm = compile_assembly(source, &path).unwrap();
    assert_eq!(asm.measurements.solids, 3);
    common::assert_close(asm.measurements.volume, 4. * (2. + 4. + 4.), 1e-7);
}

#[test]
fn nested_contract_and_overridden_source() {
    use partup::{CompileOptions, ComponentOverride, inspect_assembly_contract};
    let dir = common::TempDir::new("assembly-scalar-contract");
    let provider = r#"partdown 3 part "Pin" {
        param h = 3 mm
        let reach = h * 2
        sketch stock on xy { body = rect(2,2) }
        solid = extrude(stock,h)
        frame anchor = place(origin:[0,0,0],z:[0,0,1])
    }"#;
    dir.write("pin.part", provider);
    let nested = r#"partdown 3 assembly "Inner" {
        use pin = part("pin.part")
        frame remote = place(origin:[pin.reach,0,0],z:[0,0,1])
        joint mount = fixed(remote,pin.anchor,same_way:true)
    }"#;
    dir.write("inner.asm", nested);
    let outer = r#"partdown 3 assembly "Outer" {
        use inner = assembly("inner.asm")
    }"#;
    let path = dir.write("outer.asm", outer);
    let assembly = compile_assembly(outer, &path).unwrap();
    assert_eq!(assembly.measurements.bbox_min, [5., -1., 0.]);
    assert_eq!(assembly.measurements.bbox_max, [7., 1., 3.]);
    inspect_assembly_contract(
        outer,
        &path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        CompileOptions::default(),
    )
    .unwrap();
    let source = r#"partdown 3 assembly "Override" {
        use pin = part("pin.part")
        use other = part("pin.part",h:pin.reach)
        frame remote = place(origin:[20,0,0],z:[0,0,1])
        joint mount = fixed(remote,other.anchor,same_way:true)
    }"#;
    let overrides = BTreeMap::from([(
        "pin".into(),
        ComponentOverride {
            source: provider.replace("3 mm", "4 mm"),
            compiled: None,
            compiled_overrides: BTreeMap::new(),
            is_assembly: false,
            result_id: None,
        },
    )]);
    let coordinated = integrate_assembly_with_options(
        source,
        &path,
        &BTreeMap::new(),
        &overrides,
        None,
        &mut ComponentCache::new(),
        &AssemblyOptions::default(),
    )
    .unwrap()
    .assembly;
    // The override changes the first height from 3 to 4 and derived second to 8.
    common::assert_close(coordinated.measurements.volume, 4. * (4. + 8.), 1e-7);
    assert_eq!(coordinated.measurements.bbox_max, [21., 1., 8.]);
    inspect_assembly_contract(
        source,
        &path,
        &BTreeMap::new(),
        &overrides,
        CompileOptions::default(),
    )
    .unwrap();
}

#[test]
fn sibling_declarations_and_geometry_diagnostics() {
    let dir = common::TempDir::new("assembly-scalar-siblings");
    dir.write(
        "constants.part",
        r#"partdown 3 part "Constants" { let dimension = 7 mm }"#,
    );
    dir.write(
        "stock.part",
        r#"partdown 3 part "Stock" {
        use k = part("constants.part")
        let dimension = k.dimension
        sketch stock on xy { body = rect(2,2) }
        solid = extrude(stock,dimension)
        frame anchor = place(origin:[0,0,0],z:[0,0,1])
    }"#,
    );
    let source = r#"partdown 3 assembly "Stock" {
        use a = part("stock.part")
        frame target = place(origin:[a.dimension,0,0],z:[0,0,1])
        joint fix = fixed(target,a.anchor,same_way:true)
    }"#;
    let path = dir.join("stock.asm");
    let asm = compile_assembly(source, &path).unwrap();
    assert_eq!(asm.measurements.bbox_min, [6., -1., 0.]);
    assert_eq!(asm.measurements.bbox_max, [8., 1., 7.]);
    common::assert_close(asm.measurements.volume, 28., 1e-7);
    dir.write(
        "constants.part",
        r#"partdown 3 part "Constants" {
        use k = part("stock.part")
        let dimension = k.dimension
    }"#,
    );
    let err = compile_assembly(source, &path).err().unwrap();
    assert!(err.to_string().contains("cyclic dependency"), "{err}");
    dir.write(
        "stock.part",
        r#"partdown 3 part "Stock" {
        let dimension = 7 mm
        solid = future_operation()
    }"#,
    );
    let err = compile_assembly(source, &path).err().unwrap();
    assert!(err.to_string().contains("stock.part"), "{err}");
    // Geometry is still rejected even though its declarations can be read.
    assert!(
        err.to_string().contains("future_operation") || err.to_string().contains("expected"),
        "{err}"
    );
}

#[test]
fn repeated_provider_and_cli_parameter_drive_joint() {
    use partup::{compile_assembly_pose, inspect_assembly_poses};
    let dir = common::TempDir::new("assembly-scalar-drive");
    dir.write(
        "pin.part.txt",
        r#"partdown 3 part "Pin" {
        param h = 2 mm in 1..10 mm
        let travel = 2 * h
        sketch stock on xy { body = rect(2,2) }
        solid = extrude(stock,h)
        frame anchor = place(origin:[0,0,0],z:[0,0,1])
    }"#,
    );
    let source = r#"partdown 3 assembly "Driven" {
        param height = 2 mm
        use pin = part("pin.part",copies:2,h:height)
        use moving = part("pin.part",h:pin.travel)
        frame left = place(origin:[-10,0,0],z:[0,0,1])
        frame right = place(origin:[10,0,0],z:[0,0,1])
        frame above = place(origin:[0,0,20],z:[0,0,1])
        joint first = fixed(left,pin[0].anchor,same_way:true)
        joint second = fixed(right,pin[1].anchor,same_way:true)
        joint slide = prismatic(above,moving.anchor,limit: 0..pin.travel,at:pin.h,same_way:true)
        pose extended = [slide:pin.travel]
    }"#;
    let path = dir.join("drive.asm");
    // Pathless pose inspection cannot resolve a declaration on disk.
    assert!(inspect_assembly_poses(source).is_err());
    let params = BTreeMap::from([("height".into(), 3.)]);
    let options = AssemblyOptions {
        pose: Some("extended".into()),
        ..Default::default()
    };
    let asm = compile_assembly_pose(source, &path, &params, &options).unwrap();
    // Two 3-mm pins, one 6-mm pin; the latter starts at Z=20+6.
    common::assert_close(asm.measurements.volume, 4. * (3. + 3. + 6.), 1e-7);
    assert_eq!(asm.measurements.bbox_min, [-11., -1., 0.]);
    assert_eq!(asm.measurements.bbox_max, [11., 1., 32.]);
}
