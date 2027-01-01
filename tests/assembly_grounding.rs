mod common;
use partup::{
    Assembly, AssemblyOptions, ComponentCache, compile_assembly, compile_assembly_pose,
    integrate_assembly_with_options,
};
use std::{collections::BTreeMap, path::Path};

fn fixtures() -> common::TempDir {
    let dir = common::TempDir::new("mixed-grounding");
    dir.write(
        "root.part",
        r#"partdown 2 part "Native root" {
            sketch stock on xy { body = rect(4,3,center:[-5,2]) }
            solid = extrude(stock,2)
            frame seat = place(origin:[-5,2,2],z:[0,0,1],x:[1,0,0])
        }"#,
    );
    dir.write(
        "pin.part",
        r#"partdown 3 part "Small fixture" {
            sketch stock on xy { body = rect(2,1) }
            solid = extrude(stock,3)
            frame base = place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])
        }"#,
    );
    dir
}

fn mixed_source(version: u8, anchor_joint: &str, extra: &str) -> String {
    format!(
        r#"partdown {version} assembly "Mixed independent anchors" {{
            use root = part("root.part")
            use attached = part("pin.part")
            use anchored = part("pin.part")
            frame remote = place(origin:[10,-2,4],z:[0,1,0],x:[0,0,1])
            joint attached_fix = fixed(root.seat,attached.base,same_way:true)
            joint anchored_fix = {anchor_joint}
            {extra}
        }}"#
    )
}

const FIXED: &str = "fixed(remote,anchored.base,same_way:true)";

fn assert_geometry(assembly: &Assembly, solids: usize, volume: f64, lo: [f64; 3], hi: [f64; 3]) {
    let m = &assembly.measurements;
    assert_eq!(m.solids, solids);
    common::assert_close(m.volume, volume, 1e-7);
    for (actual, expected) in m.bbox_min.into_iter().zip(lo) {
        common::assert_close(actual, expected, 1e-7);
    }
    for (actual, expected) in m.bbox_max.into_iter().zip(hi) {
        common::assert_close(actual, expected, 1e-7);
    }
}

fn integrate(source: &str, path: &Path, options: &AssemblyOptions) -> Assembly {
    integrate_assembly_with_options(
        source,
        path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut ComponentCache::new(),
        options,
    )
    .unwrap()
    .assembly
}

#[test]
fn explicit_anchors_and_one_implicit_root() {
    for version in [2, 3] {
        let dir = fixtures();
        let source = mixed_source(version, FIXED, "");
        let path = dir.write("mixed.asm", &source);
        let compiled = compile_assembly(&source, &path).unwrap();
        let coordinated = integrate(&source, &path, &AssemblyOptions::default());
        for assembly in [&compiled, &coordinated] {
            // Root: 4*3*2 at X [-7,-3], Y [0.5,3.5], Z [0,2].
            // Attached pin: 2*1*3 at (-5,2,2), reaching Z = 5.
            // Independent pin: local X maps to world Z, local Y to
            // world X, and local Z to world Y at (10,-2,4).
            // Its intervals are X [9.5,10.5], Y [-2,1], Z [3,5].
            assert_geometry(assembly, 3, 36., [-7., -2., 0.], [10.5, 3.5, 5.]);
            assert_eq!(assembly.frames["root.seat"].origin, [-5., 2., 2.]);
            assert_eq!(assembly.frames["anchored.base"].origin, [10., -2., 4.]);
            assert_eq!(assembly.frames["anchored.base"].z, [0., 1., 0.]);
            let step = assembly.export_step().unwrap();
            assert!(assembly.verify_step_roundtrip(step.as_bytes()).unwrap().0);
            let readback = springrep::step::read(step.as_bytes(), "mixed").unwrap();
            assert!(readback.rejected.is_empty());
            assert_eq!(readback.brep.solid_ids().count(), 3);
            // The attached pin intentionally touches the root's cap. As
            // with other assemblies, validate each exported solid's own
            // topology rather than treating that joint as self-contact.
            for id in readback.brep.solid_ids() {
                let solid = springrep::boolean::solids_of(&readback.brep, &[id]);
                assert!(springrep::check::check(&solid).is_empty());
            }
            common::assert_close(springrep::measure::volume(&readback.brep), 36., 1e-6);
        }
        // A nested assembly's implicit root and independently grounded
        // members retain the same placement in an implicit wrapper.
        let wrapper = format!(
            "partdown {version} assembly \"Wrapper\" {{ use cluster=assembly(\"mixed.asm\") }}"
        );
        let nested = compile_assembly(&wrapper, &dir.write("wrapper.asm", &wrapper)).unwrap();
        assert_geometry(&nested, 3, 36., [-7., -2., 0.], [10.5, 3.5, 5.]);
    }
}

#[test]
fn explicit_pose_moves_only_its_anchored_group() {
    let dir = fixtures();
    let source = mixed_source(
        3,
        "revolute(remote,anchored.base,same_way:true,limit:-90..90 deg,at:0 deg)",
        "pose turned = [anchored_fix:90 deg]",
    );
    let path = dir.write("pose.asm", &source);
    let options = AssemblyOptions {
        pose: Some("turned".into()),
        ..Default::default()
    };
    let compiled = compile_assembly_pose(&source, &path, &BTreeMap::new(), &options).unwrap();
    let coordinated = integrate(&source, &path, &options);
    for assembly in [&compiled, &coordinated] {
        // +90 degrees about world Y takes local X to world X and
        // local Y to -Z. The remote box now spans X [9,11]. The
        // implicit root and its attached pin retain their intervals.
        assert_geometry(assembly, 3, 36., [-7., -2., 0.], [11., 3.5, 5.]);
        assert_eq!(assembly.frames["root.seat"].origin, [-5., 2., 2.]);
        common::assert_close(assembly.frames["anchored.base"].x[0], 1., 1e-7);
    }
}

#[test]
fn reverse_explicit_anchor_and_ambiguous_roots() {
    let dir = fixtures();
    let backward = r#"partdown 3 assembly "Explicit anchor through reversed joint" {
        use root = part("root.part")
        use anchored = part("pin.part")
        frame remote = place(origin:[10,-2,4],z:[0,1,0],x:[0,0,1])
        joint link = fixed(root.seat,anchored.base,same_way:true)
        joint anchored_fix = fixed(remote,anchored.base,same_way:true)
    }"#;
    let path = dir.write("backward.asm", backward);
    let compiled = compile_assembly(backward, &path).unwrap();
    let coordinated = integrate(backward, &path, &AssemblyOptions::default());
    for assembly in [&compiled, &coordinated] {
        // Reverse placement gives translation (10,-2,4)-(2,2,-5)
        // = (8,-4,9), using X -> Z, Y -> X, Z -> Y. Root then has
        // X [8.5,11.5], Y [-4,-2], Z [2,6]. No implicit root should
        // be added before the known child constrains the parent.
        assert_geometry(assembly, 2, 30., [8.5, -4., 2.], [11.5, 1., 6.]);
        assert_eq!(assembly.frames["root.seat"].origin, [10., -2., 4.]);
    }
    let disconnected = mixed_source(3, FIXED, "use detached=part(\"pin.part\")");
    let unknown = mixed_source(3, "fixed(missing,anchored.base,same_way:true)", "");
    let orphan = r#"partdown 3 assembly "Later disconnected use" {
        use anchored = part("pin.part")
        use detached = part("pin.part")
        frame remote = place(origin:[10,-2,4],z:[0,1,0],x:[0,0,1])
        joint anchored_fix = fixed(remote,anchored.base,same_way:true)
    }"#;
    let copied_root = r#"partdown 3 assembly "No implicit indexed copy root" {
        use pair = part("pin.part",copies:2)
        use anchored = part("pin.part")
        frame remote = place(origin:[10,-2,4],z:[0,1,0],x:[0,0,1])
        joint link = fixed(pair[0].base,pair[1].base,same_way:true)
        joint anchored_fix = fixed(remote,anchored.base,same_way:true)
    }"#;
    for invalid in [disconnected.as_str(), unknown.as_str(), orphan, copied_root] {
        let path = dir.write("invalid.asm", invalid);
        let error = compile_assembly(invalid, &path).err().unwrap();
        assert!(error.to_string().contains("unresolved frame"));
        assert!(error.line().is_some());
        let error = integrate_assembly_with_options(
            invalid,
            &path,
            &BTreeMap::new(),
            &BTreeMap::new(),
            None,
            &mut ComponentCache::new(),
            &AssemblyOptions::default(),
        )
        .err()
        .unwrap();
        assert!(error.to_string().contains("unresolved frame"));
        assert!(error.line().is_some());
    }

    // The existing no-explicit-anchor rule still locates the first
    // undriven component even if a driven child is declared before it.
    let ordered = r#"partdown 2 assembly "Declared child first" {
        use attached = part("pin.part")
        use root = part("root.part")
        joint link = fixed(root.seat,attached.base,same_way:true)
    }"#;
    let path = dir.write("ordered.asm", ordered);
    let compiled = compile_assembly(ordered, &path).unwrap();
    let coordinated = integrate(ordered, &path, &AssemblyOptions::default());
    for assembly in [&compiled, &coordinated] {
        assert_geometry(assembly, 2, 30., [-7., 0.5, 0.], [-3., 3.5, 5.]);
    }
}
