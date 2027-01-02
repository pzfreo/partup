mod common;
use partup::{AssemblyOptions, ComponentCache, compile_assembly, integrate_assembly_with_options};
use std::collections::BTreeMap;

fn fixtures() -> common::TempDir {
    let dir = common::TempDir::new("empty-collision-sweep");
    dir.write(
        "box.part",
        r#"partdown 2 part "Box" {
        sketch p on xy { r=rect(4,6) }
        stock=extrude(p,3)
        frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])
    }"#,
    );
    dir
}
fn assembly(version: u8, shift: i32, check: &str, joint: &str) -> String {
    format!(
        r#"partdown {version} assembly "Two boxes" {{
        use a=part("box.part")
        use b=part("box.part")
        frame station=place(origin:[{shift},0,0],z:[0,0,1],x:[1,0,0])
        check {check}
        joint seat={joint}(station,b.base,same_way:true)
    }}"#
    )
}

#[test]
fn fixed_empty_sweep_matches_real_static_check() {
    let dir = fixtures();
    for version in [2, 3] {
        for shift in [-8, 4, 9] {
            let source = assembly(version, shift, "no_collisions(sweep: [])", "fixed");
            let path = dir.write("test.asm", &source);
            let model = compile_assembly(&source, &path).unwrap();
            assert_eq!(model.checks.len(), 1);
            assert_eq!(model.checks[0].kind, "no_collisions");
            assert!(model.checks[0].passed);
            assert_eq!(model.measurements.solids, 2);
            // Two 4×6×3 boxes, separated or tangent. Global X bounds include both.
            common::assert_close(model.measurements.volume, 144., 1e-7);
            assert_eq!(
                model.measurements.bbox_min,
                [(shift.min(0) - 2) as f64, -3., 0.]
            );
            assert_eq!(
                model.measurements.bbox_max,
                [(shift.max(0) + 2) as f64, 3., 3.]
            );
            let data = model.export_step().unwrap();
            if shift == 4 {
                // The touching solids are separate assembly components. The global
                // B-rep intersection check rejects face contact between them;
                // inspect STEP readback and compare against the existing static form.
                let read = springrep::step::read(data.as_bytes(), "touching assembly").unwrap();
                assert!(read.rejected.is_empty());
                assert_eq!(read.brep.solid_ids().count(), 2);
                common::assert_close(springrep::measure::volume(&read.brep), 144., 1e-7);
            } else {
                common::verify_step_text_volume(&data, 144., 1e-7);
            }
            let static_src = source.replace("no_collisions(sweep: [])", "no_collisions()");
            let static_model = compile_assembly(&static_src, &path).unwrap();
            assert_eq!(static_model.checks, model.checks);
            assert_eq!(static_model.export_step().unwrap(), data);
            let integrated = integrate_assembly_with_options(
                &source,
                &path,
                &BTreeMap::new(),
                &BTreeMap::new(),
                None,
                &mut ComponentCache::new(),
                &AssemblyOptions::default(),
            )
            .unwrap();
            assert!(integrated.assembly.checks[0].passed);
        }
        // Shift 3 leaves 1×6×3 = 18 cubic mm actual interference.
        let source = assembly(version, 3, "no_collisions(sweep: [])", "fixed");
        let path = dir.write("clash.asm", &source);
        let err = compile_assembly(&source, &path).err().unwrap();
        assert!(err.to_string().contains("no_collisions failed"), "{err}");
        assert_eq!(err.byte_offset(), source.find("check no_collisions"));
        let report = partup::compile_assembly_report(&source, &path, &BTreeMap::new()).unwrap();
        assert!(!report.checks[0].passed);
        assert_eq!(report.checks[0].location_mm, Some([1.5, 0., 1.5]));
        assert_eq!(report.collisions.len(), 1);
    }
}

#[test]
fn v2_nonempty_sweeps_and_malformed_lists_rejected() {
    let dir = fixtures();
    for check in [
        "no_collisions(sweep:[seat])",
        "no_collisions(sweep:[1])",
        "no_collisions(sweep:[,])",
        "no_collisions(sweep:[],other:[])",
    ] {
        let source = assembly(2, 9, check, "fixed");
        let path = dir.write("bad.asm", &source);
        let err = compile_assembly(&source, &path).err().unwrap();
        assert!(err.byte_offset().is_some(), "{check}: {err}");
    }
    // Without evidence for V2 movable semantics, even a later-declared
    // unbounded movable joint is outside the fixed-only subset.
    let source = assembly(2, 9, "no_collisions(sweep: [])", "revolute");
    let path = dir.write("moving.asm", &source);
    let err = compile_assembly(&source, &path).err().unwrap();
    assert_eq!(err.byte_offset(), source.find("check no_collisions"));
    assert!(err.to_string().contains("requires fixed joints"));

    dir.write(
        "child.asm",
        r#"partdown 2 assembly "Child" { use a=part("box.part") }"#,
    );
    let parent = r#"partdown 2 assembly "Parent" {
        use child=assembly("child.asm")
        check no_collisions(sweep: [])
    }"#;
    let path = dir.write("parent.asm", parent);
    let err = compile_assembly(parent, &path).err().unwrap();
    assert_eq!(err.byte_offset(), parent.find("check no_collisions"));
    assert!(err.to_string().contains("direct parts"));
    let static_parent = parent.replace("no_collisions(sweep: [])", "no_collisions()");
    assert!(compile_assembly(&static_parent, &path).unwrap().checks[0].passed);
}
