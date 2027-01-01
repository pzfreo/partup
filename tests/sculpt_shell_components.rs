mod common;

use partup::{compile, parse};
use std::f64::consts::PI;

fn sphere(radius: f64) -> f64 {
    4. * PI * radius.powi(3) / 3.
}

fn verify_sampled_parts(source: &str, volume: f64, solids: usize, voids: usize, size: [f64; 3]) {
    let compiled = compile(&parse(source).unwrap(), &Default::default()).unwrap();
    let topology = compiled.topology();
    assert_eq!(
        (topology.solids, topology.shells, topology.voids),
        (solids, solids + voids, voids)
    );
    let measures = compiled.model().measurements();
    // Surface sampling approximates these curved fields. The fixture radii
    // are more than seven grid cells except for the separately checked island.
    common::assert_close(measures.volume, volume, volume * 0.03);
    for (actual, expected) in measures.dimensions.into_iter().zip(size) {
        common::assert_close(actual, expected, 0.15);
    }
    let step = compiled.export_step().unwrap();
    let brep = common::verify_step_text_volume(&step, measures.volume, 1e-7 * volume);
    assert_eq!(brep.solid_ids().count(), solids);
    let actual_voids: usize = brep
        .solid_ids()
        .map(|id| {
            let solid = brep.solid(id);
            solid.shells.len() - solid.outer
        })
        .sum();
    assert_eq!(actual_voids, voids);
}

#[test]
fn sampled_distinct_beads_are_separate_material_solids() {
    // Radius 1.2, centres separated by 6: air gap 3.6, total extent 8.4.
    verify_sampled_parts(
        r#"partdown 3 part "Separate beads" {
      body=sculpt([ball([-3,0,0],d:2.4),ball([3,0,0],d:2.4)],blend:0,detail:0.13)
    }"#,
        2. * sphere(1.2),
        2,
        0,
        [8.4, 2.4, 2.4],
    );
}

#[test]
fn sampled_cavity_is_an_inner_shell_of_the_outer_material() {
    // The box's circumradius is less than 1.1, wholly inside radius 2.5.
    // Rotation preserves the box volume, subtracted from the sphere.
    verify_sampled_parts(
        r#"partdown 2 part "Hollow sphere" {
      body=sculpt([ball([0,0,0],d:5),cut([slab(rect(1.3,1.1),1.2,on:xy,turn:[20 deg,31 deg,12 deg],at:[0,0,0])],blend:0)],blend:0,detail:0.13)
    }"#,
        sphere(2.5) - 1.3 * 1.1 * 1.2,
        1,
        1,
        [5., 5., 5.],
    );
}

#[test]
fn sampled_cavity_attaches_only_to_its_containing_material() {
    // The second ball stays at least 2.7 mm away. The first rotated cutter
    // has circumradius <1.1, contained only within the radius 2.3 ball.
    verify_sampled_parts(
        r#"partdown 3 part "Hollow and solid beads" {
      body=sculpt([ball([-3,0,0],d:4.6),cut([slab(rect(1.5,1.1),1,on:xy,turn:[20 deg,31 deg,12 deg],at:[-3,0,0])],blend:0),ball([3,0,0],d:2)],blend:0,detail:0.15)
    }"#,
        sphere(2.3) + sphere(1.) - 1.5 * 1.1,
        2,
        1,
        [9.3, 4.6, 4.6],
    );
}

#[test]
fn sampled_material_island_in_a_void_is_not_a_void_owner() {
    // The side-2 cavity lies wholly inside the radius 2.5 ball. A radius
    // .4 island lies inside the cavity, with .6 clearance to each face.
    verify_sampled_parts(
        r#"partdown 3 part "Island in cavity" {
      body=sculpt([ball([0,0,0],d:5),cut([slab(rect(2,2),2,on:xy,turn:[0,0,0],at:[0,0,0])],blend:0),ball([0,0,0],d:0.8)],blend:0,detail:0.12)
    }"#,
        sphere(2.5) - 8. + sphere(0.4),
        2,
        1,
        [5., 5., 5.],
    );
}

#[test]
fn unresolved_corner_only_grid_samples_report_located_detail_error() {
    // Along x=y=z, the lattice spacing is .3 and the origin is (-1.2)^3.
    // Only diagonal lattice points lie inside the radius .2049 capsule;
    // the nearest off-axis lattice point is .3*sqrt(2/3) > .2049.
    // The continuous capsule is one solid, but the sampled surface has
    // multiple disconnected triangle fans around a cell vertex.
    let source = r#"partdown 2 part "Coarse diagonal centreline" {
     body=sculpt([limb([[0,0,0],[1.5,1.5,1.5]],d:[[0.4098,0.4098,0.4098],[0.4098,0.4098,0.4098]])],blend:0,detail:0.3)
    }"#;
    let Err(error) = compile(&parse(source).unwrap(), &Default::default()) else {
        panic!("corner-only grid samples must not produce a pinched mesh");
    };
    assert!(error.location().resolve_line_col(source).is_some());
    assert!(error.to_string().contains("sampling detail"), "{error}");
}

#[test]
fn sampled_shells_survive_rotated_assembly_occurrences() {
    let dir = common::TempDir::new("sampled-shell-assembly");
    dir.write(
        "pair.part",
        r#"partdown 2 part "Pair of beads" {
        body=sculpt([ball([3,0,0],d:2.4,pair:true)],blend:0,detail:0.13)
        frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])
    }"#,
    );
    let source = r#"partdown 3 assembly "Two pairs" {
        use a=part("pair.part")
        use b=part("pair.part")
        frame fa=place(origin:[10,-5,2],z:[0,1,0],x:[0,0,1])
        frame fb=place(origin:[-10,5,-2],z:[0,0,1],x:[1,0,0])
        joint ja=fixed(fa,a.base,same_way:true)
        joint jb=fixed(fb,b.base,same_way:true)
    }"#;
    let path = dir.write("pairs.asm", source);
    let assembly = partup::compile_assembly(source, &path).unwrap();
    let m = &assembly.measurements;
    assert_eq!(m.solids, 4);
    common::assert_close(m.volume, 4. * sphere(1.2), 0.12 * sphere(1.2));
    // A rotates local X onto global Z, B retains it along global X.
    for (actual, expected) in m.bbox_min.into_iter().zip([-14.2, -6.2, -3.2]) {
        common::assert_close(actual, expected, 0.15);
    }
    for (actual, expected) in m.bbox_max.into_iter().zip([11.2, 6.2, 6.2]) {
        common::assert_close(actual, expected, 0.15);
    }
    let step = assembly.export_step().unwrap();
    let brep = common::verify_step_text_volume(&step, m.volume, 1e-7);
    assert_eq!(brep.solid_ids().count(), 4);
    assert!(assembly.verify_step_roundtrip(step.as_bytes()).unwrap().0);
}

#[test]
fn sampled_positive_components_keep_relative_scale() {
    for scale in [0.05, 20.] {
        let source = format!(
            r#"partdown 3 part "Scaled pair" {{
            body=sculpt([ball([{},0,0],d:{},pair:true)],blend:0,detail:{})
        }}"#,
            3. * scale,
            2.4 * scale,
            0.13 * scale
        );
        let c = compile(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert_eq!(c.topology().solids, 2);
        let expected = 2. * sphere(1.2 * scale);
        common::assert_close(c.model().measurements().volume, expected, expected * 0.03);
    }
}
