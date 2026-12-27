use partup::{ClipPlane, RenderOptions, RenderView, compile, compile_assembly, load_step, parse};
use std::path::Path;

#[test]
fn preview_is_a_snapshot_across_clips_views_and_edits() {
    let part = parse(
        r#"partdown 2 part "Ticket" {
        param width: length = 18 in 12..36
        sketch face on xy { p = rect(width,10) - circle(r:2) }
        stock = extrude(face,6)
    }"#,
    )
    .unwrap();
    let body = compile(&part, &Default::default()).unwrap();
    let preview = body.prepare_preview().unwrap();
    let iso = body.render_png().unwrap();
    for (view, clips) in [
        (RenderView::Front, vec![]),
        (RenderView::Top, vec![ClipPlane::parse("z=3").unwrap()]),
        (RenderView::Sheet, vec![]),
    ] {
        let opts = RenderOptions {
            view,
            clips,
            ..Default::default()
        };
        assert_eq!(
            preview.render_png_report(&opts).unwrap(),
            body.render_png_report(&opts).unwrap()
        );
    }
    drop(body);
    let edited = compile(&part, &[("width".to_string(), 30.)].into()).unwrap();
    let opts = RenderOptions::default();
    let updated = edited
        .prepare_preview()
        .unwrap()
        .render_png_with(&opts)
        .unwrap();
    assert!(iso != updated);
    assert!(updated == edited.render_png().unwrap());
    assert!(iso == preview.render_png_with(&opts).unwrap());
}

#[test]
fn native_step_and_assembly_previews_match_single_views() {
    let part = parse(
        r#"partdown 2 part "Block" {
        sketch face on xy { p=rect(8,7) }
        stock=extrude(face,5)
    }"#,
    )
    .unwrap();
    let step = compile(&part, &Default::default())
        .unwrap()
        .export_step()
        .unwrap();
    let loaded = load_step(step.as_bytes(), "block").unwrap();
    let opts = RenderOptions::default();
    assert_eq!(
        loaded
            .prepare_preview()
            .unwrap()
            .render_png_report(&opts)
            .unwrap(),
        loaded.render_png_report(&opts).unwrap()
    );
    let assembly = compile_assembly(
        include_str!("../examples/pair.asm"),
        Path::new("examples/pair.asm"),
    )
    .unwrap();
    assert_eq!(
        assembly
            .prepare_preview()
            .unwrap()
            .render_png_report(&opts)
            .unwrap(),
        assembly.render_png_report(&opts).unwrap()
    );
}
