//! Deterministic, headless orthographic preview. All distances are in model units
//! until the projection is fitted to the image.
use flate2::{Compression, write::ZlibEncoder};
use springrep::{math::Vec3, mesh, topo::Brep};
use std::io::Write;
const SIZE: usize = 768;
const N: usize = 2 * SIZE;

pub fn render_png(model: &crate::Model) -> Result<Vec<u8>, String> {
    render(&crate::step::build(model).map_err(|e| e.to_string())?)
}
pub(crate) fn render(body: &Brep) -> Result<Vec<u8>, String> {
    let span = springrep::measure::bbox(body).diagonal();
    let mesh = mesh::tessellate(body, &mesh::MeshOptions::new(span / 3000., 0.12))
        .map_err(|e| e.to_string())?;
    rasterize(mesh.positions, mesh.triangles)
}
fn rasterize(vertices: Vec<Vec3>, triangles: Vec<[u32; 3]>) -> Result<Vec<u8>, String> {
    let view = Vec3::new(4., -6., 4.);
    let right = Vec3::new(6., 4., 0.);
    let up = view.cross(right);
    let project = |p: Vec3| {
        Vec3::new(
            p.dot(right) / right.norm(),
            -p.dot(up) / up.norm(),
            p.dot(view) / view.norm(),
        )
    };
    let mut points: Vec<_> = vertices.into_iter().map(project).collect();
    let bounds = |f: fn(&Vec3) -> f64| {
        let lo = points.iter().map(f).fold(f64::INFINITY, f64::min);
        let hi = points.iter().map(f).fold(f64::NEG_INFINITY, f64::max);
        ((lo + hi) * 0.5, hi - lo)
    };
    let (x, w) = bounds(|p| p.x);
    let (y, h) = bounds(|p| p.y);
    let scale = N as f64 * 0.88 / w.max(h);
    if !(scale.is_finite() && scale > 0.) {
        return Err("empty preview".into());
    }
    for p in &mut points {
        *p = (*p - Vec3::new(x, y, 0.)) * scale + Vec3::new(SIZE as f64, SIZE as f64, 0.);
    }
    let mut depth = vec![f64::NEG_INFINITY; N * N];
    let mut colors = vec![[246u8, 248, 250]; N * N];
    for triangle in triangles {
        if triangle.iter().any(|&i| i as usize >= points.len()) {
            return Err("invalid mesh index".into());
        }
        let [a, b, c] = triangle.map(|i| points[i as usize]);
        let u = b - a;
        let v = c - a;
        let normal = u.cross(v);
        if normal.z.abs() < 1e-10 {
            continue;
        }
        let n = normal * (normal.z.signum() / normal.norm());
        let shade = 0.48 + 0.52 * n.dot(Vec3::new(-0.42, -0.72, 0.55)).max(0.);
        let color = [91., 171., 217.].map(|t| (t * shade) as u8);
        let range = |x: f64, y: f64, z: f64| {
            x.min(y).min(z) as usize..(x.max(y).max(z).ceil() as usize).min(N)
        };
        for j in range(a.y, b.y, c.y) {
            for i in range(a.x, b.x, c.x) {
                let dx = i as f64 + 0.5 - a.x;
                let dy = j as f64 + 0.5 - a.y;
                let s = (dx * v.y - dy * v.x) / normal.z;
                let t = (dy * u.x - dx * u.y) / normal.z;
                if s.min(t) < -1e-10 || s + t > 1. + 1e-10 {
                    continue;
                }
                let k = j * N + i;
                let z = a.z + s * u.z + t * v.z;
                if z > depth[k] {
                    depth[k] = z;
                    colors[k] = color;
                }
            }
        }
    }
    if !depth.iter().any(|d| d.is_finite()) {
        return Err("no visible faces".into());
    }
    let mut raw = Vec::with_capacity(SIZE * (3 * SIZE + 1));
    for y in (0..N).step_by(2) {
        raw.push(0);
        for x in (0..N).step_by(2) {
            let k = y * N + x;
            let mut rgb = [0u16; 3];
            for i in [k, k + 1, k + N, k + N + 1] {
                let outline = depth[i].is_finite()
                    && i > N
                    && i + N < N * N
                    && [i - 1, i + 1, i - N, i + N]
                        .iter()
                        .any(|&j| depth[i] - depth[j] > 6.);
                let c = if outline { [26, 57, 82] } else { colors[i] };
                for j in 0..3 {
                    rgb[j] += u16::from(c[j]);
                }
            }
            raw.extend(rgb.map(|v| (v / 4) as u8));
        }
    }
    encode(&raw).map_err(|e| e.to_string())
}
fn encode(data: &[u8]) -> std::io::Result<Vec<u8>> {
    let mut png = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut chunk = |kind: &[u8; 4], payload: &[u8]| {
        png.extend((payload.len() as u32).to_be_bytes());
        let start = png.len();
        png.extend(kind);
        png.extend(payload);
        png.extend(crc32fast::hash(&png[start..]).to_be_bytes());
    };
    let side = (SIZE as u32).to_be_bytes();
    chunk(b"IHDR", &[&side[..], &side, &[8, 2, 0, 0, 0]].concat());
    let mut z = ZlibEncoder::new(Vec::new(), Compression::fast());
    z.write_all(data)?;
    chunk(b"IDAT", &z.finish()?);
    chunk(b"IEND", &[]);
    Ok(png)
}
