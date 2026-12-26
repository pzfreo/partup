//! Literal control geometry for the experimental precision sweep extension.
//! All angular parameters in this module are radians.
type Xy = [f64; 2];
type Xyz = [f64; 3];
#[derive(Debug, Clone, PartialEq)]
pub struct Spline<const N: usize> {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub controls: Vec<[f64; N]>,
}
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum Curve2 {
    Line(Xy, Xy),
    Arc(Xy, f64, f64, f64),
    Conic(Xy, Xy, Xy, f64),
    Smooth(Xy, Xy, Xy, u32, f64),
    Spline(Spline<2>),
}
pub type Outline = Vec<Vec<Curve2>>;
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum Leg {
    Straight(f64),
    Bend(f64, f64),
}
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum Form {
    Sphere(f64),
    Extrude(Outline, f64),
    Turn(Outline, f64),
    Screw(Outline, f64, f64),
    Rail(Outline, Spline<3>, f64),
    Path(Outline, Vec<Leg>),
    Loft(Vec<(f64, Outline)>, bool),
    Slab(Xy, Vec<f64>, Vec<f64>, Vec<Vec<f64>>),
}
#[derive(Debug, Clone, PartialEq)]
pub struct Precision {
    pub origin: Xyz,
    pub z: Xyz,
    pub x: Xyz,
    pub form: Form,
}
