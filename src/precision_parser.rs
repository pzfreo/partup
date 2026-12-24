//! Literal control geometry. Bounded lists and fixed grammar nesting.
use super::Reader;
use crate::ir::precise::*;
type R<T> = Result<T, String>;
impl Reader<'_> {
    pub(super) fn literal(&mut self) -> R<f64> {
        let sign = if self.take("-") { -1. } else { 1. };
        Ok(sign * self.number()?)
    }
    fn order(&mut self) -> R<usize> {
        let n = self.number()?;
        if !(1.0..=32.).contains(&n) || n.fract() != 0. {
            return Err(self.error("expected integer order 1..32"));
        }
        Ok(n as usize)
    }
    fn list<T>(&mut self, read: impl Fn(&mut Self) -> R<T>) -> R<Vec<T>> {
        self.expect("[")?;
        let mut out = Vec::new();
        loop {
            if out.len() >= 4096 {
                return Err(self.error("control list too long"));
            }
            out.push(read(self)?);
            if self.take("]") {
                return Ok(out);
            }
            self.expect(",")?;
        }
    }
    fn coords<const N: usize>(&mut self) -> R<[f64; N]> {
        self.list(Self::literal)?
            .try_into()
            .map_err(|_| self.error("wrong coordinate dimension"))
    }
    fn next_literal(&mut self) -> R<f64> {
        self.expect(",")?;
        self.literal()
    }
    fn spline_data<const N: usize>(&mut self) -> R<Spline<N>> {
        let degree = self.order()?;
        self.expect(",")?;
        let knots = self.list(Self::literal)?;
        self.expect(",")?;
        let controls = self.list(Self::coords)?;
        Ok(Spline {
            degree,
            knots,
            controls,
        })
    }
    fn outline_data(&mut self) -> R<Outline> {
        self.list(|r| {
            r.list(|r| {
                let kind = r.ident()?;
                r.expect("(")?;
                let c = if kind == "bspline" {
                    Curve2::Spline(r.spline_data()?)
                } else {
                    let a = r.coords()?;
                    match kind {
                        "line" => {
                            r.expect(",")?;
                            Curve2::Line(a, r.coords()?)
                        }
                        "arc" => {
                            Curve2::Arc(a, r.next_literal()?, r.next_literal()?, r.next_literal()?)
                        }
                        "conic" | "smooth" => {
                            r.expect(",")?;
                            let mid = r.coords()?;
                            r.expect(",")?;
                            let b = r.coords()?;
                            if kind == "conic" {
                                Curve2::Conic(a, mid, b, r.next_literal()?)
                            } else {
                                r.expect(",")?;
                                Curve2::Smooth(a, mid, b, r.order()? as u32, r.next_literal()?)
                            }
                        }
                        _ => return Err(r.error("unknown profile segment")),
                    }
                };
                r.expect(")")?;
                Ok(c)
            })
        })
    }
    pub(super) fn precision(&mut self) -> R<Precision> {
        let kind = self.ident()?;
        self.expect(",")?;
        self.expect("origin")?;
        self.expect(":")?;
        let origin = self.coords()?;
        self.expect(",")?;
        self.expect("z")?;
        self.expect(":")?;
        let z = self.coords()?;
        self.expect(",")?;
        self.expect("x")?;
        self.expect(":")?;
        let x = self.coords()?;
        self.expect(",")?;
        let form = match kind {
            "sphere" => Form::Sphere(self.literal()?),
            "slab" => {
                let size = self.coords()?;
                self.expect(",")?;
                let u = self.list(Self::literal)?;
                self.expect(",")?;
                let v = self.list(Self::literal)?;
                self.expect(",")?;
                Form::Slab(size, u, v, self.list(|r| r.list(Self::literal))?)
            }
            "ruled" | "loft" => Form::Loft(
                self.list(|r| {
                    r.expect("section")?;
                    r.expect("(")?;
                    let h = r.literal()?;
                    r.expect(",")?;
                    let p = r.outline_data()?;
                    r.expect(")")?;
                    Ok((h, p))
                })?,
                kind == "ruled",
            ),
            _ => {
                let p = self.outline_data()?;
                match kind {
                    "extrude" => Form::Extrude(p, self.next_literal()?),
                    "turn" => Form::Turn(p, self.next_literal()?),
                    "screw" => Form::Screw(p, self.next_literal()?, self.next_literal()?),
                    "rail" => {
                        self.expect(",")?;
                        self.expect("bspline")?;
                        self.expect("(")?;
                        let s = self.spline_data()?;
                        self.expect(")")?;
                        Form::Rail(p, s, self.next_literal()?)
                    }
                    "path" => {
                        self.expect(",")?;
                        Form::Path(
                            p,
                            self.list(|r| {
                                let k = r.ident()?;
                                r.expect("(")?;
                                let a = r.literal()?;
                                let leg = match k {
                                    "straight" => Leg::Straight(a),
                                    "bend" => Leg::Bend(a, r.next_literal()?),
                                    _ => return Err(r.error("unknown path leg")),
                                };
                                r.expect(")")?;
                                Ok(leg)
                            })?,
                        )
                    }
                    _ => return Err(self.error("unknown precision sweep")),
                }
            }
        };
        self.expect(")")?;
        Ok(Precision { origin, z, x, form })
    }
}
