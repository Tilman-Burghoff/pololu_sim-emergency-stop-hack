use crate::pololu_model::{Pololu};

#[derive(Copy, Clone)]
pub struct Point {
    pub x: f32,
    pub y: f32,
}

#[derive(Copy, Clone)]
pub struct TrajPoint {
    pub x: f32,
    pub y: f32,
    pub theta: f32,
    pub v: f32,
    pub w: f32,
}

impl Pololu {
    pub fn bezier_trajectory(&mut self, p0: Point, p1: Point, p2: Point, p3: Point, t: f32, tau: f32) -> TrajPoint {
        let u = (t / tau).clamp(0.0, 1.0);

        // position
        let x = (1.0 - u).powi(3) * p0.x 
            + 3.0 * (1.0 - u).powi(2) * u * p1.x 
            + 3.0 * (1.0 - u) * u.powi(2) * p2.x 
            + u.powi(3) * p3.x;
        let y = (1.0 - u).powi(3) * p0.y 
            + 3.0 * (1.0 - u).powi(2) * u * p1.y
            + 3.0 * (1.0 - u) * u.powi(2) * p2.y
            + u.powi(3) * p3.y;

        // first order derivatives
        let xd = 3.0 * (1.0 - u).powi(2) * (p1.x - p0.x)
            + 6.0 * (1.0 - u) * u * (p2.x - p1.x)
            + 3.0 * u.powi(2) * (p3.x - p2.x);
        let yd = 3.0 * (1.0 - u).powi(2) * (p1.y - p0.y)
            + 6.0 * (1.0 - u) * u * (p2.y - p1.y)
            + 3.0 * u.powi(2) * (p3.y - p2.y);

        // second order derivatives
        let xdd = 6.0 * (1.0 - u) * (p2.x - 2.0 * p1.x + p0.x) + 6.0 * u * (p3.x - 2.0 * p2.x + p1.x);
        let ydd = 6.0 * (1.0 - u) * (p2.y - 2.0 * p1.y + p0.y) + 6.0 * u * (p3.y - 2.0 * p2.y + p1.y);

        let v = (xd * xd + yd * yd).sqrt();
        let theta = yd.atan2(xd);
        let w = (ydd * xd - xdd * yd) / (xd * xd + yd * yd + 1e-6);

        TrajPoint { x, y, theta, v, w }
    }
}