//! Draws triangles and lines into a picture, with the depth of every pixel, so
//! that bodies which run into each other are seen to. Runs without a graphics
//! card.

use egui::{Color32, Pos2, Vec2};

use super::solid::{Point, Triangle};

/// Nothing nearer to the eye than this is drawn \[m\].
const NEAR: f32 = 0.02;
/// Height of the picture at a distance of 1.
const FIELD: f32 = 0.7;

/// Looks at `target` from a distance, turned about it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub target: Point,
    /// \[rad\]
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

impl Camera {
    /// Right, up and forward.
    fn axes(&self) -> [Point; 3] {
        let ((sy, cy), (sp, cp)) = (self.yaw.sin_cos(), self.pitch.sin_cos());
        let forward = -Point::new(cy * cp, sy * cp, sp);
        let right = Point::new(-sy, cy, 0.0);
        [right, right.cross(&forward), forward]
    }

    /// Distance at which a ball around the target fills the picture.
    pub fn distance_for(radius: f32, size: Vec2) -> f32 {
        let least = (size.x / size.y).min(1.0);
        2.0 * radius / (FIELD * least)
    }

    /// Moves the target by this much on the screen, `height` high.
    pub fn pan(&mut self, by: Vec2, height: f32) {
        let [right, up, _] = self.axes();
        let scale = FIELD * self.distance / height;
        self.target += (up * by.y - right * by.x) * scale;
    }

    /// How far something at `at` goes that is moved by this much on the screen.
    pub fn drag(&self, at: &Point, by: Vec2, height: f32) -> Point {
        let [right, up, forward] = self.axes();
        let away = (at - self.target).dot(&forward) + self.distance;
        (right * by.x - up * by.y) * (FIELD * away.max(NEAR) / height)
    }

    /// How points come to be in a picture of this size.
    pub fn eye(&self, size: Vec2) -> Eye {
        let axes = self.axes();
        Eye {
            axes,
            at: self.target - axes[2] * self.distance,
            middle: size / 2.0,
            scale: size.y / FIELD,
        }
    }
}

pub struct Eye {
    axes: [Point; 3],
    at: Point,
    middle: Vec2,
    scale: f32,
}

impl Eye {
    /// Right, up and away from the eye.
    fn seen(&self, p: &Point) -> Point {
        let p = p - self.at;
        Point::new(
            self.axes[0].dot(&p),
            self.axes[1].dot(&p),
            self.axes[2].dot(&p),
        )
    }

    fn flat(&self, seen: &Point) -> Pos2 {
        let k = self.scale / seen.z;
        Pos2::new(self.middle.x + seen.x * k, self.middle.y - seen.y * k)
    }

    /// From the eye through this place in the picture.
    pub fn ray(&self, at: Vec2) -> (Point, Point) {
        let (x, y) = (at.x - self.middle.x, self.middle.y - at.y);
        let [right, up, forward] = self.axes;
        (
            self.at,
            right * (x / self.scale) + up * (y / self.scale) + forward,
        )
    }

    /// Place in the picture, if it is in front of the eye.
    pub fn place(&self, p: &Point) -> Option<Pos2> {
        let seen = self.seen(p);
        (seen.z > NEAR).then(|| self.flat(&seen))
    }
}

/// A picture with the depth of its pixels.
pub struct Layer {
    pub size: [usize; 2],
    /// One over the distance from the eye; 0 is nothing.
    near: Vec<f32>,
    color: Vec<Color32>,
}

impl Layer {
    pub fn new(size: [usize; 2]) -> Self {
        let n = size[0] * size[1];
        Self {
            size,
            near: vec![0.0; n],
            color: vec![Color32::TRANSPARENT; n],
        }
    }

    pub fn solid(&mut self, eye: &Eye, triangles: &[Triangle], color: Color32) {
        // Over the left shoulder.
        let light = Point::new(-0.35, 0.65, -0.68).normalize();
        for t in triangles {
            let [a, b, c] = [0, 1, 2].map(|k| eye.seen(&t[k]));
            let normal = (b - a).cross(&(c - a));
            let Some(normal) = normal.try_normalize(0.0) else {
                continue;
            };
            // Whichever way the triangle runs: the side that is seen.
            let normal = if normal.dot(&a) > 0.0 {
                -normal
            } else {
                normal
            };
            let shade = 0.42 + 0.58 * normal.dot(&light).max(0.0);
            let [r, g, b_, _] = color.to_array();
            let shaded = [r, g, b_].map(|v| (f32::from(v) * shade) as u8);
            let shaded = Color32::from_rgb(shaded[0], shaded[1], shaded[2]);
            let corners = [a, b, c];
            if corners.iter().all(|p| p.z > NEAR) {
                self.fill(corners.map(|p| (eye.flat(&p), 1.0 / p.z)), shaded);
                continue;
            }
            // What is left in front of the eye.
            let mut left = Vec::with_capacity(4);
            for k in 0..3 {
                let (p, q) = (corners[k], corners[(k + 1) % 3]);
                if p.z > NEAR {
                    left.push(p);
                }
                if (p.z > NEAR) != (q.z > NEAR) {
                    left.push(p + (q - p) * ((NEAR - p.z) / (q.z - p.z)));
                }
            }
            for k in 2..left.len() {
                let part = [left[0], left[k - 1], left[k]];
                self.fill(part.map(|p| (eye.flat(&p), 1.0 / p.z)), shaded);
            }
        }
    }

    fn fill(&mut self, t: [(Pos2, f32); 3], color: Color32) {
        let [(a, na), (b, nb), (c, nc)] = t;
        let (u, v) = (b - a, c - a);
        let area = u.x * v.y - u.y * v.x;
        if !(area.abs() > 1e-9 && area.is_finite()) {
            return;
        }
        let [width, height] = self.size.map(|n| n as f32);
        let range = |p: [f32; 3], most: f32| {
            let low = p[0].min(p[1]).min(p[2]).clamp(0.0, most);
            let high = p[0].max(p[1]).max(p[2]).clamp(0.0, most);
            ((low - 0.5).ceil().max(0.0), (high - 0.5).floor())
        };
        let (left, right) = range([a.x, b.x, c.x], width);
        let (top, bottom) = range([a.y, b.y, c.y], height);
        // Depth and the share of each corner change evenly over the picture.
        let (dbx, dcx) = (v.y / area, -u.y / area);
        let (dby, dcy) = (-v.x / area, u.x / area);
        let mut y = top;
        while y <= bottom {
            let from = Vec2::new(left + 0.5 - a.x, y + 0.5 - a.y);
            let (b0, c0) = (from.x * dbx + from.y * dby, from.x * dcx + from.y * dcy);
            // The columns in which all shares are positive.
            let (mut low, mut high) = (0.0_f32, right - left);
            for (at, by) in [(b0, dbx), (c0, dcx), (1.0 - b0 - c0, -dbx - dcx)] {
                if by > 0.0 {
                    low = low.max((-at / by).ceil());
                } else if by < 0.0 {
                    high = high.min((-at / by).floor());
                } else if at < 0.0 {
                    high = -1.0;
                }
            }
            if low <= high {
                let row = y as usize * self.size[0] + left as usize;
                let by = dbx * (nb - na) + dcx * (nc - na);
                let start = na + b0 * (nb - na) + c0 * (nc - na);
                for k in low as usize..=high as usize {
                    let near = start + by * k as f32;
                    if near > self.near[row + k] {
                        (self.near[row + k], self.color[row + k]) = (near, color);
                    }
                }
            }
            y += 1.0;
        }
    }

    /// A square `width` pixels wide.
    pub fn dot(&mut self, eye: &Eye, p: &Point, width: f32, color: Color32) {
        let seen = eye.seen(p);
        if seen.z <= NEAR {
            return;
        }
        let (at, near) = (eye.flat(&seen), 1.0 / seen.z);
        let range = |v: f32, most: usize| {
            let from = (v - width / 2.0).round().max(0.0) as usize;
            let to = (v + width / 2.0).round().max(0.0) as usize;
            from.min(most)..to.max(from + usize::from(v >= 0.0)).min(most)
        };
        for y in range(at.y, self.size[1]) {
            for x in range(at.x, self.size[0]) {
                let k = y * self.size[0] + x;
                if near > self.near[k] {
                    (self.near[k], self.color[k]) = (near, color);
                }
            }
        }
    }

    /// A line `width` pixels wide, a little in front of what it lies on.
    pub fn line(&mut self, eye: &Eye, from: &Point, to: &Point, width: f32, color: Color32) {
        let (mut a, mut b) = (eye.seen(from), eye.seen(to));
        if a.z <= NEAR && b.z <= NEAR {
            return;
        }
        let cut = |p: Point, q: Point| p + (q - p) * ((1.01 * NEAR - p.z) / (q.z - p.z));
        if a.z <= NEAR {
            a = cut(a, b);
        } else if b.z <= NEAR {
            b = cut(b, a);
        }
        let (p, q) = (eye.flat(&a), eye.flat(&b));
        let along = q - p;
        if along.length() < 1e-3 {
            return;
        }
        let aside = along.normalized().rot90() * (width / 2.0);
        let [na, nb] = [a, b].map(|p| 1.002 / p.z);
        let corners = [
            (p + aside, na),
            (q + aside, nb),
            (q - aside, nb),
            (p - aside, na),
        ];
        self.fill([corners[0], corners[1], corners[2]], color);
        self.fill([corners[0], corners[2], corners[3]], color);
    }

    /// Puts another one over this, as much as `front` where it is in front and
    /// `behind` where it is hidden.
    pub fn blend(&mut self, over: &Self, front: f32, behind: f32) {
        let pixels = self.color.iter_mut().zip(&self.near);
        for ((color, near), (new, new_near)) in pixels.zip(over.color.iter().zip(&over.near)) {
            if *new_near > 0.0 {
                let share = if new_near >= near { front } else { behind };
                *color = color.lerp_to_gamma(*new, share);
            }
        }
    }

    pub fn picture(self, background: Color32) -> egui::ColorImage {
        let mut pixels = self.color;
        for pixel in &mut pixels {
            *pixel = background.blend(*pixel);
        }
        egui::ColorImage {
            size: self.size,
            pixels,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RED: Color32 = Color32::from_rgb(255, 0, 0);
    const BLUE: Color32 = Color32::from_rgb(0, 0, 255);

    fn camera() -> Camera {
        Camera {
            target: Point::zeros(),
            yaw: 0.0,
            pitch: 0.0,
            distance: 2.0,
        }
    }

    /// Across the line of sight, which is against x.
    fn wall(x: [f32; 2], half: f32) -> Vec<Triangle> {
        let [low, high] = x;
        let [a, b] = [-half, half].map(|y| Point::new(low, y, -half));
        let [c, d] = [half, -half].map(|y| Point::new(high, y, half));
        vec![[a, b, c], [a, c, d]]
    }

    #[test]
    fn the_nearer_one_is_seen() {
        let size = [100, 80];
        let eye = camera().eye(Vec2::new(100.0, 80.0));
        for turn in [false, true] {
            let mut layer = Layer::new(size);
            let mut walls = [(wall([0.0, 0.0], 0.3), BLUE), (wall([-0.1, 0.1], 0.3), RED)];
            if turn {
                walls.reverse();
            }
            for (triangles, color) in &walls {
                layer.solid(&eye, triangles, *color);
            }
            let at = |x: usize, y: usize| layer.color[y * size[0] + x];
            // They cross in the middle: the upper half of the red one is nearer.
            assert!(at(50, 30).r() > 0 && at(50, 30).b() == 0);
            assert!(at(50, 50).b() > 0 && at(50, 50).r() == 0);
            assert_eq!(at(2, 2), Color32::TRANSPARENT);
        }
    }

    #[test]
    fn fills_what_it_should() {
        let size = [100, 80];
        let eye = camera().eye(Vec2::new(100.0, 80.0));
        let mut layer = Layer::new(size);
        layer.solid(&eye, &wall([0.0, 0.0], 0.3), RED);
        let corner = eye.place(&Point::new(0.0, 0.3, 0.3)).unwrap();
        // It is square, and in the middle.
        let half = corner.x - 50.0;
        assert!((half - (40.0 - corner.y)).abs() < 1e-3);
        let filled = layer.near.iter().filter(|n| **n > 0.0).count() as f32;
        assert!((filled - 4.0 * half * half).abs() <= 8.0 * half, "{filled}");
        // No hole along the diagonal.
        for k in -10..10 {
            let at = (40 + k) * 100 + 50 + k;
            assert!(layer.near[at as usize] > 0.0);
        }
    }

    #[test]
    fn what_is_behind_the_eye_is_left_out() {
        let size = [60, 60];
        let eye = camera().eye(Vec2::new(60.0, 60.0));
        let mut layer = Layer::new(size);
        // A floor that goes on behind the eye.
        let corner = |x: f32, y: f32| Point::new(x, y, -0.2);
        let floor = [corner(-1.0, -5.0), corner(-1.0, 5.0), corner(9.0, 0.0)];
        layer.solid(&eye, &[floor], RED);
        assert!(layer.near[59 * 60 + 30] > 0.0, "below");
        assert!(layer.near[5 * 60 + 30] == 0.0, "above");
        assert!(eye.place(&corner(9.0, 0.0)).is_none());
        layer.line(&eye, &corner(9.0, 0.0), &corner(0.0, 0.0), 2.0, BLUE);
        layer.line(&eye, &corner(9.0, 0.0), &corner(8.0, 0.0), 2.0, BLUE);
    }
}
