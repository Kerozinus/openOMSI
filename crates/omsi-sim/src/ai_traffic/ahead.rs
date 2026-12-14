//! The blind spot sensors' view forward (`blind_spot`): the area directly in front of the
//! player's bus, and its way up to 250 m ahead along the curve it drives (the traffic's
//! `player_turn`), so that a car in the next lane or round the bend is not on it. For the
//! nearest body on the way it gives the gap and how fast the bus closes in on it; what a
//! bus makes of that (a warning, braking) is its scripts' to decide.

use super::blind_spot::Hit;
use super::model::PlayerBox;
use super::surround::{self, Body, Frame};
use crate::collision::Obb;
use glam::DVec2;

/// How far the sensors look forward, in metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reach {
    /// How far ahead of the front along the bus's way.
    pub range: f32,
    /// How far ahead of the front the area directly in front reaches.
    pub near: f32,
    /// How much wider than the bus, on each side, both areas are.
    pub margin: f32,
}

impl Reach {
    /// 250 m ahead, 3 m directly in front, 0.3 m wider than the bus on each side.
    pub const DEFAULT: Reach = Reach {
        range: 250.0,
        near: 3.0,
        margin: 0.3,
    };
}

impl Default for Reach {
    fn default() -> Self {
        Reach::DEFAULT
    }
}

/// The nearest body on the bus's way: the gap (m, along the way from the front), what it
/// is and how fast the bus closes in on it (m/s, negative while it pulls away).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AheadHit {
    pub gap: f32,
    pub kind: surround::Kind,
    pub closing: f32,
}

/// What is in front of the bus: directly in front of it, and on its way ahead.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Forward {
    pub front: Option<Hit>,
    pub ahead: Option<AheadHit>,
}

/// A bend sharper than this (1/m, an 8 m radius) is taken as this one.
const SHARPEST: f64 = 1.0 / 8.0;
/// The steepest road (rise per metre) a body ahead may still stand on to be seen.
const GRADE: f64 = 0.08;
/// The way is asked about in pieces this long (m), so that the collision world is asked
/// about the road and not about the whole quarter round it.
const PIECE: f64 = 25.0;

/// Where `p` (in the frame of the front: x right, y ahead) lies along the bus's way of
/// curvature `k` (1/m, + to the right): how far along it (s, m) and how far beside it (d, m,
/// + right). `None` for a point round the far side of a sharp turn.
fn on_way(p: DVec2, k: f64) -> Option<(f64, f64)> {
    if k.abs() < 1e-4 {
        return Some((p.y, p.x));
    }
    let r = 1.0 / k;
    // the turn's centre is `r` to the right (left for a negative `r`) of the front
    let b = p - DVec2::new(r, 0.0);
    let a = DVec2::new(-r, 0.0);
    let cross = a.x * b.y - a.y * b.x;
    let angle = (-k.signum() * cross).atan2(a.dot(b));
    if angle.abs() > std::f64::consts::FRAC_PI_2 * 1.5 {
        return None;
    }
    Some((r.abs() * angle, k.signum() * (r.abs() - b.length())))
}

/// The point `s` m along the way of curvature `k` and the way's direction there, in the
/// frame of the front.
fn way_at(s: f64, k: f64) -> (DVec2, DVec2) {
    if k.abs() < 1e-4 {
        return (DVec2::new(0.0, s), DVec2::Y);
    }
    let t = s * k;
    (
        DVec2::new((1.0 - t.cos()) / k, t.sin() / k),
        DVec2::new(t.sin(), t.cos()),
    )
}

/// The frame of the middle of the front bumper of `front` (centre, heading in degrees, half
/// length, half width, speed).
fn bumper(front: PlayerBox) -> Frame {
    let section = Frame::of(front);
    Frame {
        origin: section.origin + section.fwd * front.2 as f64,
        ..section
    }
}

/// The areas (world boxes) to ask the collision world and the traffic about along the way
/// of curvature `turn` ahead of `front`.
pub fn way_areas(front: PlayerBox, turn: f64, reach: Reach) -> Vec<Obb> {
    let k = turn.clamp(-SHARPEST, SHARPEST);
    let b = bumper(front);
    let half = front.3 as f64 + reach.margin as f64 + 1.0;
    let pieces = (reach.range as f64 / PIECE).ceil().max(1.0) as usize;
    (0..pieces)
        .map(|j| {
            let (p, dir) = way_at((j as f64 + 0.5) * PIECE, k);
            let f = Frame {
                origin: b.origin + b.right * p.x + b.fwd * p.y,
                fwd: b.right * dir.x + b.fwd * dir.y,
                right: b.right * dir.y - b.fwd * dir.x,
            };
            let h = PIECE * 0.5 + 1.0;
            surround::area(&f, -half, half, -h, h, front.0.z)
        })
        .collect()
}

/// Look ahead of the player's bus (`front`: its front section, centre, heading in degrees,
/// half length, half width, speed) on a way of curvature `turn` (1/m, + right) among
/// `bodies` (in the world frame). A body that overlaps the bus's own front is not seen.
pub fn look(
    bodies: impl IntoIterator<Item = Body>,
    front: PlayerBox,
    turn: f64,
    reach: Reach,
) -> Forward {
    let (hl, hw) = (front.2 as f64, front.3 as f64);
    let ground = front.0.z;
    let section = Frame::of(front);
    let bumper = bumper(front);
    let k = turn.clamp(-SHARPEST, SHARPEST);
    let wide = hw + reach.margin as f64;
    let range = (reach.range as f64).min(if k.abs() < 1e-4 {
        f64::INFINITY
    } else {
        std::f64::consts::PI / k.abs()
    });
    let mut out = Forward::default();
    for body in bodies {
        let poly = section.footprint(&body.corners);
        if surround::overlaps_rect(&poly, hw, hl) {
            continue;
        }
        if body.in_sensed_heights(ground, 0.0) {
            let part = surround::clip(&poly, -wide, wide, hl, hl + reach.near as f64);
            if !part.is_empty() {
                let gap = surround::gap_to_rect(&part, hw, hl).max(0.0) as f32;
                if out.front.is_none_or(|h| gap < h.gap) {
                    out.front = Some(Hit {
                        gap,
                        kind: body.kind,
                    });
                }
            }
        }
        // along the way: the corners as (s, d), the part within the bus's width
        let mut way = Vec::with_capacity(4);
        for c in body.corners {
            match on_way(bumper.local(c), k) {
                Some((s, d)) => way.push(DVec2::new(d, s)),
                None => break,
            }
        }
        if way.len() < 4 {
            continue;
        }
        let part = surround::clip(&way, -wide, wide, 0.0, range);
        let Some(gap) = part.iter().map(|p| p.y).reduce(f64::min) else {
            continue;
        };
        if !body.in_sensed_heights(ground, GRADE * gap) {
            continue;
        }
        let gap = gap.max(0.0);
        if out.ahead.is_some_and(|a| a.gap as f64 <= gap) {
            continue;
        }
        let (_, dir) = way_at(gap, k);
        let dir = bumper.right * dir.x + bumper.fwd * dir.y;
        out.ahead = Some(AheadHit {
            gap: gap as f32,
            kind: body.kind,
            closing: front.4 - body.velocity.dot(dir) as f32,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ai_traffic::surround::Kind;
    use glam::DVec3;

    /// The player's bus: 12 m long, 2.55 m wide, facing +y (heading 0), at the origin,
    /// driving at `speed` (m/s).
    fn bus(speed: f32) -> PlayerBox {
        (DVec3::ZERO, 0.0, 6.0, 1.275, speed)
    }

    fn body(x: f64, y: f64, half: f64, kind: Kind) -> Body {
        Body::square(DVec3::new(x, y, 0.0), half, kind)
    }

    #[test]
    fn a_car_ahead_in_the_lane_is_measured_from_the_front() {
        // its rear 50 m ahead of the bus's front (front at 6 m, car centre at 58 m)
        let f = look(
            [body(0.0, 58.0, 2.0, Kind::Vehicle)],
            bus(10.0),
            0.0,
            Reach::DEFAULT,
        );
        let a = f.ahead.expect("the car ahead");
        assert!((a.gap - 50.0).abs() < 1e-4, "{a:?}");
        assert_eq!(a.kind, Kind::Vehicle);
        assert!(
            (a.closing - 10.0).abs() < 1e-4,
            "it stands, the bus does 10 m/s"
        );
        assert!(f.front.is_none());
    }

    #[test]
    fn the_range_is_250_metres() {
        let at = |y: f64| {
            look(
                [body(0.0, y, 0.5, Kind::Object)],
                bus(10.0),
                0.0,
                Reach::DEFAULT,
            )
        };
        assert!(at(6.0 + 249.0).ahead.is_some());
        assert_eq!(at(6.0 + 252.0), Forward::default());
    }

    #[test]
    fn beside_the_way_or_behind_the_bus_is_not_ahead() {
        // the next lane: 3.5 m to the right of the bus's middle, beyond its width
        let f = look(
            [body(3.5, 40.0, 0.5, Kind::Vehicle)],
            bus(10.0),
            0.0,
            Reach::DEFAULT,
        );
        assert_eq!(f, Forward::default());
        let f = look(
            [body(0.0, -20.0, 1.0, Kind::Vehicle)],
            bus(10.0),
            0.0,
            Reach::DEFAULT,
        );
        assert_eq!(f, Forward::default());
    }

    #[test]
    fn the_way_follows_the_bend() {
        // a right-hand bend of 50 m radius: 30 m along it the way is 8.7 m to the right
        let k = 1.0 / 50.0;
        let (p, _) = way_at(30.0, k);
        let on_bend = body(p.x, 6.0 + p.y, 0.5, Kind::Person);
        let a = look([on_bend], bus(8.0), k, Reach::DEFAULT)
            .ahead
            .expect("the person on the bend");
        // (the square's nearest corner is 0.7 m short of its middle along the way)
        assert!((a.gap - 29.3).abs() < 0.1, "{a:?}");
        assert_eq!(a.kind, Kind::Person);
        // straight on, the same spot is off the way
        assert!(
            look([on_bend], bus(8.0), 0.0, Reach::DEFAULT)
                .ahead
                .is_none()
        );
        // and straight ahead is off a bent way
        let f = look(
            [body(0.0, 36.0, 0.5, Kind::Person)],
            bus(8.0),
            k,
            Reach::DEFAULT,
        );
        assert!(f.ahead.is_none(), "{f:?}");
    }

    #[test]
    fn a_car_driving_away_has_a_negative_closing_speed() {
        let mut car = body(0.0, 30.0, 2.0, Kind::Vehicle);
        car.velocity = DVec2::new(0.0, 12.0);
        let a = look([car], bus(10.0), 0.0, Reach::DEFAULT).ahead.unwrap();
        assert!((a.closing + 2.0).abs() < 1e-4, "{a:?}");
    }

    #[test]
    fn somebody_directly_in_front_is_in_the_front_area() {
        // 1 m in front of the bumper, in the middle
        let person = Body::person(DVec3::new(0.0, 7.3, 0.0), DVec2::ZERO);
        let f = look([person], bus(0.0), 0.0, Reach::DEFAULT);
        let front = f.front.expect("in front of the bus");
        assert!((front.gap - 1.0).abs() < 1e-4, "{front:?}");
        assert_eq!(front.kind, Kind::Person);
        // (and on the way too, 1 m ahead)
        assert!(f.ahead.is_some_and(|a| (a.gap - 1.0).abs() < 1e-4));
        // a kerb stone in front is under the sensors
        let kerb = Body {
            z1: 0.1,
            ..body(0.0, 7.0, 0.3, Kind::Object)
        };
        assert_eq!(
            look([kerb], bus(0.0), 0.0, Reach::DEFAULT),
            Forward::default()
        );
    }

    #[test]
    fn the_areas_asked_about_cover_the_way() {
        let areas = way_areas(bus(0.0), 0.0, Reach::DEFAULT);
        assert_eq!(areas.len(), 10);
        // the last piece reaches past 250 m ahead of the front
        let last = areas.last().unwrap();
        assert!(last.center.y + last.half.y >= 6.0 + 250.0, "{last:?}");
        assert!(areas[0].center.y - areas[0].half.y <= 6.0);
    }
}
