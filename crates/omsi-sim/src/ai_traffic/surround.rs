//! What the player's bus's blind spot sensors (`blind_spot`, `ahead`) can see around it.
//! A sensor does not care what a thing is before it sees it, so the AI traffic is not all
//! there is: the parked cars, the
//! map's objects (posts, shelters, walls, the collision meshes) and the people on foot are
//! bodies too, each a footprint in the ground plane with a height range, a velocity and
//! what it is, so that a script can tell a cyclist from a lamp post.

use super::model::PlayerBox;
use crate::collision::{CollisionWorld, Obb};
use glam::{DVec2, DVec3};

/// What a body is, as the scripts read it in the `_Type` variables (0 is nothing).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Kind {
    /// An AI vehicle, another player's bus or a vehicle placed by hand.
    #[default]
    Vehicle = 1,
    /// A parked car of the map.
    Parked = 2,
    /// A map object: a post, a shelter, a wall, a building.
    Object = 3,
    /// Somebody on foot.
    Person = 4,
}

impl Kind {
    /// The value of a `_Type` variable.
    pub fn code(self) -> f32 {
        self as u8 as f32
    }
}

/// Half the width of somebody on foot (m): shoulders and a bag.
pub const PERSON_HALF: f64 = 0.3;
/// How tall somebody on foot is for the sensors (m).
pub const PERSON_HEIGHT: f64 = 1.8;
/// The heights the sensors look at, over the bus's own origin (m): a kerb stone is under
/// them, a bridge deck over them.
pub const SENSED_LOW: f64 = 0.3;
pub const SENSED_HIGH: f64 = 4.0;

/// One body the sensors may see: its footprint (four corners in the world's ground plane),
/// its heights, its ground velocity (m/s) and what it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    pub corners: [DVec2; 4],
    pub z0: f64,
    pub z1: f64,
    pub velocity: DVec2,
    pub kind: Kind,
}

impl Body {
    /// A collision box (a map object, a parked car, an AI vehicle's body).
    pub fn from_obb(o: &Obb, kind: Kind) -> Body {
        Body {
            corners: o.corners(),
            z0: o.z0,
            z1: o.z1,
            velocity: o.velocity,
            kind,
        }
    }

    /// A square body `2 * half` across, standing at `centre` and 1.5 m tall.
    pub fn square(centre: DVec3, half: f64, kind: Kind) -> Body {
        let c = centre.truncate();
        Body {
            corners: [
                c + DVec2::new(half, half),
                c + DVec2::new(-half, half),
                c + DVec2::new(-half, -half),
                c + DVec2::new(half, -half),
            ],
            z0: centre.z,
            z1: centre.z + 1.5,
            velocity: DVec2::ZERO,
            kind,
        }
    }

    /// Somebody on foot at `feet`, walking at `velocity`.
    pub fn person(feet: DVec3, velocity: DVec2) -> Body {
        Body {
            z1: feet.z + PERSON_HEIGHT,
            velocity,
            ..Body::square(feet, PERSON_HALF, Kind::Person)
        }
    }

    /// A vehicle as the traffic sees the player's and the LAN players' (centre, heading,
    /// half length, half width, speed along the heading).
    pub fn of_box(b: PlayerBox, kind: Kind) -> Body {
        let (centre, _, half_len, half_width, speed) = b;
        let f = Frame::of(b);
        let (hl, hw) = (half_len as f64, half_width as f64);
        let c = centre.truncate();
        Body {
            corners: [
                c + f.right * hw + f.fwd * hl,
                c - f.right * hw + f.fwd * hl,
                c - f.right * hw - f.fwd * hl,
                c + f.right * hw - f.fwd * hl,
            ],
            z0: centre.z,
            z1: centre.z + 3.0,
            velocity: f.fwd * speed as f64,
            kind,
        }
    }

    /// Does the body reach into the heights the sensors look at, over a bus standing at
    /// `ground` (m), with `slack` (m) more each way (a road climbing far ahead)?
    pub fn in_sensed_heights(&self, ground: f64, slack: f64) -> bool {
        self.z1 > ground + SENSED_LOW - slack && self.z0 < ground + SENSED_HIGH + slack
    }
}

/// A vehicle section's own frame in the ground plane: its centre, forward and right.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub origin: DVec2,
    pub fwd: DVec2,
    pub right: DVec2,
}

impl Frame {
    /// The frame of a box (`heading` in degrees, 0 facing +y, clockwise).
    pub fn of(b: PlayerBox) -> Frame {
        let r = b.1.to_radians();
        Frame {
            origin: b.0.truncate(),
            fwd: DVec2::new(r.sin(), r.cos()),
            right: DVec2::new(r.cos(), -r.sin()),
        }
    }

    /// `p` in the frame: x to the right, y ahead.
    pub fn local(&self, p: DVec2) -> DVec2 {
        let d = p - self.origin;
        DVec2::new(d.dot(self.right), d.dot(self.fwd))
    }

    /// A footprint in the frame.
    pub fn footprint(&self, corners: &[DVec2; 4]) -> [DVec2; 4] {
        corners.map(|c| self.local(c))
    }
}

/// The part of the convex polygon `poly` inside the rectangle `x0..x1` by `y0..y1`
/// (Sutherland-Hodgman); empty when they do not meet.
pub fn clip(poly: &[DVec2], x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = poly.to_vec();
    // each edge of the rectangle as "inside" and where a segment crosses it
    let edges: [(usize, f64, bool); 4] =
        [(0, x0, true), (0, x1, false), (1, y0, true), (1, y1, false)];
    for (axis, limit, above) in edges {
        if out.is_empty() {
            break;
        }
        let inside = |p: DVec2| {
            let v = if axis == 0 { p.x } else { p.y };
            if above { v >= limit } else { v <= limit }
        };
        let input = std::mem::take(&mut out);
        for i in 0..input.len() {
            let (a, b) = (input[i], input[(i + 1) % input.len()]);
            let (ia, ib) = (inside(a), inside(b));
            if ia {
                out.push(a);
            }
            if ia != ib {
                let (va, vb) = if axis == 0 { (a.x, b.x) } else { (a.y, b.y) };
                let t = (limit - va) / (vb - va);
                out.push(a + (b - a) * t);
            }
        }
    }
    out
}

/// Distance from `p` to the rectangle `-hw..hw` by `-hl..hl` (0 inside it).
pub fn rect_dist(p: DVec2, hw: f64, hl: f64) -> f64 {
    DVec2::new((p.x.abs() - hw).max(0.0), (p.y.abs() - hl).max(0.0)).length()
}

/// Distance from `p` to the segment `a`-`b`.
fn segment_dist(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let t = if ab.length_squared() > 1e-12 {
        ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + ab * t - p).length()
}

/// The gap between the convex polygon `poly` and the rectangle `-hw..hw` by `-hl..hl`
/// (a vehicle body in its own frame) when they do not overlap: the nearest two points of
/// two convex shapes are a corner of one and an edge of the other.
pub fn gap_to_rect(poly: &[DVec2], hw: f64, hl: f64) -> f64 {
    let mut best = poly
        .iter()
        .map(|&p| rect_dist(p, hw, hl))
        .fold(f64::INFINITY, f64::min);
    let rect = [
        DVec2::new(hw, hl),
        DVec2::new(-hw, hl),
        DVec2::new(-hw, -hl),
        DVec2::new(hw, -hl),
    ];
    for c in rect {
        for i in 0..poly.len() {
            best = best.min(segment_dist(c, poly[i], poly[(i + 1) % poly.len()]));
        }
    }
    best
}

/// Does the convex polygon `poly` overlap the rectangle `-hw..hw` by `-hl..hl` (more than
/// touching)? Separating axes: the rectangle's two and the polygon's edge normals.
pub fn overlaps_rect(poly: &[DVec2], hw: f64, hl: f64) -> bool {
    const TOUCH: f64 = 1e-6;
    let (min_x, max_x) = poly
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| {
            (a.min(p.x), b.max(p.x))
        });
    let (min_y, max_y) = poly
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| {
            (a.min(p.y), b.max(p.y))
        });
    if min_x >= hw - TOUCH || max_x <= -hw + TOUCH || min_y >= hl - TOUCH || max_y <= -hl + TOUCH {
        return false;
    }
    let rect = [
        DVec2::new(hw, hl),
        DVec2::new(-hw, hl),
        DVec2::new(-hw, -hl),
        DVec2::new(hw, -hl),
    ];
    for i in 0..poly.len() {
        let edge = poly[(i + 1) % poly.len()] - poly[i];
        let n = DVec2::new(-edge.y, edge.x);
        if n.length_squared() < 1e-12 {
            continue;
        }
        let span = |pts: &[DVec2]| {
            pts.iter()
                .map(|p| p.dot(n))
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                    (a.min(v), b.max(v))
                })
        };
        let (a0, a1) = span(poly);
        let (b0, b1) = span(&rect);
        let eps = TOUCH * n.length();
        if a1 <= b0 + eps || b1 <= a0 + eps {
            return false;
        }
    }
    true
}

/// The map around the bus as the sensors see it: the player's collision world (objects
/// and parked cars, `World`'s tile lists) and which of its boxes are parked cars.
#[derive(Clone, Copy)]
pub struct Scenery<'a> {
    pub collision: &'a CollisionWorld,
    pub parked: &'a [Obb],
}

impl Scenery<'_> {
    /// The map's bodies that may touch the areas `around`: a box that is also among the
    /// parked cars is a parked car, everything else an object.
    pub fn bodies_near(&self, around: &[Obb], out: &mut Vec<Body>) {
        let reach = |o: &Obb| {
            around
                .iter()
                .any(|a| (o.center - a.center).length() <= a.radius() + o.radius())
        };
        let parked: hashbrown::HashSet<i64> = self
            .parked
            .iter()
            .filter(|o| o.id >= 0 && reach(o))
            .map(|o| o.id)
            .collect();
        for a in around {
            for o in self.collision.obstacles_near_solid(a, None) {
                let kind = if o.id >= 0 && parked.contains(&o.id) {
                    Kind::Parked
                } else {
                    Kind::Object
                };
                out.push(Body::from_obb(&o, kind));
            }
        }
    }
}

/// An upright box in the world covering `x0..x1` by `y0..y1` of `frame` (the area a
/// sensor looks at), for asking the collision world what is there.
pub fn area(frame: &Frame, x0: f64, x1: f64, y0: f64, y1: f64, ground: f64) -> Obb {
    let mid = DVec2::new((x0 + x1) * 0.5, (y0 + y1) * 0.5);
    Obb {
        center: frame.origin + frame.right * mid.x + frame.fwd * mid.y,
        half: DVec2::new((x1 - x0) * 0.5, (y1 - y0) * 0.5),
        heading: frame.fwd.x.atan2(frame.fwd.y),
        z0: ground + SENSED_LOW,
        z1: ground + SENSED_HIGH,
        velocity: DVec2::ZERO,
        mass: 0.0,
        pole: None,
        id: -1,
    }
}

impl super::TrafficSim {
    /// Everything the sensors may see in the areas `around` (world boxes): the AI vehicles
    /// (each section of an articulated one), the other players' and the placed vehicles,
    /// the people on foot and, with `scenery`, the map's objects and parked cars. `own`:
    /// the player's sections, which are not seen (the traffic keeps the player's rear
    /// sections among the other vehicles).
    pub fn bodies_near(
        &self,
        around: &[Obb],
        own: &[PlayerBox],
        scenery: Option<Scenery>,
    ) -> Vec<Body> {
        // (a 25 m articulated bus's centre is 12.5 m from its ends)
        const LONGEST: f64 = 15.0;
        let near = |p: DVec2, slack: f64| {
            around
                .iter()
                .any(|a| (p - a.center).length() <= a.radius() + slack)
        };
        let mut out = Vec::new();
        for c in self.cars.iter().filter(|c| !c.gone) {
            if !near(c.vehicle.position.truncate(), LONGEST + 15.0) {
                continue;
            }
            let h = c.vehicle.body_heading().to_radians();
            let v = DVec2::new(h.sin(), h.cos()) * c.state.speed as f64 + c.body.impact_velocity();
            let bb = c.vehicle.ty.def.bounding_box.unwrap_or([
                c.half_width * 2.0,
                4.5,
                1.6,
                0.0,
                0.0,
                0.8,
            ]);
            let front = Obb::from_box(bb, c.vehicle.position, c.vehicle.body_heading());
            out.push(Body {
                velocity: v,
                ..Body::from_obb(&front, Kind::Vehicle)
            });
            for t in &c.vehicle.trailers {
                if let Some(bb) = t.ty.def.bounding_box {
                    let o = Obb::from_box(bb, t.position, t.body_heading());
                    out.push(Body {
                        velocity: v,
                        ..Body::from_obb(&o, Kind::Vehicle)
                    });
                }
            }
        }
        for b in &self.others_now {
            let mine = own
                .iter()
                .any(|o| (o.0.truncate() - b.0.truncate()).length() < 0.5);
            if !mine && near(b.0.truncate(), LONGEST) {
                out.push(Body::of_box(*b, Kind::Vehicle));
            }
        }
        for (pos, vel, _waiting) in &self.people {
            if near(pos.truncate(), 1.0) {
                out.push(Body::person(*pos, *vel));
            }
        }
        if let Some(s) = scenery {
            s.bodies_near(around, &mut out);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(cx: f64, cy: f64, half: f64) -> Vec<DVec2> {
        Body::square(DVec3::new(cx, cy, 0.0), half, Kind::Object)
            .corners
            .to_vec()
    }

    #[test]
    fn clipping_keeps_the_part_inside() {
        let part = clip(&square(1.0, 0.0, 1.0), 1.0, 5.0, -10.0, 10.0);
        assert!(!part.is_empty());
        let min_x = part.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        let max_x = part.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
        assert!(
            (min_x - 1.0).abs() < 1e-9 && (max_x - 2.0).abs() < 1e-9,
            "{part:?}"
        );
        assert!(clip(&square(10.0, 0.0, 1.0), 1.0, 5.0, -10.0, 10.0).is_empty());
    }

    #[test]
    fn the_gap_to_a_body_is_between_the_nearest_points() {
        // beside: 2 m from the right side of a 2 m wide, 10 m long body
        assert!((gap_to_rect(&square(3.5, 0.0, 0.5), 1.0, 5.0) - 2.0).abs() < 1e-9);
        // diagonally off the front right corner: 3-4-5
        assert!((gap_to_rect(&square(4.5, 9.5, 0.5), 1.0, 5.0) - 5.0).abs() < 1e-9);
        // a corner of the body against a long wall's edge
        let wall = [
            DVec2::new(-20.0, 6.0),
            DVec2::new(20.0, 6.0),
            DVec2::new(20.0, 7.0),
            DVec2::new(-20.0, 7.0),
        ];
        assert!((gap_to_rect(&wall, 1.0, 5.0) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn overlap_with_the_body_is_told_from_touching() {
        assert!(overlaps_rect(&square(1.0, 0.0, 0.5), 1.0, 5.0));
        assert!(!overlaps_rect(&square(1.5, 0.0, 0.5), 1.0, 5.0), "touching");
        assert!(!overlaps_rect(&square(3.0, 0.0, 0.5), 1.0, 5.0));
        // a diamond just off the front right corner: the rectangle's axes alone would call
        // it inside, its own edge keeps it 0.14 m away
        let diamond = [
            DVec2::new(2.6, 5.6),
            DVec2::new(1.6, 6.6),
            DVec2::new(0.6, 5.6),
            DVec2::new(1.6, 4.6),
        ];
        assert!(!overlaps_rect(&diamond, 1.0, 5.0));
        let gap = gap_to_rect(&diamond, 1.0, 5.0);
        assert!((gap - 0.2 / 2f64.sqrt()).abs() < 1e-9, "{gap}");
    }

    #[test]
    fn a_frame_turns_with_its_heading() {
        let f = Frame::of((DVec3::ZERO, 90.0, 6.0, 1.25, 0.0));
        // facing east: a point to the south is on the right
        let p = f.local(DVec2::new(0.0, -2.0));
        assert!((p.x - 2.0).abs() < 1e-9 && p.y.abs() < 1e-9, "{p:?}");
    }

    #[test]
    fn heights_out_of_reach_are_not_sensed() {
        let kerb = Body {
            z1: 0.15,
            ..Body::square(DVec3::ZERO, 0.5, Kind::Object)
        };
        assert!(!kerb.in_sensed_heights(0.0, 0.0));
        let deck = Body {
            z0: 5.0,
            z1: 6.0,
            ..Body::square(DVec3::ZERO, 0.5, Kind::Object)
        };
        assert!(!deck.in_sensed_heights(0.0, 0.0));
        assert!(Body::person(DVec3::ZERO, DVec2::ZERO).in_sensed_heights(0.0, 0.0));
    }
}
