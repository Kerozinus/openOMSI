//! The blind spot sensors of the player's bus (#2090): what stands around it and ahead of it.
//!
//! OMSI 2 scripts cannot ask the game what is around the vehicle, so a bus add-on could only
//! fake a blind spot monitor. Here the game measures it: the whole length of both sides
//! (every section of an articulated bus), the two front corners, the rear, the area directly
//! in front and the bus's way up to 250 m ahead (`ahead`). What the sensors see is anything
//! with a body (`surround`): the AI traffic, the other players' buses, parked cars, the map's
//! objects and people on foot, each nearest one with its gap from the bus's body and what it
//! is. A bus's scripts read the result in the `BSM_` variables ([`BlindSpot::VARIABLES`]); a
//! vehicle whose `[varlist]` has none of them is untouched. The game only measures: what a
//! bus makes of it (a lamp, a warning, braking) is its scripts' to decide.

use super::ahead::{self, AheadHit, Reach};
use super::model::PlayerBox;
use super::surround::{self, Body, Frame, Kind, Scenery};

/// How big the zones are, in metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Zone {
    /// How far out from the bus's side a body still counts as beside it.
    pub side: f32,
    /// How far ahead of the front body line the front corner zones reach. They are beside
    /// the front only: a body that reaches into the strip straight ahead of the bus is the
    /// area directly in front's (`ahead`), not a corner's.
    pub corner: f32,
    /// How far behind the rear body line the rear zone reaches.
    pub rear: f32,
}

impl Zone {
    /// Beside the body up to 3.5 m out, its front corners 3 m ahead, and 20 m behind.
    pub const DEFAULT: Zone = Zone {
        side: 3.5,
        corner: 3.0,
        rear: 20.0,
    };
}

impl Default for Zone {
    fn default() -> Self {
        Zone::DEFAULT
    }
}

/// The nearest body in a zone: the gap (m) from the bus's body to it, and what it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    pub gap: f32,
    pub kind: Kind,
}

impl Hit {
    fn nearer(slot: &mut Option<Hit>, gap: f64, kind: Kind) {
        let gap = gap.max(0.0) as f32;
        if slot.is_none_or(|h| gap < h.gap) {
            *slot = Some(Hit { gap, kind });
        }
    }
}

/// What the sensors found: the nearest body in each zone, `None` when it is clear.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BlindSpot {
    pub left: Option<Hit>,
    pub right: Option<Hit>,
    pub rear: Option<Hit>,
    pub front_left: Option<Hit>,
    pub front_right: Option<Hit>,
    /// Directly in front of the bus.
    pub front: Option<Hit>,
    /// On the bus's way ahead, with the closing speed.
    pub ahead: Option<AheadHit>,
}

impl BlindSpot {
    /// Nothing in any zone.
    pub fn clear(&self) -> bool {
        self.left.is_none()
            && self.right.is_none()
            && self.rear.is_none()
            && self.front_left.is_none()
            && self.front_right.is_none()
            && self.front.is_none()
            && self.ahead.is_none()
    }

    /// The nearest body on one side, along it or at its front corner: what `BSM_Left` and
    /// `BSM_Right` say (a mirror lamp warns for both).
    pub fn side(&self, right: bool) -> Option<Hit> {
        let (along, corner) = if right {
            (self.right, self.front_right)
        } else {
            (self.left, self.front_left)
        };
        match (along, corner) {
            (Some(a), Some(c)) => Some(if c.gap < a.gap { c } else { a }),
            (a, c) => a.or(c),
        }
    }

    /// The variables a bus's scripts read, in the order of [`BlindSpot::VARIABLES`].
    pub fn values(&self) -> [f32; 22] {
        let on = |h: Option<Hit>| if h.is_some() { 1.0 } else { 0.0 };
        let dist = |h: Option<Hit>| h.map_or(0.0, |h| h.gap);
        let kind = |h: Option<Hit>| h.map_or(0.0, |h| h.kind.code());
        let (left, right) = (self.side(false), self.side(true));
        [
            on(left),
            dist(left),
            on(right),
            dist(right),
            on(self.rear),
            dist(self.rear),
            kind(left),
            kind(right),
            kind(self.rear),
            on(self.front_left),
            dist(self.front_left),
            kind(self.front_left),
            on(self.front_right),
            dist(self.front_right),
            kind(self.front_right),
            on(self.front),
            dist(self.front),
            kind(self.front),
            if self.ahead.is_some() { 1.0 } else { 0.0 },
            self.ahead.map_or(0.0, |a| a.gap),
            self.ahead.map_or(0.0, |a| a.kind.code()),
            self.ahead.map_or(0.0, |a| a.closing),
        ]
    }

    /// The names of those variables (what a `[varlist]` has to declare to see them). The
    /// first six are the ones of the first blind spot monitor, in its order.
    pub const VARIABLES: [&'static str; 22] = [
        "BSM_Left",
        "BSM_Left_Dist",
        "BSM_Right",
        "BSM_Right_Dist",
        "BSM_Rear",
        "BSM_Rear_Dist",
        "BSM_Left_Type",
        "BSM_Right_Type",
        "BSM_Rear_Type",
        "BSM_FrontLeft",
        "BSM_FrontLeft_Dist",
        "BSM_FrontLeft_Type",
        "BSM_FrontRight",
        "BSM_FrontRight_Dist",
        "BSM_FrontRight_Type",
        "BSM_Front",
        "BSM_Front_Dist",
        "BSM_Front_Type",
        "BSM_Ahead",
        "BSM_Ahead_Dist",
        "BSM_Ahead_Type",
        "BSM_Ahead_RelSpeed",
    ];
}

/// Measure the zones of the player's bus against `bodies` (in the world frame). `sections`:
/// the bus's sections as the traffic sees them (centre, heading in degrees, half length,
/// half width, speed), the front one first - an articulated bus's sides are watched along
/// every section, its front corners at the first and its rear behind the last. The gap is
/// from the bus's body to the other body's nearest point in the zone. A body that overlaps
/// the bus's own (one it is driving through, or one of its own sections) is not seen.
pub fn rise(
    bodies: impl IntoIterator<Item = Body>,
    sections: &[PlayerBox],
    zone: Zone,
) -> BlindSpot {
    let mut out = BlindSpot::default();
    let Some(first) = sections.first() else {
        return out;
    };
    let ground = first.0.z;
    let frames: Vec<(Frame, f64, f64)> = sections
        .iter()
        .map(|s| (Frame::of(*s), s.2 as f64, s.3 as f64))
        .collect();
    let (side, corner, rear) = (zone.side as f64, zone.corner as f64, zone.rear as f64);
    let last = frames.len() - 1;
    for body in bodies {
        if !body.in_sensed_heights(ground, 0.0) {
            continue;
        }
        let local: Vec<[glam::DVec2; 4]> = frames
            .iter()
            .map(|(f, _, _)| f.footprint(&body.corners))
            .collect();
        if local
            .iter()
            .zip(&frames)
            .any(|(p, (_, hl, hw))| surround::overlaps_rect(p, *hw, *hl))
        {
            continue;
        }
        for (i, (poly, (_, hl, hw))) in local.iter().zip(&frames).enumerate() {
            let (hl, hw) = (*hl, *hw);
            let look = |slot: &mut Option<Hit>, x0: f64, x1: f64, y0: f64, y1: f64| {
                let part = surround::clip(poly, x0, x1, y0, y1);
                if !part.is_empty() {
                    Hit::nearer(slot, surround::gap_to_rect(&part, hw, hl), body.kind);
                }
            };
            // along both flanks, from the section's rear body line to its front
            look(&mut out.right, hw, hw + side, -hl, hl);
            look(&mut out.left, -hw - side, -hw, -hl, hl);
            // the front corners: ahead of the front, beside it. What reaches into the strip
            // straight ahead (the bus in front at a stop, somebody crossing) is in front of
            // the bus, not at its corners - else it lit both corners and so both sides too.
            if i == 0 && surround::clip(poly, -hw, hw, hl, hl + corner).is_empty() {
                look(&mut out.front_right, hw, hw + side, hl, hl + corner);
                look(&mut out.front_left, -hw - side, -hw, hl, hl + corner);
            }
            if i == last {
                look(&mut out.rear, -hw - side, hw + side, -hl - rear, -hl);
            }
        }
    }
    out
}

impl crate::vehicle::VehicleInstance {
    /// Write `spot` into the bus's scripts (#2090): the variables of
    /// [`BlindSpot::VARIABLES`]. Returns how many of them the bus declares; a bus that
    /// declares none is left exactly as it was, since setting an undeclared variable does
    /// nothing - that is what keeps OMSI 2 add-ons working.
    pub fn apply_blind_spot(&mut self, spot: BlindSpot) -> usize {
        let mut written = 0;
        for (name, value) in BlindSpot::VARIABLES.iter().zip(spot.values()) {
            written += usize::from(self.set_var(name, value));
        }
        written
    }

    /// Does the vehicle's `[varlist]` declare any of `names`? (Nothing to measure for a bus
    /// that reads none of the sensors' variables.)
    pub fn declares_any(&self, names: &[&str]) -> bool {
        names.iter().any(|n| self.var(n).is_some())
    }
}

impl super::TrafficSim {
    /// What stands around the player's bus and ahead of it now (#2090): the traffic, the
    /// people on foot and, with `scenery`, the map's objects and parked cars, measured in the
    /// bus's own frame, ahead along the curve it drives (`player_turn`). `sections`: the
    /// bus's, front first.
    pub fn blind_spot(&self, sections: &[PlayerBox], scenery: Option<Scenery>) -> BlindSpot {
        self.blind_spot_with(sections, scenery, Zone::DEFAULT, Reach::DEFAULT)
    }

    /// [`TrafficSim::blind_spot`] with zones and a reach ahead of the caller's size.
    pub fn blind_spot_with(
        &self,
        sections: &[PlayerBox],
        scenery: Option<Scenery>,
        zone: Zone,
        reach: Reach,
    ) -> BlindSpot {
        let Some(&first) = sections.first() else {
            return BlindSpot::default();
        };
        let ground = first.0.z;
        let round = zone.side.max(zone.corner).max(zone.rear) as f64;
        let mut around: Vec<_> = sections
            .iter()
            .map(|s| {
                let (hl, hw) = (s.2 as f64, s.3 as f64);
                let f = Frame::of(*s);
                surround::area(&f, -hw - round, hw + round, -hl - round, hl + round, ground)
            })
            .collect();
        around.extend(ahead::way_areas(first, self.player_turn, reach));
        let bodies = self.bodies_near(&around, sections, scenery);
        let forward = ahead::look(bodies.iter().copied(), first, self.player_turn, reach);
        BlindSpot {
            front: forward.front,
            ahead: forward.ahead,
            ..rise(bodies, sections, zone)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DVec2, DVec3};

    /// The player's bus: 12 m long, 2.55 m wide, facing +y (heading 0), at the origin.
    fn bus() -> PlayerBox {
        (DVec3::ZERO, 0.0, 6.0, 1.275, 0.0)
    }

    /// A square body `2 * half` across at (x, y).
    fn car(x: f64, y: f64, half: f64) -> Body {
        Body::square(DVec3::new(x, y, 0.0), half, Kind::Vehicle)
    }

    fn near(a: Option<Hit>, gap: f32) -> bool {
        a.is_some_and(|h| (h.gap - gap).abs() < 1e-4)
    }

    #[test]
    fn a_car_beside_the_bus_is_in_the_zone_of_its_side() {
        // a 1 m wide car whose near flank is 1.5 m from the bus's right side
        let spot = rise([car(3.275, 0.0, 0.5)], &[bus()], Zone::default());
        assert!(near(spot.right, 1.5), "{spot:?}");
        assert!(spot.left.is_none());
        assert!(spot.rear.is_none());
        // and the same on the other side
        let spot = rise([car(-3.275, 0.0, 0.5)], &[bus()], Zone::default());
        assert!(near(spot.left, 1.5));
        assert!(spot.right.is_none());
    }

    #[test]
    fn the_nearest_body_is_the_one_reported() {
        let far = car(5.275, 0.0, 0.5); // 3.5 m out: at the edge of the zone
        let near_one = car(2.275, 0.0, 0.5); // 0.5 m out
        let spot = rise([far, near_one], &[bus()], Zone::default());
        assert!(
            near(spot.right, 0.5),
            "the nearer car is the one that counts"
        );
    }

    #[test]
    fn a_car_across_the_street_or_ahead_is_in_no_zone() {
        // 25 m out: beyond the zone's width
        assert!(rise([car(25.0, 0.0, 0.5)], &[bus()], Zone::default()).clear());
        // straight ahead, in the bus's own lane, both far away and just ahead: neither is a
        // flank nor a front corner, so neither is a side blind spot (that is the area in front, `ahead`)
        assert!(rise([car(0.0, 20.0, 0.5)], &[bus()], Zone::default()).clear());
        assert!(rise([car(0.0, 7.0, 0.5)], &[bus()], Zone::default()).clear());
        // far behind, past the rear zone's reach
        assert!(rise([car(0.0, -40.0, 0.5)], &[bus()], Zone::default()).clear());
        // overlapping the bus's own body is not outside a flank either
        assert!(rise([car(1.0, 0.0, 0.5)], &[bus()], Zone::default()).clear());
    }

    #[test]
    fn a_car_behind_the_bus_is_measured_from_the_rear_body_line() {
        // its front 3 m behind the bus's rear (its centre 6 + 3 + 1 = 10 m behind)
        let spot = rise([car(0.0, -10.0, 1.0)], &[bus()], Zone::default());
        assert!(near(spot.rear, 3.0), "{spot:?}");
        assert!(
            spot.left.is_none() && spot.right.is_none(),
            "a car directly behind is not beside"
        );
    }

    #[test]
    fn a_car_just_behind_the_rear_is_not_in_a_side_zone() {
        // its centre 6.5 m behind the bus, so its front flank touches the rear body line
        let spot = rise([car(0.0, -6.5, 0.5)], &[bus()], Zone::default());
        assert!(near(spot.rear, 0.0), "{spot:?}");
        assert!(
            spot.left.is_none() && spot.right.is_none(),
            "the rear is not a side flank"
        );
    }

    #[test]
    fn the_zone_turns_with_the_bus() {
        // the bus heading east (+x): a car to its south (driver's right) is in the right zone
        let player: PlayerBox = (DVec3::ZERO, 90.0, 6.0, 1.275, 0.0);
        let spot = rise([car(0.0, -3.275, 0.5)], &[player], Zone::default());
        assert!(near(spot.right, 1.5), "{spot:?}");
        let spot = rise([car(0.0, 3.275, 0.5)], &[player], Zone::default());
        assert!(near(spot.left, 1.5));
    }

    #[test]
    fn a_cyclist_at_the_front_corner_is_seen() {
        // 1 m ahead of the front and just outside the right flank: under the A-pillar
        let cyclist = Body::person(DVec3::new(1.6, 7.3, 0.0), DVec2::new(0.0, 4.0));
        let spot = rise([cyclist], &[bus()], Zone::default());
        assert!(spot.front_right.is_some(), "{spot:?}");
        assert_eq!(spot.front_right.unwrap().kind, Kind::Person);
        assert!(
            spot.right.is_none(),
            "ahead of the front is not along the flank"
        );
        // `BSM_Right` warns for the corner too
        assert_eq!(spot.side(true), spot.front_right);
        let v = spot.values();
        assert_eq!((v[2], v[7], v[12], v[14]), (1.0, 4.0, 1.0, 4.0));
        // the front-left corner is the mirror image
        let spot = rise(
            [Body::person(DVec3::new(-1.6, 7.3, 0.0), DVec2::ZERO)],
            &[bus()],
            Zone::default(),
        );
        assert!(spot.front_left.is_some() && spot.front_right.is_none());
    }

    #[test]
    fn a_bus_straight_ahead_is_in_front_not_at_the_corners_or_sides() {
        // the bus in front at a stop, as wide as ours, 1.9 m from our front
        let front = car(0.0, 6.0 + 1.9 + 1.275, 1.275);
        let spot = rise([front], &[bus()], Zone::default());
        assert!(
            spot.front_left.is_none() && spot.front_right.is_none(),
            "{spot:?}"
        );
        assert!(spot.side(false).is_none() && spot.side(true).is_none());
        // a little to the right of our line it is still in front
        let offset = car(0.8, 6.0 + 1.9 + 1.275, 1.275);
        assert!(
            rise([offset], &[bus()], Zone::default())
                .side(true)
                .is_none()
        );
    }

    #[test]
    fn the_sides_of_an_articulated_bus_are_watched_to_its_end() {
        // an 18 m articulated bus going straight: the front section 12 m (its centre at
        // the origin), the rear section 7 m behind it
        let front: PlayerBox = (DVec3::ZERO, 0.0, 6.0, 1.275, 0.0);
        let rear: PlayerBox = (DVec3::new(0.0, -9.5, 0.0), 0.0, 3.5, 1.275, 0.0);
        // a car beside the rear section, 1 m out
        let beside_rear = car(2.775, -10.0, 0.5);
        let spot = rise([beside_rear], &[front, rear], Zone::default());
        assert!(near(spot.right, 1.0), "{spot:?}");
        assert!(
            spot.rear.is_none(),
            "beside the rear section is not behind the bus"
        );
        // the front section alone did not see it beside: it is behind the front section
        let alone = rise([beside_rear], &[front], Zone::default());
        assert!(alone.right.is_none());
        // behind the bus is behind the rear section
        let spot = rise([car(0.0, -16.0, 1.0)], &[front, rear], Zone::default());
        assert!(near(spot.rear, 2.0), "{spot:?}");
    }

    #[test]
    fn objects_and_parked_cars_are_seen_with_what_they_are() {
        let post = Body::square(DVec3::new(-2.0, 2.0, 0.0), 0.1, Kind::Object);
        let parked = Body::square(DVec3::new(3.5, -2.0, 0.0), 1.0, Kind::Parked);
        let spot = rise([post, parked], &[bus()], Zone::default());
        assert_eq!(spot.left.map(|h| h.kind), Some(Kind::Object));
        assert_eq!(spot.right.map(|h| h.kind), Some(Kind::Parked));
        assert!(near(spot.left, 0.625), "{spot:?}");
        // a kerb stone is under the sensors
        let kerb = Body {
            z1: 0.12,
            ..Body::square(DVec3::new(-2.0, 0.0, 0.0), 0.2, Kind::Object)
        };
        assert!(rise([kerb], &[bus()], Zone::default()).clear());
    }

    #[test]
    fn the_variables_a_bus_reads() {
        let spot = BlindSpot {
            right: Some(Hit {
                gap: 1.5,
                kind: Kind::Vehicle,
            }),
            ..BlindSpot::default()
        };
        let v = spot.values();
        assert_eq!(v[..6], [0.0, 0.0, 1.0, 1.5, 0.0, 0.0]);
        assert_eq!(v[7], 1.0, "BSM_Right_Type: a vehicle");
        assert_eq!(BlindSpot::VARIABLES.len(), v.len());
        let ahead = BlindSpot {
            front: Some(Hit {
                gap: 1.0,
                kind: Kind::Person,
            }),
            ahead: Some(AheadHit {
                gap: 50.0,
                kind: Kind::Parked,
                closing: 10.0,
            }),
            ..BlindSpot::default()
        };
        assert_eq!(ahead.values()[15..], [1.0, 1.0, 4.0, 1.0, 50.0, 2.0, 10.0]);
        assert!(!ahead.clear());
        assert!(BlindSpot::default().clear());
    }
}
