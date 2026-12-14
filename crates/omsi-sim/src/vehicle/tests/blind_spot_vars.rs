use super::*;
use crate::ai_traffic::ahead::AheadHit;
use crate::ai_traffic::blind_spot::{BlindSpot, Hit};
use crate::ai_traffic::surround::Kind;

/// A bus whose `[varlist]` is `varlist` and whose script does nothing.
fn bus(varlist: &str) -> VehicleInstance {
    crate::timetable_run::tests::script_test_vehicle("{init}\n{end}\n", varlist, "")
}

fn hit(gap: f32, kind: Kind) -> Option<Hit> {
    Some(Hit { gap, kind })
}

#[test]
fn the_traffic_writes_the_blind_spot_into_the_script_variables() {
    let mut b =
        bus("BSM_Left\nBSM_Left_Dist\nBSM_Right\nBSM_Right_Dist\nBSM_Rear\nBSM_Rear_Dist\n");
    let spot = BlindSpot {
        right: hit(2.5, Kind::Vehicle),
        rear: hit(11.0, Kind::Vehicle),
        ..BlindSpot::default()
    };
    assert_eq!(b.apply_blind_spot(spot), 6, "the bus declares six of them");
    assert_eq!(b.var("BSM_Left"), Some(0.0));
    assert_eq!(b.var("BSM_Right"), Some(1.0));
    assert_eq!(b.var("BSM_Right_Dist"), Some(2.5));
    assert_eq!(b.var("BSM_Rear"), Some(1.0));
    assert_eq!(b.var("BSM_Rear_Dist"), Some(11.0));
    // and once the traffic has passed, the variables say so again
    let clear = b.apply_blind_spot(BlindSpot::default());
    assert_eq!(
        (clear, b.var("BSM_Right"), b.var("BSM_Right_Dist")),
        (6, Some(0.0), Some(0.0))
    );
}

#[test]
fn the_front_corners_and_what_is_there_are_written_too() {
    let mut b = bus(
        "BSM_Right\nBSM_Right_Type\nBSM_FrontRight\nBSM_FrontRight_Dist\n\
         BSM_FrontRight_Type\n",
    );
    let spot = BlindSpot {
        front_right: hit(0.8, Kind::Person),
        ..BlindSpot::default()
    };
    assert_eq!(b.apply_blind_spot(spot), 5);
    assert_eq!(
        b.var("BSM_Right"),
        Some(1.0),
        "a side counts its front corner too"
    );
    assert_eq!(b.var("BSM_Right_Type"), Some(4.0));
    assert_eq!(b.var("BSM_FrontRight"), Some(1.0));
    assert_eq!(b.var("BSM_FrontRight_Dist"), Some(0.8));
    assert_eq!(b.var("BSM_FrontRight_Type"), Some(4.0));
}

#[test]
fn a_bus_that_declares_none_of_the_variables_is_untouched() {
    // an OMSI 2 add-on written before this existed: nothing to set, nothing added
    let mut b = bus("elec_busbar_main\ndoorfront\n");
    let before = b.var_index().len();
    assert!(!b.declares_any(&BlindSpot::VARIABLES));
    let spot = BlindSpot {
        left: hit(1.0, Kind::Vehicle),
        right: hit(1.0, Kind::Object),
        rear: hit(1.0, Kind::Parked),
        front: hit(1.0, Kind::Person),
        ahead: Some(AheadHit {
            gap: 10.0,
            kind: Kind::Vehicle,
            closing: 5.0,
        }),
        ..BlindSpot::default()
    };
    assert_eq!(b.apply_blind_spot(spot), 0);
    assert_eq!(
        b.var_index().len(),
        before,
        "no variable was added to the bus"
    );
    assert_eq!(b.var("BSM_Left"), None);
    assert_eq!(b.var("BSM_Ahead"), None);
    assert_eq!(
        b.var("elec_busbar_main"),
        Some(0.0),
        "its own variables are as they were"
    );
}

#[test]
fn a_bus_may_declare_only_some_of_them() {
    // a dashboard lamp for the right side only
    let mut b = bus("BSM_Right\n");
    assert!(b.declares_any(&BlindSpot::VARIABLES));
    let spot = BlindSpot {
        left: hit(1.0, Kind::Vehicle),
        right: hit(0.5, Kind::Vehicle),
        ..BlindSpot::default()
    };
    assert_eq!(b.apply_blind_spot(spot), 1);
    assert_eq!(b.var("BSM_Right"), Some(1.0));
    assert_eq!(b.var("BSM_Left"), None);
}

#[test]
fn what_is_in_front_and_ahead_is_written_too() {
    let mut b = bus("BSM_Front
BSM_Front_Dist
BSM_Front_Type
BSM_Ahead
BSM_Ahead_Dist
         BSM_Ahead_Type
BSM_Ahead_RelSpeed
");
    // somebody 1 m in front, and a parked car 10 m ahead of a bus doing 10 m/s
    let spot = BlindSpot {
        front: hit(1.0, Kind::Person),
        ahead: Some(AheadHit {
            gap: 10.0,
            kind: Kind::Parked,
            closing: 10.0,
        }),
        ..BlindSpot::default()
    };
    assert_eq!(b.apply_blind_spot(spot), 7);
    assert_eq!(b.var("BSM_Front"), Some(1.0));
    assert_eq!(b.var("BSM_Front_Dist"), Some(1.0));
    assert_eq!(b.var("BSM_Front_Type"), Some(4.0));
    assert_eq!(b.var("BSM_Ahead"), Some(1.0));
    assert_eq!(b.var("BSM_Ahead_Dist"), Some(10.0));
    assert_eq!(b.var("BSM_Ahead_Type"), Some(2.0));
    assert_eq!(b.var("BSM_Ahead_RelSpeed"), Some(10.0));
    // the way clear again
    b.apply_blind_spot(BlindSpot::default());
    assert_eq!(
        (
            b.var("BSM_Front"),
            b.var("BSM_Ahead"),
            b.var("BSM_Ahead_Dist")
        ),
        (Some(0.0), Some(0.0), Some(0.0))
    );
}
