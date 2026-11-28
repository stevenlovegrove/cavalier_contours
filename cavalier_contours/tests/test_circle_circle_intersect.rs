use cavalier_contours::core::math::{CircleCircleIntr::*, Vector2, circle_circle_intr};

macro_rules! assert_case_eq {
    ($left:expr, $right:expr) => {
        match ($left, $right) {
            (NoIntersect, NoIntersect) => {}
            (TangentIntersect { point: a1 }, TangentIntersect { point: a2 }) if a1.fuzzy_eq(a2) => {
            }
            (
                TwoIntersects {
                    point1: a1,
                    point2: b1,
                },
                TwoIntersects {
                    point1: a2,
                    point2: b2,
                },
            ) if a1.fuzzy_eq(a2) && b1.fuzzy_eq(b2) => {}
            (Overlapping, Overlapping) => (),
            _ => panic!(
                "intersect cases do not match: left: {:?}, right: {:?}",
                $left, $right
            ),
        };
    };
}

#[test]
fn no_intersect_outside() {
    let r1 = 1.0;
    let c1 = Vector2::new(-1.0, -1.0);
    let r2 = 0.5;
    let c2 = Vector2::new(0.0, 5.0);
    let result = circle_circle_intr(r1, c1, r2, c2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn no_intersect_inside() {
    let r1 = 5.0;
    let c1 = Vector2::new(-1.0, -1.0);
    let r2 = 0.5;
    let c2 = Vector2::new(1.0, 1.0);
    let result = circle_circle_intr(r1, c1, r2, c2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn tangent_intersect_outside() {
    let r1 = 1.0;
    let c1 = Vector2::new(-1.0, 1.0);
    let r2 = 0.5;
    let c2 = Vector2::new(0.5, 1.0);
    let result = circle_circle_intr(r1, c1, r2, c2, 1e-5);
    assert_case_eq!(
        result,
        TangentIntersect {
            point: Vector2::new(0.0, 1.0)
        }
    );
}

#[test]
fn tangent_intersect_inside() {
    let r1 = 3.0;
    let c1 = Vector2::new(0.0, 1.0);
    let r2 = 4.0;
    let c2 = Vector2::new(0.0, 0.0);
    let result = circle_circle_intr(r1, c1, r2, c2, 1e-5);
    assert_case_eq!(
        result,
        TangentIntersect {
            point: Vector2::new(0.0, 4.0)
        }
    );
}

#[test]
fn two_intersects() {
    let r1 = 3.0;
    let c1 = Vector2::new(0.0, 1.0);
    let r2 = 4.0;
    let c2 = Vector2::new(5.0, 5.0);
    let result = circle_circle_intr(r1, c1, r2, c2, 1e-5);
    let expected_point1 = Vector2::new(2.945782625365772, 1.567771718292785);
    let expected_point2 = Vector2::new(1.2005588380488623, 3.749301452438922);
    assert_case_eq!(
        result,
        TwoIntersects {
            point1: expected_point1,
            point2: expected_point2
        }
    );
}

#[test]
fn overlapping() {
    let r1 = 1.0;
    let c1 = Vector2::new(-1.0, 1.0);
    let r2 = r1;
    let c2 = c1;
    let result = circle_circle_intr(r1, c1, r2, c2, 1e-5);
    assert_case_eq!(result, Overlapping::<f64>);
}

#[test]
fn nearly_one_circle_crossing_where_their_centers_are_little_more_apart_than_their_radii_differ() {
    // circles of nearly one radius, their centers 2.05e-5 apart and their radii 1.06e-5 apart, at
    // epsilon 1e-5: they cross at two points far apart (a good part of the radius either side of
    // the line of centers), and are apart only where more than epsilon apart (one within the other
    // as circles outside each other), a tangent within epsilon of touching
    let (r1, r2) = (0.2806435f64, 0.2806329f64);
    let c1 = Vector2::new(100.0, -60.0);
    let c2 = Vector2::new(100.0 - 3.8e-6, -60.0 + 2.0112e-5);
    let TwoIntersects { point1, point2 } = circle_circle_intr(r1, c1, r2, c2, 1e-5) else {
        panic!("expected two intersects");
    };
    for p in [point1, point2] {
        assert!(((p - c1).length() - r1).abs() < 1e-12, "{p:?}");
        assert!(((p - c2).length() - r2).abs() < 1e-12, "{p:?}");
    }
    assert!((point1 - point2).length() > 0.3, "{point1:?} {point2:?}");
    // one within the other (radii 5e-5 apart), less than epsilon from touching: a tangent; more
    // than epsilon: apart
    let r3 = r1 - 5e-5;
    let near = Vector2::new(100.0, -60.0 + 5e-5 - 5e-6);
    assert!(matches!(
        circle_circle_intr(r1, c1, r3, near, 1e-5),
        TangentIntersect { .. }
    ));
    let far = Vector2::new(100.0, -60.0 + 5e-5 - 2e-5);
    assert!(matches!(
        circle_circle_intr(r1, c1, r3, far, 1e-5),
        NoIntersect
    ));
}

#[test]
fn a_tangent_within_epsilon_of_touching_is_on_both_circles() {
    // one circle within another, its radius 1.8e-5 less and its center 1.3e-5 off the other's, at
    // epsilon 1e-5: within epsilon of touching from within, crossing nowhere. The tangent point is
    // where they come closest, within epsilon of each (it was 0.04 off both, beyond the circles on
    // the line of centers); and the same, either way round
    let (r1, r2) = (0.09799911612929593f64, 0.09798068158096385f64);
    let c1 = Vector2::new(160.45083587813934, -74.79075592989169);
    let c2 = Vector2::new(160.450835923733, -74.79076893625877);
    let on_both = |p: Vector2<f64>| {
        assert!(((p - c1).length() - r1).abs() < 1e-5, "{p:?}");
        assert!(((p - c2).length() - r2).abs() < 1e-5, "{p:?}");
    };
    let TangentIntersect { point } = circle_circle_intr(r1, c1, r2, c2, 1e-5) else {
        panic!("expected a tangent");
    };
    on_both(point);
    let TangentIntersect { point: back } = circle_circle_intr(r2, c2, r1, c1, 1e-5) else {
        panic!("expected a tangent");
    };
    on_both(back);
    assert!((point - back).length() < 1e-12, "{point:?} {back:?}");
    // and outside each other, within epsilon of touching
    let (c3, r3) = (Vector2::new(1.0 + 2.0 + 5e-6, 0.0), 2.0);
    let TangentIntersect { point } = circle_circle_intr(1.0, Vector2::new(0.0, 0.0), r3, c3, 1e-5)
    else {
        panic!("expected a tangent");
    };
    assert!(
        (point - Vector2::new(1.0 + 2.5e-6, 0.0)).length() < 1e-12,
        "{point:?}"
    );
}

#[test]
fn circles_are_one_only_where_within_epsilon_all_round() {
    // two circles are one (overlapping) where they are within epsilon of each other all round:
    // their centers' distance and their radii's difference together within it. Centers 8e-6
    // apart and radii 8e-6 apart, at epsilon 1e-5, are 1.6e-5 apart at their farthest: not one,
    // and where they cross is on both; half as far apart, they are one
    let eps = 1e-5;
    let (r1, c1) = (0.25f64, Vector2::new(150.0, -80.0));
    let near =
        |d: f64, dr: f64| circle_circle_intr(r1, c1, r1 + dr, Vector2::new(150.0 + d, -80.0), eps);
    assert!(matches!(near(4e-6, 4e-6), Overlapping));
    let on_both = |p: Vector2<f64>, dr: f64, d: f64| {
        let c2 = Vector2::new(150.0 + d, -80.0);
        ((p - c1).length() - r1).abs() < eps && ((p - c2).length() - (r1 + dr)).abs() < eps
    };
    match near(8e-6, 8e-6) {
        TwoIntersects { point1, point2 } => {
            assert!(
                on_both(point1, 8e-6, 8e-6) && on_both(point2, 8e-6, 8e-6),
                "{point1:?} {point2:?}"
            )
        }
        TangentIntersect { point } => assert!(on_both(point, 8e-6, 8e-6), "{point:?}"),
        other => panic!("{other:?}"),
    }
    // one radius, centers 8e-6 apart: within it all round, one; 1.2e-5 apart, they cross, on both
    assert!(matches!(near(8e-6, 0.0), Overlapping));
    match near(1.2e-5, 0.0) {
        TwoIntersects { point1, point2 } => {
            assert!(
                on_both(point1, 0.0, 1.2e-5) && on_both(point2, 0.0, 1.2e-5),
                "{point1:?} {point2:?}"
            )
        }
        other => panic!("{other:?}"),
    }
}

// KNOWN, not mended: where two circles lie within epsilon of each other along a stretch (nearly one
// circle, crossing at a very shallow angle), an arc's end within epsilon of the other arc there is
// taken by the arc-arc intersect in place of a crossing, however far along the stretch the crossing
// is, and the crossing is lost (an oblong less a via on its end, their circles 2e-5 apart, came out
// the oblong whole). Keeping both breaks the case of two circles within epsilon all round, where the
// substitution is right; choosing by whether the circles are within epsilon between the end and the
// crossing keeps both cases' tests but loses the crossing along such a stretch again. The library's
// model (crossing points, or overlaps of one circle) has no consistent answer for a stretch within
// epsilon: the proper fix is a new overlap case, a stretch of two circles within epsilon taken as
// overlapping, its ends the intersects.
