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
