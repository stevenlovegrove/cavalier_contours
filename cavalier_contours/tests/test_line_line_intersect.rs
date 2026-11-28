use cavalier_contours::core::{
    math::{LineLineIntr::*, ParallelTest, Vector2, line_line_intr, line_line_intr_opt},
    traits::FuzzyEq,
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6, FRAC_PI_8};

macro_rules! assert_case_eq {
    ($left:expr, $right:expr) => {
        match ($left, $right) {
            (NoIntersect, NoIntersect) => {}
            (
                TrueIntersect {
                    seg1_t: a1,
                    seg2_t: b1,
                },
                TrueIntersect {
                    seg1_t: a2,
                    seg2_t: b2,
                },
            )
            | (
                FalseIntersect {
                    seg1_t: a1,
                    seg2_t: b1,
                },
                FalseIntersect {
                    seg1_t: a2,
                    seg2_t: b2,
                },
            )
            | (
                Overlapping {
                    seg2_t0: a1,
                    seg2_t1: b1,
                },
                Overlapping {
                    seg2_t0: a2,
                    seg2_t1: b2,
                },
            ) if a1.fuzzy_eq(a2) && b1.fuzzy_eq(b2) => {}
            _ => panic!(
                "intersect cases do not match: left: {:?}, right: {:?}",
                $left, $right
            ),
        };
    };
}

const TEST_ROTATION_ANGLES: &[f64] = &[FRAC_PI_8, FRAC_PI_6, FRAC_PI_4, FRAC_PI_3, FRAC_PI_2];

#[test]
fn true_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(-1.0, 1.0);
    let v2 = Vector2::new(1.0, -1.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.5
        }
    );
}

#[test]
fn end_point_start_point_touch_same_direction() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(1.0, 1.0);
    let v2 = Vector2::new(2.0, 2.0);

    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 1.0,
            seg2_t: 0.0
        }
    );

    // flip argument order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 1.0
        }
    );

    // rotate v1->v2 should get same result
    for &angle in TEST_ROTATION_ANGLES {
        let v2 = v2.rotate_about(v1, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            TrueIntersect {
                seg1_t: 1.0,
                seg2_t: 0.0
            }
        );
    }
}

#[test]
fn start_points_touch_opposing_direction() {
    let u1 = Vector2::new(0.0, 0.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(-1.0, -1.0);

    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // flip argument order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // rotate v1->v2 should get same result
    for &angle in TEST_ROTATION_ANGLES {
        let v2 = v2.rotate_about(v1, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            TrueIntersect {
                seg1_t: 0.0,
                seg2_t: 0.0
            }
        );
    }
}

#[test]
fn false_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(-0.5, -0.5);
    let v1 = Vector2::new(-1.0, 1.0);
    let v2 = Vector2::new(1.0, -1.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        FalseIntersect {
            seg1_t: 2.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn no_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 1.0);
    let v2 = Vector2::new(1.0, 2.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn no_intersect_vertical() {
    let u1 = Vector2::new(2.0, 0.0);
    let u2 = Vector2::new(2.0, 1.0);
    let v1 = Vector2::new(-1.0, -1.0);
    let v2 = Vector2::new(-1.0, -2.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn no_intersect_horizontal() {
    let u1 = Vector2::new(-2.0, -1.0);
    let u2 = Vector2::new(2.0, -1.0);
    let v1 = Vector2::new(-1.0, 5.0);
    let v2 = Vector2::new(1.0, 5.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn overlapping_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.5, 0.5);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );
}

#[test]
fn point_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.0, 0.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn point_intersect_vertical() {
    let u1 = Vector2::new(0.0, -1.0);
    let u2 = Vector2::new(0.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.0, 0.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn point_intersect_horizontal() {
    let u1 = Vector2::new(-1.0, 0.0);
    let u2 = Vector2::new(1.0, 0.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.0, 0.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn point_intersect_at_end() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = u1;
    let v2 = u1;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // other end
    let v1 = u2;
    let v2 = u2;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 1.0,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 1.0
        }
    );
}

#[test]
fn entirely_overlapping_same_direction() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = u1;
    let v2 = u2;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );

    // rotate both lines together
    for &angle in TEST_ROTATION_ANGLES {
        let u2 = u2.rotate_about(u1, angle);
        let v2 = v2.rotate_about(v1, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            Overlapping {
                seg2_t0: 0.0,
                seg2_t1: 1.0
            }
        );
    }
}
#[test]
fn entirely_overlapping_opposing_direction() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = u2;
    let v2 = u1;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );

    // rotate both lines together
    for &angle in TEST_ROTATION_ANGLES {
        let u2 = u2.rotate_about(u1, angle);
        let v1 = v1.rotate_about(v2, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            Overlapping {
                seg2_t0: 0.0,
                seg2_t1: 1.0
            }
        );
    }
}

#[test]
fn end_distance_short_segments_at_small_angle() {
    // two segments 0.014 long crossing at their middles at 0.003 radians: their ends are 2.1e-5
    // from each other's line, far more than epsilon, but the perp dot products of their directions
    // (1.96e-4 * sin(0.003)) are within it
    let eps = 1e-6;
    let (c, s) = (0.003_f64.cos(), 0.003_f64.sin());
    let v1 = Vector2::new(-0.007, 0.0);
    let v2 = Vector2::new(0.007, 0.0);
    let u1 = Vector2::new(-0.007 * c, -0.007 * s);
    let u2 = Vector2::new(0.007 * c, 0.007 * s);
    assert!(matches!(
        line_line_intr(v1, v2, u1, u2, eps),
        Overlapping { .. }
    ));
    let result = line_line_intr_opt(v1, v2, u1, u2, eps, ParallelTest::EndDistance);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.5
        }
    );
}

#[test]
fn end_distance_long_segments_nearly_collinear() {
    // two segments 14000 long crossing at their middles at 1e-12 radians: their ends are 7e-9
    // from each other's line, within epsilon, but the perp dot product of their directions
    // (1.96e8 * 1e-12) is not
    let eps = 1e-5;
    let (c, s) = (1e-12_f64.cos(), 1e-12_f64.sin());
    let v1 = Vector2::new(-7000.0, 0.0);
    let v2 = Vector2::new(7000.0, 0.0);
    let u1 = Vector2::new(-7000.0 * c, -7000.0 * s);
    let u2 = Vector2::new(7000.0 * c, 7000.0 * s);
    assert!(matches!(
        line_line_intr(v1, v2, u1, u2, eps),
        TrueIntersect { .. }
    ));
    let result = line_line_intr_opt(v1, v2, u1, u2, eps, ParallelTest::EndDistance);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );
}

#[test]
fn end_distance_agrees_at_unit_scale() {
    // where segments are about unit length both tests give the same results
    let eps = 1e-5;
    let cases = [
        // crossing
        ((-1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (1.0, -1.0)),
        // parallel and apart
        ((0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)),
        // collinear, overlapping by half
        ((0.0, 0.0), (1.0, 0.0), (0.5, 0.0), (1.5, 0.0)),
        // collinear, end to end
        ((0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (2.0, 0.0)),
        // crossing beyond the second segment
        ((0.0, 0.0), (1.0, 1.0), (0.0, 2.0), (0.5, 1.5)),
        // a point on a segment
        ((0.5, 0.0), (0.5, 0.0), (0.0, 0.0), (1.0, 0.0)),
    ];
    for (v1, v2, u1, u2) in cases {
        let (v1, v2) = (Vector2::new(v1.0, v1.1), Vector2::new(v2.0, v2.1));
        let (u1, u2) = (Vector2::new(u1.0, u1.1), Vector2::new(u2.0, u2.1));
        assert_case_eq!(
            line_line_intr_opt(v1, v2, u1, u2, eps, ParallelTest::EndDistance),
            line_line_intr(v1, v2, u1, u2, eps)
        );
    }
}

#[test]
fn end_to_end_touching_just_over_epsilon_apart_on_an_axis() {
    // two collinear segments at 45 degrees lining up end to end, the first's start 1e-5 (as these
    // coordinates are in f64, just more than epsilon) from the second's end on y: they touch at the
    // first's start (seg1_t 0), not at its end a whole segment's length away
    let eps = 1e-5;
    let v1: Vector2<f64> = Vector2::new(141.1262286437627, -212.92475635623728);
    let v2 = Vector2::new(141.38639864376267, -213.1849263562373);
    let u1 = Vector2::new(141.0172886437627, -212.81582635623732);
    let u2 = Vector2::new(141.1262286437627, -212.9247663562373);
    // (where on the other segment they touch, to epsilon in position)
    let (v_length, u_length) = ((v2 - v1).length(), (u2 - u1).length());
    for parallel_test in [ParallelTest::PerpDot, ParallelTest::EndDistance] {
        match line_line_intr_opt(v1, v2, u1, u2, eps, parallel_test) {
            TrueIntersect { seg1_t, seg2_t } => {
                assert_eq!(seg1_t, 0.0, "{parallel_test:?}");
                assert!(
                    ((seg2_t - 1.0) * u_length).abs() < eps,
                    "{parallel_test:?} {seg2_t}"
                );
            }
            r => panic!("{parallel_test:?}: {r:?}"),
        }
        // and the other way round, touching at the first's end
        match line_line_intr_opt(u1, u2, v1, v2, eps, parallel_test) {
            TrueIntersect { seg1_t, seg2_t } => {
                assert_eq!(seg1_t, 1.0, "{parallel_test:?}");
                assert!(
                    (seg2_t * v_length).abs() < eps,
                    "{parallel_test:?} {seg2_t}"
                );
            }
            r => panic!("{parallel_test:?}: {r:?}"),
        }
    }
}
