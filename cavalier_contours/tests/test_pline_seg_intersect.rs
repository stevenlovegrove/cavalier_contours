use cavalier_contours::{
    core::math::{Vector2, bulge_from_angle},
    polyline::{PlineSegIntr::*, PlineVertex, pline_seg_intr},
};
use std::f64::consts::FRAC_PI_2;

macro_rules! assert_case_eq {
    ($left:expr, $right:expr) => {
        match ($left, $right) {
            (NoIntersect, NoIntersect) => {}
            (TangentIntersect { point: a1 }, TangentIntersect { point: a2 })
            | (OneIntersect { point: a1 }, OneIntersect { point: a2 })
                if a1.fuzzy_eq(a2) => {}
            (
                TwoIntersects {
                    point1: a1,
                    point2: b1,
                },
                TwoIntersects {
                    point1: a2,
                    point2: b2,
                },
            )
            | (
                OverlappingLines {
                    point1: a1,
                    point2: b1,
                },
                OverlappingLines {
                    point1: a2,
                    point2: b2,
                },
            )
            | (
                OverlappingArcs {
                    point1: a1,
                    point2: b1,
                },
                OverlappingArcs {
                    point1: a2,
                    point2: b2,
                },
            ) if a1.fuzzy_eq(a2) && b1.fuzzy_eq(b2) => {}
            _ => panic!(
                "intersect cases do not match: left: {:?}, right: {:?}",
                $left, $right
            ),
        };
    };
}

fn arc_segment(
    center: Vector2<f64>,
    radius: f64,
    start_angle: f64,
    sweep: f64,
) -> (PlineVertex<f64>, PlineVertex<f64>) {
    let point_at_angle = |angle: f64| {
        let (sin, cos) = angle.sin_cos();
        center + Vector2::new(radius * cos, radius * sin)
    };
    (
        PlineVertex::from_vector2(point_at_angle(start_angle), (sweep / 4.0).tan()),
        PlineVertex::from_vector2(point_at_angle(start_angle + sweep), 0.0),
    )
}

#[test]
fn line_arc_intersect_sticks_to_fuzzy_circle_endpoint() {
    let epsilon = 1e-5;
    let line_start = PlineVertex::new(0.0, -1.0 - 0.5 * epsilon, 0.0);
    let line_end = PlineVertex::new(0.0, -2.0, 0.0);
    let (arc_start, arc_end) = arc_segment(
        Vector2::new(0.0, 0.0),
        1.0,
        std::f64::consts::PI,
        std::f64::consts::PI,
    );

    assert_case_eq!(
        pline_seg_intr(line_start, line_end, arc_start, arc_end, epsilon),
        OneIntersect {
            point: line_start.pos()
        }
    );
}

#[test]
fn overlapping_arcs_handle_angle_wrap_at_different_scales() {
    for scale in [0.001, 1.0, 1e9] {
        let center = Vector2::new(2.5 * scale, -3.25 * scale);
        let arc1 = arc_segment(center, scale, 6.0, 0.8);
        let arc2 = arc_segment(center, scale, 0.1, 0.8);
        assert_case_eq!(
            pline_seg_intr(arc1.0, arc1.1, arc2.0, arc2.1, 1e-5 * scale,),
            OverlappingArcs {
                point1: arc2.0.pos(),
                point2: arc1.1.pos()
            }
        );
    }
}

#[test]
fn overlapping_arc_endpoint_touch_uses_position_tolerance() {
    for scale in [0.001, 1.0, 1000.0] {
        let epsilon = 1e-5 * scale;
        let center = Vector2::new(0.0, 0.0);
        let arc1 = arc_segment(center, scale, 0.0, 0.5);

        let within_tolerance = arc_segment(center, scale, 0.5 + 0.5 * epsilon / scale, 0.5);
        assert_case_eq!(
            pline_seg_intr(
                arc1.0,
                arc1.1,
                within_tolerance.0,
                within_tolerance.1,
                epsilon,
            ),
            OneIntersect {
                point: within_tolerance.0.pos()
            }
        );

        let outside_tolerance = arc_segment(center, scale, 0.5 + 2.0 * epsilon / scale, 0.5);
        assert_case_eq!(
            pline_seg_intr(
                arc1.0,
                arc1.1,
                outside_tolerance.0,
                outside_tolerance.1,
                epsilon,
            ),
            NoIntersect::<f64>
        );
    }
}

#[test]
fn arc_line_no_intersect() {
    let v1 = PlineVertex::new(0.0, 0.0, 1.0);
    let v2 = PlineVertex::new(2.0, 0.0, 0.0);
    let u1 = PlineVertex::new(0.0, 1.0, 0.0);
    let u2 = PlineVertex::new(2.0, 3.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn line_arc_no_intersect() {
    let v1 = PlineVertex::new(0.0, 1.0, 0.0);
    let v2 = PlineVertex::new(2.0, 3.0, 0.0);
    let u1 = PlineVertex::new(0.0, 0.0, 1.0);
    let u2 = PlineVertex::new(2.0, 0.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn overlapping_lines() {
    let v1 = PlineVertex::new(3.0, 3.0, 0.0);
    let v2 = PlineVertex::new(1.0, 1.0, 0.0);
    let u1 = PlineVertex::new(1.0, 1.0, 0.0);
    let u2 = PlineVertex::new(2.0, 2.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingLines {
            point1: Vector2::new(1.0, 1.0),
            point2: Vector2::new(2.0, 2.0)
        }
    );
}

#[test]
fn overlapping_lines_reverse_dir() {
    let v1 = PlineVertex::new(1.0, 1.0, 0.0);
    let v2 = PlineVertex::new(3.0, 3.0, 0.0);
    let u1 = PlineVertex::new(2.0, 2.0, 0.0);
    let u2 = PlineVertex::new(1.0, 1.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingLines {
            point1: Vector2::new(2.0, 2.0),
            point2: Vector2::new(1.0, 1.0)
        }
    );
}

#[test]
fn overlapping_same_arcs() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 3.0, 0.0);
    let u1 = PlineVertex::new(1.0, 1.0, 1.0);
    let u2 = PlineVertex::new(3.0, 3.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(1.0, 1.0),
            point2: Vector2::new(3.0, 3.0)
        }
    );
}

#[test]
fn overlapping_same_arcs_reverse_dir() {
    let v1 = PlineVertex::new(3.0, 3.0, -1.0);
    let v2 = PlineVertex::new(1.0, 1.0, 0.0);
    let u1 = PlineVertex::new(1.0, 1.0, 1.0);
    let u2 = PlineVertex::new(3.0, 3.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(1.0, 1.0),
            point2: Vector2::new(3.0, 3.0)
        }
    );
}

#[test]
fn arc_arc_end_points_touch() {
    let v1 = PlineVertex::new(3.0, 3.0, 1.0);
    let v2 = PlineVertex::new(1.0, 1.0, 0.0);
    let u1 = PlineVertex::new(1.0, 1.0, 1.0);
    let u2 = PlineVertex::new(3.0, 3.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TwoIntersects {
            point1: Vector2::new(1.0, 1.0),
            point2: Vector2::new(3.0, 3.0)
        }
    );
}

#[test]
fn arc_arc_end_points_touch_reverse_dir() {
    let v1 = PlineVertex::new(1.0, 1.0, -1.0);
    let v2 = PlineVertex::new(3.0, 3.0, 0.0);
    let u1 = PlineVertex::new(1.0, 1.0, 1.0);
    let u2 = PlineVertex::new(3.0, 3.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TwoIntersects {
            point1: Vector2::new(1.0, 1.0),
            point2: Vector2::new(3.0, 3.0)
        }
    );

    // reverse parameter order should yield the same result
    let result = pline_seg_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TwoIntersects {
            point1: Vector2::new(1.0, 1.0),
            point2: Vector2::new(3.0, 3.0)
        }
    );

    // changing direction of arc2 should yield the same result BUT point1/point2 ordered according to
    // second segment direction
    let u1 = PlineVertex::new(3.0, 3.0, -1.0);
    let u2 = PlineVertex::new(1.0, 1.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TwoIntersects {
            point1: Vector2::new(3.0, 3.0),
            point2: Vector2::new(1.0, 1.0)
        }
    );
}

#[test]
fn arc2_within_arc1_overlapping() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let bulge = bulge_from_angle(FRAC_PI_2);
    let u1 = PlineVertex::new(2.0, 0.0, bulge);
    let u2 = PlineVertex::new(3.0, 1.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(2.0, 0.0),
            point2: Vector2::new(3.0, 1.0)
        }
    );
}

#[test]
fn arc1_within_arc2_overlapping() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let bulge = bulge_from_angle(FRAC_PI_2);
    let u1 = PlineVertex::new(2.0, 0.0, bulge);
    let u2 = PlineVertex::new(3.0, 1.0, 0.0);
    let result = pline_seg_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(2.0, 0.0),
            point2: Vector2::new(3.0, 1.0)
        }
    );
}

#[test]
fn arc2_within_arc1_overlapping_reverse_dir() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let bulge = bulge_from_angle(FRAC_PI_2);
    let u1 = PlineVertex::new(3.0, 1.0, -bulge);
    let u2 = PlineVertex::new(2.0, 0.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(3.0, 1.0),
            point2: Vector2::new(2.0, 0.0)
        }
    );
}

#[test]
fn arc1_within_arc2_overlapping_reverse_dir() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let bulge = bulge_from_angle(FRAC_PI_2);
    let u1 = PlineVertex::new(3.0, 1.0, -bulge);
    let u2 = PlineVertex::new(2.0, 0.0, 0.0);
    let result = pline_seg_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(2.0, 0.0),
            point2: Vector2::new(3.0, 1.0)
        }
    );
}

#[test]
fn arc_arc_partial_overlap() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let u1 = PlineVertex::new(2.0, 0.0, 1.0);
    let u2 = PlineVertex::new(2.0, 2.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(2.0, 0.0),
            point2: Vector2::new(3.0, 1.0)
        }
    );
}

#[test]
fn arc_arc_partial_overlap_flipped() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let u1 = PlineVertex::new(2.0, 0.0, 1.0);
    let u2 = PlineVertex::new(2.0, 2.0, 0.0);
    let result = pline_seg_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(2.0, 0.0),
            point2: Vector2::new(3.0, 1.0)
        }
    );
}

#[test]
fn arc_arc_partial_overlap_arc2_reverse_dir() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let u1 = PlineVertex::new(2.0, 2.0, -1.0);
    let u2 = PlineVertex::new(2.0, 0.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(3.0, 1.0),
            point2: Vector2::new(2.0, 0.0)
        }
    );
}

#[test]
fn arc_arc_partial_overlap_arc2_reverse_dir_flipped() {
    let v1 = PlineVertex::new(1.0, 1.0, 1.0);
    let v2 = PlineVertex::new(3.0, 1.0, 0.0);

    let u1 = PlineVertex::new(2.0, 2.0, -1.0);
    let u2 = PlineVertex::new(2.0, 0.0, 0.0);
    let result = pline_seg_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(2.0, 0.0),
            point2: Vector2::new(3.0, 1.0)
        }
    );
}

#[test]
fn arc_arc_partial_overlap_arc1_reverse_dir() {
    let v1 = PlineVertex::new(3.0, 1.0, -1.0);
    let v2 = PlineVertex::new(1.0, 1.0, 0.0);

    let u1 = PlineVertex::new(2.0, 0.0, 1.0);
    let u2 = PlineVertex::new(2.0, 2.0, 0.0);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(2.0, 0.0),
            point2: Vector2::new(3.0, 1.0)
        }
    );
}

#[test]
fn arc_arc_partial_overlap_arc1_reverse_dir_flipped() {
    let v1 = PlineVertex::new(3.0, 1.0, -1.0);
    let v2 = PlineVertex::new(1.0, 1.0, 0.0);

    let u1 = PlineVertex::new(2.0, 0.0, 1.0);
    let u2 = PlineVertex::new(2.0, 2.0, 0.0);
    let result = pline_seg_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        OverlappingArcs {
            point1: Vector2::new(3.0, 1.0),
            point2: Vector2::new(2.0, 0.0)
        }
    );
}

#[test]
fn arc_arc_opposite_direction_touch_at_ends_bug() {
    // This test case reproduces the bug where arcs have the same radius and center but opposite
    // directions and only touch at the end points.
    // The bug was that when same_direction_arcs = false, the code would return u1.pos()
    // as the intersection point, but after direction adjustment, u1.pos() is actually
    // the END of arc2, not the start. The actual intersection should be at u2.pos().
    //
    // Original issue that found it: https://github.com/jbuckmccready/cavalier_contours/issues/42

    // Arc1
    let v1 = PlineVertex::new(-189.0, -196.91384910249, 0.553407781718062);
    let v2 = PlineVertex::new(-170.999999999999, -225.631646989572, -0.553407781718061);

    // Arc2
    let u1 = PlineVertex::new(-153.0, -196.91384910249, -0.553407781718061);
    let u2 = PlineVertex::new(-171.0, -225.631646989571, -0.553407781718061);

    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);

    // The arcs should intersect at u2.pos() (where arc1 and arc2 ends),
    // NOT at u1.pos() (which is ~34 units away from the actual intersection)
    assert_case_eq!(
        result,
        OneIntersect {
            point: Vector2::new(-171.0, -225.631646989571) // u2.pos()
        }
    );

    // reverse parameter order should yield the same result
    let result = pline_seg_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        OneIntersect {
            point: Vector2::new(-171.0, -225.631646989571) // u2.pos()
        }
    );

    // changing direction of arc2 should yield the same result
    let u1 = PlineVertex::new(-171.0, -225.631646989571, 0.553407781718062);
    let u2 = PlineVertex::new(-153.0, -196.91384910249, -0.553407781718061);
    let result = pline_seg_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        OneIntersect {
            point: Vector2::new(-171.0, -225.631646989571)
        }
    );
}

#[test]
fn chord_with_ends_just_inside_arc_touches_it_at_its_ends() {
    // A chord of a unit circle a fortieth of a turn long, its ends 2e-6 inside the circle: each end is within epsilon
    // (1e-5) of the arc, but the chord's line crosses the circle 2.5e-5 beyond each end (a shallow angle), farther than
    // epsilon. The ends are the intersects, as they are where a crossing is found on the segment.
    let (center, radius) = (Vector2::new(3.0, -2.0), 1.0);
    let (a1, a2) = arc_segment(center, radius, -FRAC_PI_2, std::f64::consts::PI);
    let half = std::f64::consts::PI / 40.0;
    let at = |r: f64, angle: f64| center + Vector2::new(r * angle.cos(), r * angle.sin());
    let inside = radius - 2e-6;
    let (p0, p1) = (at(inside, -half), at(inside, half));
    let (l1, l2) = (
        PlineVertex::new(p0.x, p0.y, 0.0),
        PlineVertex::new(p1.x, p1.y, 0.0),
    );
    let result = pline_seg_intr(l1, l2, a1, a2, 1e-5);
    assert_case_eq!(
        result,
        TwoIntersects {
            point1: p0,
            point2: p1
        }
    );
    // (Line second: points ordered along it.)
    let result = pline_seg_intr(a1, a2, l1, l2, 1e-5);
    assert_case_eq!(
        result,
        TwoIntersects {
            point1: p0,
            point2: p1
        }
    );
    // (One end only within epsilon of the arc: that end.)
    let far = at(0.9, half);
    let result = pline_seg_intr(l1, PlineVertex::new(far.x, far.y, 0.0), a1, a2, 1e-5);
    assert_case_eq!(result, OneIntersect { point: p0 });
    // (Ends more than epsilon inside: none.)
    let (q0, q1) = (at(radius - 2e-5, -half), at(radius - 2e-5, half));
    let result = pline_seg_intr(
        PlineVertex::new(q0.x, q0.y, 0.0),
        PlineVertex::new(q1.x, q1.y, 0.0),
        a1,
        a2,
        1e-5,
    );
    assert!(matches!(result, NoIntersect), "{result:?}");
}

#[test]
fn arcs_of_near_copies_cross_past_an_end_on_the_other_and_properly() {
    // Two circles nearly one (radii 0.2211 and 0.221063, centers 4.2e-5 apart) meet at two points: one at the bottom,
    // where they touch at a shallow angle, and one properly, a third of the way round. The first arc begins 6e-6 past
    // the bottom meeting point (outside its sweep at epsilon 1e-7), its start on the second arc; both arcs run on to the
    // right. Its start stands for the bottom meeting point; the proper crossing is an intersect as well.
    let (c1, r1) = (Vector2::new(0.0, 0.0), 0.2211_f64);
    let (c2, r2) = (Vector2::new(2e-5, -3.7e-5), 0.221063_f64);
    // (The circles' meeting points.)
    let cv = c2 - c1;
    let d = cv.length();
    let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
    let h = (r1 * r1 - a * a).sqrt();
    let mid = c1 + cv.scale(a / d);
    let (m1, m2) = (
        Vector2::new(mid.x + h * cv.y / d, mid.y - h * cv.x / d),
        Vector2::new(mid.x - h * cv.y / d, mid.y + h * cv.x / d),
    );
    let (bottom, proper) = if m1.y < m2.y { (m1, m2) } else { (m2, m1) };
    let start1 = (bottom.y - c1.y).atan2(bottom.x - c1.x) + 6e-6 / r1;
    let (v1, v2) = arc_segment(c1, r1, start1, -start1);
    let start2 = -FRAC_PI_2 - 1e-3;
    let (u1, u2) = arc_segment(c2, r2, start2, -start2);
    for eps in [1e-5, 1e-7] {
        for (first, second) in [((v1, v2), (u1, u2)), ((u1, u2), (v1, v2))] {
            let result = pline_seg_intr(first.0, first.1, second.0, second.1, eps);
            let points = match result {
                TwoIntersects { point1, point2 } => vec![point1, point2],
                other => panic!("at {eps}: {other:?}"),
            };
            assert!(
                points.iter().any(|p| (*p - proper).length() < eps),
                "at {eps}: {points:?}, the crossing {proper:?}"
            );
            assert!(
                points.iter().any(|p| (*p - bottom).length() < 1e-5),
                "at {eps}: {points:?}, the touch {bottom:?}"
            );
        }
    }
}

#[test]
fn line_from_just_inside_an_arc_across_it_touches_and_crosses() {
    // A segment from a point 2e-6 inside a unit circle, at a hundredth of a radian to its tangent there, across to the
    // circle's far side 0.02 away: its line meets the circle 2e-4 behind its start (off the segment) and crosses it
    // again on it. Its start, within epsilon of the arc, stands for the meeting point behind it; the crossing ahead is
    // an intersect as well.
    let (center, radius) = (Vector2::new(3.0, -2.0), 1.0_f64);
    let (a1, a2) = arc_segment(center, radius, -FRAC_PI_2, std::f64::consts::PI);
    let at = |r: f64, angle: f64| center + Vector2::new(r * angle.cos(), r * angle.sin());
    let p0 = at(radius - 2e-6, -0.5);
    // (Inward of the tangent (anticlockwise, along the arc) by a hundredth of a radian.)
    let (t, n) = (
        Vector2::new(0.5_f64.sin(), 0.5_f64.cos()),
        Vector2::new(-(-0.5_f64).cos(), -(-0.5_f64).sin()),
    );
    let dir = t.scale(0.01_f64.cos()) + n.scale(0.01_f64.sin());
    let p1 = p0 + dir.scale(0.03);
    // (Where the line crosses the circle ahead: the root of |p0 + s dir - center| = radius.)
    let q = p0 - center;
    let (b, c) = (q.dot(dir), q.dot(q) - radius * radius);
    let ahead = p0 + dir.scale(-b + (b * b - c).sqrt());
    let (l1, l2) = (
        PlineVertex::new(p0.x, p0.y, 0.0),
        PlineVertex::new(p1.x, p1.y, 0.0),
    );
    for (first, second) in [((l1, l2), (a1, a2)), ((a1, a2), (l1, l2))] {
        let result = pline_seg_intr(first.0, first.1, second.0, second.1, 1e-5);
        let points = match result {
            TwoIntersects { point1, point2 } => vec![point1, point2],
            other => panic!("{other:?}"),
        };
        assert!(
            points.iter().any(|p| (*p - ahead).length() < 1e-9),
            "{points:?}, the crossing {ahead:?}"
        );
        assert!(
            points.iter().any(|p| *p == p0),
            "{points:?}, the start {p0:?}"
        );
    }
}
