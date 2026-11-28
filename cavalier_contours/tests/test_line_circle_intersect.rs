use cavalier_contours::core::{
    math::{LineCircleIntr::*, Vector2, line_circle_intr},
    traits::FuzzyEq,
};

macro_rules! assert_case_eq {
    ($left:expr, $right:expr) => {
        match ($left, $right) {
            (NoIntersect, NoIntersect) => {}
            (TangentIntersect { t0: a1 }, TangentIntersect { t0: a2 }) if a1.fuzzy_eq(a2) => {}
            (TwoIntersects { t0: a1, t1: b1 }, TwoIntersects { t0: a2, t1: b2 })
                if a1.fuzzy_eq(a2) && b1.fuzzy_eq(b2) => {}
            _ => panic!(
                "intersect cases do not match: left: {:?}, right: {:?}",
                $left, $right
            ),
        };
    };
}

#[test]
fn no_intersect() {
    let p0 = Vector2::new(-1.0, -1.0);
    let p1 = Vector2::new(1.0, 1.0);
    let circle_center = Vector2::new(0.0, 5.0);
    let radius = 0.5;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn no_intersect_vertical() {
    let p0 = Vector2::new(0.0, -1.0);
    let p1 = Vector2::new(0.0, 1.0);
    let circle_center = Vector2::new(2.0, 0.0);
    let radius = 0.5;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn no_intersect_horizontal() {
    let p0 = Vector2::new(1.0, 1.0);
    let p1 = Vector2::new(3.0, 1.0);
    let circle_center = Vector2::new(2.0, -2.0);
    let radius = 0.5;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn two_intersects_true() {
    let p0 = Vector2::new(-1.0, -1.0);
    let p1 = Vector2::new(1.0, 1.0);
    // placing edge of circle at (0, 0)
    let radius = 0.5f64;
    let offset = (radius * radius / 2.0).sqrt();
    let circle_center = Vector2::new(offset, offset);
    let expected_t1_intr_point_x = 2.0 * offset;
    let expected_t1 = (expected_t1_intr_point_x - p0.x) / (p1.x - p0.x);
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(
        result,
        TwoIntersects {
            t0: 0.5,
            t1: expected_t1
        }
    );
}

#[test]
fn two_intersects_seg_inside_vertical() {
    let p0 = Vector2::new(0.0, -1.0);
    let p1 = Vector2::new(0.0, 1.0);
    let circle_center = Vector2::new(0.0, 0.0);
    let radius = 1.0;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, TwoIntersects { t0: 0.0, t1: 1.0 });
}

#[test]
fn two_intersects_seg_inside_horizontal() {
    let p0 = Vector2::new(-1.0, 0.0);
    let p1 = Vector2::new(1.0, 0.0);
    let circle_center = Vector2::new(0.0, 0.0);
    let radius = 1.0;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, TwoIntersects { t0: 0.0, t1: 1.0 });
}

#[test]
fn two_intersects_seg_touching() {
    let p0 = Vector2::new(0.0, -1.0);
    let p1 = Vector2::new(0.0, 1.0);
    let circle_center = Vector2::new(0.0, 0.0);
    let radius = 1.0;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, TwoIntersects { t0: 0.0, t1: 1.0 });
}

#[test]
fn tangent_intersect_vertical() {
    let p0 = Vector2::new(0.0, -1.0);
    let p1 = Vector2::new(0.0, 1.0);
    let circle_center = Vector2::new(1.0, 0.0);
    let radius = 1.0;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, TangentIntersect { t0: 0.5 });
}

#[test]
fn tangent_intersect_horizontal() {
    let p0 = Vector2::new(-1.0, 0.0);
    let p1 = Vector2::new(1.0, 0.0);
    let circle_center = Vector2::new(0.0, -1.0);
    let radius = 1.0;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, TangentIntersect { t0: 0.5 });
}

#[test]
fn tangent_at_start_point() {
    // this is a case that previously failed due to numeric stability issues
    let p0 = Vector2::new(161.29, 113.665);
    let p1 = Vector2::new(167.64, 113.665);
    let circle_center = Vector2::new(161.29, 114.30000000000001);
    let radius = 0.634_999_999_999_998;
    let result = line_circle_intr(p0, p1, radius, circle_center, 1e-5);
    assert_case_eq!(result, TangentIntersect { t0: 0.0 });
}

#[test]
fn near_tangent_intersections_use_position_epsilon_at_different_radii() {
    let p0 = Vector2::new(-1.0, 0.0);
    let p1 = Vector2::new(1.0, 0.0);
    let half_intersect_spacing = 5e-4f64;

    for radius in [0.01, 1.0, 100.0] {
        let center_y = (radius * radius - half_intersect_spacing * half_intersect_spacing).sqrt();
        let result = line_circle_intr(p0, p1, radius, Vector2::new(0.0, center_y), 1e-5);
        assert_case_eq!(
            result,
            TwoIntersects {
                t0: 0.5 - half_intersect_spacing / 2.0,
                t1: 0.5 + half_intersect_spacing / 2.0,
            }
        );
    }
}

#[test]
fn near_tangent_intersections_snap_when_positions_are_equal() {
    let p0 = Vector2::new(-1.0, 0.0);
    let p1 = Vector2::new(1.0, 0.0);
    let half_intersect_spacing = 2e-6f64;

    for radius in [0.01, 1.0, 100.0] {
        let center_y = (radius * radius - half_intersect_spacing * half_intersect_spacing).sqrt();
        let result = line_circle_intr(p0, p1, radius, Vector2::new(0.0, center_y), 1e-5);
        assert_case_eq!(result, TangentIntersect { t0: 0.5 });
    }
}

#[test]
fn point_segment_uses_position_epsilon() {
    let point = Vector2::new(0.0, 100.001);
    let result = line_circle_intr(point, point, 100.0, Vector2::new(0.0, 0.0), 0.01);
    assert_case_eq!(result, TangentIntersect { t0: 0.0 });
}

#[test]
fn short_segment_nearly_vertical_crossing_a_circle_at_a_small_epsilon() {
    // a segment 3.4e-5 long, 9e-12 off vertical (not within the vertical branch's epsilon), 9.25e-9
    // within the edge of a circle of radius 0.0625, at epsilon 1e-9: by the line's equation y = m x + c
    // (m about 3.7e6) the intersect points were found 1.1e-8 off the line (a debug assertion in
    // parametric_from_point failing); found along the line, each is on it and on the circle
    let (radius, center) = (0.0625f64, Vector2::new(100.0, -100.0));
    let p0 = Vector2::new(100.0625 - 9.25e-9 - 9.25e-12, -100.000034);
    let p1 = Vector2::new(100.0625 - 9.25e-9, -100.0);
    let eps = 1e-9;
    let TwoIntersects { t0, t1 } = line_circle_intr(p0, p1, radius, center, eps) else {
        panic!("expected two intersects");
    };
    assert!(t0 < t1);
    for t in [t0, t1] {
        let point = p0 + (p1 - p0).scale(t);
        assert!(
            ((point - center).length() - radius).abs() < 1e-12,
            "{t}: {point:?}"
        );
    }
}
