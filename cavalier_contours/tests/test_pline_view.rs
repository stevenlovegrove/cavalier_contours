use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI};

use cavalier_contours::{
    assert_fuzzy_eq,
    core::math::{Vector2, bulge_from_angle, point_on_circle},
    pline_closed, pline_open,
    polyline::{PlineCreation, PlineSource, PlineSourceMut, PlineVertex, PlineViewData, Polyline},
};

const POS_EQ_EPS: f64 = 1e-5;

#[test]
fn from_slice_points_single_seg() {
    let pline = pline_open![(0.0, 0.0, 1.0), (1.0, 0.0, 0.0)];

    // complete polyline
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(1.0, 0.0),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        assert_fuzzy_eq!(&pline_from_slice, &pline);
    }

    // complete polyline (end segment index on top of final vertex)
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(1.0, 0.0),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        assert_fuzzy_eq!(&pline_from_slice, &pline);
    }

    // slice from start to middle
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(0.5, -0.5),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![(0.0, 0.0, bulge), (0.5, -0.5, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from middle to end
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.5, -0.5),
            0,
            Vector2::new(1.0, 0.0),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![(0.5, -0.5, bulge), (1.0, 0.0, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from middle to end (end segment index on top of final vertex)
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.5, -0.5),
            0,
            Vector2::new(1.0, 0.0),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![(0.5, -0.5, bulge), (1.0, 0.0, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from first third to second third of the segment
    {
        let start_point = point_on_circle(0.5, Vector2::new(0.5, 0.0), PI + FRAC_PI_3);
        let end_point = point_on_circle(0.5, Vector2::new(0.5, 0.0), PI + 2.0 * FRAC_PI_3);
        let slice =
            PlineViewData::from_slice_points(&pline, start_point, 0, end_point, 0, POS_EQ_EPS)
                .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_3);
        let expected_result = {
            let mut p = Polyline::new();
            p.add_vertex(PlineVertex::from_vector2(start_point, bulge));
            p.add_vertex(PlineVertex::from_vector2(end_point, 0.0));
            p
        };

        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // collapsed slice at start
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(0.0, 0.0),
            0,
            POS_EQ_EPS,
        );

        assert!(slice.is_none());
    }

    // collapsed slice at end
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(1.0, 0.0),
            0,
            Vector2::new(1.0, 0.0),
            0,
            POS_EQ_EPS,
        );

        assert!(slice.is_none());
    }

    let closed_pline = pline_closed![
        (0.0, 0.0, 0.0),
        (5.0, 0.0, 0.0),
        (5.0, 5.0, 0.0),
        (0.0, 5.0, 0.0)
    ];

    // collapsed closed polyline (by having start and end point same with same segment index)
    {
        let slice = PlineViewData::from_slice_points(
            &closed_pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(0.0, 0.0),
            0,
            POS_EQ_EPS,
        );

        assert!(slice.is_none());
    }

    // complete closed polyline (by having end point be at end of last segment)
    {
        let slice = PlineViewData::from_slice_points(
            &closed_pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(0.0, 0.0),
            3,
            POS_EQ_EPS,
        )
        .unwrap();

        for ((v1, v2), (u1, u2)) in closed_pline
            .iter_segments()
            .zip(slice.view(&closed_pline).iter_segments())
        {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2, u2);
        }
    }
}

#[test]
fn from_slice_points_collapsed_across_near_vertex() {
    let pline = pline_open![
        (0.0, 0.0, 0.0),
        (0.0, POS_EQ_EPS * 1.1, 0.0),
        (0.0, -1.0, 0.0)
    ];

    let slice = PlineViewData::from_slice_points(
        &pline,
        Vector2::new(0.0, 0.0),
        0,
        Vector2::new(0.0, POS_EQ_EPS * 0.55),
        1,
        POS_EQ_EPS,
    );

    assert!(slice.is_none());
}

#[test]
fn from_slice_points_near_vertex_with_small_eps() {
    // End point is further than `pos_equal_eps` from the start of its segment but within the
    // default validation epsilon (1e-5) of it: valid view data at this `pos_equal_eps`, so the
    // debug validation must use it too.
    let pos_equal_eps = 1e-9;
    let pline = pline_closed![
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
        (0.0, 1.0, 0.0)
    ];

    let slice = PlineViewData::from_slice_points(
        &pline,
        Vector2::new(0.5, 0.0),
        0,
        Vector2::new(1.0, 6e-7),
        1,
        pos_equal_eps,
    )
    .unwrap();

    assert_eq!(
        slice.validate_for_source_eps(&pline, pos_equal_eps),
        cavalier_contours::polyline::ViewDataValidation::IsValid
    );
    let pline_from_slice = Polyline::create_from(&slice.view(&pline));
    let expected_result = pline_open![(0.5, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 6e-7, 0.0)];
    assert_fuzzy_eq!(&pline_from_slice, &expected_result);
}

#[test]
fn from_slice_points_off_segment_within_a_large_eps() {
    // Start and end points 0.1 off their segment (as an intersect found at `pos_equal_eps` 0.2 may
    // be, where another segment runs within it): valid view data at that `pos_equal_eps`, though
    // more than the fixed on-segment epsilon (1e-3) off; not at a small one.
    let pos_equal_eps = 0.2;
    let pline = pline_closed![
        (0.0, 0.0, 0.0),
        (100.0, 0.0, 0.0),
        (100.0, 10.0, 0.0),
        (0.0, 10.0, 0.0)
    ];
    let start = Vector2::new(20.0, -0.1);
    let end = Vector2::new(100.1, 5.0);

    let slice = PlineViewData::from_slice_points(&pline, start, 0, end, 1, pos_equal_eps).unwrap();

    assert_eq!(
        slice.validate_for_source_eps(&pline, pos_equal_eps),
        cavalier_contours::polyline::ViewDataValidation::IsValid
    );
    assert_eq!(
        slice.validate_for_source_eps(&pline, POS_EQ_EPS),
        cavalier_contours::polyline::ViewDataValidation::UpdatedStartNotOnSegment {
            start_point: start
        }
    );
    let pline_from_slice = Polyline::create_from(&slice.view(&pline));
    let expected_result = pline_open![(20.0, -0.1, 0.0), (100.0, 0.0, 0.0), (100.1, 5.0, 0.0)];
    assert_fuzzy_eq!(&pline_from_slice, &expected_result);
}

#[test]
fn from_slice_points_off_segment_checked_at_the_operations_epsilon() {
    // The points are checked on their segments within the epsilon the view data was made with,
    // with no floor of its own: at `pos_equal_eps` 1e-4, a start point 5e-5 off its segment is
    // valid view data, and one 5e-4 off (within the fixed 1e-3 once taken as the least) is not.
    let pos_equal_eps = 1e-4;
    let pline = pline_closed![
        (0.0, 0.0, 0.0),
        (100.0, 0.0, 0.0),
        (100.0, 10.0, 0.0),
        (0.0, 10.0, 0.0)
    ];
    let end = Vector2::new(100.0, 5.0);
    let near = Vector2::new(20.0, -5e-5);
    let slice = PlineViewData::from_slice_points(&pline, near, 0, end, 1, pos_equal_eps).unwrap();
    assert_eq!(
        slice.validate_for_source_eps(&pline, pos_equal_eps),
        cavalier_contours::polyline::ViewDataValidation::IsValid
    );
    let far = Vector2::new(20.0, -5e-4);
    let slice = PlineViewData::from_slice_points(&pline, far, 0, end, 1, 1e-3).unwrap();
    assert_eq!(
        slice.validate_for_source_eps(&pline, pos_equal_eps),
        cavalier_contours::polyline::ViewDataValidation::UpdatedStartNotOnSegment {
            start_point: far
        }
    );
}

#[test]
fn from_slice_points_off_segment_by_the_epsilon_and_the_rounding_of_their_coordinates() {
    // At coordinates near 180, the epsilon (1e-5) and a few times 1e-15 past it are the epsilon
    // to their rounding: valid view data. A thousandth of the epsilon past it is not.
    let pos_equal_eps = 1e-5;
    let pline = pline_closed![
        (150.0, -190.0, 0.0),
        (180.0, -190.0, 0.0),
        (180.0, -170.0, 0.0),
        (150.0, -170.0, 0.0)
    ];
    let end = Vector2::new(180.0, -180.0);
    for (off, valid) in [
        (pos_equal_eps + 3e-15, true),
        (pos_equal_eps * 1.001, false),
    ] {
        let start = Vector2::new(160.0, -190.0 - off);
        let slice = PlineViewData::from_slice_points(&pline, start, 0, end, 1, 1e-3).unwrap();
        let got = slice.validate_for_source_eps(&pline, pos_equal_eps);
        assert_eq!(
            got == cavalier_contours::polyline::ViewDataValidation::IsValid,
            valid,
            "{off:e}: {got:?}"
        );
    }
}

#[test]
fn from_slice_points_on_a_shallow_arc_to_the_rounding_of_its_center() {
    // An arc of bulge 1e-7 across 30 at x 150 to 180: its center is 7.5e7 away, and a point on it is
    // found on it only to that center's rounding (some 1.5e-8, at places along it). At an epsilon
    // far finer than that, a point anywhere on the arc is valid view data, and one 1e-6 off it is
    // not.
    let pos_equal_eps = 1e-12;
    let (y0, bulge) = (-170.0f64, 1e-7);
    let pline = pline_closed![
        (150.0, y0, bulge),
        (180.0, y0, 0.0),
        (165.0, y0 - 10.0, 0.0)
    ];
    let (v1, v2) = (pline.at(0), pline.at(1));
    let (r, c): (f64, Vector2<f64>) =
        cavalier_contours::polyline::seg_arc_radius_and_center(v1, v2);
    let (a0, a1) = (
        (v1.y - c.y).atan2(v1.x - c.x),
        (v2.y - c.y).atan2(v2.x - c.x),
    );
    let end = Vector2::new(172.5, y0 - 5.0);
    // (at a thousand places along it: some dozen of them, 0.015 along among them, are found 1.5e-8 off)
    let along = (1..1000).map(|k| (k as f64 / 1000.0, 0.0, true));
    for (t, off, valid) in along.chain([(0.5, 1e-6, false)]) {
        let a = a0 + (a1 - a0) * t;
        let start = Vector2::new(c.x + (r + off) * a.cos(), c.y + (r + off) * a.sin());
        let slice = PlineViewData::from_slice_points(&pline, start, 0, end, 1, 1e-3).unwrap();
        let got = slice.validate_for_source_eps(&pline, pos_equal_eps);
        assert_eq!(
            got == cavalier_contours::polyline::ViewDataValidation::IsValid,
            valid,
            "{t} {off:e}: {got:?}"
        );
    }
}

#[test]
fn from_slice_points_multi_seg() {
    let pline = pline_closed![(0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0)];
    // complete polyline
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(1.0, 1.0),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let expected_result = {
            let mut pl = pline.clone();
            pl.set_is_closed(false);
            pl
        };
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // complete polyline (end segment index on top of last vertex)
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(1.0, 1.0),
            2,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let expected_result = {
            let mut pl = pline.clone();
            pl.set_is_closed(false);
            pl
        };
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from start to middle of first segment
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(0.5, -0.5),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![(0.0, 0.0, bulge), (0.5, -0.5, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from middle to end of first segment
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.5, -0.5),
            0,
            Vector2::new(1.0, 0.0),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![(0.5, -0.5, bulge), (1.0, 0.0, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from start to second vertex
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(1.0, 0.0),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let expected_result = pline_open![(0.0, 0.0, 1.0), (1.0, 0.0, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from start to middle of second segment
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(1.0, 0.5),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let expected_result = pline_open![(0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (1.0, 0.5, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from second vertex to middle of second segment
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(1.0, 0.0),
            1,
            Vector2::new(1.0, 0.5),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let expected_result = pline_open![(1.0, 0.0, 0.0), (1.0, 0.5, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from second vertex to middle of second segment (using previous index for start)
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(1.0, 0.0),
            0,
            Vector2::new(1.0, 0.5),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let expected_result = pline_open![(1.0, 0.0, 0.0), (1.0, 0.5, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from middle of first segment to last vertex position
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.5, -0.5),
            0,
            Vector2::new(1.0, 1.0),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![(0.5, -0.5, bulge), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0)];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from middle of end segment to middle of first segment (wrapping)
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(1.0, 0.5),
            1,
            Vector2::new(0.5, -0.5),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![
            (1.0, 0.5, 0.0),
            (1.0, 1.0, 0.0),
            (0.0, 0.0, bulge),
            (0.5, -0.5, 0.0)
        ];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // collapsed slice at start
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.0, 0.0),
            0,
            Vector2::new(0.0, 0.0),
            0,
            POS_EQ_EPS,
        );
        assert!(slice.is_none());
    }

    // collapsed slice at midpoint of second segment
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(1.0, 0.5),
            1,
            Vector2::new(1.0, 0.5),
            1,
            POS_EQ_EPS,
        );
        assert!(slice.is_none());
    }

    // slice from middle of first segment wrapping back to start of first segment
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(0.5, -0.5),
            0,
            Vector2::new(0.0, 0.0),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![
            (0.5, -0.5, bulge),
            (1.0, 0.0, 0.0),
            (1.0, 1.0, 0.0),
            (0.0, 0.0, 0.0)
        ];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }

    // slice from middle of second segment wrapping back to middle of first segment
    {
        let slice = PlineViewData::from_slice_points(
            &pline,
            Vector2::new(1.0, 0.5),
            1,
            Vector2::new(0.5, -0.5),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let pline_from_slice = Polyline::create_from(&slice.view(&pline));
        let bulge = bulge_from_angle(FRAC_PI_2);
        let expected_result = pline_open![
            (1.0, 0.5, 0.0),
            (1.0, 1.0, 0.0),
            (0.0, 0.0, bulge),
            (0.5, -0.5, 0.0)
        ];
        assert_fuzzy_eq!(&pline_from_slice, &expected_result);
    }
}

#[test]
#[should_panic(
    expected = "start index should be less than or equal to end index if polyline is open"
)]
fn attempting_to_wrap_slice_on_open_pline() {
    let pline = pline_open![(0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0)];
    let _ = PlineViewData::from_slice_points(
        &pline,
        Vector2::new(1.0, 0.5),
        1,
        Vector2::new(0.5, -0.5),
        0,
        POS_EQ_EPS,
    );
}

#[test]
fn from_new_start() {
    let closed_pline = pline_closed![
        (0.0, 0.0, 0.0),
        (5.0, 0.0, 0.0),
        (5.0, 5.0, 0.0),
        (0.0, 5.0, 0.0)
    ];

    let closed_pline_with_bulges = pline_closed![
        (0.0, 0.0, 0.1),
        (5.0, 0.0, 0.2),
        (5.0, 5.0, 0.3),
        (0.0, 5.0, 0.4)
    ];

    // change start on first segment of closed polyline
    {
        let view_data =
            PlineViewData::from_new_start(&closed_pline, Vector2::new(1.5, 0.0), 0, POS_EQ_EPS)
                .unwrap();

        let expected = pline_closed![
            (1.5, 0.0, 0.0),
            (5.0, 0.0, 0.0),
            (5.0, 5.0, 0.0),
            (0.0, 5.0, 0.0),
            (0.0, 0.0, 0.0),
        ];

        let view = view_data.view(&closed_pline);

        assert_eq!(expected.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in expected.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on top of first vertex of closed polyline (no change)
    {
        let view_data =
            PlineViewData::from_new_start(&closed_pline, Vector2::new(0.0, 0.0), 0, POS_EQ_EPS)
                .unwrap();

        let view = view_data.view(&closed_pline);

        assert_eq!(closed_pline.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in closed_pline.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on top of first vertex of closed polyline with bulge values (no change)
    {
        let view_data = PlineViewData::from_new_start(
            &closed_pline_with_bulges,
            Vector2::new(0.0, 0.0),
            0,
            POS_EQ_EPS,
        )
        .unwrap();

        let view = view_data.view(&closed_pline_with_bulges);

        assert_eq!(
            closed_pline_with_bulges.segment_count(),
            view.segment_count()
        );

        for ((v1, v2), (u1, u2)) in closed_pline_with_bulges
            .iter_segments()
            .zip(view.iter_segments())
        {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on top of first vertex of closed polyline (no change) (using last segment index
    // that puts point on end of segment)
    {
        let view_data =
            PlineViewData::from_new_start(&closed_pline, Vector2::new(0.0, 0.0), 3, POS_EQ_EPS)
                .unwrap();

        let view = view_data.view(&closed_pline);

        assert_eq!(closed_pline.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in closed_pline.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on top of second vertex of closed polyline
    {
        let view_data =
            PlineViewData::from_new_start(&closed_pline, Vector2::new(5.0, 0.0), 1, POS_EQ_EPS)
                .unwrap();

        let expected = pline_closed![
            (5.0, 0.0, 0.0),
            (5.0, 5.0, 0.0),
            (0.0, 5.0, 0.0),
            (0.0, 0.0, 0.0),
        ];

        let view = view_data.view(&closed_pline);

        assert_eq!(expected.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in expected.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on top of first vertex of closed polyline with bulge values (no change)
    {
        let view_data = PlineViewData::from_new_start(
            &closed_pline_with_bulges,
            Vector2::new(5.0, 0.0),
            1,
            POS_EQ_EPS,
        )
        .unwrap();

        let expected = pline_closed![
            (5.0, 0.0, 0.2),
            (5.0, 5.0, 0.3),
            (0.0, 5.0, 0.4),
            (0.0, 0.0, 0.1),
        ];

        let view = view_data.view(&closed_pline_with_bulges);

        assert_eq!(expected.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in expected.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on top of second vertex of closed polyline (using last segment index
    // that puts point on end of segment)
    {
        let view_data =
            PlineViewData::from_new_start(&closed_pline, Vector2::new(5.0, 0.0), 0, POS_EQ_EPS)
                .unwrap();

        let expected = pline_closed![
            (5.0, 0.0, 0.0),
            (5.0, 5.0, 0.0),
            (0.0, 5.0, 0.0),
            (0.0, 0.0, 0.0),
        ];

        let view = view_data.view(&closed_pline);

        assert_eq!(expected.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in expected.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on second segment of closed polyline
    {
        let view_data =
            PlineViewData::from_new_start(&closed_pline, Vector2::new(5.0, 2.22), 1, POS_EQ_EPS)
                .unwrap();

        let expected = pline_closed![
            (5.0, 2.22, 0.0),
            (5.0, 5.0, 0.0),
            (0.0, 5.0, 0.0),
            (0.0, 0.0, 0.0),
            (5.0, 0.0, 0.0),
        ];

        let view = view_data.view(&closed_pline);

        assert_eq!(expected.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in expected.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }

    // change start on last segment of closed polyline
    {
        let view_data =
            PlineViewData::from_new_start(&closed_pline, Vector2::new(0.0, 2.22), 3, POS_EQ_EPS)
                .unwrap();

        let expected = pline_closed![
            (0.0, 2.22, 0.0),
            (0.0, 0.0, 0.0),
            (5.0, 0.0, 0.0),
            (5.0, 5.0, 0.0),
            (0.0, 5.0, 0.0),
        ];

        let view = view_data.view(&closed_pline);

        assert_eq!(expected.segment_count(), view.segment_count());

        for ((v1, v2), (u1, u2)) in expected.iter_segments().zip(view.iter_segments()) {
            assert_fuzzy_eq!(v1, u1);
            assert_fuzzy_eq!(v2.pos(), u2.pos());
        }
    }
}
