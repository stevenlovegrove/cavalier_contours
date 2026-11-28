use super::{
    Vector2,
    base_math::{dist_squared, parametric_from_point},
};
use crate::core::traits::Real;

/// Holds the result of finding the intersect between two line segments.
#[derive(Debug, Copy, Clone)]
pub enum LineLineIntr<T>
where
    T: Real,
{
    /// No intersect, segments are parallel and not collinear.
    NoIntersect,
    /// There is a true intersect between the line segments.
    TrueIntersect {
        /// Parametric value for intersect on first segment.
        seg1_t: T,
        /// Parametric value for intersect on second segment.
        seg2_t: T,
    },
    /// Segments overlap each other (are collinear) by some amount.
    Overlapping {
        /// Parametric value for start of coincidence along second segment.
        seg2_t0: T,
        /// Parametric value for end of coincidence along second segment.
        seg2_t1: T,
    },
    /// There is an intersect between the lines but one or both of the segments must be extended.
    FalseIntersect {
        /// Parametric value for intersect on first segment.
        seg1_t: T,
        /// Parametric value for intersect on second segment.
        seg2_t: T,
    },
}

/// Finds the intersects between two lines segments.
///
/// This function returns the parametric solution(s) using the general line segment equation
/// `P(t) = p0 + t * (p1 - p0)`. Where `t` then goes from 0 to 1. For `t < 0` or `t > 1` the result
/// is on the same line but not within the line segment.
///
/// `epsilon` is used for fuzzy float comparisons.
///
/// # Explanation on result cases `LineLineIntr`
/// ## `NoIntersect`
/// Either of the following cases:
/// * Lines are (or almost, using `epsilon` to determine) parallel
/// * Both line segments are points and distinct from each other
/// * One line segment is a point and distinct from the other line segment
///
/// ## `TrueIntersect`
/// Either of the following cases:
/// * Line segments are not parallel and intersect at one point
/// * Both line segments are points and lie over each other (using `epsilon` for position compare)
/// * One line segment is a point and lies in other line segment (again using `epsilon`)
///
/// ## `FalseIntersect`
/// Either of the following cases:
/// * Line segments are not parallel and at least one must be extended to intersect (that is for
///   `0 <= t <= 1` for both segments there is no intersect)
///
/// ## `Overlapping`
/// Either of the following cases:
/// * The lines are collinear and overlap, the segments may fully, partially or not overlap at all
///   (determined by parametric t values returned)
///
/// # Examples
///
/// ```
/// # use cavalier_contours::core::traits::*;
/// # use cavalier_contours::core::math::*;
/// # use cavalier_contours::core::math::LineLineIntr::TrueIntersect;
/// // A line segment tangent-intersecting a circle with one of the line segments end points.
/// let v1 = Vector2::new(0.0, 0.0);
/// let v2 = Vector2::new(1.0, 0.0);
/// let u1 = Vector2::new(0.5, -1.0);
/// let u2 = Vector2::new(0.5, 1.0);
/// if let LineLineIntr::TrueIntersect {
///     seg1_t: t1,
///     seg2_t: t2,
/// } = line_line_intr(v1, v2, u1, u2, 1e-5)
/// {
///     assert_eq!(t1, 0.5);
///     assert_eq!(t2, 0.5);
/// } else {
///     unreachable!("expected true intersection between line segments");
/// }
///```
/// Line segments are defined by `v1->v2` and `u1->u2`.
/// Handles the cases where the lines may be parallel, collinear, or single points.
///
/// Segments are judged parallel by [`ParallelTest::PerpDot`], see [`line_line_intr_opt`].
#[must_use]
pub fn line_line_intr<T>(
    v1: Vector2<T>,
    v2: Vector2<T>,
    u1: Vector2<T>,
    u2: Vector2<T>,
    epsilon: T,
) -> LineLineIntr<T>
where
    T: Real,
{
    line_line_intr_opt(v1, v2, u1, u2, epsilon, ParallelTest::PerpDot)
}

/// How two line segments are judged parallel (and collinear) when finding their intersect.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ParallelTest {
    /// Parallel where the perpendicular dot product of the segments' directions is within
    /// `epsilon`, and collinear where that of each direction with the vector between their starts
    /// is too. These products are lengths squared compared against a length, so whether segments
    /// are parallel depends on their lengths: segments much shorter than unit length are parallel
    /// at large angles (two segments 0.014 long turning by 0.003 radians are parallel at an
    /// `epsilon` of 1e-6), and much longer ones not at small angles. This is the original test.
    #[default]
    PerpDot,
    /// Collinear where both ends of the shorter segment are less than `epsilon` from the longer's line
    /// (distances compared against a distance, so the same at any scale); otherwise their
    /// intersect is found as for segments that are not parallel (an intersect beyond either is a
    /// [`LineLineIntr::FalseIntersect`]), and exactly parallel segments that are not collinear do
    /// not intersect.
    EndDistance,
}

/// Same as [`line_line_intr`] but judging the segments parallel by `parallel_test`.
#[must_use]
pub fn line_line_intr_opt<T>(
    v1: Vector2<T>,
    v2: Vector2<T>,
    u1: Vector2<T>,
    u2: Vector2<T>,
    epsilon: T,
    parallel_test: ParallelTest,
) -> LineLineIntr<T>
where
    T: Real,
{
    // This implementation works by processing the segments in parametric equation form and using
    // perpendicular products
    // http://geomalgorithms.com/a05-_intersect-1.html
    // http://mathworld.wolfram.com/PerpDotProduct.html

    use LineLineIntr::{FalseIntersect, NoIntersect, Overlapping, TrueIntersect};

    if parallel_test == ParallelTest::EndDistance {
        return line_line_intr_by_end_distance(v1, v2, u1, u2, epsilon);
    }

    let v = v2 - v1;
    let u = u2 - u1;
    let v_pdot_u = v.perp_dot(u);
    let w = v1 - u1;

    let eps = epsilon;

    // threshold check here to avoid almost parallel lines resulting in very distant intersection
    if !v_pdot_u.fuzzy_eq_zero_eps(eps) {
        // segments not parallel or collinear
        let seg1_t = u.perp_dot(w) / v_pdot_u;
        let seg2_t = v.perp_dot(w) / v_pdot_u;
        // Segment lengths scale the parametric values so epsilon is applied at a position scale.
        let seg1_length = v.length();
        let seg2_length = u.length();
        if !(seg1_t * seg1_length).fuzzy_in_range_eps(T::zero(), seg1_length, eps)
            || !(seg2_t * seg2_length).fuzzy_in_range_eps(T::zero(), seg2_length, eps)
        {
            return FalseIntersect { seg1_t, seg2_t };
        }
        return TrueIntersect { seg1_t, seg2_t };
    }

    // segments are parallel and possibly collinear
    let v_pdot_w = v.perp_dot(w);
    let u_pdot_w = u.perp_dot(w);

    // threshold check here, we consider almost parallel lines to be parallel
    if !v_pdot_w.fuzzy_eq_zero_eps(eps) || !u_pdot_w.fuzzy_eq_zero_eps(eps) {
        // parallel and not collinear so no intersect
        return NoIntersect;
    }

    // either collinear or degenerate (segments are single points)
    let v_is_point = v1.fuzzy_eq_eps(v2, eps);
    let u_is_point = u1.fuzzy_eq_eps(u2, eps);

    if v_is_point && u_is_point {
        // both segments are points
        if v1.fuzzy_eq_eps(u1, eps) {
            // same point
            return TrueIntersect {
                seg1_t: T::zero(),
                seg2_t: T::zero(),
            };
        }
        // distinct points
        return NoIntersect;
    }

    if v_is_point {
        // v is point and u is not a point
        let seg2_t = parametric_from_point(u1, u2, v1, eps);
        let seg2_length = u.length();
        if (seg2_t * seg2_length).fuzzy_in_range_eps(T::zero(), seg2_length, eps) {
            return TrueIntersect {
                seg1_t: T::zero(),
                seg2_t,
            };
        }

        return NoIntersect;
    }

    if u_is_point {
        // u is point and v is not a point
        let seg1_t = parametric_from_point(v1, v2, u1, eps);
        let seg1_length = v.length();
        if (seg1_t * seg1_length).fuzzy_in_range_eps(T::zero(), seg1_length, eps) {
            return TrueIntersect {
                seg1_t,
                seg2_t: T::zero(),
            };
        }

        return NoIntersect;
    }

    // neither segment is a point, check if they overlap
    let w2 = v2 - u1;
    let (mut seg2_t0, mut seg2_t1) = if u.x.fuzzy_eq_zero_eps(eps) {
        (w.y / u.y, w2.y / u.y)
    } else {
        (w.x / u.x, w2.x / u.x)
    };

    if seg2_t0 > seg2_t1 {
        std::mem::swap(&mut seg2_t0, &mut seg2_t1);
    }

    let seg2_length = u.length();
    // using threshold check here to make intersect "sticky" to prefer considering it an intersect
    if !(seg2_t0 * seg2_length).fuzzy_lt_eps(seg2_length, eps)
        || !(seg2_t1 * seg2_length).fuzzy_gt_eps(T::zero(), eps)
    {
        return NoIntersect;
    }

    seg2_t0 = num_traits::real::Real::max(seg2_t0, T::zero());
    seg2_t1 = num_traits::real::Real::min(seg2_t1, T::one());

    if ((seg2_t1 - seg2_t0) * seg2_length).fuzzy_eq_zero_eps(eps) {
        // intersect is a single point (segments line up end to end)
        // determine if seg1_t is 0.0 or 1.0
        let seg1_t = end_touching(v1, v2, u1 + u.scale(seg2_t0));

        return TrueIntersect {
            seg1_t,
            seg2_t: seg2_t0,
        };
    }

    Overlapping { seg2_t0, seg2_t1 }
}

/// Where segments that line up end to end touch at `point`, the parametric value of the first
/// segment's end (`v1` or `v2`) that touches it: the nearer. (Asking whether `v1` is within epsilon
/// of the second segment's ends took `v2` where `v1` touched but just more than epsilon away on an
/// axis, `v2` being a whole segment's length away.)
fn end_touching<T>(v1: Vector2<T>, v2: Vector2<T>, point: Vector2<T>) -> T
where
    T: Real,
{
    if dist_squared(v1, point) <= dist_squared(v2, point) {
        T::zero()
    } else {
        T::one()
    }
}

/// [`line_line_intr_opt`] with [`ParallelTest::EndDistance`].
fn line_line_intr_by_end_distance<T>(
    v1: Vector2<T>,
    v2: Vector2<T>,
    u1: Vector2<T>,
    u2: Vector2<T>,
    eps: T,
) -> LineLineIntr<T>
where
    T: Real,
{
    use LineLineIntr::{FalseIntersect, NoIntersect, Overlapping, TrueIntersect};

    let v = v2 - v1;
    let u = u2 - u1;
    let w = v1 - u1;
    let v_is_point = v1.fuzzy_eq_eps(v2, eps);
    let u_is_point = u1.fuzzy_eq_eps(u2, eps);

    if v_is_point && u_is_point {
        if v1.fuzzy_eq_eps(u1, eps) {
            return TrueIntersect {
                seg1_t: T::zero(),
                seg2_t: T::zero(),
            };
        }
        return NoIntersect;
    }

    let seg1_length = v.length();
    let seg2_length = u.length();

    if v_is_point || u_is_point {
        // a point and a segment: intersect where the point is within epsilon of the segment
        let (p0, p1, point, length) = if v_is_point {
            (u1, u2, v1, seg2_length)
        } else {
            (v1, v2, u1, seg1_length)
        };
        let d = p1 - p0;
        if !(d.perp_dot(point - p0) / length).fuzzy_eq_zero_eps(eps) {
            return NoIntersect;
        }
        let t = d.dot(point - p0) / (length * length);
        if !(t * length).fuzzy_in_range_eps(T::zero(), length, eps) {
            return NoIntersect;
        }
        return if v_is_point {
            TrueIntersect {
                seg1_t: T::zero(),
                seg2_t: t,
            }
        } else {
            TrueIntersect {
                seg1_t: t,
                seg2_t: T::zero(),
            }
        };
    }

    // collinear where the shorter segment's ends are both within epsilon of the longer's line
    let collinear = if seg1_length >= seg2_length {
        (v.perp_dot(u1 - v1) / seg1_length).fuzzy_eq_zero_eps(eps)
            && (v.perp_dot(u2 - v1) / seg1_length).fuzzy_eq_zero_eps(eps)
    } else {
        (u.perp_dot(v1 - u1) / seg2_length).fuzzy_eq_zero_eps(eps)
            && (u.perp_dot(v2 - u1) / seg2_length).fuzzy_eq_zero_eps(eps)
    };

    if !collinear {
        let v_pdot_u = v.perp_dot(u);
        if v_pdot_u == T::zero() {
            // exactly parallel and apart
            return NoIntersect;
        }
        let seg1_t = u.perp_dot(w) / v_pdot_u;
        let seg2_t = v.perp_dot(w) / v_pdot_u;
        if !(seg1_t * seg1_length).fuzzy_in_range_eps(T::zero(), seg1_length, eps)
            || !(seg2_t * seg2_length).fuzzy_in_range_eps(T::zero(), seg2_length, eps)
        {
            return FalseIntersect { seg1_t, seg2_t };
        }
        return TrueIntersect { seg1_t, seg2_t };
    }

    // collinear: where the first segment's ends project onto the second
    let u_length_squared = seg2_length * seg2_length;
    let mut seg2_t0 = u.dot(v1 - u1) / u_length_squared;
    let mut seg2_t1 = u.dot(v2 - u1) / u_length_squared;
    if seg2_t0 > seg2_t1 {
        std::mem::swap(&mut seg2_t0, &mut seg2_t1);
    }

    if !(seg2_t0 * seg2_length).fuzzy_lt_eps(seg2_length, eps)
        || !(seg2_t1 * seg2_length).fuzzy_gt_eps(T::zero(), eps)
    {
        return NoIntersect;
    }

    seg2_t0 = num_traits::real::Real::max(seg2_t0, T::zero());
    seg2_t1 = num_traits::real::Real::min(seg2_t1, T::one());

    if ((seg2_t1 - seg2_t0) * seg2_length).fuzzy_eq_zero_eps(eps) {
        // intersect is a single point (segments line up end to end)
        let seg1_t = end_touching(v1, v2, u1 + u.scale(seg2_t0));

        return TrueIntersect {
            seg1_t,
            seg2_t: seg2_t0,
        };
    }

    Overlapping { seg2_t0, seg2_t1 }
}
