use super::Vector2;
use crate::core::traits::Real;

/// Holds the result of finding the intersect between a line segment and a circle.
#[derive(Debug, Copy, Clone)]
pub enum LineCircleIntr<T>
where
    T: Real,
{
    /// No intersects found.
    NoIntersect,
    /// One tangent intersect point found.
    TangentIntersect {
        /// Holds the line segment parametric value for where the intersect point is.
        t0: T,
    },
    /// Simple case of two intersect points found.
    TwoIntersects {
        /// Holds the line segment parametric value for where the first intersect point is.
        t0: T,
        /// Holds the line segment parametric value for where the second intersect point is.
        t1: T,
    },
}

/// Finds the intersects between a line segment and a circle.
///
/// This function returns the parametric solution(s) for the line segment equation
/// `P(t) = p0 + t * (p1 - p0)` for `t = 0` to `t = 1`. If `t < 0` or `t > 1` then intersect occurs
/// only when extending the segment out past the points `p0` and `p1` given.
/// If `t < 0` then the intersect is nearest to `p0`, if `t > 1.0` then the intersect is
/// nearest to `p1`. Intersects are "sticky" and "snap" to tangent points using fuzzy comparisons.
/// Two intersect points that are fuzzy equal are returned as one tangent intersect. A line outside
/// the circle but within `epsilon` of its radius is also returned as a tangent intersect.
///
/// `epsilon` is a positional tolerance used for fuzzy comparisons.
///
/// # Examples
///
/// ```
/// # use cavalier_contours::core::traits::*;
/// # use cavalier_contours::core::math::*;
/// # use cavalier_contours::core::math::LineCircleIntr::TangentIntersect;
/// // A line segment tangent-intersecting a circle with one of the line segments end points.
/// let p0 = Vector2::new(0.0, 0.0);
/// let p1 = Vector2::new(1.0, 0.0);
/// let r = 1.0;
/// let c = Vector2::new(0.0, 1.0);
///
/// if let LineCircleIntr::TangentIntersect{ t0: t } = line_circle_intr(p0, p1, r, c, 1e-5) {
///     assert_eq!(t, 0.0);
/// } else {
///     unreachable!("expected tangent intersect");
/// }
///```
#[must_use]
pub fn line_circle_intr<T>(
    p0: Vector2<T>,
    p1: Vector2<T>,
    radius: T,
    circle_center: Vector2<T>,
    epsilon: T,
) -> LineCircleIntr<T>
where
    T: Real,
{
    // This function solves for t along the line from the foot of the perpendicular from the circle's
    // center: the intersects are that far either side of it, by the radius and the center's distance
    // from the line. The points found are on the line, whatever its direction. (Solving for the
    // cartesian points by the line's equation y = m x + c lost them for a line close to vertical but
    // not within the vertical branch's epsilon: a segment 3.4e-5 long, 9e-12 off vertical, gave
    // points 1.1e-8 off it.)

    use LineCircleIntr::{NoIntersect, TangentIntersect, TwoIntersects};

    let h = circle_center.x;
    let k = circle_center.y;

    let eps = epsilon;

    if p0.fuzzy_eq_eps(p1, eps) {
        // p0 == p1, test if point is on the circle, using average of the points x and y values for
        // fuzziness
        let xh = (p0.x + p1.x) / T::two() - h;
        let yk = (p0.y + p1.y) / T::two() - k;
        if (xh * xh + yk * yk).sqrt().fuzzy_eq_eps(radius, eps) {
            return TangentIntersect { t0: T::zero() };
        }

        return NoIntersect;
    }

    let d = p1 - p0;
    let length_squared = d.dot(d);
    // the foot of the perpendicular from the center, as a parametric value and a point
    let t_foot = (circle_center - p0).dot(d) / length_squared;
    let foot = p0 + d.scale(t_foot);
    // shortest distance from the line to the center
    let shortest_dist = (foot - circle_center).length();

    if shortest_dist > radius + eps {
        return NoIntersect;
    }

    if shortest_dist >= radius {
        return TangentIntersect { t0: t_foot };
    }

    // half the chord, as a parametric value (by (r - d)(r + d), which keeps its precision where the
    // line passes near the circle's edge)
    let half = ((radius - shortest_dist) * (radius + shortest_dist) / length_squared).sqrt();
    let (t0, t1) = (t_foot - half, t_foot + half);
    let point1 = p0 + d.scale(t0);
    let point2 = p0 + d.scale(t1);
    // Apply the positional epsilon to the intersection positions. Avoiding comparing shortest_dist
    // with the radius because that can merge points much farther apart than epsilon when the circle
    // radius is large.
    if point1.fuzzy_eq_eps(point2, eps) {
        return TangentIntersect { t0: t_foot };
    }

    TwoIntersects { t0, t1 }
}
