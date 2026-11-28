use super::Vector2;
use crate::core::traits::Real;

/// Holds the result of finding the intersect between two circles.
#[derive(Debug, Copy, Clone)]
pub enum CircleCircleIntr<T>
where
    T: Real,
{
    /// No intersects found.
    NoIntersect,
    /// One tangent intersect point found.
    TangentIntersect {
        /// Holds the tangent intersect point.
        point: Vector2<T>,
    },
    /// Simple case of two intersect points found.
    TwoIntersects {
        /// Holds the first intersect point.
        point1: Vector2<T>,
        /// Holds the second intersect point.
        point2: Vector2<T>,
    },
    /// Circles overlap each other (same circle).
    Overlapping,
}

/// Finds the intersects between two circles defined by the radius and center.
///
/// This function returns the geometric solution(s) for the intersection of two circles.
/// The result will hold `NoIntersect`, if the circles are too far apart, `Overlapping`
/// if the circles are similar in radii and center. In the other cases, the result will
/// hold either a `TangentIntersect` with a single intersection point or `TwoIntersects`
/// with two intersection points.
///
/// `epsilon` is used for fuzzy float comparisons.
///
/// # Examples
///
/// ```
/// # use cavalier_contours::core::traits::*;
/// # use cavalier_contours::core::math::*;
/// # use cavalier_contours::core::math::CircleCircleIntr::TangentIntersect;
/// // Two tangent-intersecting circles of radius `1.0` with euclidean distance of `2.0`
/// let r1 = 1.0;
/// let c1 = Vector2::new(0.0, 0.0);
/// let r2 = 1.0;
/// let c2 = Vector2::new(0.0, 2.0);
/// if let CircleCircleIntr::TangentIntersect { point: p } =
///     circle_circle_intr(r1, c1, r2, c2, 1e-5)
/// {
///     assert_eq!(p, Vector2::new(0.0, 1.0));
/// } else {
///     unreachable!("expected a tangent intersection");
/// }
///```
#[must_use]
pub fn circle_circle_intr<T>(
    radius1: T,
    center1: Vector2<T>,
    radius2: T,
    center2: Vector2<T>,
    epsilon: T,
) -> CircleCircleIntr<T>
where
    T: Real,
{
    // Reference algorithm: http://paulbourke.net/geometry/circlesphere/
    use CircleCircleIntr::{NoIntersect, Overlapping, TangentIntersect, TwoIntersects};

    let cv = center2 - center1;
    let d2 = cv.dot(cv);
    let d = d2.sqrt();

    let eps = epsilon;

    // One circle where they are within epsilon of each other all round: their farthest apart is
    // their centers' distance and their radii's difference together, strictly less than epsilon
    // as the fuzzy comparisons are. (Centers within epsilon and radii within it, as once taken, may
    // be nearly twice it apart: an overlap's ends, one arc's ends, were that far off the other
    // circle.)
    if d + (radius1 - radius2).abs() < eps {
        return Overlapping;
    }
    if d == T::zero() {
        // one center, radii more than epsilon apart
        return NoIntersect;
    }

    // different center position
    if !d.fuzzy_lt_eps(radius1 + radius2, eps) || !d.fuzzy_gt_eps((radius1 - radius2).abs(), eps) {
        // distance relative to radii is too large or too small for intersects to occur
        return NoIntersect;
    }

    let rad1_sq = radius1 * radius1;
    let a = (rad1_sq - radius2 * radius2 + d2) / (T::two() * d);
    let midpoint = center1 + cv.scale(a / d);
    let diff = rad1_sq - a * a;

    if diff <= T::zero() {
        // Within epsilon of touching but not crossing: where the two come closest, on the line
        // through their centers (each circle's place there, and the point halfway between them).
        // Not `midpoint`: at `a` along that line, which is on both circles only where they touch
        // exactly. Where one circle is nearly the other, one within it, `a` is far beyond both (two
        // circles of radius 0.098, 1.8e-5 apart in radius, their centers 1.3e-5 apart, gave a point
        // 0.04 off both).
        let along = if a < T::zero() { -radius1 } else { radius1 };
        let p1 = center1 + cv.scale(along / d);
        let to_p1 = p1 - center2;
        let p2 = center2 + to_p1.scale(radius2 / to_p1.length());
        return TangentIntersect {
            point: (p1 + p2).scale(T::one() / T::two()),
        };
    }

    let h = diff.sqrt();
    let h_over_d = h / d;
    let x_term = h_over_d * cv.y;
    let y_term = h_over_d * cv.x;

    let pt1 = Vector2::new(midpoint.x + x_term, midpoint.y - y_term);
    let pt2 = Vector2::new(midpoint.x - x_term, midpoint.y + y_term);

    if pt1.fuzzy_eq_eps(pt2, eps) {
        return TangentIntersect { point: pt1 };
    }

    TwoIntersects {
        point1: pt1,
        point2: pt2,
    }
}
