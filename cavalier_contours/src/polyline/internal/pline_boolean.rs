//! Internal stages of the polyline Boolean algorithm.
//!
//! The public items in this module are exposed only so workspace visualization and tests can
//! inspect intermediate algorithm results.

use crate::{
    core::math::{ParallelTest, dist_squared},
    polyline::{
        BooleanOp, BooleanPlineSlice, BooleanResult, BooleanResultInfo, BooleanResultPline,
        FindIntersectsOptions, PlineBasicIntersect, PlineBooleanOptions, PlineCreation,
        PlineSource, PlineVertex, PlineViewData, seg_arc_radius_and_center, seg_closest_point,
        seg_midpoint, seg_split_at_point,
    },
};
use std::collections::BTreeMap;

use super::pline_intersects::{
    OverlappingSlice, find_intersects, sort_and_join_overlapping_intersects,
};
use crate::{
    core::{math::Vector2, traits::Real},
    polyline::PlineOrientation,
};
use static_aabb2d_index::{StaticAABB2DIndex, StaticAABB2DIndexBuilder};

pub struct ProcessForBooleanResult<T> {
    pub overlapping_slices: Vec<OverlappingSlice<T>>,
    pub intersects: Vec<PlineBasicIntersect<T>>,
    pub pline1_orientation: PlineOrientation,
    pub pline2_orientation: PlineOrientation,
}

impl<T> ProcessForBooleanResult<T>
where
    T: Real,
{
    #[must_use]
    pub fn completely_overlapping(&self) -> bool {
        self.overlapping_slices.len() == 1 && self.overlapping_slices[0].is_loop
    }

    #[must_use]
    pub fn opposing_directions(&self) -> bool {
        self.pline1_orientation != self.pline2_orientation
    }

    #[must_use]
    pub fn any_intersects(&self) -> bool {
        !self.intersects.is_empty() || !self.overlapping_slices.is_empty()
    }
}

pub fn process_for_boolean<P, R, T>(
    pline1: &P,
    pline2: &R,
    pline1_aabb_index: &StaticAABB2DIndex<T>,
    pos_equal_eps: T,
    parallel_test: ParallelTest,
    keep_end_intersects: bool,
) -> ProcessForBooleanResult<T>
where
    P: PlineSource<Num = T> + ?Sized,
    R: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    let mut intrs = find_intersects(
        pline1,
        pline2,
        &FindIntersectsOptions {
            pline1_aabb_index: Some(pline1_aabb_index),
            pos_equal_eps,
            parallel_test,
            keep_end_intersects,
        },
    );
    let overlapping_slices = sort_and_join_overlapping_intersects(
        &mut intrs.overlapping_intersects,
        pline1,
        pline2,
        pos_equal_eps,
    );

    let pline1_orientation = pline1.orientation();
    let pline2_orientation = pline2.orientation();

    ProcessForBooleanResult {
        overlapping_slices,
        intersects: intrs.basic_intersects,
        pline1_orientation,
        pline2_orientation,
    }
}

#[derive(Debug, Clone, Copy)]
struct SlicePoint<T> {
    pos: Vector2<T>,
    is_start_of_overlapping_slice: bool,
}

impl<T> SlicePoint<T> {
    fn new(pos: Vector2<T>, is_start_of_overlapping_slice: bool) -> Self {
        Self {
            pos,
            is_start_of_overlapping_slice,
        }
    }
}

/// Builds intersection points keyed by segment start index and sorted along each segment.
fn build_intersects_lookup<P, T>(
    pline: &P,
    boolean_info: &ProcessForBooleanResult<T>,
    use_second_index: bool,
    pos_equal_eps: T,
) -> BTreeMap<usize, Vec<SlicePoint<T>>>
where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    let mut intersects_lookup = BTreeMap::<usize, Vec<SlicePoint<T>>>::new();

    // helper function to adjust overlapping slice start point and endpoint indexes for lookup
    let adjust_sp_ep_indexes =
        |sp_idx: &mut usize, sp: Vector2<T>, ep_idx: &mut usize, ep: Vector2<T>| {
            // checking if positioned at end of segment in which case the point should use the next
            // index to match convention used for intersects
            let sp_idx_next = pline.next_wrapping_index(*sp_idx);
            if sp.fuzzy_eq_eps(pline.at(sp_idx_next).pos(), pos_equal_eps) {
                *sp_idx = sp_idx_next;
            }
            let ep_idx_next = pline.next_wrapping_index(*ep_idx);
            if ep.fuzzy_eq_eps(pline.at(ep_idx_next).pos(), pos_equal_eps) {
                *ep_idx = ep_idx_next;
            }
        };

    if use_second_index {
        // using start_index2 from intersects
        for intr in &boolean_info.intersects {
            intersects_lookup
                .entry(intr.start_index2)
                .or_default()
                .push(SlicePoint::new(intr.point, false));
        }

        for overlapping_slice in &boolean_info.overlapping_slices {
            let sp = overlapping_slice.view_data.updated_start.pos();
            let ep = overlapping_slice.view_data.end_point;
            let mut sp_idx = overlapping_slice.start_indexes.1;
            let mut ep_idx = overlapping_slice.end_indexes.1;
            adjust_sp_ep_indexes(&mut sp_idx, sp, &mut ep_idx, ep);

            intersects_lookup
                .entry(sp_idx)
                .or_default()
                .push(SlicePoint::new(sp, true));
            intersects_lookup
                .entry(ep_idx)
                .or_default()
                .push(SlicePoint::new(ep, false));
        }
    } else {
        // use start_index1 from intersects
        for intr in &boolean_info.intersects {
            intersects_lookup
                .entry(intr.start_index1)
                .or_default()
                .push(SlicePoint::new(intr.point, false));
        }

        for overlapping_slice in &boolean_info.overlapping_slices {
            let sp = overlapping_slice.view_data.updated_start.pos();
            let ep = overlapping_slice.view_data.end_point;
            let mut sp_idx = overlapping_slice.start_indexes.0;
            let mut ep_idx = overlapping_slice.end_indexes.0;
            adjust_sp_ep_indexes(&mut sp_idx, sp, &mut ep_idx, ep);

            // overlapping slices are always constructed following the direction of pline2 so if
            // pline1 has opposing direction then sp becomes slice end point and ep becomes slice
            // start point
            let sp_is_slice_start = !overlapping_slice.opposing_directions;
            intersects_lookup
                .entry(sp_idx)
                .or_default()
                .push(SlicePoint::new(sp, sp_is_slice_start));
            intersects_lookup
                .entry(ep_idx)
                .or_default()
                .push(SlicePoint::new(ep, !sp_is_slice_start));
        }
    }

    // sort intersects by distance from segment start vertex, those on top of the start vertex (to
    // pos_equal_eps) first and those on top of the end vertex last: two places are one where each
    // coordinate is within epsilon, so a place on top of the start may be farther from it than one
    // that is not (both nearly sqrt(2) epsilon away), and sorted after it a slice ran back to the
    // start vertex
    for (&i, intr_list) in &mut intersects_lookup {
        let start_pos = pline.at(i).pos();
        let end_pos = pline.at(pline.next_wrapping_index(i)).pos();
        let rank = |p: Vector2<T>| {
            if p.fuzzy_eq_eps(start_pos, pos_equal_eps) {
                0
            } else if p.fuzzy_eq_eps(end_pos, pos_equal_eps) {
                2
            } else {
                1
            }
        };
        intr_list.sort_unstable_by(|intr1, intr2| {
            let dist1 = dist_squared(intr1.pos, start_pos);
            let dist2 = dist_squared(intr2.pos, start_pos);
            rank(intr1.pos)
                .cmp(&rank(intr2.pos))
                .then(dist1.total_cmp(&dist2))
        });
    }

    intersects_lookup
}

/// Slice the given pline at all of its intersects for boolean operations.
///
/// If `use_second_index` is true then the second index of the intersect types is used to correspond
/// with pline, otherwise the first index is used. `point_on_slice_pred` is called on at least one
/// point from each slice, if it returns true then the slice is kept, otherwise it is discarded.
/// `output` is populated with open polylines that represent all the slices.
pub fn slice_at_intersects<P, T, F>(
    pline: &P,
    boolean_info: &ProcessForBooleanResult<T>,
    use_second_index: bool,
    point_on_slice_pred: &mut F,
    output_slices: &mut Vec<BooleanPlineSlice<T>>,
    pos_equal_eps: T,
) where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
    F: FnMut(Vector2<T>) -> bool,
{
    slice_at_intersects_directed(
        pline,
        boolean_info,
        use_second_index,
        &mut |pieces: &mut dyn Iterator<Item = SlicePiece<T>>| {
            pieces
                .next()
                .is_some_and(|piece| point_on_slice_pred(piece.midpoint))
        },
        output_slices,
        pos_equal_eps,
    );
}

/// A piece of a slice along one segment of its source: its midpoint, its direction there (the
/// chord of the piece, which is an arc's direction at its midpoint too), and its bulge.
#[derive(Debug, Clone, Copy)]
pub struct SlicePiece<T> {
    pub midpoint: Vector2<T>,
    pub direction: Vector2<T>,
    /// Its bulge (zero for a line)
    pub bulge: T,
}

impl<T> SlicePiece<T>
where
    T: Real,
{
    fn of(start: PlineVertex<T>, end: PlineVertex<T>) -> Self {
        Self {
            midpoint: seg_midpoint(start, end),
            direction: end.pos() - start.pos(),
            bulge: start.bulge,
        }
    }
}

/// Same as [`slice_at_intersects`] but `slice_pred` is given the pieces of each slice, one along
/// each segment of the source it passes, in order (as asked for: [`slice_at_intersects`] asks for
/// the first piece's midpoint alone), and keeps the slice where it returns true.
pub fn slice_at_intersects_directed<P, T, F>(
    pline: &P,
    boolean_info: &ProcessForBooleanResult<T>,
    use_second_index: bool,
    slice_pred: &mut F,
    output_slices: &mut Vec<BooleanPlineSlice<T>>,
    pos_equal_eps: T,
) where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
    F: FnMut(&mut dyn Iterator<Item = SlicePiece<T>>) -> bool,
{
    let intersects_lookup =
        build_intersects_lookup(pline, boolean_info, use_second_index, pos_equal_eps);

    for (&start_index, intrs_list) in &intersects_lookup {
        let next_index = pline.next_wrapping_index(start_index);
        let start_vertex = pline.at(start_index);
        let end_vertex = pline.at(next_index);

        if intrs_list.len() != 1 {
            // build all the slices between the N intersects in intr_list (N > 1), skipping the
            // first slice (to be processed at the end)
            let first_split =
                seg_split_at_point(start_vertex, end_vertex, intrs_list[0].pos, pos_equal_eps);
            let mut prev_vertex = first_split.split_vertex;
            for i in 1..intrs_list.len() {
                let split =
                    seg_split_at_point(prev_vertex, end_vertex, intrs_list[i].pos, pos_equal_eps);
                // update prev_vertex for next loop iteration
                prev_vertex = split.split_vertex;

                if intrs_list[i - 1].is_start_of_overlapping_slice {
                    // skip overlapping slices
                    continue;
                }

                if split
                    .updated_start
                    .pos()
                    .fuzzy_eq_eps(split.split_vertex.pos(), pos_equal_eps)
                {
                    // slice end points overlap each other, skip slice
                    continue;
                }

                if split
                    .split_vertex
                    .pos()
                    .fuzzy_eq_eps(start_vertex.pos(), pos_equal_eps)
                {
                    // slice ends on top of the segment's start vertex, as its start does (sorted
                    // first): both are that vertex, and the slice is collapsed there, skip slice
                    continue;
                }

                let piece = SlicePiece::of(split.updated_start, split.split_vertex);
                if !slice_pred(&mut std::iter::once(piece)) {
                    // failed predicate, skip slice
                    continue;
                }

                let opl = PlineViewData::create_on_single_segment(
                    pline,
                    start_index,
                    split.updated_start,
                    split.split_vertex.pos(),
                    pos_equal_eps,
                );

                if let Some(s) = opl {
                    output_slices.push(BooleanPlineSlice::from_open_pline_slice(
                        &s,
                        !use_second_index,
                        false,
                    ));
                }
            }
        }

        let last_intr = intrs_list.last().unwrap();

        if last_intr.is_start_of_overlapping_slice {
            // skip overlapping slices
            continue;
        }

        // build the slice between the last intersect in the intr_list and the next intersect found

        let slice_start_vertex = {
            let slice_start_point = last_intr.pos;
            let split =
                seg_split_at_point(start_vertex, end_vertex, slice_start_point, pos_equal_eps);
            split.split_vertex
        };

        let mut index = next_index;
        let mut loop_count = 0;
        let max_loop_count = pline.vertex_count();
        loop {
            if loop_count > max_loop_count {
                // prevent infinite loop
                unreachable!(
                    "loop_count exceeded max_loop_count while creating slices from intersects"
                );
            }
            loop_count += 1;

            // check if segment that starts at current vertex just added to slice has an intersect
            if let Some(next_intr_list) = intersects_lookup.get(&index) {
                // there is an intersect, slice is done
                let intersect_point = next_intr_list[0].pos;

                // every vertex the slice passes, and the start of the segment it starts on, on top of
                // its end point (segments shorter than twice epsilon, both their ends within epsilon
                // of the intersect on each coordinate): the slice is collapsed there, skip slice. Its
                // start, on that segment, is on top of the end point too where the segment is a line;
                // an arc bows out of its chord by at most half the chord, so no part of the slice is
                // farther than about (1 + sqrt(2)) epsilon from the end point. (No view of such a slice
                // is valid: its end point is on top of every vertex it might end the view at.)
                if (0..loop_count).all(|k| {
                    pline
                        .at(pline.fwd_wrapping_index(start_index, k + 1))
                        .pos()
                        .fuzzy_eq_eps(intersect_point, pos_equal_eps)
                }) && start_vertex
                    .pos()
                    .fuzzy_eq_eps(intersect_point, pos_equal_eps)
                {
                    break;
                }

                let slice = BooleanPlineSlice::from_open_pline_slice(
                    &PlineViewData::create(
                        pline,
                        start_index,
                        intersect_point,
                        index,
                        slice_start_vertex,
                        loop_count,
                        pos_equal_eps,
                    ),
                    !use_second_index,
                    false,
                );

                // its pieces: on its first segment, the segments it passes whole, and on the
                // segment it ends on (none where it ends at that segment's start)
                let first = SlicePiece::of(slice.view_data.updated_start, pline.at(next_index));
                let whole = std::iter::successors(Some(next_index), |&j| {
                    Some(pline.next_wrapping_index(j))
                })
                .take_while(|&j| j != index)
                .map(|j| SlicePiece::of(pline.at(j), pline.at(pline.next_wrapping_index(j))));
                let last = std::iter::once_with(|| {
                    (!intersect_point.fuzzy_eq_eps(pline.at(index).pos(), pos_equal_eps)).then(
                        || {
                            let split = seg_split_at_point(
                                pline.at(index),
                                pline.at(pline.next_wrapping_index(index)),
                                intersect_point,
                                pos_equal_eps,
                            );
                            SlicePiece::of(split.updated_start, split.split_vertex)
                        },
                    )
                })
                .flatten();
                let mut pieces = std::iter::once(first).chain(whole).chain(last);
                if slice_pred(&mut pieces) {
                    output_slices.push(slice);
                }

                break;
            }
            // else there is not an intersect, increment index and continue
            index = pline.next_wrapping_index(index);
        }
    }
}

/// Start indices for the ordered groups in [`PrunedSlices::slices_remaining`].
#[derive(Debug, Clone, Copy)]
pub struct SliceStarts {
    /// Start of the non-overlapping slices from the second polyline.
    pub pline2: usize,
    /// Start of the overlapping slices from the first polyline.
    pub pline1_overlapping: usize,
    /// Start of the overlapping slices from the second polyline.
    pub pline2_overlapping: usize,
}

/// Holds all the slices after pruning them for the boolean operation performed. These slices can
/// then be stitched together to form the final result.
pub struct PrunedSlices<T> {
    /// Remaining slices to be stitched together.
    ///
    /// This Vec holds all the slices ordered according to their source and type: first block is
    /// pline1 non-overlapping slices, next block starting at `starts.pline2` is non-overlapping
    /// slices from pline2, next block starting at `starts.pline1_overlapping` is pline1 overlapping
    /// slices, and finally the last block starting at `starts.pline2_overlapping` holds pline2
    /// overlapping slices.
    pub slices_remaining: Vec<BooleanPlineSlice<T>>,
    /// Start indices for each slice group.
    pub starts: SliceStarts,
}

/// Controls which non-overlapping polyline slices are kept during pruning.
///
/// Overlapping slice candidates are retained in every mode for stitch selection.
#[derive(Debug, Clone, Copy)]
pub enum PruneMode {
    /// Keeps each polyline's slices that lie outside the other polyline.
    Union,
    /// Keeps each polyline's slices that lie inside the other polyline.
    Intersection,
    /// Keeps first-polyline slices outside the second and second-polyline slices inside the first.
    FirstMinusSecond,
    /// Keeps first-polyline slices inside the second and second-polyline slices outside the first.
    SecondMinusFirst,
}

/// Prunes slices from polylines based on the specified pruning mode.
///
/// This function slices both polylines at their intersection points and filters the resulting
/// slices based on the pruning mode's requirements.
///
/// The resulting slices are organized into categories:
/// 1. Non-overlapping slices from pline1
/// 2. Non-overlapping slices from pline2
/// 3. Overlapping slices from pline1
/// 4. Overlapping slices from pline2
///
/// These categorized slices can then be stitched together to form the final boolean result.
///
/// # Arguments
///
/// - `pline1`: First polyline
/// - `pline2`: Second polyline
/// - `boolean_info`: Precomputed intersection and overlap information
/// - `mode`: The slice pruning mode to apply
/// - `pos_equal_eps`: Epsilon for position equality comparisons
///
/// # Returns
///
/// A `PrunedSlices` struct containing the filtered slices organized by category.
///
/// # Public Visibility
///
/// This function is public for visualization and testing purposes.
pub fn prune_slices<P, R, T>(
    pline1: &P,
    pline2: &R,
    boolean_info: &ProcessForBooleanResult<T>,
    mode: PruneMode,
    pos_equal_eps: T,
) -> PrunedSlices<T>
where
    P: PlineSource<Num = T> + ?Sized,
    R: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    prune_slices_opt(
        pline1,
        pline2,
        boolean_info,
        mode,
        pos_equal_eps,
        false,
        None,
    )
}

/// Same as [`prune_slices`], and where `coincident_by_side` is true a slice is judged by the first
/// of its pieces that does not lie along the other polyline, and one that lies along it all the
/// way by a point beside it (see [`PlineBooleanOptions::coincident_by_side`]).
pub fn prune_slices_opt<P, R, T>(
    pline1: &P,
    pline2: &R,
    boolean_info: &ProcessForBooleanResult<T>,
    mode: PruneMode,
    pos_equal_eps: T,
    coincident_by_side: bool,
    pline1_aabb_index: Option<&StaticAABB2DIndex<T>>,
) -> PrunedSlices<T>
where
    P: PlineSource<Num = T> + ?Sized,
    R: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    let mut slices_remaining = Vec::new();

    let point_in_pline1 = |pt: Vector2<T>| pline1.winding_number(pt) != 0;
    let point_in_pline2 = |pt: Vector2<T>| pline2.winding_number(pt) != 0;
    // whether a slice lies along the other polyline at its midpoint: within epsilon of it, and in
    // line with it (its half leaving the other's tangent there by less than epsilon), so its
    // midpoint alone cannot say on which side of the other it is (a short slice between two
    // crossings near each other is within epsilon of the other at its midpoint, not along it)
    // (each found by its spatial index where it has one or is large enough to want one, made when
    // first wanted, and not asked of a polyline with no segment of the piece's other kind)
    let (other1, other2) = (
        Along::new(pline1, pline1_aabb_index),
        Along::new(pline2, None),
    );
    // (pieces no longer than twice epsilon passed over in judging a slice, which `lies_along` never
    // finds along)
    let short = coincident_by_side.then(|| pos_equal_eps + pos_equal_eps);
    let along_pline1 =
        |piece: SlicePiece<T>| coincident_by_side && other1.lies_along(piece, pos_equal_eps);
    let along_pline2 =
        |piece: SlicePiece<T>| coincident_by_side && other2.lies_along(piece, pos_equal_eps);
    // a point twice epsilon beside a slice of pline1, on its inside or its outside (pline1's inside
    // is left of its direction where it is counter clockwise)
    let pline1_ccw = boolean_info.pline1_orientation == PlineOrientation::CounterClockwise;
    let beside_pline1 = |pt: Vector2<T>, direction: Vector2<T>, inside: bool| {
        let left = direction.unit_perp().scale(pos_equal_eps + pos_equal_eps);
        if inside == pline1_ccw {
            pt + left
        } else {
            pt - left
        }
    };

    // a slice of either polyline is judged by the first of its pieces not along the other (inside
    // it or not); one all along the other is, of pline1, kept where the result's side of it is (the
    // side outside pline1 for a union, inside for an intersection, ...) as a point beside its first
    // piece is in pline2 or not, and of pline2 discarded (pline1's slice along it is kept where one
    // is)
    let mut pline1_pred = |pieces: &mut dyn Iterator<Item = SlicePiece<T>>| -> bool {
        match judged(pieces, &along_pline2, short) {
            Judged::Empty => false,
            Judged::Off(off) => match mode {
                PruneMode::Union | PruneMode::FirstMinusSecond => !point_in_pline2(off.midpoint),
                PruneMode::Intersection | PruneMode::SecondMinusFirst => {
                    point_in_pline2(off.midpoint)
                }
            },
            Judged::AllAlong(first) => {
                let (pt, direction) = (first.midpoint, first.direction);
                match mode {
                    PruneMode::Union => !point_in_pline2(beside_pline1(pt, direction, false)),
                    PruneMode::Intersection => point_in_pline2(beside_pline1(pt, direction, true)),
                    PruneMode::FirstMinusSecond => {
                        !point_in_pline2(beside_pline1(pt, direction, true))
                    }
                    PruneMode::SecondMinusFirst => {
                        point_in_pline2(beside_pline1(pt, direction, false))
                    }
                }
            }
        }
    };
    slice_at_intersects_directed(
        pline1,
        boolean_info,
        false,
        &mut pline1_pred,
        &mut slices_remaining,
        pos_equal_eps,
    );

    let pline2_start = slices_remaining.len();

    let mut pline2_pred = |pieces: &mut dyn Iterator<Item = SlicePiece<T>>| -> bool {
        match judged(pieces, &along_pline1, short) {
            Judged::Empty | Judged::AllAlong(_) => false,
            Judged::Off(off) => match mode {
                PruneMode::Union | PruneMode::SecondMinusFirst => !point_in_pline1(off.midpoint),
                PruneMode::Intersection | PruneMode::FirstMinusSecond => {
                    point_in_pline1(off.midpoint)
                }
            },
        }
    };
    slice_at_intersects_directed(
        pline2,
        boolean_info,
        true,
        &mut pline2_pred,
        &mut slices_remaining,
        pos_equal_eps,
    );

    let pline1_overlapping = slices_remaining.len();

    // reserve space for set of overlapping slices from both polylines
    slices_remaining.reserve(2 * boolean_info.overlapping_slices.len());

    // add pline1 overlapping slices
    slices_remaining.extend(boolean_info.overlapping_slices.iter().map(|s| {
        BooleanPlineSlice::from_overlapping(pline2, s, s.opposing_directions, pos_equal_eps)
    }));

    let pline2_overlapping = slices_remaining.len();

    // add pline2 overlapping slices (note they are already oriented with same direction as pline2)
    slices_remaining.extend(
        boolean_info
            .overlapping_slices
            .iter()
            .map(|s| BooleanPlineSlice::from_overlapping(pline2, s, false, pos_equal_eps)),
    );

    // Determine set_opposing_direction based on mode
    let set_opposing_direction = match mode {
        PruneMode::Union | PruneMode::Intersection => false,
        PruneMode::FirstMinusSecond | PruneMode::SecondMinusFirst => true,
    };

    if set_opposing_direction != boolean_info.opposing_directions() {
        // invert pline1 directions to match request to set opposing direction
        slices_remaining[0..pline2_start]
            .iter_mut()
            .for_each(|s| s.view_data.inverted_direction = true);
    }

    let starts = SliceStarts {
        pline2: pline2_start,
        pline1_overlapping,
        pline2_overlapping,
    };
    PrunedSlices {
        slices_remaining,
        starts,
    }
}
/// How a slice is judged: by its first piece not along the other polyline, or, all along it, by its
/// first piece along it
enum Judged<T> {
    Empty,
    Off(SlicePiece<T>),
    AllAlong(SlicePiece<T>),
}

/// How a slice is judged by its pieces. Where `short` is given (`coincident_by_side`), a piece no
/// longer than it is passed over: too short to be found along the other polyline, and as near it at
/// its midpoint as a piece along it, so it cannot say which side of the other the slice is (a slice
/// along the other, its first piece the 1.5 epsilon from a crossing to a vertex, was judged by that
/// piece's midpoint, and both copies of it dropped). A slice of short pieces only is judged by its
/// first, as without `short`.
fn judged<T>(
    pieces: &mut dyn Iterator<Item = SlicePiece<T>>,
    along: &dyn Fn(SlicePiece<T>) -> bool,
    short: Option<T>,
) -> Judged<T>
where
    T: Real,
{
    let (mut first, mut first_along) = (None, None);
    for piece in pieces {
        first.get_or_insert(piece);
        if short.is_some_and(|s| piece.direction.length() <= s) {
            continue;
        }
        if !along(piece) {
            return Judged::Off(piece);
        }
        first_along.get_or_insert(piece);
    }
    match (first_along, first) {
        (Some(piece), _) => Judged::AllAlong(piece),
        (None, Some(piece)) => Judged::Off(piece),
        (None, None) => Judged::Empty,
    }
}

/// A polyline asked whether pieces of the other's slices lie along it: its spatial index (given,
/// or made when first wanted where it has more than a few segments) and which kinds of segment it
/// has (found when first wanted)
struct Along<'a, S, T>
where
    S: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    pline: &'a S,
    given: Option<&'a StaticAABB2DIndex<T>>,
    made: std::cell::OnceCell<Option<StaticAABB2DIndex<T>>>,
    kinds: std::cell::OnceCell<(bool, bool)>,
}

impl<'a, S, T> Along<'a, S, T>
where
    S: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    /// Segments below which a polyline is searched whole rather than by an index made for it
    const INDEXED_FROM: usize = 16;

    fn new(pline: &'a S, given: Option<&'a StaticAABB2DIndex<T>>) -> Self {
        Self {
            pline,
            given,
            made: std::cell::OnceCell::new(),
            kinds: std::cell::OnceCell::new(),
        }
    }

    fn index(&self) -> Option<&StaticAABB2DIndex<T>> {
        self.given.or_else(|| {
            self.made
                .get_or_init(|| {
                    (self.pline.vertex_count() >= Self::INDEXED_FROM)
                        .then(|| self.pline.create_approx_aabb_index())
                })
                .as_ref()
        })
    }

    /// The segment nearest `point` (its start index and the point on it), where one is within
    /// `pos_equal_eps`: the first of those equally near, as `closest_point` takes it
    fn nearest(&self, point: Vector2<T>, pos_equal_eps: T) -> Option<(usize, Vector2<T>)> {
        let Some(index) = self.index() else {
            return self
                .pline
                .closest_point(point, pos_equal_eps)
                .filter(|c| c.distance < pos_equal_eps)
                .map(|c| (c.seg_start_index, c.seg_point));
        };
        let mut near = index.query(
            point.x - pos_equal_eps,
            point.y - pos_equal_eps,
            point.x + pos_equal_eps,
            point.y + pos_equal_eps,
        );
        near.sort_unstable();
        let mut best: Option<(usize, Vector2<T>, T)> = None;
        for i in near {
            let v1 = self.pline.at(i);
            let v2 = self.pline.at(self.pline.next_wrapping_index(i));
            let on = seg_closest_point(v1, v2, point, pos_equal_eps);
            let d2 = dist_squared(on, point);
            if best.is_none_or(|(_, _, b)| d2 < b) {
                best = Some((i, on, d2));
            }
        }
        best.filter(|&(_, _, d2)| d2.sqrt() < pos_equal_eps)
            .map(|(i, on, _)| (i, on))
    }

    fn has(&self, arcs: bool) -> bool {
        let (lines, arcs_found) = *self.kinds.get_or_init(|| {
            let mut kinds = (false, false);
            for i in 0..self.pline.vertex_count() {
                if self.pline.at(i).bulge_is_zero() {
                    kinds.0 = true;
                } else {
                    kinds.1 = true;
                }
            }
            kinds
        });
        if arcs { arcs_found } else { lines }
    }

    /// Whether a piece of a slice lies along `other` where the two are not found as overlapping: a
    /// line along an arc, or an arc along a line (overlapping lines and arcs of one circle are found as
    /// overlaps). It is longer than twice `pos_equal_eps`, its midpoint is within `pos_equal_eps` of
    /// `other`'s segment of the other kind, and its half leaves that segment's tangent there, with the
    /// bow of the arc of the two over its length, by less than `pos_equal_eps` (so the two are within
    /// about that of each other all along it: a line along an arc of radius R only for a length L with
    /// L squared over 8 R within it).
    fn lies_along(&self, piece: SlicePiece<T>, pos_equal_eps: T) -> bool {
        let (point, direction) = (piece.midpoint, piece.direction);
        let piece_is_arc = !piece.bulge.is_zero();
        if !self.has(!piece_is_arc) {
            return false;
        }
        let Some((at, seg_point)) = self.nearest(point, pos_equal_eps) else {
            return false;
        };
        let other = self.pline;
        let v1 = other.at(at);
        let v2 = other.at(other.next_wrapping_index(at));
        if v1.bulge_is_zero() != piece_is_arc {
            return false;
        }
        // (and the bow of whichever is the arc over the piece's length: the piece's own sagitta, chord
        // times half its bulge, or the other arc's, the length squared over eight times its radius)
        let mut other_radius = T::zero();
        let tangent = if v1.bulge_is_zero() {
            v2.pos() - v1.pos()
        } else {
            let (radius, center) = seg_arc_radius_and_center(v1, v2);
            other_radius = radius;
            let radial = (seg_point - center).perp();
            if v1.bulge < T::zero() {
                -radial
            } else {
                radial
            }
        };
        // (a piece no longer than twice epsilon is a place, not a run along another: its midpoint is
        // within epsilon of its ends, which are on the other)
        let (length, tangent_length) = (direction.length(), tangent.length());
        if length <= pos_equal_eps + pos_equal_eps || tangent_length == T::zero() {
            return false;
        }
        let sin = direction.perp_dot(tangent) / (length * tangent_length);
        let bow = if piece_is_arc {
            length * piece.bulge.abs() / T::two()
        } else {
            length * length / (T::from(8.0).unwrap() * other_radius)
        };
        (sin * length / T::two()).abs() + bow < pos_equal_eps
    }
}

pub trait StitchSelector {
    fn select(&self, current_slice_idx: usize, available_idx: &[usize]) -> Option<usize>;
}

#[derive(Debug, Clone)]
pub struct OrAndStitchSelector {
    starts: SliceStarts,
}

impl OrAndStitchSelector {
    #[must_use]
    pub fn new(starts: SliceStarts) -> Self {
        Self { starts }
    }

    #[must_use]
    pub fn from_pruned_slices<T>(pruned_slices: &PrunedSlices<T>) -> Self {
        Self::new(pruned_slices.starts)
    }
}

impl StitchSelector for OrAndStitchSelector {
    fn select(&self, current_slice_idx: usize, available_idx: &[usize]) -> Option<usize> {
        let is_pline1_idx = current_slice_idx < self.starts.pline2
            || (current_slice_idx >= self.starts.pline1_overlapping
                && current_slice_idx < self.starts.pline2_overlapping);

        let first_available = || Some(available_idx[0]);

        let available = || available_idx.iter().copied();

        if is_pline1_idx {
            // attempt to stitch to non-overlapping pline2 slice
            available()
                .find(|&i| i >= self.starts.pline2 && i < self.starts.pline1_overlapping)
                // attempt to stitch to non-overlapping pline1 slice
                .or_else(|| available().find(|&i| i < self.starts.pline2))
                // just use first available
                .or_else(first_available)
        } else {
            // attempt to stitch to non-overlapping pline1 slice
            available()
                .find(|&i| i < self.starts.pline2)
                // attempt to stitch to non-overlapping pline2 slice
                .or_else(|| {
                    available()
                        .find(|&i| i >= self.starts.pline2 && i < self.starts.pline1_overlapping)
                })
                // just use first available
                .or_else(first_available)
        }
    }
}

pub struct NotXorStitchSelector {
    starts: SliceStarts,
}

impl NotXorStitchSelector {
    #[must_use]
    pub fn new(starts: SliceStarts) -> Self {
        Self { starts }
    }

    #[must_use]
    pub fn from_pruned_slices<T>(pruned_slices: &PrunedSlices<T>) -> Self {
        Self::new(pruned_slices.starts)
    }

    fn idx_for_pline1_slice(&self, available_idx: &[usize]) -> Option<usize> {
        available_idx
            .iter()
            .copied()
            .find(|&i| i < self.starts.pline2)
    }

    fn idx_for_pline2_slice(&self, available_idx: &[usize]) -> Option<usize> {
        available_idx
            .iter()
            .copied()
            .find(|&i| i >= self.starts.pline2 && i < self.starts.pline1_overlapping)
    }
}

impl StitchSelector for NotXorStitchSelector {
    fn select(&self, current_slice_idx: usize, available_idx: &[usize]) -> Option<usize> {
        if current_slice_idx >= self.starts.pline1_overlapping {
            // current slice is overlapping
            if current_slice_idx < self.starts.pline2_overlapping {
                // current overlapping slice is from pline1
                // attempt to stitch to slice from pline2 then to
                // pline1 and if both fail then return None (stitching overlapping to overlapping is
                // never valid)
                return self
                    .idx_for_pline2_slice(available_idx)
                    .or_else(|| self.idx_for_pline1_slice(available_idx));
            }
            // else current overlapping slice is from pline2
            // attempt to stitch to slice from pline1 then to slice from pline2 and if both fail
            // then return None (stitching overlapping to overlapping is never valid)
            return self
                .idx_for_pline1_slice(available_idx)
                .or_else(|| self.idx_for_pline2_slice(available_idx));
        }

        // else current slice is not overlapping
        if current_slice_idx < self.starts.pline2 {
            // current slice is from pline1, attempt to stitch to slice from pline2 and if not
            // possible then just return first available
            return self
                .idx_for_pline2_slice(available_idx)
                .or_else(|| Some(available_idx[0]));
        }

        // else current slice is from pline2, attempt to stitch to slice from pline1 and if not
        // possible then just return first available
        self.idx_for_pline1_slice(available_idx)
            .or_else(|| Some(available_idx[0]))
    }
}

/// Stitches open polyline slices together into closed polylines. The open polylines must be
/// ordered/agree on direction (every start point connects with an end point). `stitch_selector` is
/// used to determine priority of stitching in the case multiple possibilities exist.
pub fn stitch_slices_into_closed_polylines<P, R, T, S, O>(
    slices: &[BooleanPlineSlice<T>],
    source_pline1: &P,
    source_pline2: &R,
    stitch_selector: &S,
    pos_equal_eps: T,
    collapsed_area_eps: Option<T>,
) -> Vec<BooleanResultPline<O>>
where
    P: PlineSource<Num = T> + ?Sized,
    R: PlineSource<Num = T> + ?Sized,
    T: Real,
    S: StitchSelector,
    O: PlineCreation<Num = T>,
{
    let mut result = Vec::new();
    if slices.is_empty() {
        return result;
    }

    // slice start points
    let start_points: Vec<Vector2<T>> = slices
        .iter()
        .map(|slice| {
            if slice.view_data.inverted_direction {
                slice.view_data.end_point
            } else {
                slice.view_data.updated_start.pos()
            }
        })
        .collect();

    // load all the slice start points into spatial index
    let aabb_index = {
        let mut builder = StaticAABB2DIndexBuilder::new(slices.len());

        for pt in &start_points {
            builder.add(pt.x, pt.y, pt.x, pt.y);
        }

        builder.build().unwrap()
    };

    let mut visited_slice_idx = vec![false; slices.len()];

    let mut close_pline = |mut pline: O, subslices: Vec<BooleanPlineSlice<T>>| {
        // sanity assert (start should connect back with end)
        debug_assert!(
            pline
                .at(0)
                .pos()
                .fuzzy_eq_eps(pline.last().unwrap().pos(), pos_equal_eps)
        );

        if pline.vertex_count() < 3 {
            // skip slice in case of just two vertexes on top of each other
            return;
        }
        pline.remove_last();
        pline.set_is_closed(true);
        if let Some(collapsed_area) = collapsed_area_eps
            && pline.area().abs() < collapsed_area
        {
            // skip slice with area less than collapsed_area_eps
            return;
        }
        result.push(BooleanResultPline::new(pline, subslices));
    };

    let mut query_results = Vec::new();
    let mut query_stack = Vec::with_capacity(8);

    let slice_to_pline = |s: &BooleanPlineSlice<T>| {
        if s.source_is_pline1 {
            O::create_from_remove_repeat(&s.view(source_pline1), pos_equal_eps)
        } else {
            O::create_from_remove_repeat(&s.view(source_pline2), pos_equal_eps)
        }
    };

    let stitch_slice_onto = |s: &BooleanPlineSlice<T>, target: &mut O| {
        if s.source_is_pline1 {
            target.extend_remove_repeat(&s.view(source_pline1), pos_equal_eps);
        } else {
            target.extend_remove_repeat(&s.view(source_pline2), pos_equal_eps);
        }
    };

    // loop through all slice indexes
    for i in 0..slices.len() {
        if visited_slice_idx[i] {
            continue;
        }
        visited_slice_idx[i] = true;

        let s = slices[i];
        let mut current_pline: O = slice_to_pline(&s);
        let mut subslices = vec![s];

        let beginning_slice_idx = i;
        let mut current_slice_idx = i;
        let mut loop_count = 0;
        let max_loop_count = slices.len();
        loop {
            if loop_count > max_loop_count {
                // prevent infinite loop
                unreachable!(
                    "loop_count exceeded max_loop_count while creating closed polylines from slices"
                );
            }
            loop_count += 1;

            query_results.clear();
            let ep = current_pline.last().unwrap().pos();
            let mut query_visitor = |i: usize| {
                // skip already visited, and starts not fuzzy equal to the end point: the query box
                // is only a first filter, its bounds `ep -/+ pos_equal_eps` are rounded and may take
                // in a start just more than `pos_equal_eps` away on an axis
                if (i == beginning_slice_idx || !visited_slice_idx[i])
                    && start_points[i].fuzzy_eq_eps(ep, pos_equal_eps)
                {
                    query_results.push(i);
                }
            };

            aabb_index.visit_query_with_stack(
                ep.x - pos_equal_eps,
                ep.y - pos_equal_eps,
                ep.x + pos_equal_eps,
                ep.y + pos_equal_eps,
                &mut query_visitor,
                &mut query_stack,
            );

            if query_results.is_empty() {
                // may arrive here due to epsilon/thresholds around overlapping segments,
                // discard the pline
                break;
            }

            match stitch_selector.select(current_slice_idx, &query_results) {
                None => {
                    // discard current polyline
                    break;
                }
                Some(connected_slice_idx) if connected_slice_idx == beginning_slice_idx => {
                    // connected back to beginning, close pline and add to result
                    close_pline(current_pline, subslices);
                    break;
                }
                Some(connected_slice_idx) => {
                    let s = slices[connected_slice_idx];
                    current_pline.remove_last();
                    stitch_slice_onto(&s, &mut current_pline);
                    visited_slice_idx[connected_slice_idx] = true;
                    subslices.push(s);

                    // continue stitching slices to current pline, using last stitched index to find
                    // next
                    current_slice_idx = connected_slice_idx;
                }
            }
        }
    }

    let mut composite_userdata: Vec<u64> = Vec::new();
    composite_userdata.extend(source_pline1.get_userdata_values());
    composite_userdata.extend(source_pline2.get_userdata_values());

    for result_item in &mut result {
        result_item
            .pline
            .set_userdata_values(composite_userdata.iter().copied());
    }

    result
}

/// Perform boolean operation between two polylines using parameters given.
pub fn polyline_boolean<P, R, O, T>(
    pline1: &P,
    pline2: &R,
    operation: BooleanOp,
    options: &PlineBooleanOptions<T>,
) -> BooleanResult<O>
where
    P: PlineSource<Num = T> + ?Sized,
    R: PlineSource<Num = T> + ?Sized,
    T: Real,
    O: PlineCreation<Num = T>,
{
    if pline1.vertex_count() < 2
        || !pline1.is_closed()
        || pline2.vertex_count() < 2
        || !pline2.is_closed()
    {
        return BooleanResult::empty(BooleanResultInfo::InvalidInput);
    }

    let constructed_index;
    let pline1_aabb_index = if let Some(x) = options.pline1_aabb_index {
        x
    } else {
        constructed_index = pline1.create_approx_aabb_index();
        &constructed_index
    };

    let boolean_info = process_for_boolean(
        pline1,
        pline2,
        pline1_aabb_index,
        options.pos_equal_eps,
        options.parallel_test,
        options.keep_end_intersects,
    );

    // helper functions (assuming no intersects between pline1 and pline2)
    let is_pline1_in_pline2 = || pline2.winding_number(pline1.at(0).pos()) != 0;
    let is_pline2_in_pline1 = || pline1.winding_number(pline2.at(0).pos()) != 0;

    let pos_equal_eps = options.pos_equal_eps;
    let collapsed_area_eps = options.collapsed_area_eps;

    match operation {
        BooleanOp::Or => {
            if boolean_info.completely_overlapping() {
                // pline1 completely overlapping pline2 just return pline2
                BooleanResult::from_whole_plines(
                    vec![O::create_from(pline2)],
                    Vec::new(),
                    BooleanResultInfo::Overlapping,
                )
            } else if !boolean_info.any_intersects() {
                // no intersects, returning only one pline if one is inside other or both if they
                // are completely disjoint
                if is_pline1_in_pline2() {
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline2)],
                        Vec::new(),
                        BooleanResultInfo::Pline1InsidePline2,
                    )
                } else if is_pline2_in_pline1() {
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline1)],
                        Vec::new(),
                        BooleanResultInfo::Pline2InsidePline1,
                    )
                } else {
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline1), O::create_from(pline2)],
                        Vec::new(),
                        BooleanResultInfo::Disjoint,
                    )
                }
            } else {
                // keep all slices of pline1 that are not in pline2 and all slices of pline2 that
                // are not in pline1
                let pruned_slices = prune_slices_opt(
                    pline1,
                    pline2,
                    &boolean_info,
                    PruneMode::Union,
                    pos_equal_eps,
                    options.coincident_by_side,
                    Some(pline1_aabb_index),
                );

                let stitch_selector = OrAndStitchSelector::from_pruned_slices(&pruned_slices);

                let remaining: Vec<BooleanResultPline<O>> = stitch_slices_into_closed_polylines(
                    &pruned_slices.slices_remaining,
                    pline1,
                    pline2,
                    &stitch_selector,
                    pos_equal_eps,
                    collapsed_area_eps,
                );

                let mut pos_plines = Vec::new();
                let mut neg_plines = Vec::new();

                for result_pline in remaining {
                    let orientation = result_pline.pline.orientation();
                    if orientation == boolean_info.pline2_orientation {
                        // orientation stayed the same, therefore it represents positive space
                        pos_plines.push(result_pline);
                    } else {
                        // orientation inverted from original, therefore it represents negative
                        // space
                        neg_plines.push(result_pline);
                    }
                }

                BooleanResult::new(pos_plines, neg_plines, BooleanResultInfo::Intersected)
            }
        }
        BooleanOp::And => {
            if boolean_info.completely_overlapping() {
                // pline1 completely overlapping pline2 just return pline2
                BooleanResult::from_whole_plines(
                    vec![O::create_from(pline2)],
                    Vec::new(),
                    BooleanResultInfo::Overlapping,
                )
            } else if !boolean_info.any_intersects() {
                // no intersects, returning only one pline if one is inside other or none if they
                // are completely disjoint
                if is_pline1_in_pline2() {
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline1)],
                        Vec::new(),
                        BooleanResultInfo::Pline1InsidePline2,
                    )
                } else if is_pline2_in_pline1() {
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline2)],
                        Vec::new(),
                        BooleanResultInfo::Pline2InsidePline1,
                    )
                } else {
                    BooleanResult::empty(BooleanResultInfo::Disjoint)
                }
            } else {
                // keep all slices from pline1 that are in pline2 and all slices from pline2 that
                // are in pline1
                let pruned_slices = prune_slices_opt(
                    pline1,
                    pline2,
                    &boolean_info,
                    PruneMode::Intersection,
                    pos_equal_eps,
                    options.coincident_by_side,
                    Some(pline1_aabb_index),
                );

                let stitch_selector = OrAndStitchSelector::from_pruned_slices(&pruned_slices);
                let pos_plines = stitch_slices_into_closed_polylines(
                    &pruned_slices.slices_remaining,
                    pline1,
                    pline2,
                    &stitch_selector,
                    pos_equal_eps,
                    collapsed_area_eps,
                );

                BooleanResult::new(pos_plines, Vec::new(), BooleanResultInfo::Intersected)
            }
        }
        BooleanOp::Not => {
            if boolean_info.completely_overlapping() {
                // completely overlapping, nothing is left
                BooleanResult::empty(BooleanResultInfo::Overlapping)
            } else if !boolean_info.any_intersects() {
                if is_pline1_in_pline2() {
                    // everything is subtracted (nothing left)
                    BooleanResult::empty(BooleanResultInfo::Pline1InsidePline2)
                } else if is_pline2_in_pline1() {
                    // negative space island created inside pline1
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline1)],
                        vec![O::create_from(pline2)],
                        BooleanResultInfo::Pline2InsidePline1,
                    )
                } else {
                    // disjoint
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline1)],
                        Vec::new(),
                        BooleanResultInfo::Disjoint,
                    )
                }
            } else {
                // keep all slices from pline1 that are not in pline2 and all slices on pline2 that
                // are in pline1
                let pruned_slices = prune_slices_opt(
                    pline1,
                    pline2,
                    &boolean_info,
                    PruneMode::FirstMinusSecond,
                    pos_equal_eps,
                    options.coincident_by_side,
                    Some(pline1_aabb_index),
                );

                let stitch_selector = NotXorStitchSelector::from_pruned_slices(&pruned_slices);

                let pos_plines = stitch_slices_into_closed_polylines(
                    &pruned_slices.slices_remaining,
                    pline1,
                    pline2,
                    &stitch_selector,
                    pos_equal_eps,
                    collapsed_area_eps,
                );

                BooleanResult::new(pos_plines, Vec::new(), BooleanResultInfo::Intersected)
            }
        }
        BooleanOp::Xor => {
            if boolean_info.completely_overlapping() {
                BooleanResult::empty(BooleanResultInfo::Overlapping)
            } else if !boolean_info.any_intersects() {
                if is_pline1_in_pline2() {
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline2)],
                        vec![O::create_from(pline1)],
                        BooleanResultInfo::Pline1InsidePline2,
                    )
                } else if is_pline2_in_pline1() {
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline1)],
                        vec![O::create_from(pline2)],
                        BooleanResultInfo::Pline2InsidePline1,
                    )
                } else {
                    // disjoint
                    BooleanResult::from_whole_plines(
                        vec![O::create_from(pline1), O::create_from(pline2)],
                        Vec::new(),
                        BooleanResultInfo::Disjoint,
                    )
                }
            } else {
                // collect pline1 NOT pline2 results
                let pruned_slices1 = prune_slices_opt(
                    pline1,
                    pline2,
                    &boolean_info,
                    PruneMode::FirstMinusSecond,
                    pos_equal_eps,
                    options.coincident_by_side,
                    Some(pline1_aabb_index),
                );

                let stitch_selector1 = NotXorStitchSelector::from_pruned_slices(&pruned_slices1);
                let mut remaining1 = stitch_slices_into_closed_polylines(
                    &pruned_slices1.slices_remaining,
                    pline1,
                    pline2,
                    &stitch_selector1,
                    pos_equal_eps,
                    collapsed_area_eps,
                );

                // collect pline2 NOT pline1 results
                let pruned_slices2 = prune_slices_opt(
                    pline1,
                    pline2,
                    &boolean_info,
                    PruneMode::SecondMinusFirst,
                    pos_equal_eps,
                    options.coincident_by_side,
                    Some(pline1_aabb_index),
                );

                let stitch_selector2 = NotXorStitchSelector::from_pruned_slices(&pruned_slices2);
                let remaining2 = stitch_slices_into_closed_polylines(
                    &pruned_slices2.slices_remaining,
                    pline1,
                    pline2,
                    &stitch_selector2,
                    pos_equal_eps,
                    collapsed_area_eps,
                );

                remaining1.extend(remaining2);
                BooleanResult::new(remaining1, Vec::new(), BooleanResultInfo::Intersected)
            }
        }
    }
}
