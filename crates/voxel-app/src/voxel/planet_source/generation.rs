use bevy::{math::{DMat3, DVec3}, prelude::*};
use smallvec::SmallVec;
use tracy_client::span;
use bile_math::NonZeroRegion;
use voxel_data::voxels::{VoxelRef, VoxelType, Voxels};
use voxel_mass::{CenterOfMass, InertiaTensor, Mass, MassProperties, RotationalInertia};
use voxel_tasks::CancellationToken;

use basic_voxel::{BasicVoxel, LodVoxel};

use super::config::{TILE_INWARD_DEPTH, TILE_OUTWARD_HEIGHT, TILE_SHAPE_EPSILON};
use super::tiles::{PlanetTile, planet_tiles};

const PLANET_VOXEL_MASS: u32 = 100;

pub(super) fn planet_voxel(_pos: IVec3) -> BasicVoxel {
	BasicVoxel { color: [200, 100, 30, 255], mass: PLANET_VOXEL_MASS }
}

pub(super) fn planet_lod_voxel(_pos: IVec3) -> LodVoxel {
	LodVoxel::solid([200, 100, 30, 255])
}

fn div_ceil_uvec3(value: UVec3, divisor: u32) -> UVec3 {
	UVec3::new(value.x.div_ceil(divisor), value.y.div_ceil(divisor), value.z.div_ceil(divisor))
}

pub(super) fn build_planet_region<V: VoxelType>(
	tile_index: usize,
	region: NonZeroRegion,
	lod: u8,
	negative_areas: &[NonZeroRegion],
	cancellation: &CancellationToken,
	sample: impl Fn(IVec3) -> V,
) -> Option<Voxels> {
	let _zone = span!("planet build region");
	let tile = planet_tiles().get(tile_index)?;
	let active_region = region.intersection(tile.bounds)?;
	let step = 1i32.checked_shl(lod as u32)?;
	let grid_min = (active_region.min() - region.min()).div_euclid(IVec3::splat(step));
	let grid_max = (active_region.max() - region.min()).div_euclid(IVec3::splat(step));
	let grid_origin = region.min() + grid_min * step;
	let grid_offset = grid_min.as_uvec3();
	let extent = (grid_max - grid_min + IVec3::ONE).as_uvec3();
	let grid_end = grid_offset.as_ivec3() + extent.as_ivec3();
	let sample_origin = region.min() + IVec3::splat(step / 2);
	let neg_grid_bounds = |neg: NonZeroRegion| {
		let lo = (neg.min() - sample_origin + IVec3::splat(step - 1)).div_euclid(IVec3::splat(step));
		let hi = (neg.end() - sample_origin + IVec3::splat(step - 1)).div_euclid(IVec3::splat(step));
		(lo, hi)
	};
	if negative_areas.iter().any(|&neg| {
		let (lo, hi) = neg_grid_bounds(neg);
		lo.cmple(grid_offset.as_ivec3()).all() && hi.cmpge(grid_end).all()
	}) {
		return None;
	}

	let voxel = sample(IVec3::ZERO);
	let voxel_ref = voxel.get_ref();
	let mut areas: Vec<(UVec3, UVec3, VoxelRef<'_>)> = Vec::new();

	if extent.x <= 2 && extent.y <= 2 {
		for_each_shape_column(tile, grid_origin, step, extent, |x, y, z0, z1| {
			let pos = grid_offset + UVec3::new(x as u32, y as u32, z0 as u32);
			let size = UVec3::new(1, 1, (z1 - z0) as u32);
			areas.push((pos, size, voxel_ref));
		});
	} else {
		for_each_region_box(tile, grid_origin, step, extent, cancellation, |x, y, z, w, h, d| {
			areas.push((
				grid_offset + UVec3::new(x as u32, y as u32, z as u32),
				UVec3::new(w as u32, h as u32, d as u32),
				voxel_ref,
			));
		});
	}

	if cancellation.is_cancelled() || areas.is_empty() {
		return None;
	}
	let mut voxels = Voxels::new::<V>();
	voxels.add_areas(&areas);
	let max_grid = div_ceil_uvec3(region.size(), step as u32).as_ivec3();
	for &neg in negative_areas {
		if cancellation.is_cancelled() { return None; }
		let (lo, hi) = neg_grid_bounds(neg);
		let lo = lo.max(IVec3::ZERO);
		let hi = hi.min(max_grid);
		if let Some(clear_region) = NonZeroRegion::from_min_end(lo, hi) {
			voxels.remove_area(clear_region.min().as_uvec3(), clear_region.size());
		}
	}
	(!voxels.is_empty()).then_some(voxels)
}

fn for_each_region_box(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent: UVec3,
	cancellation: &CancellationToken,
	mut push_box: impl FnMut(usize, usize, usize, usize, usize, usize),
) {
	assert!(tile.halfspaces.len() <= 64, "planet tile has more than 64 halfspaces");
	let extent_x = extent.x as usize;
	let extent_y = extent.y as usize;
	let extent_z = extent.z as i32;
	if extent_x == 0 || extent_y == 0 || extent_z <= 0 { return; }

	let (z0_base, z1_base) = cell_z_bases(origin.z, step);
	let slab_z0 = z_index(-TILE_INWARD_DEPTH as f32, z0_base, step, extent_z);
	let slab_z1 = z_index(TILE_OUTWARD_HEIGHT as f32, z1_base, step, extent_z);
	if slab_z0 >= slab_z1 { return; }

	let active_mask = if tile.halfspaces.len() == 64 {
		u64::MAX
	} else {
		(1u64 << tile.halfspaces.len()) - 1
	};

	emit_region_boxes_recursive(
		tile,
		origin,
		step,
		extent_z,
		z0_base,
		z1_base,
		0,
		0,
		extent_x,
		extent_y,
		slab_z0,
		slab_z1,
		active_mask,
		cancellation,
		&mut push_box,
	);
}

/// Returns `(z0_base, z1_base)` such that a cell `iz` spans `lod = 0` sample
/// centers `[origin_z + iz * step + 0.5, origin_z + (iz + 1) * step - 0.5]`.
/// At `step == 1`, both bases equal `origin_z as f32 + 0.5`.
#[inline(always)]
fn cell_z_bases(origin_z: i32, step: i32) -> (f32, f32) {
	(origin_z as f32 + (step - 1) as f32 + 0.5, origin_z as f32 + 0.5)
}

#[inline(always)]
fn axis_cell_range(origin: i32, start_cell: usize, cell_count: usize, step: i32) -> (f32, f32) {
	let lo = (origin + start_cell as i32 * step) as f32 + 0.5;
	let hi = (origin + (start_cell + cell_count) as i32 * step - 1) as f32 + 0.5;
	(lo, hi)
}

#[inline(always)]
fn z_index(z: f32, sample_base_z: f32, step: i32, extent_z: i32) -> i32 {
	(((z - sample_base_z) / step as f32).ceil() as i32).clamp(0, extent_z)
}

fn split_size(size: usize) -> usize {
	let mut half = 16;
	while half * 2 < size {
		half *= 2;
	}
	half
}

fn emit_region_boxes_recursive(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent_z: i32,
	z0_base: f32,
	z1_base: f32,
	bx: usize,
	by: usize,
	bw: usize,
	bh: usize,
	clamp_z0: i32,
	clamp_z1: i32,
	active_mask: u64,
	cancellation: &CancellationToken,
	push_box: &mut impl FnMut(usize, usize, usize, usize, usize, usize),
) {
	if clamp_z0 >= clamp_z1 || bw == 0 || bh == 0 || cancellation.is_cancelled() { return; }

	let (x_lo, x_hi) = axis_cell_range(origin.x, bx, bw, step);
	let (y_lo, y_hi) = axis_cell_range(origin.y, by, bh, step);

	let mut child_mask = active_mask;
	let mut max_z0 = clamp_z0;
	let mut min_z1 = clamp_z1;
	let mut bits = active_mask;
	while bits != 0 {
		let idx = bits.trailing_zeros() as usize;
		bits &= bits - 1;
		let h = &tile.halfspaces[idx];
		let (x_min, x_max) = if h.normal.x >= 0.0 { (x_lo, x_hi) } else { (x_hi, x_lo) };
		let (y_min, y_max) = if h.normal.y >= 0.0 { (y_lo, y_hi) } else { (y_hi, y_lo) };
		let base_max = h.normal.x * x_max + h.normal.y * y_max + h.offset;
		let base_min = h.normal.x * x_min + h.normal.y * y_min + h.offset;

		if h.normal.z > 1e-6 {
			let bound_lo = (-TILE_SHAPE_EPSILON - base_max) / h.normal.z;
			if z_index(bound_lo, z0_base, step, extent_z) >= clamp_z1 { return; }
			let bound_hi = (-TILE_SHAPE_EPSILON - base_min) / h.normal.z;
			let z0_hi = z_index(bound_hi, z0_base, step, extent_z);
			if z0_hi <= clamp_z0 {
				child_mask &= !(1u64 << idx);
			} else {
				max_z0 = max_z0.max(z0_hi);
			}
		} else if h.normal.z < -1e-6 {
			let bound_hi = (-TILE_SHAPE_EPSILON - base_max) / h.normal.z;
			if z_index(bound_hi, z1_base, step, extent_z) <= clamp_z0 { return; }
			let bound_lo = (-TILE_SHAPE_EPSILON - base_min) / h.normal.z;
			let z1_lo = z_index(bound_lo, z1_base, step, extent_z);
			if z1_lo >= clamp_z1 {
				child_mask &= !(1u64 << idx);
			} else {
				min_z1 = min_z1.min(z1_lo);
			}
		} else if base_max < -TILE_SHAPE_EPSILON {
			return;
		} else if base_min >= -TILE_SHAPE_EPSILON {
			child_mask &= !(1u64 << idx);
		} else {
			min_z1 = clamp_z0;
		}
	}

	if child_mask == 0 {
		push_box(bx, by, clamp_z0 as usize, bw, bh, (clamp_z1 - clamp_z0) as usize);
		return;
	}

	if bw <= 16 && bh <= 16 {
		emit_leaf_block_boxes(
			tile,
			origin,
			step,
			extent_z,
			z0_base,
			z1_base,
			bx,
			by,
			bw,
			bh,
			clamp_z0,
			clamp_z1,
			child_mask,
			push_box,
		);
		return;
	}

	let bz = (max_z0 + 15) & !15;
	let bz_end = min_z1 & !15;
	if bz < bz_end {
		push_box(bx, by, bz as usize, bw, bh, (bz_end - bz) as usize);
		split_and_recurse_xy(
			tile, origin, step, extent_z, z0_base, z1_base, bx, by, bw, bh,
			clamp_z0, bz, child_mask, cancellation, push_box,
		);
		split_and_recurse_xy(
			tile, origin, step, extent_z, z0_base, z1_base, bx, by, bw, bh,
			bz_end, clamp_z1, child_mask, cancellation, push_box,
		);
	} else {
		split_and_recurse_xy(
			tile, origin, step, extent_z, z0_base, z1_base, bx, by, bw, bh,
			clamp_z0, clamp_z1, child_mask, cancellation, push_box,
		);
	}
}

fn split_and_recurse_xy(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent_z: i32,
	z0_base: f32,
	z1_base: f32,
	bx: usize,
	by: usize,
	bw: usize,
	bh: usize,
	clamp_z0: i32,
	clamp_z1: i32,
	active_mask: u64,
	cancellation: &CancellationToken,
	push_box: &mut impl FnMut(usize, usize, usize, usize, usize, usize),
) {
	if clamp_z0 >= clamp_z1 || cancellation.is_cancelled() { return; }
	match (bw > 16, bh > 16) {
		(true, true) => {
			let w0 = split_size(bw);
			let h0 = split_size(bh);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx, by, w0, h0, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx + w0, by, bw - w0, h0, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx, by + h0, w0, bh - h0, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx + w0, by + h0, bw - w0, bh - h0, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
		}
		(true, false) => {
			let w0 = split_size(bw);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx, by, w0, bh, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx + w0, by, bw - w0, bh, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
		}
		(false, true) => {
			let h0 = split_size(bh);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx, by, bw, h0, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
			emit_region_boxes_recursive(tile, origin, step, extent_z, z0_base, z1_base, bx, by + h0, bw, bh - h0, clamp_z0, clamp_z1, active_mask, cancellation, push_box);
		}
		(false, false) => unreachable!(),
	}
}

fn emit_leaf_block_boxes(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent_z: i32,
	z0_base: f32,
	z1_base: f32,
	bx: usize,
	by: usize,
	bw: usize,
	bh: usize,
	clamp_z0: i32,
	clamp_z1: i32,
	active_mask: u64,
	push_box: &mut impl FnMut(usize, usize, usize, usize, usize, usize),
) {
	let mut x_lo = [0.0f32; 16];
	let mut x_hi = [0.0f32; 16];
	for lx in 0..bw {
		(x_lo[lx], x_hi[lx]) = axis_cell_range(origin.x, bx + lx, 1, step);
	}

	let mut z0s = [clamp_z1; 256];
	let mut z1s = [clamp_z0; 256];
	let mut min_z = [0.0f32; 16];
	let mut max_z = [0.0f32; 16];
	let mut non_empty = 0usize;
	let mut min_z0 = i32::MAX;
	let mut max_z0 = i32::MIN;
	let mut min_z1 = i32::MAX;
	let mut max_z1 = i32::MIN;

	'rows: for ly in 0..bh {
		let (y_lo, y_hi) = axis_cell_range(origin.y, by + ly, 1, step);
		min_z[..bw].fill(-TILE_INWARD_DEPTH as f32);
		max_z[..bw].fill(TILE_OUTWARD_HEIGHT as f32);

		let mut bits = active_mask;
		while bits != 0 {
			let idx = bits.trailing_zeros() as usize;
			bits &= bits - 1;
			let h = &tile.halfspaces[idx];
			let sample_x = if h.normal.x >= 0.0 { &x_hi[..bw] } else { &x_lo[..bw] };
			let sample_y = if h.normal.y >= 0.0 { y_hi } else { y_lo };
			let y_term = h.normal.y * sample_y;
			// Keep the scalar arithmetic order: rounding here affects voxel ownership.
			let base0 = h.normal.x * sample_x[0] + y_term + h.offset;
			let base1 = h.normal.x * sample_x[bw - 1] + y_term + h.offset;
			if h.normal.z > 1e-6 {
				let bound0 = (-TILE_SHAPE_EPSILON - base0) / h.normal.z;
				let bound1 = (-TILE_SHAPE_EPSILON - base1) / h.normal.z;
				if z_index(bound0.min(bound1), z0_base, step, extent_z) >= clamp_z1 { continue 'rows; }
				if z_index(bound0.max(bound1), z0_base, step, extent_z) <= clamp_z0 { continue; }
				for (mz, &x) in min_z[..bw].iter_mut().zip(sample_x) {
					let base = h.normal.x * x + y_term + h.offset;
					*mz = mz.max((-TILE_SHAPE_EPSILON - base) / h.normal.z);
				}
			} else if h.normal.z < -1e-6 {
				let bound0 = (-TILE_SHAPE_EPSILON - base0) / h.normal.z;
				let bound1 = (-TILE_SHAPE_EPSILON - base1) / h.normal.z;
				if z_index(bound0.max(bound1), z1_base, step, extent_z) <= clamp_z0 { continue 'rows; }
				if z_index(bound0.min(bound1), z1_base, step, extent_z) >= clamp_z1 { continue; }
				for (mz, &x) in max_z[..bw].iter_mut().zip(sample_x) {
					let base = h.normal.x * x + y_term + h.offset;
					*mz = mz.min((-TILE_SHAPE_EPSILON - base) / h.normal.z);
				}
			} else {
				if base0.max(base1) < -TILE_SHAPE_EPSILON { continue 'rows; }
				if base0.min(base1) >= -TILE_SHAPE_EPSILON { continue; }
				for (mz, &x) in max_z[..bw].iter_mut().zip(sample_x) {
					let base = h.normal.x * x + y_term + h.offset;
					if base < -TILE_SHAPE_EPSILON { *mz = f32::NEG_INFINITY; }
				}
			}
		}

		let row = ly * bw;
		for lx in 0..bw {
			if min_z[lx] >= max_z[lx] { continue; }
			let z0 = z_index(min_z[lx], z0_base, step, extent_z).max(clamp_z0);
			let z1 = z_index(max_z[lx], z1_base, step, extent_z).min(clamp_z1);
			if z0 < z1 {
				z0s[row + lx] = z0;
				z1s[row + lx] = z1;
				non_empty += 1;
				min_z0 = min_z0.min(z0);
				max_z0 = max_z0.max(z0);
				min_z1 = min_z1.min(z1);
				max_z1 = max_z1.max(z1);
			}
		}
	}

	if non_empty == 0 { return; }
	if non_empty == bw * bh && min_z0 == max_z0 && min_z1 == max_z1 {
		push_box(bx, by, min_z0 as usize, bw, bh, (min_z1 - min_z0) as usize);
		return;
	}
	let bz = if non_empty == bw * bh { (max_z0 + 15) & !15 } else { clamp_z1 };
	let bz_end = if non_empty == bw * bh { min_z1 & !15 } else { clamp_z0 };
	let mut emit_box = |lx, ly, z, w, h, d| push_box(bx + lx, by + ly, z, w, h, d);
	if bz < bz_end {
		emit_box(0, 0, bz as usize, bw, bh, (bz_end - bz) as usize);
		for sy in (0..bh).step_by(4) {
			let sh = (bh - sy).min(4);
			for sx in (0..bw).step_by(4) {
				let sw = (bw - sx).min(4);
				emit_subblock_band(&z0s, &z1s, bw, sx, sy, sw, sh, clamp_z0, bz, &mut emit_box);
				emit_subblock_band(&z0s, &z1s, bw, sx, sy, sw, sh, bz_end, clamp_z1, &mut emit_box);
			}
		}
	} else {
		for sy in (0..bh).step_by(4) {
			let sh = (bh - sy).min(4);
			for sx in (0..bw).step_by(4) {
				let sw = (bw - sx).min(4);
				emit_subblock_band(&z0s, &z1s, bw, sx, sy, sw, sh, clamp_z0, clamp_z1, &mut emit_box);
			}
		}
	}
}

fn emit_subblock_band(
	z0s: &[i32],
	z1s: &[i32],
	extent_x: usize,
	sx: usize,
	sy: usize,
	sw: usize,
	sh: usize,
	clamp_z0: i32,
	clamp_z1: i32,
	push_box: &mut impl FnMut(usize, usize, usize, usize, usize, usize),
) {
	if clamp_z0 >= clamp_z1 { return; }
	let mut non_empty = 0usize;
	let mut min_lo = i32::MAX;
	let mut max_lo = i32::MIN;
	let mut min_hi = i32::MAX;
	let mut max_hi = i32::MIN;
	for y in sy..sy + sh {
		let row = y * extent_x;
		for x in sx..sx + sw {
			let lo = z0s[row + x].max(clamp_z0);
			let hi = z1s[row + x].min(clamp_z1);
			if lo < hi {
				non_empty += 1;
				min_lo = min_lo.min(lo);
				max_lo = max_lo.max(lo);
				min_hi = min_hi.min(hi);
				max_hi = max_hi.max(hi);
			}
		}
	}
	if non_empty == 0 { return; }
	if non_empty == sw * sh && min_lo == max_lo && min_hi == max_hi {
		push_box(sx, sy, min_lo as usize, sw, sh, (min_hi - min_lo) as usize);
		return;
	}
	let cz = if non_empty == sw * sh { (max_lo + 3) & !3 } else { clamp_z1 };
	let cz_end = if non_empty == sw * sh { min_hi & !3 } else { clamp_z0 };
	if cz < cz_end {
		push_box(sx, sy, cz as usize, sw, sh, (cz_end - cz) as usize);
		for y in sy..sy + sh {
			let row = y * extent_x;
			for x in sx..sx + sw {
				let lo = z0s[row + x].max(clamp_z0);
				let hi = z1s[row + x].min(clamp_z1);
				if lo < cz {
					push_box(x, y, lo as usize, 1, 1, (cz - lo) as usize);
				}
				if cz_end < hi {
					push_box(x, y, cz_end as usize, 1, 1, (hi - cz_end) as usize);
				}
			}
		}
		return;
	}
	for y in sy..sy + sh {
		let row = y * extent_x;
		for x in sx..sx + sw {
			let lo = z0s[row + x].max(clamp_z0);
			let hi = z1s[row + x].min(clamp_z1);
			if lo < hi {
				push_box(x, y, lo as usize, 1, 1, (hi - lo) as usize);
			}
		}
	}
}

pub(super) fn planet_mass_properties(tile_index: usize, cancellation: &CancellationToken) -> Option<MassProperties> {
	let _zone = span!("planet mass properties");
	let tile = planet_tiles().get(tile_index)?;
	planet_region_mass_properties(tile, tile.bounds, cancellation)
}

pub(super) fn planet_region_mass_properties(
	tile: &PlanetTile,
	region: NonZeroRegion,
	cancellation: &CancellationToken,
) -> Option<MassProperties> {
	let Some(overlap) = tile.bounds.intersection(region) else {
		return Some(MassProperties::ZERO);
	};
	let origin = overlap.min();
	const BATCH_SIZE: usize = 20;
	let mut boxes = SmallVec::<[MassProperties; BATCH_SIZE]>::new();
	for_each_region_box(tile, origin, 1, overlap.size(), cancellation, |x, y, z, w, h, d| {
		boxes.push(box_mass_properties(
			DVec3::new(f64::from(origin.x + x as i32), f64::from(origin.y + y as i32), f64::from(origin.z + z as i32)),
			w as u64,
			h as u64,
			d as u64,
		));
		if boxes.len() == BATCH_SIZE {
			let mass_properties = MassProperties::sum(boxes.drain(..));
			boxes.push(mass_properties);
		}
	});
	if cancellation.is_cancelled() { return None; }
	let total = MassProperties::sum(boxes.drain(..));
	assert!(total.rotational_inertia.0.mat.is_finite(), "planet mass estimate has non-finite inertia");
	Some(total)
}

fn box_mass_properties(origin: DVec3, w: u64, h: u64, d: u64) -> MassProperties {
	let mass = u64::from(PLANET_VOXEL_MASS) * w * h * d;
	let size = DVec3::new(w as f64, h as f64, d as f64);
	MassProperties {
		mass: Mass(mass),
		center_of_mass: CenterOfMass(origin + size * 0.5),
		rotational_inertia: RotationalInertia(InertiaTensor::from_mat3(DMat3::from_diagonal(
			DVec3::new(
				size.y * size.y + size.z * size.z,
				size.x * size.x + size.z * size.z,
				size.x * size.x + size.y * size.y,
			) * (mass as f64 / 12.0),
		))),
	}
}

#[inline(always)]
fn for_each_shape_column(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent: UVec3,
	mut visit: impl FnMut(i32, i32, i32, i32),
) {
	let (z0_base, z1_base) = cell_z_bases(origin.z, step);
	for y in 0..extent.y as usize {
		let y_range = axis_cell_range(origin.y, y, 1, step);
		for x in 0..extent.x as usize {
			let x_range = axis_cell_range(origin.x, x, 1, step);
			if let Some((z0, z1)) = column_shape_z_range(
				tile, x_range, y_range, z0_base, z1_base, extent.z as i32, step as f32,
			) {
				visit(x as i32, y as i32, z0, z1);
			}
		}
	}
}

pub(super) fn column_shape_z_range(
	tile: &PlanetTile,
	x_range: (f32, f32),
	y_range: (f32, f32),
	z0_base: f32,
	z1_base: f32,
	extent_z: i32,
	step: f32,
) -> Option<(i32, i32)> {
	let mut min_sample_z = -TILE_INWARD_DEPTH as f32;
	let mut max_sample_z = TILE_OUTWARD_HEIGHT as f32;

	for h in &tile.halfspaces {
		let sample_x = if h.normal.x >= 0.0 { x_range.1 } else { x_range.0 };
		let sample_y = if h.normal.y >= 0.0 { y_range.1 } else { y_range.0 };
		let base = h.normal.x * sample_x + h.normal.y * sample_y + h.offset;
		if h.normal.z > 1e-6 {
			min_sample_z = min_sample_z.max((-TILE_SHAPE_EPSILON - base) / h.normal.z);
		} else if h.normal.z < -1e-6 {
			max_sample_z = max_sample_z.min((-TILE_SHAPE_EPSILON - base) / h.normal.z);
		} else if base < -TILE_SHAPE_EPSILON {
			return None;
		}
		if min_sample_z >= max_sample_z { return None; }
	}

	let z0 = (((min_sample_z - z0_base) / step).ceil() as i32).clamp(0, extent_z);
	let z1 = (((max_sample_z - z1_base) / step).ceil() as i32).clamp(0, extent_z);
	(z0 < z1).then_some((z0, z1))
}
