use bevy::{math::{DMat3, DVec3}, prelude::*};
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
	let step = 1i32 << lod as u32;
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
	let extent_x = extent.x as usize;
	let extent_y = extent.y as usize;
	let extent_z = extent.z as i32;
	let mut z0s = vec![extent_z; extent_x * extent_y];
	let mut z1s = vec![0i32; extent_x * extent_y];
	let mut region_non_empty = 0usize;
	let mut region_min_z0 = i32::MAX;
	let mut region_max_z0 = i32::MIN;
	let mut region_min_z1 = i32::MAX;
	let mut region_max_z1 = i32::MIN;

	for_each_shape_column(tile, origin, step, extent, |x, y, z0, z1| {
		let idx = x as usize + y as usize * extent_x;
		z0s[idx] = z0;
		z1s[idx] = z1;
		region_non_empty += 1;
		region_min_z0 = region_min_z0.min(z0);
		region_max_z0 = region_max_z0.max(z0);
		region_min_z1 = region_min_z1.min(z1);
		region_max_z1 = region_max_z1.max(z1);
	});

	if region_non_empty == 0 || cancellation.is_cancelled() { return; }

	if region_non_empty == extent_x * extent_y && region_min_z0 == region_max_z0 && region_min_z1 == region_max_z1 {
		push_box(0, 0, region_min_z0 as usize, extent_x, extent_y, (region_min_z1 - region_min_z0) as usize);
		return;
	}

	for by in (0..extent_y).step_by(16) {
		let bh = (extent_y - by).min(16);
		for bx in (0..extent_x).step_by(16) {
			if cancellation.is_cancelled() { return; }
			let bw = (extent_x - bx).min(16);
			let mut non_empty = 0usize;
			let mut min_z0 = i32::MAX;
			let mut max_z0 = i32::MIN;
			let mut min_z1 = i32::MAX;
			let mut max_z1 = i32::MIN;
			for y in by..by + bh {
				let row = y * extent_x;
				for x in bx..bx + bw {
					let z0 = z0s[row + x];
					let z1 = z1s[row + x];
					if z0 < z1 {
						non_empty += 1;
						min_z0 = min_z0.min(z0);
						max_z0 = max_z0.max(z0);
						min_z1 = min_z1.min(z1);
						max_z1 = max_z1.max(z1);
					}
				}
			}
			if non_empty == 0 { continue; }
			if non_empty == bw * bh && min_z0 == max_z0 && min_z1 == max_z1 {
				push_box(bx, by, min_z0 as usize, bw, bh, (min_z1 - min_z0) as usize);
				continue;
			}
			let bz = if non_empty == bw * bh { (max_z0 + 15) & !15 } else { extent_z };
			let bz_end = if non_empty == bw * bh { min_z1 & !15 } else { 0 };
			if bz < bz_end {
				push_box(bx, by, bz as usize, bw, bh, (bz_end - bz) as usize);
				for sy in (by..by + bh).step_by(4) {
					let sh = (by + bh - sy).min(4);
					for sx in (bx..bx + bw).step_by(4) {
						let sw = (bx + bw - sx).min(4);
						emit_subblock_band(&z0s, &z1s, extent_x, sx, sy, sw, sh, 0, bz, &mut push_box);
						emit_subblock_band(&z0s, &z1s, extent_x, sx, sy, sw, sh, bz_end, extent_z, &mut push_box);
					}
				}
			} else {
				for sy in (by..by + bh).step_by(4) {
					let sh = (by + bh - sy).min(4);
					for sx in (bx..bx + bw).step_by(4) {
						let sw = (bx + bw - sx).min(4);
						emit_subblock_band(&z0s, &z1s, extent_x, sx, sy, sw, sh, 0, extent_z, &mut push_box);
					}
				}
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
	let mut boxes = Vec::new();
	for_each_region_box(tile, origin, 1, overlap.size(), cancellation, |x, y, z, w, h, d| {
		boxes.push(box_mass_properties(
			DVec3::new(f64::from(origin.x + x as i32), f64::from(origin.y + y as i32), f64::from(origin.z + z as i32)),
			w as u64,
			h as u64,
			d as u64,
		));
	});
	if cancellation.is_cancelled() { return None; }
	let total = MassProperties::sum(boxes);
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
	// Coarse LODs or small regions have too few columns to benefit from row setup.
	if extent.x <= 4 && extent.y <= 4 {
		let sample_offset = step / 2;
		let sample_base_z = origin.z as f32 + sample_offset as f32 + 0.5;
		for y in 0..extent.y as i32 {
			let sample_y = (origin.y + y * step + sample_offset) as f32 + 0.5;
			for x in 0..extent.x as i32 {
				let sample_x = (origin.x + x * step + sample_offset) as f32 + 0.5;
				if let Some((z0, z1)) = column_shape_z_range(
					tile, sample_x, sample_y, sample_base_z, extent.z as i32, step as f32,
				) {
					visit(x, y, z0, z1);
				}
			}
		}
	} else {
		for_each_shape_column_batched(tile, origin, step, extent, visit);
	}
}

fn for_each_shape_column_batched(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent: UVec3,
	mut visit: impl FnMut(i32, i32, i32, i32),
) {
	let extent_x = extent.x as usize;
	let extent_y = extent.y as usize;
	let extent_z = extent.z as i32;
	let sample_offset = step / 2;
	let sample_base_z = origin.z as f32 + sample_offset as f32 + 0.5;
	let z_index = |z: f32| {
		(((z - sample_base_z) / step as f32).ceil() as i32).clamp(0, extent_z)
	};
	let slab_z0 = z_index(-TILE_INWARD_DEPTH as f32);
	let slab_z1 = z_index(TILE_OUTWARD_HEIGHT as f32);
	if slab_z0 >= slab_z1 { return; }

	let sample_x: Vec<f32> = (0..extent_x)
		.map(|x| (origin.x + x as i32 * step + sample_offset) as f32 + 0.5)
		.collect();

	// Reject empty regions using the furthest sampled corner of each halfspace.
	let sample_y0 = (origin.y + sample_offset) as f32 + 0.5;
	let sample_y1 = (origin.y + (extent_y as i32 - 1) * step + sample_offset) as f32 + 0.5;
	for h in &tile.halfspaces {
		let x = if h.normal.x >= 0.0 { sample_x[extent_x - 1] } else { sample_x[0] };
		let y = if h.normal.y >= 0.0 { sample_y1 } else { sample_y0 };
		let base = h.normal.x * x + h.normal.y * y + h.offset;
		if h.normal.z > 1e-6 {
			if z_index((-TILE_SHAPE_EPSILON - base) / h.normal.z) >= slab_z1 { return; }
		} else if h.normal.z < -1e-6 {
			if z_index((-TILE_SHAPE_EPSILON - base) / h.normal.z) <= slab_z0 { return; }
		} else if base < -TILE_SHAPE_EPSILON {
			return;
		}
	}

	let mut min_z = vec![0.0f32; extent_x];
	let mut max_z = vec![0.0f32; extent_x];

	'rows: for y in 0..extent_y {
		let sample_y = (origin.y + y as i32 * step + sample_offset) as f32 + 0.5;
		min_z.fill(-TILE_INWARD_DEPTH as f32);
		max_z.fill(TILE_OUTWARD_HEIGHT as f32);

		// Row endpoints bound every column, so many planes need no per-column work.
		for h in &tile.halfspaces {
			let y_term = h.normal.y * sample_y;
			// Keep the scalar arithmetic order: rounding here affects voxel ownership.
			let base0 = h.normal.x * sample_x[0] + y_term + h.offset;
			let base1 = h.normal.x * sample_x[extent_x - 1] + y_term + h.offset;
			if h.normal.z > 1e-6 {
				let bound0 = (-TILE_SHAPE_EPSILON - base0) / h.normal.z;
				let bound1 = (-TILE_SHAPE_EPSILON - base1) / h.normal.z;
				if z_index(bound0.min(bound1)) >= slab_z1 { continue 'rows; }
				if z_index(bound0.max(bound1)) <= slab_z0 { continue; }
				for (min_z, &x) in min_z.iter_mut().zip(&sample_x) {
					let base = h.normal.x * x + y_term + h.offset;
					*min_z = min_z.max((-TILE_SHAPE_EPSILON - base) / h.normal.z);
				}
			} else if h.normal.z < -1e-6 {
				let bound0 = (-TILE_SHAPE_EPSILON - base0) / h.normal.z;
				let bound1 = (-TILE_SHAPE_EPSILON - base1) / h.normal.z;
				if z_index(bound0.max(bound1)) <= slab_z0 { continue 'rows; }
				if z_index(bound0.min(bound1)) >= slab_z1 { continue; }
				for (max_z, &x) in max_z.iter_mut().zip(&sample_x) {
					let base = h.normal.x * x + y_term + h.offset;
					*max_z = max_z.min((-TILE_SHAPE_EPSILON - base) / h.normal.z);
				}
			} else {
				if base0.max(base1) < -TILE_SHAPE_EPSILON { continue 'rows; }
				if base0.min(base1) >= -TILE_SHAPE_EPSILON { continue; }
				for (max_z, &x) in max_z.iter_mut().zip(&sample_x) {
					let base = h.normal.x * x + y_term + h.offset;
					if base < -TILE_SHAPE_EPSILON { *max_z = f32::NEG_INFINITY; }
				}
			}
		}

		for x in 0..extent_x {
			if min_z[x] >= max_z[x] { continue; }
			let z0 = z_index(min_z[x]);
			let z1 = z_index(max_z[x]);
			if z0 < z1 { visit(x as i32, y as i32, z0, z1); }
		}
	}
}

pub(super) fn column_shape_z_range(
	tile: &PlanetTile,
	sample_x: f32,
	sample_y: f32,
	sample_base_z: f32,
	extent_z: i32,
	step: f32,
) -> Option<(i32, i32)> {
	let mut min_sample_z = -TILE_INWARD_DEPTH as f32;
	let mut max_sample_z = TILE_OUTWARD_HEIGHT as f32;

	for h in &tile.halfspaces {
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

	let z0 = (((min_sample_z - sample_base_z) / step).ceil() as i32).clamp(0, extent_z);
	let z1 = (((max_sample_z - sample_base_z) / step).ceil() as i32).clamp(0, extent_z);
	(z0 < z1).then_some((z0, z1))
}
