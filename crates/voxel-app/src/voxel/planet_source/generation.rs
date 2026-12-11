use bevy::{math::{DMat3, DVec3}, prelude::*};
use tracy_client::span;
use bile_math::NonZeroRegion;
use tile_data::{CHUNK_SIZE, chunk_origin};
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

pub(super) fn build_planet_region<V: VoxelType>(
	tile_index: usize,
	region: NonZeroRegion,
	chunks: &[IVec3],
	lod: u8,
	cancellation: &CancellationToken,
	sample: impl Fn(IVec3) -> V,
) -> Option<Voxels> {
	let _zone = span!("planet build region");
	let tile = planet_tiles().get(tile_index)?;
	let step = 1i32 << lod as u32;
	let extent = CHUNK_SIZE as usize / step as usize;
	let voxel = sample(IVec3::ZERO);
	let voxel_ref = voxel.get_ref();

	let mut areas: Vec<(UVec3, UVec3, VoxelRef<'_>)> = Vec::new();

	for &chunk in chunks {
		if cancellation.is_cancelled() { return None; }
		let origin = chunk_origin(chunk);
		let chunk_offset = ((origin - region.min()) / step).as_uvec3();
		if extent <= 2 {
			for_each_shape_column(tile, origin, step, |x, y, z0, z1| {
				let pos = chunk_offset + UVec3::new(x as u32, y as u32, z0 as u32);
				let size = UVec3::new(1, 1, (z1 - z0) as u32);
				areas.push((pos, size, voxel_ref));
			});
			continue;
		}

		emit_chunk_boxes(tile, origin, step, extent, chunk_offset, voxel_ref, &mut areas);
	}

	if areas.is_empty() {
		return None;
	}
	let mut voxels = Voxels::new::<V>();
	voxels.add_areas(&areas);
	Some(voxels)
}

fn emit_chunk_boxes<'a>(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent: usize,
	chunk_offset: UVec3,
	voxel_ref: VoxelRef<'a>,
	areas: &mut Vec<(UVec3, UVec3, VoxelRef<'a>)>,
) {
	for_each_chunk_box(tile, origin, step, extent, |x, y, z, w, h, d| {
		areas.push((
			chunk_offset + UVec3::new(x as u32, y as u32, z as u32),
			UVec3::new(w as u32, h as u32, d as u32),
			voxel_ref,
		));
	});
}

fn for_each_chunk_box(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	extent: usize,
	mut push_box: impl FnMut(usize, usize, usize, usize, usize, usize),
) {
	const MAX_EXTENT: usize = CHUNK_SIZE as usize;
	let mut z0s = [extent as u8; MAX_EXTENT * MAX_EXTENT];
	let mut z1s = [0u8; MAX_EXTENT * MAX_EXTENT];
	let mut chunk_non_empty = 0usize;
	let mut chunk_min_z0 = u8::MAX;
	let mut chunk_max_z0 = 0u8;
	let mut chunk_min_z1 = u8::MAX;
	let mut chunk_max_z1 = 0u8;

	for_each_shape_column(tile, origin, step, |x, y, z0, z1| {
		let idx = x as usize + y as usize * extent;
		let z0 = z0 as u8;
		let z1 = z1 as u8;
		z0s[idx] = z0;
		z1s[idx] = z1;
		chunk_non_empty += 1;
		chunk_min_z0 = chunk_min_z0.min(z0);
		chunk_max_z0 = chunk_max_z0.max(z0);
		chunk_min_z1 = chunk_min_z1.min(z1);
		chunk_max_z1 = chunk_max_z1.max(z1);
	});

	if chunk_non_empty == 0 { return; }

	if chunk_non_empty == extent * extent && chunk_min_z0 == chunk_max_z0 && chunk_min_z1 == chunk_max_z1 {
		push_box(0, 0, chunk_min_z0 as usize, extent, extent, (chunk_min_z1 - chunk_min_z0) as usize);
		return;
	}

	if extent >= 16 {
		for by in (0..extent).step_by(16) {
			for bx in (0..extent).step_by(16) {
				let mut non_empty = 0usize;
				let mut min_z0 = u8::MAX;
				let mut max_z0 = 0u8;
				let mut min_z1 = u8::MAX;
				let mut max_z1 = 0u8;
				for y in by..by + 16 {
					let row = y * extent;
					for x in bx..bx + 16 {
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
				if non_empty == 256 && min_z0 == max_z0 && min_z1 == max_z1 {
					push_box(bx, by, min_z0 as usize, 16, 16, (min_z1 - min_z0) as usize);
					continue;
				}
				let bz = if non_empty == 256 { (max_z0 + 15) & !15 } else { extent as u8 };
				let bz_end = if non_empty == 256 { min_z1 & !15 } else { 0 };
				if bz < bz_end {
					push_box(bx, by, bz as usize, 16, 16, (bz_end - bz) as usize);
					for sy in (by..by + 16).step_by(4) {
						for sx in (bx..bx + 16).step_by(4) {
							emit_4x4_band(&z0s, &z1s, extent, sx, sy, 0, bz, &mut push_box);
							emit_4x4_band(&z0s, &z1s, extent, sx, sy, bz_end, extent as u8, &mut push_box);
						}
					}
				} else {
					for sy in (by..by + 16).step_by(4) {
						for sx in (bx..bx + 16).step_by(4) {
							emit_4x4_band(&z0s, &z1s, extent, sx, sy, 0, extent as u8, &mut push_box);
						}
					}
				}
			}
		}
	} else {
		for sy in (0..extent).step_by(4) {
			for sx in (0..extent).step_by(4) {
				emit_4x4_band(&z0s, &z1s, extent, sx, sy, 0, extent as u8, &mut push_box);
			}
		}
	}
}

fn emit_4x4_band(
	z0s: &[u8],
	z1s: &[u8],
	extent: usize,
	sx: usize,
	sy: usize,
	clamp_z0: u8,
	clamp_z1: u8,
	push_box: &mut impl FnMut(usize, usize, usize, usize, usize, usize),
) {
	if clamp_z0 >= clamp_z1 { return; }
	let mut non_empty = 0usize;
	let mut min_lo = u8::MAX;
	let mut max_lo = 0u8;
	let mut min_hi = u8::MAX;
	let mut max_hi = 0u8;
	for y in sy..sy + 4 {
		let row = y * extent;
		for x in sx..sx + 4 {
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
	if non_empty == 16 && min_lo == max_lo && min_hi == max_hi {
		push_box(sx, sy, min_lo as usize, 4, 4, (min_hi - min_lo) as usize);
		return;
	}
	let cz = if non_empty == 16 { (max_lo + 3) & !3 } else { clamp_z1 };
	let cz_end = if non_empty == 16 { min_hi & !3 } else { clamp_z0 };
	if cz < cz_end {
		push_box(sx, sy, cz as usize, 4, 4, (cz_end - cz) as usize);
		for y in sy..sy + 4 {
			let row = y * extent;
			for x in sx..sx + 4 {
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
	for y in sy..sy + 4 {
		let row = y * extent;
		for x in sx..sx + 4 {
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
	let mut chunk_masses = Vec::with_capacity(tile.present_chunks.len());
	let mut boxes = Vec::new();
	for &chunk in &tile.present_chunks {
		if cancellation.is_cancelled() { return None; }
		let mass = planet_chunk_mass_properties_with(tile, chunk, &mut boxes);
		if mass.mass.0 != 0 {
			chunk_masses.push(mass);
		}
	}
	let total = MassProperties::sum(chunk_masses);
	assert!(total.rotational_inertia.0.mat.is_finite(), "planet mass estimate has non-finite inertia");
	Some(total)
}

pub(super) fn planet_chunk_mass_properties(tile: &PlanetTile, chunk: IVec3) -> MassProperties {
	let mut boxes = Vec::new();
	planet_chunk_mass_properties_with(tile, chunk, &mut boxes)
}

fn planet_chunk_mass_properties_with(
	tile: &PlanetTile,
	chunk: IVec3,
	boxes: &mut Vec<MassProperties>,
) -> MassProperties {
	boxes.clear();
	let origin = chunk_origin(chunk);
	for_each_chunk_box(tile, origin, 1, CHUNK_SIZE as usize, |x, y, z, w, h, d| {
		boxes.push(box_mass_properties(
			DVec3::new(f64::from(origin.x + x as i32), f64::from(origin.y + y as i32), f64::from(origin.z + z as i32)),
			w as u64,
			h as u64,
			d as u64,
		));
	});
	MassProperties::sum(boxes.iter().copied())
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
	mut visit: impl FnMut(i32, i32, i32, i32),
) {
	let extent = CHUNK_SIZE as i32 / step;
	// Coarse LODs have too few columns to benefit from row setup.
	if extent <= 4 {
		let sample_offset = step / 2;
		let sample_base_z = origin.z as f32 + sample_offset as f32 + 0.5;
		if extent == 1 {
			let sample_x = (origin.x + sample_offset) as f32 + 0.5;
			let sample_y = (origin.y + sample_offset) as f32 + 0.5;
			if let Some((z0, z1)) = column_shape_z_range(tile, sample_x, sample_y, sample_base_z, 1, step as f32) {
				visit(0, 0, z0, z1);
			}
			return;
		}
		for y in 0..extent {
			let sample_y = (origin.y + y * step + sample_offset) as f32 + 0.5;
			for x in 0..extent {
				let sample_x = (origin.x + x * step + sample_offset) as f32 + 0.5;
				if let Some((z0, z1)) = column_shape_z_range(
					tile, sample_x, sample_y, sample_base_z, extent, step as f32,
				) {
					visit(x, y, z0, z1);
				}
			}
		}
	} else {
		for_each_shape_column_batched(tile, origin, step, visit);
	}
}

fn for_each_shape_column_batched(
	tile: &PlanetTile,
	origin: IVec3,
	step: i32,
	mut visit: impl FnMut(i32, i32, i32, i32),
) {
	let extent = CHUNK_SIZE as usize / step as usize;
	let sample_offset = step / 2;
	let sample_base_z = origin.z as f32 + sample_offset as f32 + 0.5;
	let z_index = |z: f32| {
		(((z - sample_base_z) / step as f32).ceil() as i32).clamp(0, extent as i32)
	};
	let slab_z0 = z_index(-TILE_INWARD_DEPTH as f32);
	let slab_z1 = z_index(TILE_OUTWARD_HEIGHT as f32);
	if slab_z0 >= slab_z1 { return; }

	let mut sample_x = [0.0; CHUNK_SIZE as usize];
	for (x, sample) in sample_x[..extent].iter_mut().enumerate() {
		*sample = (origin.x + x as i32 * step + sample_offset) as f32 + 0.5;
	}

	// Reject empty chunks using the furthest sampled corner of each halfspace.
	let sample_y0 = (origin.y + sample_offset) as f32 + 0.5;
	let sample_y1 = (origin.y + (extent as i32 - 1) * step + sample_offset) as f32 + 0.5;
	for h in &tile.halfspaces {
		let x = if h.normal.x >= 0.0 { sample_x[extent - 1] } else { sample_x[0] };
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

	'rows: for y in 0..extent {
		let sample_y = (origin.y + y as i32 * step + sample_offset) as f32 + 0.5;
		let mut min_z = [-TILE_INWARD_DEPTH as f32; CHUNK_SIZE as usize];
		let mut max_z = [TILE_OUTWARD_HEIGHT as f32; CHUNK_SIZE as usize];

		// Row endpoints bound every column, so many planes need no per-column work.
		for h in &tile.halfspaces {
			let y_term = h.normal.y * sample_y;
			// Keep the scalar arithmetic order: rounding here affects voxel ownership.
			let base0 = h.normal.x * sample_x[0] + y_term + h.offset;
			let base1 = h.normal.x * sample_x[extent - 1] + y_term + h.offset;
			if h.normal.z > 1e-6 {
				let bound0 = (-TILE_SHAPE_EPSILON - base0) / h.normal.z;
				let bound1 = (-TILE_SHAPE_EPSILON - base1) / h.normal.z;
				if z_index(bound0.min(bound1)) >= slab_z1 { continue 'rows; }
				if z_index(bound0.max(bound1)) <= slab_z0 { continue; }
				for (min_z, &x) in min_z[..extent].iter_mut().zip(&sample_x[..extent]) {
					let base = h.normal.x * x + y_term + h.offset;
					*min_z = min_z.max((-TILE_SHAPE_EPSILON - base) / h.normal.z);
				}
			} else if h.normal.z < -1e-6 {
				let bound0 = (-TILE_SHAPE_EPSILON - base0) / h.normal.z;
				let bound1 = (-TILE_SHAPE_EPSILON - base1) / h.normal.z;
				if z_index(bound0.max(bound1)) <= slab_z0 { continue 'rows; }
				if z_index(bound0.min(bound1)) >= slab_z1 { continue; }
				for (max_z, &x) in max_z[..extent].iter_mut().zip(&sample_x[..extent]) {
					let base = h.normal.x * x + y_term + h.offset;
					*max_z = max_z.min((-TILE_SHAPE_EPSILON - base) / h.normal.z);
				}
			} else {
				if base0.max(base1) < -TILE_SHAPE_EPSILON { continue 'rows; }
				if base0.min(base1) >= -TILE_SHAPE_EPSILON { continue; }
				for (max_z, &x) in max_z[..extent].iter_mut().zip(&sample_x[..extent]) {
					let base = h.normal.x * x + y_term + h.offset;
					if base < -TILE_SHAPE_EPSILON { *max_z = f32::NEG_INFINITY; }
				}
			}
		}

		for x in 0..extent {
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
