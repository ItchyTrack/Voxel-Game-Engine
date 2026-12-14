use std::ops::RangeInclusive;

use bevy::{ecs::component::ComponentId, prelude::*};
use bile_math::{NonZeroRegion, Region};
use bile_region_loader::{LodBand, RegionLoaderComponent, RegionLoaderPlugin};
use bile_scene::NodeBounds;
use tile_data::{CHUNK_SIZE, chunk_of, chunk_origin};
use voxel_data::grid::Grid;

#[derive(Component, Default)]
pub struct CameraTiles;

pub type CameraTileLoader = RegionLoaderComponent<CameraTiles>;

#[derive(Component, Clone, Copy, Debug, PartialEq, Eq)]
pub struct GridRenderClass(pub ComponentId);

#[derive(Resource, Default, Debug, Clone, Copy)]
pub struct FreezeCameraVoxelLoader(pub bool);

#[derive(Resource, Debug, Clone, PartialEq, Eq)]
pub struct CameraTileSettings {
	pub max_lod: u8,
	pub near_radius_chunks: u32,
	pub rings_per_lod: u32,
}

impl Default for CameraTileSettings {
	fn default() -> Self {
		Self { max_lod: 16, near_radius_chunks: 5, rings_per_lod: 5 }
	}
}

fn align_bounds(min: IVec3, max: IVec3, size: i32) -> (IVec3, IVec3) {
	let mask = IVec3::splat(!(size - 1));
	(min & mask, (max + (size - 1)) & mask)
}

fn band_chunk_bounds(center: IVec3, lod: u8, settings: &CameraTileSettings) -> (IVec3, IVec3) {
	let radius = settings.near_radius_chunks as i32;
	let shift = lod + 1;
	let expand = (((1_i64 << shift) - 2) * settings.rings_per_lod as i64) as i32;
	align_bounds(center - radius - expand, center + radius + 1 + expand, 1 << shift)
}

fn estimate_lod(dist: u64, rings: u64) -> u8 {
	let min_s = (dist + 2 * rings + 1).div_ceil(rings + 1).max(2);
	(min_s - 1).ilog2() as u8
}

fn band_lod_range(center: IVec3, bounds: NonZeroRegion, settings: &CameraTileSettings) -> Option<RangeInclusive<u8>> {
	debug_assert!(settings.rings_per_lod > 0);
	let radius = settings.near_radius_chunks as i32;
	let n_min = center - radius;
	let n_max = center + radius + 1;
	let c_min = chunk_of(bounds.min());
	let c_end = chunk_of(bounds.max()) + IVec3::ONE;

	let gap = (n_min - c_end).max(c_min - n_max).max(IVec3::ZERO).max_element() as u64;
	let overhang = (n_min - c_min).max(c_end - n_max).max(IVec3::ZERO).max_element() as u64;
	let rings = settings.rings_per_lod as u64;
	let top = settings.max_lod.max(1) - 1;

	let est_lower = estimate_lod(gap, rings);
	if est_lower > top {
		return None;
	}
	let (o_min, o_max) = band_chunk_bounds(center, est_lower, settings);
	let lower = if o_min.cmplt(c_end).all() && o_max.cmpgt(c_min).all() {
		est_lower
	} else if est_lower == top {
		return None;
	} else {
		est_lower + 1
	};

	let est_upper = estimate_lod(overhang, rings);
	let upper = if est_upper >= top {
		top
	} else {
		let (o_min, o_max) = band_chunk_bounds(center, est_upper, settings);
		if o_min.cmple(c_min).all() && o_max.cmpge(c_end).all() { est_upper } else { est_upper + 1 }
	};

	Some(lower..=upper)
}

fn for_each_band_in_range(
	center: IVec3,
	class: ComponentId,
	range: RangeInclusive<u8>,
	settings: &CameraTileSettings,
	mut f: impl FnMut(LodBand) -> bool,
) -> bool {
	let mut inner = None;
	for lod in range {
		let (min, max) = band_chunk_bounds(center, lod, settings);
		let outer = Region::from_min_end(chunk_origin(min), chunk_origin(max)).unwrap();
		if !f(LodBand { class, lod, outer, inner }) {
			return false;
		}
		inner = Some(outer);
	}
	true
}

fn needs_update(
	current: &[LodBand],
	center: IVec3,
	class: ComponentId,
	bounds: NonZeroRegion,
	settings: &CameraTileSettings,
) -> bool {
	let Some(range) = band_lod_range(center, bounds, settings) else {
		return !current.is_empty();
	};
	let len = (*range.end() - *range.start()) as usize + 1;
	if current.len() != len {
		return true;
	}
	let mut iter = current.iter();
	!for_each_band_in_range(center, class, range, settings, |band| iter.next() == Some(&band))
}

fn camera_bands(center: IVec3, class: ComponentId, bounds: NonZeroRegion, settings: &CameraTileSettings) -> Vec<LodBand> {
	let Some(range) = band_lod_range(center, bounds, settings) else {
		return Vec::new();
	};
	let mut bands = Vec::with_capacity((*range.end() - *range.start()) as usize + 1);
	for_each_band_in_range(center, class, range, settings, |band| {
		bands.push(band);
		true
	});
	bands
}

fn update_camera_tile_regions(
	mut commands: Commands,
	freeze: Res<FreezeCameraVoxelLoader>,
	settings: Res<CameraTileSettings>,
	cameras: Query<(&Camera, &GlobalTransform), With<Camera3d>>,
	mut grids: Query<(Entity, &GlobalTransform, &GridRenderClass, &NodeBounds, Option<&mut CameraTileLoader>), With<Grid>>,
) {
	if freeze.0 { return; }
	let camera = cameras.iter().find(|(camera, _)| camera.is_active).map(|(_, transform)| transform.translation());
	for (entity, grid_transform, class, bounds, loader) in &mut grids {
		let center = camera.map(|camera| {
			let local = grid_transform.affine().inverse().transform_point3(camera);
			(local / CHUNK_SIZE as f32).round().as_ivec3()
		});
		if let Some(ref loader) = loader {
			let current = loader.pending_regions().unwrap_or(loader.regions());
			let skip = match center {
				Some(center) => !needs_update(current, center, class.0, bounds.region(), &settings),
				None => current.is_empty(),
			};
			if skip {
				continue;
			}
		}
		let bands = center.map_or_else(Vec::new, |center| camera_bands(center, class.0, bounds.region(), &settings));
		match loader {
			Some(mut loader) => loader.set_regions(bands),
			None => {
				let mut loader = CameraTileLoader::new(CHUNK_SIZE);
				loader.set_regions(bands);
				commands.entity(entity).insert(loader);
			}
		}
	}
}

pub struct CameraTilesPlugin;

impl Plugin for CameraTilesPlugin {
	fn build(&self, app: &mut App) {
		app.add_plugins(RegionLoaderPlugin::<CameraTiles>::default())
			.init_resource::<FreezeCameraVoxelLoader>()
			.init_resource::<CameraTileSettings>()
			.add_systems(Update, update_camera_tile_regions);
	}
}
