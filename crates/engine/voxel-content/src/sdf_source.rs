use std::collections::HashMap;
use std::sync::Arc;

use bevy::{math::{IVec2, IVec3, Vec3}, prelude::Component};

use voxel_data::{grid::GridId, voxels::{VoxelRef, Voxels}};
use voxel_trees::sdf::Sdf;
use voxel_sources::{GridBoundSource, PresenceSink, SourceRequest, VoxelSink, VoxelSource};
use bile_math::NonZeroRegion;
use tile_data::{CHUNK_SIZE, chunk_aligned, chunk_origin, chunk_region};
use voxel_tasks::AsyncPriorityTaskPool;

/// Procedural SDF contract used by [`SdfSource`].
///
/// Coordinates are grid-local voxel coordinates. Negative distances are solid,
/// positive distances are empty, and zero is treated as solid.
pub trait VoxelSdf: Sdf + Send + Sync + 'static {
	fn voxel(&self) -> VoxelRef<'_>;

	fn lod_voxel(&self) -> VoxelRef<'_> {
		self.voxel()
	}

	fn bounds(&self) -> Option<(Vec3, Vec3)> {
		None
	}
}

#[derive(Clone, Copy, Debug)]
pub struct SdfSourceOptions {
	pub cost: u32,
	pub sample_radius_scale: f32,
}

impl Default for SdfSourceOptions {
	fn default() -> Self {
		Self { cost: 10, sample_radius_scale: 0.0 }
	}
}

/// Generates the voxels of the grids with an [`SdfGrid`].
#[derive(Default)]
pub struct SdfSource {
	bindings: HashMap<GridId, SdfGrid>,
}

/// The SDF a grid's voxels are generated from.
#[derive(Component, Clone)]
pub struct SdfGrid {
	sdf: Arc<dyn VoxelSdf>,
	options: SdfSourceOptions,
}

impl SdfGrid {
	pub fn new<S: VoxelSdf>(sdf: S) -> Self {
		Self::with_options(sdf, SdfSourceOptions::default())
	}

	pub fn with_options<S: VoxelSdf>(sdf: S, options: SdfSourceOptions) -> Self {
		Self { sdf: Arc::new(sdf), options }
	}
}

impl SdfSource {
	pub fn new() -> Self {
		Self::default()
	}

	fn binding(&self, grid: GridId) -> Option<SdfGrid> {
		self.bindings.get(&grid).cloned()
	}

	fn might_intersect_region(binding: &SdfGrid, region: NonZeroRegion) -> bool {
		let Some((bounds_min, bounds_max)) = binding.sdf.bounds() else { return true };
		if !bounds_min.cmplt(bounds_max).all() {
			return false;
		}
		let (region_min, region_max) = (region.min().as_vec3(), region.end().as_vec3());
		region_min.cmplt(bounds_max).all() && region_max.cmpgt(bounds_min).all()
	}
}

impl GridBoundSource for SdfSource {
	type Binding = SdfGrid;

	fn bind(&mut self, grid: GridId, binding: SdfGrid) {
		self.bindings.insert(grid, binding);
	}

	fn unbind(&mut self, grid: GridId) {
		self.bindings.remove(&grid);
	}
}

impl VoxelSource for SdfSource {
	fn serves(&self, grid: GridId) -> bool {
		self.bindings.contains_key(&grid)
	}

	fn request_voxels(&mut self, request: SourceRequest, sink: VoxelSink) {
		let SourceRequest { request, owned_chunks, cancellation } = request;
		let Some(binding) = self.binding(request.grid) else { return };
		let owned_chunks: Vec<_> = owned_chunks.into_iter()
			.filter(|&chunk| Self::might_intersect_region(&binding, chunk_region(chunk)))
			.collect();
		if owned_chunks.is_empty() { return; }
		let (region, lod, voxel_type) = (request.area, request.lod, request.voxel_type);

		AsyncPriorityTaskPool::get().spawn(1.0, async move {
			let _span = bevy::log::info_span!("SdfSource build").entered();
			let step = step_for_lod(lod);
			let sample_radius = sample_radius(binding.options, step);
			let step_f32 = step as f32;
			let voxel = match voxel_type {
				Some(id) if binding.sdf.voxel().type_id() == id => binding.sdf.voxel(),
				Some(id) if binding.sdf.lod_voxel().type_id() == id => binding.sdf.lod_voxel(),
				_ if lod == 0 => binding.sdf.voxel(),
				_ => binding.sdf.lod_voxel(),
			};
			let chunk_extent = IVec3::splat(CHUNK_SIZE as i32 / step as i32);
			let mut merged: Option<Voxels> = None;

			for chunk in owned_chunks {
				if cancellation.is_cancelled() {
					break;
				}
				let origin = chunk_origin(chunk).as_vec3();
				let local_sdf = |p: Vec3| {
					if cancellation.is_cancelled() {
						f32::MAX
					} else {
						(binding.sdf.sample(origin + p * step_f32) - sample_radius) / step_f32
					}
				};
				let mut voxels = Voxels::new_with_type(voxel.type_info());
				voxels.apply_sdf(
					Vec3::ZERO,
					chunk_extent.as_vec3(),
					&local_sdf,
					IVec2::splat(9),
					8,
					voxel,
				);
				if !voxels.is_empty() {
					let offset = (chunk_origin(chunk) - region.min()) / step as i32;
					merged.get_or_insert_with(|| Voxels::new_with_type(voxel.type_info())).merge_from(&voxels, offset);
				}
			}
			if !cancellation.is_cancelled() && let Some(voxels) = merged {
				sink.voxels(region, lod, voxels);
			}
		});
	}

	fn request_presence(&mut self, grid: GridId, sink: PresenceSink) {
		if let Some(binding) = self.binding(grid)
			&& let Some((bounds_min, bounds_max)) = binding.sdf.bounds()
			&& bounds_min.cmplt(bounds_max).all() {
			if let Some(region) = NonZeroRegion::from_min_end(bounds_min.floor().as_ivec3(), bounds_max.ceil().as_ivec3()) {
				sink.region(chunk_aligned(region));
			}
		}
	}
}

pub fn sdf_source() -> SdfSource {
	SdfSource::new()
}

fn sample_radius(options: SdfSourceOptions, step: u32) -> f32 {
	let scale = options.sample_radius_scale.max(0.0);
	if scale == 0.0 {
		0.0
	} else {
		Vec3::splat(step as f32).length() * 0.5 * scale
	}
}

fn step_for_lod(lod: u8) -> u32 {
	1u32 << lod
}
