use std::future::Future;

use basic_voxel::MarchingVoxel;
use bevy::{math::{IVec3, UVec3, Vec3}, prelude::{Component, Entity}};
use bile_components::ComponentData;
use bile_data::{DataType, async_compute::{Before, simple::AsyncComputeSimple, streaming::Stream}};
use bile_math::NonZeroRegion;
use bile_tiles::TileKey;
use tile_data::{CHUNK_SIZE, TileVoxelReducerRegistry};
use voxel_data::voxels::VoxelType;
use voxel_sources::{VoxelData, VoxelRegion, VoxelRequest};

use voxel_gpu::packed_buffer_group::PackedBufferGroupAllocation;

use crate::{gpu_data::MarchingWorldGpuData, marching_cubes::make_marching_cubes_mesh_in_region};

#[derive(Component, Default)]
pub struct MarchingTileClass;

#[derive(Component, Debug, Clone)]
pub struct MarchingTileData {
	pub vertices: PackedBufferGroupAllocation,
	pub vertex_count: u32,
	pub bounds_min: Vec3,
	pub bounds_max: Vec3,
	pub voxel_lod: u8,
}

pub struct MarchingTile;

impl DataType for MarchingTile {
	type Params = (Entity, TileKey);
	type Data = Option<MarchingTileData>;
	type Diff = ();
}

impl ComponentData for MarchingTile {
	type Component = MarchingTileData;
}

pub struct MarchingTileBuilder {
	pub gpu: MarchingWorldGpuData,
	pub reducers: TileVoxelReducerRegistry,
}

fn padded_area(area: NonZeroRegion) -> NonZeroRegion {
	NonZeroRegion::new(area.min() - IVec3::splat(CHUNK_SIZE as i32), area.size() + UVec3::splat(2 * CHUNK_SIZE)).unwrap()
}

impl AsyncComputeSimple for MarchingTileBuilder {
	type Output = MarchingTile;
	type Query = Before<Stream<VoxelData>>;

	fn query_params(&self, &(grid, key): &(Entity, TileKey)) -> VoxelRequest {
		VoxelRequest { grid, area: padded_area(key.region), lod: key.lod, voxel_type: Some(MarchingVoxel::TYPE_INFO.id) }
	}

	fn compute(&self, &(_grid, key): &(Entity, TileKey), inputs: Vec<VoxelRegion>) -> impl Future<Output = Option<MarchingTileData>> + Send + 'static {
		let gpu = self.gpu.clone();
		let reducers = self.reducers.clone();
		async move {
			let area = key.region;
			let padded_area = padded_area(area);
			let voxel_lod = key.lod;
			let voxels = reducers.reduce(padded_area, voxel_lod, MarchingVoxel::TYPE_INFO.id, &inputs)?;
			let step = 1i32.checked_shl(voxel_lod as u32)?;
			let cell_min = IVec3::splat((CHUNK_SIZE as i32).div_euclid(step));
			let unscaled_size = area.size().as_ivec3();
			let cell_size = (unscaled_size + IVec3::splat(step - 1)).div_euclid(IVec3::splat(step));
			let (vertices, vertex_count, bounds_min, bounds_max) =
				make_marching_cubes_mesh_in_region(&voxels, cell_min, cell_size);
			if vertex_count == 0 { return None; }
			let vertices = gpu.create_vertex_buffer(bytemuck::cast_slice(&vertices).to_vec());
			Some(MarchingTileData {
				vertices,
				vertex_count,
				bounds_min,
				bounds_max,
				voxel_lod,
			})
		}
	}
}
