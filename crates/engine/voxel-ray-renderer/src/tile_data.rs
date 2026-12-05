use std::future::Future;

use bevy::{math::UVec3, prelude::{Component, Entity}};
use bile_components::ComponentData;
use bile_data::{DataType, async_compute::{Before, simple::AsyncComputeSimple, streaming::Stream}};
use bile_tiles::TileKey;
use tile_data::TileVoxelReducerRegistry;
use voxel_sources::{VoxelData, VoxelRegion, VoxelRequest};
use voxel_data::voxels::{VoxelTypeId, VoxelTypeInfo};
use voxel_gpu::{PackedBufferAllocation, VoxelGpuDataReaders};
use voxel_trees::views::GridTreeView;

use crate::{gpu_data::RayWorldGpuData, gpu_grid_tree::make_gpu_grid_tree};

#[derive(Clone, Copy, Debug)]
pub struct RayTilePlacement {
	pub tree_root_pos: UVec3,
	pub bounds_min: UVec3,
	pub bounds_max: UVec3,
}

#[derive(Component, Default)]
pub struct RayTileClass;

#[derive(Component, Debug, Clone)]
pub struct RayTileData {
	pub tree: PackedBufferAllocation,
	pub voxels: PackedBufferAllocation,
	pub generation: u64,
	pub placement: RayTilePlacement,
	pub voxel_type: VoxelTypeInfo,
	pub voxel_lod: u8,
}

pub struct RayTile;

impl DataType for RayTile {
	type Params = (Entity, TileKey);
	type Data = Option<RayTileData>;
	type Diff = ();
}

impl ComponentData for RayTile {
	type Component = RayTileData;
}

pub struct VoxelRayTileBuilder {
	pub voxel_type: VoxelTypeId,
	pub lod_levels: u8,
	pub gpu: RayWorldGpuData,
	pub readers: VoxelGpuDataReaders,
	pub reducers: TileVoxelReducerRegistry,
}

impl AsyncComputeSimple for VoxelRayTileBuilder {
	type Output = RayTile;
	type Query = Before<Stream<VoxelData>>;

	fn query_params(&self, &(grid, key): &(Entity, TileKey)) -> VoxelRequest {
		VoxelRequest { grid, area: key.region, lod: key.lod.saturating_sub(self.lod_levels), voxel_type: Some(self.voxel_type) }
	}

	fn compute(&self, &(_grid, key): &(Entity, TileKey), inputs: Vec<VoxelRegion>) -> impl Future<Output = Option<RayTileData>> + Send + 'static {
		let voxel_type = self.voxel_type;
		let lod_levels = self.lod_levels;
		let gpu = self.gpu.clone();
		let readers = self.readers.clone();
		let reducers = self.reducers.clone();
		async move {
			let region = key.region;
			let voxel_lod = key.lod.saturating_sub(lod_levels);
			let voxels = reducers.reduce(region, voxel_lod, voxel_type, &inputs)?;
			let source_voxel_type = voxels.voxel_type_id();
			assert!(
				readers.contains(source_voxel_type),
				"ray tile builder cannot generate voxel type {source_voxel_type:?}",
			);
			let (bounds_min, bounds_max) = voxels.bounding_box()?;
			let placement = RayTilePlacement {
				tree_root_pos: voxels.grid_tree().root_pos(),
				bounds_min,
				bounds_max,
			};
			let voxel_type = voxels.voxel_type_info();
			let (tree, voxels) = make_gpu_grid_tree(voxels.grid_tree(), voxel_type, &readers);
			let mut gpu = gpu.lock();
			Some(RayTileData {
				tree: gpu.trees.add_buffer(tree).expect("failed to allocate ray tile tree data"),
				voxels: gpu.voxels.add_buffer(voxels).expect("failed to allocate ray tile voxel data"),
				generation: gpu.next_generation(),
				placement,
				voxel_type,
				voxel_lod,
			})
		}
	}
}
