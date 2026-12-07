use bevy::{math::UVec3, prelude::{App, Component, Entity, Res}};
use bile_components::ComponentData;
use bile_data::{DataType, async_compute::{Before, BileAddAsyncComputeSimple, Params, SimpleSender, Stream}};
use bile_tiles::TileKey;
use tile_data::TileVoxelReducerRegistry;
use voxel_sources::{VoxelData, VoxelRequest};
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

pub(crate) fn register(app: &mut App, voxel_type: VoxelTypeId, lod_levels: u8) {
	app.compute_simple::<RayTile>()
		.before::<Stream<VoxelData>>(move |&(grid, key)| VoxelRequest {
			grid,
			area: key.region,
			lod: key.lod.saturating_sub(lod_levels),
			voxel_type: Some(voxel_type),
		})
		.run(move |
			params: Params<(Entity, TileKey)>,
			inputs: Before<Stream<VoxelData>>,
			sender: SimpleSender<RayTile>,
			gpu: Res<RayWorldGpuData>,
			readers: Res<VoxelGpuDataReaders>,
			reducers: Res<TileVoxelReducerRegistry>,
		| {
			let (_grid, key) = *params;
			let gpu = gpu.clone();
			let readers = readers.clone();
			let reducers = reducers.clone();
			async move {
				let result = (|| {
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
				})();
				sender.pass(result);
			}
		});
}
