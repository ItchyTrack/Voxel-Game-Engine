use std::future::Future;

use bevy::{math::UVec3, prelude::{Component, Entity}};
use bile_components::ComponentData;
use bile_data::{DataType, async_compute::{Before, simple::AsyncComputeSimple, streaming::Stream}};
use bile_tiles::TileKey;
use tile_data::TileVoxelReducerRegistry;
use voxel_sources::{VoxelData, VoxelRegion, VoxelRequest};
use voxel_data::voxels::VoxelTypeId;
use voxel_gpu::{VoxelGpuDataReaders, packed_buffer_group::PackedBufferGroupAllocation};

use crate::{gpu_data::RasterWorldGpuData, gpu_raster_mesh::make_gpu_raster_mesh};

#[derive(Component, Default)]
pub struct RasterTileClass;

#[derive(Component, Debug, Clone)]
pub struct RasterTileData {
	pub faces: PackedBufferGroupAllocation,
	pub voxel_data: PackedBufferGroupAllocation,
	pub face_count: u32,
	pub bounds_min: UVec3,
	pub bounds_max: UVec3,
	pub voxel_type: VoxelTypeId,
	pub voxel_lod: u8,
}

pub struct RasterTile;

impl DataType for RasterTile {
	type Params = (Entity, TileKey);
	type Data = Option<RasterTileData>;
	type Diff = ();
}

impl ComponentData for RasterTile {
	type Component = RasterTileData;
}

pub struct VoxelRasterTileBuilder {
	pub voxel_type: VoxelTypeId,
	pub lod_levels: u8,
	pub gpu: RasterWorldGpuData,
	pub readers: VoxelGpuDataReaders,
	pub reducers: TileVoxelReducerRegistry,
}

impl AsyncComputeSimple for VoxelRasterTileBuilder {
	type Output = RasterTile;
	type Query = Before<Stream<VoxelData>>;

	fn query_params(&self, &(grid, key): &(Entity, TileKey)) -> VoxelRequest {
		VoxelRequest { grid, area: key.region, lod: key.lod.saturating_sub(self.lod_levels), voxel_type: Some(self.voxel_type) }
	}

	fn compute(&self, &(_grid, key): &(Entity, TileKey), inputs: Vec<VoxelRegion>) -> impl Future<Output = Option<RasterTileData>> + Send + 'static {
		let voxel_type = self.voxel_type;
		let lod_levels = self.lod_levels;
		let gpu = self.gpu.clone();
		let readers = self.readers.clone();
		let reducers = self.reducers.clone();
		async move {
			let area = key.region;
			let voxel_lod = key.lod.saturating_sub(lod_levels);
			let voxels = reducers.reduce(area, voxel_lod, voxel_type, &inputs)?;
			let source_voxel_type = voxels.voxel_type_id();
			assert!(
				readers.contains(source_voxel_type),
				"raster tile builder cannot generate voxel type {source_voxel_type:?}",
			);
			let (bounds_min, bounds_max) = voxels.bounding_box()?;
			let voxel_type = voxels.voxel_type_info();
			let (faces, voxel_data, face_count) = make_gpu_raster_mesh(voxels.grid_tree(), voxel_type, &readers);
			if face_count == 0 { return None; }
			let mut gpu = gpu.lock();
			let faces = gpu.faces.add_buffer(faces).expect("failed to allocate raster tile face data");
			let voxel_data = gpu.voxel_data.add_buffer(voxel_data).expect("failed to allocate raster tile voxel data");
			Some(RasterTileData {
				faces,
				voxel_data,
				face_count,
				bounds_min,
				bounds_max,
				voxel_type: voxel_type.id,
				voxel_lod,
			})
		}
	}
}
