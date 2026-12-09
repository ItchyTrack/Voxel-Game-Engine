use std::sync::Arc;

use bevy::math::IVec3;
use bile_data::DataType;
use bile_math::NonZeroRegion;
use bile_tiles::TileIndexKey;
use tile_data::VoxelRegionResult;
use voxel_data::{grid::GridId, voxels::{VoxelTypeId, Voxels}};

use crate::edit::VoxelEdit;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct VoxelRequest {
	pub grid: GridId,
	pub area: NonZeroRegion,
	pub lod: u8,
	pub voxel_type: Option<VoxelTypeId>,
}

impl TileIndexKey for VoxelRequest {
	fn region(self) -> NonZeroRegion { self.area }
}

/// One voxel region a source streamed for a [`VoxelRequest`].
pub type VoxelRegion = Arc<VoxelRegionResult>;

/// The voxels of a region, gathered from every source of its grid. Each source streams the parts it owns.
/// Edits are passed to the consumers as diffs.
pub struct VoxelData;

impl DataType for VoxelData {
	type Params = VoxelRequest;
	type Data = VoxelRegion;
	type Diff = VoxelEdit;
}

/// The base voxels of a single chunk, owned by one source at a time.
pub struct ChunkData;

impl DataType for ChunkData {
	type Params = (GridId, IVec3);
	type Data = Option<Arc<Voxels>>;
	type Diff = VoxelEdit;
}

/// The regions where a grid has voxels, gathered from every source of the grid. An edit's diff is the region it
/// touched, which may grow the presence.
pub struct VoxelPresence;

impl DataType for VoxelPresence {
	type Params = GridId;
	type Data = NonZeroRegion;
	type Diff = NonZeroRegion;
}
