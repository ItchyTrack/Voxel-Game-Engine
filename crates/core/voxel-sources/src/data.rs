use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	DataType, StateTick,
	dyn_system_params::DynParam,
	simple::ownership::api::{DynOwnershipFulfillerParams, OwnershipFulfillerParams},
};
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

/// Queries [`StateTick`] for [`OwnershipFulfillerAPI::lose_ownership`] implementations of [`ChunkData`].
pub struct ChunkStateTick;

impl DynParam<OwnershipFulfillerParams<ChunkData>> for ChunkStateTick {
	type Param = Res<'static, StateTick>;
}

pub fn chunk_ownership_tick(ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>) -> u64 {
	ownership_params.get::<ChunkStateTick>().current_tick()
}

/// The regions where a grid has voxels, gathered from every source of the grid. An edit's diff is the region it
/// touched, which may grow the presence.
pub struct VoxelPresence;

impl DataType for VoxelPresence {
	type Params = GridId;
	type Data = NonZeroRegion;
	type Diff = NonZeroRegion;
}
