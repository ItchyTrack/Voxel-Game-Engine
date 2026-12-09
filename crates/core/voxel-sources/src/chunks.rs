use bevy::prelude::*;
use bile_data::{
	StateTick,
	dyn_system_params::DynParam,
	simple::ownership::api::{DynOwnershipFulfillerParams, OwnershipFulfillerParams},
};
use bile_math::NonZeroRegion;
use rustc_hash::{FxHashMap, FxHashSet};
use tile_data::chunks_in;
use voxel_data::grid::GridId;

use crate::ChunkData;

/// Queries [`StateTick`] for [`OwnershipFulfillerAPI::lose_ownership`] implementations of [`ChunkData`].
pub struct ChunkStateTick;

impl DynParam<OwnershipFulfillerParams<ChunkData>> for ChunkStateTick {
	type Param = Res<'static, StateTick>;
}

pub fn chunk_ownership_tick(ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>) -> u64 {
	ownership_params.get::<ChunkStateTick>().current_tick()
}

/// Tracks chunks a generator has given away via `ChunkData` transfers.
#[derive(Default)]
pub struct GivenChunks {
	given: FxHashMap<GridId, FxHashSet<IVec3>>,
}

impl GivenChunks {
	pub fn is_owned(&self, grid: GridId, chunk: IVec3) -> bool {
		self.given.get(&grid).is_none_or(|chunks| !chunks.contains(&chunk))
	}

	pub fn owned_in(&self, grid: GridId, region: NonZeroRegion) -> impl Iterator<Item = IVec3> + '_ {
		let given = self.given.get(&grid);
		chunks_in(region).filter(move |chunk| given.is_none_or(|chunks| !chunks.contains(chunk)))
	}

	pub fn give(&mut self, grid: GridId, chunk: IVec3) -> bool {
		self.given.entry(grid).or_default().insert(chunk)
	}

	pub fn remove_grid(&mut self, grid: GridId) {
		self.given.remove(&grid);
	}
}
