use std::sync::{Arc, RwLock, atomic::{AtomicUsize, Ordering}};

use bevy::prelude::*;
use bile_math::NonZeroRegion;
use rustc_hash::FxHashMap;
use tile_data::chunks_in;
use voxel_data::grid::GridId;

/// Identifies a registered voxel source.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct SourceId(pub(crate) usize);

/// Which source owns each chunk of a grid. Only one source passes a chunk's voxels.
///
/// Sources that own by default (generators) own every chunk of the grids they serve that was not transferred to
/// another source. Other sources (the store) own only what was transferred to them.
///
/// This lives outside Bile. Sources keep a clone of it and read it while a request is made, so a request sees the
/// ownership of the moment it was made.
#[derive(Resource, Clone, Default)]
pub struct VoxelOwnership {
	next_id: Arc<AtomicUsize>,
	grids: Arc<RwLock<FxHashMap<GridId, FxHashMap<IVec3, SourceId>>>>,
}

impl VoxelOwnership {
	pub fn register_source(&self) -> SourceId {
		SourceId(self.next_id.fetch_add(1, Ordering::Relaxed))
	}

	pub fn owner(&self, grid: GridId, chunk: IVec3) -> Option<SourceId> {
		self.grids.read().unwrap().get(&grid)?.get(&chunk).copied()
	}

	pub fn owns(&self, source: SourceId, owns_by_default: bool, grid: GridId, chunk: IVec3) -> bool {
		match self.owner(grid, chunk) {
			Some(owner) => owner == source,
			None => owns_by_default,
		}
	}

	/// The chunks of `region` the source owns.
	pub fn owned_chunks(&self, source: SourceId, owns_by_default: bool, grid: GridId, region: NonZeroRegion) -> Vec<IVec3> {
		let grids = self.grids.read().unwrap();
		let owners = grids.get(&grid);
		chunks_in(region)
			.filter(|chunk| match owners.and_then(|owners| owners.get(chunk)) {
				Some(&owner) => owner == source,
				None => owns_by_default,
			})
			.collect()
	}

	/// Gives every chunk of `region` to `new_owner`. Returns the chunks whose owner changed with their previous
	/// owner, `None` being the sources that own by default.
	pub fn transfer(&self, new_owner: SourceId, grid: GridId, region: NonZeroRegion) -> Vec<(IVec3, Option<SourceId>)> {
		let mut grids = self.grids.write().unwrap();
		let owners = grids.entry(grid).or_default();
		chunks_in(region)
			.filter_map(|chunk| {
				let previous = owners.insert(chunk, new_owner);
				(previous != Some(new_owner)).then_some((chunk, previous))
			})
			.collect()
	}
}

/// The voxels a source passes for a region changed outside of a request, so its streams that are still running pass
/// stale data. `None` is every source that owns by default.
#[derive(Message, Clone, Copy, Debug)]
pub struct VoxelSourceChanged {
	pub source: Option<SourceId>,
	pub grid: GridId,
	pub region: NonZeroRegion,
}
