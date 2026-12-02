use bevy::prelude::*;
use rustc_hash::FxHashMap;
use bile_data::{DirtyState, streaming::{api::StreamId, consuming::{ConsumingNodeAPI, Requester}}};
use bile_math::NonZeroRegion;
use bile_region_loader::RegionUpdated;
use bile_scene::NodeBounds;
use tile_data::chunk_origin;
use voxel_data::grid::{Grid, GridId};
use voxel_sources::{Gathered, StreamGatherer, VoxelPresence};

/// Requests [`VoxelPresence`] for every grid and grows its [`NodeBounds`] to it. The request is kept, so edits that
/// grow the presence grow the bounds too.
#[derive(Component, Default)]
pub struct ChunkPresenceNode {
	gatherer: StreamGatherer<VoxelPresence>,
}

impl ConsumingNodeAPI<VoxelPresence> for ChunkPresenceNode {
	fn push_data(&mut self, stream_id: StreamId, grid: &GridId, dirty_state: DirtyState, region: NonZeroRegion) {
		self.gatherer.push_data(stream_id, grid, dirty_state, region);
	}

	fn finish_data(&mut self, stream_id: StreamId, grid: &GridId) {
		self.gatherer.finish_data(stream_id, grid);
	}

	fn dirty_data(&mut self, grid: &GridId, _last_clean_tick: u64, region: Option<&NonZeroRegion>) {
		self.gatherer.dirty_data(grid, region);
	}
}

pub fn bounds_of_chunks(chunks: impl IntoIterator<Item = IVec3>) -> Option<NodeBounds> {
	let mut chunks = chunks.into_iter();
	let first = chunks.next()?;
	let (min, max) = chunks.fold((first, first), |(min, max), chunk| (min.min(chunk), max.max(chunk)));
	Some(NodeBounds::new(NonZeroRegion::from_min_end(chunk_origin(min), chunk_origin(max + IVec3::ONE)).unwrap()))
}

fn union(a: NonZeroRegion, b: NonZeroRegion) -> NonZeroRegion {
	NonZeroRegion::from_min_end(a.min().min(b.min()), a.end().max(b.end())).unwrap()
}

fn grow_bounds(commands: &mut Commands, bounds: &mut Query<&mut NodeBounds>, added: FxHashMap<GridId, NonZeroRegion>) {
	for (grid, region) in added {
		match bounds.get_mut(grid) {
			Ok(mut bounds) => {
				if !bounds.region().contains_region(region) {
					let region = union(bounds.region(), region);
					bounds.set_region(region);
				}
			}
			Err(_) => { commands.entity(grid).try_insert(NodeBounds::new(region)); }
		}
	}
}

pub(crate) fn update_presence(
	mut commands: Commands,
	node: Single<(Entity, &mut ChunkPresenceNode)>,
	added_grids: Query<GridId, Added<Grid>>,
	mut removed_grids: RemovedComponents<Grid>,
	mut requester: Requester<VoxelPresence>,
	mut bounds: Query<&mut NodeBounds>,
) {
	let (entity, node) = node.into_inner();
	let node = node.into_inner();
	for grid in removed_grids.read() {
		node.gatherer.cancel(&mut requester, entity, &grid);
	}
	for grid in &added_grids {
		node.gatherer.request(&mut requester, entity, grid);
	}

	let mut added: FxHashMap<GridId, NonZeroRegion> = FxHashMap::default();
	let mut add = |grid: GridId, region: NonZeroRegion| {
		added.entry(grid).and_modify(|bounds| *bounds = union(*bounds, region)).or_insert(region);
	};
	for gathered in node.gatherer.update(&mut requester, entity) {
		match gathered {
			Gathered::Complete(grid, regions) => {
				for region in regions {
					add(grid, region);
				}
			}
			Gathered::Dirty(grid, Some(region)) => add(grid, region),
			Gathered::Dirty(grid, None) => node.gatherer.restart(&mut requester, entity, &grid),
		}
	}
	grow_bounds(&mut commands, &mut bounds, added);
}

pub(crate) fn publish_bounds_updates(
	grids: Query<(Entity, &NodeBounds), Changed<NodeBounds>>,
	mut updates: MessageWriter<RegionUpdated>,
) {
	for (entity, bounds) in &grids {
		updates.write(RegionUpdated { entity, region: bounds.region() });
	}
}
