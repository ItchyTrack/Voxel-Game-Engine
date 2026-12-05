mod data;
pub mod edit;
mod gatherer;
mod ownership;
mod presence;

use bevy::prelude::*;
use bevy_trait_query::RegisterExt;
use bile_data::{BileDataPlugin, BileDataSchedule, BileDataSystemSet, streaming::{api::RequesterAPI, storage::BileAddStreamingStorage}};
use bile_tiles::{BileTilesSchedule, BileTilesSystemSet, TileDataPlugin};

pub use crate::{
	data::{VoxelData, VoxelPresence, VoxelRegion, VoxelRequest},
	gatherer::{Gathered, StreamGatherer},
	ownership::{SourceId, VoxelOwnership, VoxelSourceChanged},
	presence::{ChunkPresenceNode, bounds_of_chunks},
};

#[derive(SystemSet, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VoxelPresenceSet {
	PublishBounds,
}

#[derive(Default)]
pub struct VoxelSourcesPlugin;

impl Plugin for VoxelSourcesPlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<BileDataPlugin>() {
			app.add_plugins(BileDataPlugin);
		}
		if !app.is_plugin_added::<TileDataPlugin>() {
			app.add_plugins(TileDataPlugin);
		}
		app.add_streaming_storage::<VoxelData>()
			.add_streaming_storage::<VoxelPresence>()
			.init_resource::<VoxelOwnership>()
			.add_message::<VoxelSourceChanged>()
			.add_message::<bile_region_loader::RegionUpdated>();

		app.world_mut().spawn((Name::new("Chunk Presence Node"), ChunkPresenceNode::default()));
		app.register_component_as::<dyn RequesterAPI<VoxelPresence>, ChunkPresenceNode>()
			.configure_sets(BileTilesSchedule, VoxelPresenceSet::PublishBounds.before(BileTilesSystemSet::UpdateReadyClasses))
			.add_systems(BileDataSchedule, presence::update_presence.in_set(BileDataSystemSet::Request))
			.add_systems(BileTilesSchedule, presence::publish_bounds_updates.in_set(VoxelPresenceSet::PublishBounds));
	}
}
