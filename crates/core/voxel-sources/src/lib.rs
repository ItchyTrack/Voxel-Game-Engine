mod data;
pub mod edit;
mod gatherer;

use bevy::prelude::*;
use bile_data::{
	BileDataPlugin,
	dyn_system_params::RegisterDynParam,
	simple::ownership::{api::OwnershipFulfillerParams, storage::BileAddOwnershipStorage},
	streaming::storage::BileAddStreamingStorage,
};
use bile_tiles::TileDataPlugin;

pub use crate::{
	data::{ChunkData, ChunkKey, ChunkStateTick, VoxelData, VoxelRegion, VoxelRequest, chunk_ownership_tick},
	gatherer::{Gathered, StreamGatherer},
};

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
			.add_ownership_storage::<ChunkData>()
			.register_dyn_param::<OwnershipFulfillerParams<ChunkData>, ChunkStateTick>();
	}
}
