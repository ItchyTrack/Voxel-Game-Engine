mod data;
pub mod edit;
mod gatherer;
mod ownership;

use bevy::prelude::*;
use bile_data::{BileDataPlugin, streaming::storage::BileAddStreamingStorage};

pub use crate::{
	data::{VoxelData, VoxelPresence, VoxelRegion, VoxelRequest},
	gatherer::{Gathered, StreamGatherer},
	ownership::{SourceId, VoxelOwnership, VoxelSourceChanged},
};

#[derive(Default)]
pub struct VoxelSourcesPlugin;

impl Plugin for VoxelSourcesPlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<BileDataPlugin>() {
			app.add_plugins(BileDataPlugin);
		}
		app.add_streaming_storage::<VoxelData>()
			.add_streaming_storage::<VoxelPresence>()
			.init_resource::<VoxelOwnership>()
			.add_message::<VoxelSourceChanged>();
	}
}
