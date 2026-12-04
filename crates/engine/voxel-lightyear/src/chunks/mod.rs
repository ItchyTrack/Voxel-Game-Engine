use std::time::Duration;

use bevy::prelude::*;
use lightyear::prelude::{AppChannelExt, ChannelMode, ChannelSettings, NetworkDirection, ReliableSettings};

mod client_source;
mod edit_stream;
mod presence;
mod request_id;
mod voxel_load;

use client_source::{ClientChunkSource, ClientChunkSourceNode};
use edit_stream::EditStreamPlugin;
use presence::PresencePlugin;
use voxel_load::VoxelLoadPlugin;

pub(crate) struct ClientToServerChannel;
pub(crate) struct ServerToClientChannel;
pub(crate) struct ServerToClientVoxelDataChannel;

pub struct ChunkSourcePlugin {
	pub enable_client_chunk_source: bool,
	pub enable_server_chunk_source: bool,
}

impl Plugin for ChunkSourcePlugin {
	fn build(&self, app: &mut App) {
		if self.enable_client_chunk_source {
			use bile_data::{BileDataSchedule, BileDataSystemSet, streaming::gather::BileRegisterGather};
			use voxel_sources::{VoxelData, VoxelOwnership, VoxelPresence, VoxelSourcesPlugin};

			if !app.is_plugin_added::<VoxelSourcesPlugin>() {
				app.add_plugins(VoxelSourcesPlugin);
			}
			let ownership = app.world().resource::<VoxelOwnership>().clone();
			let id = ownership.register_source();
			let client_chunk_source = ClientChunkSource::default();
			let node = ClientChunkSourceNode::new(id, ownership, &client_chunk_source);
			app.insert_resource(client_chunk_source)
				.register_producer_gather::<VoxelData, ClientChunkSourceNode>()
				.register_producer_gather::<VoxelPresence, ClientChunkSourceNode>()
				.add_observer(client_source::register_remote_voxel_grid)
				.add_systems(BileDataSchedule, (
					client_source::dirty_client_source.in_set(BileDataSystemSet::PropagateDirty),
					client_source::pass_client_data.in_set(BileDataSystemSet::PassData),
				));
			app.world_mut().spawn((Name::new("ClientChunkSource"), node));
		}

		app.add_channel::<ClientToServerChannel>(ordered_reliable_channel())
			.add_direction(NetworkDirection::ClientToServer);
		app.add_channel::<ServerToClientChannel>(ordered_reliable_channel())
			.add_direction(NetworkDirection::ServerToClient);
		app.add_channel::<ServerToClientVoxelDataChannel>(unordered_unreliable_channel())
			.add_direction(NetworkDirection::ServerToClient);

		app.add_plugins((
			PresencePlugin {
				enable_client: self.enable_client_chunk_source,
				enable_server: self.enable_server_chunk_source,
			},
			EditStreamPlugin {
				enable_client: self.enable_client_chunk_source,
			},
			VoxelLoadPlugin {
				enable_client: self.enable_client_chunk_source,
				enable_server: self.enable_server_chunk_source,
			},
		));
	}
}

fn ordered_reliable_channel() -> ChannelSettings {
	ChannelSettings {
		mode: ChannelMode::OrderedReliable(ReliableSettings::default()),
		send_frequency: Duration::from_millis(100),
		priority: 1.0,
		..default()
	}
}

fn unordered_unreliable_channel() -> ChannelSettings {
	ChannelSettings {
		mode: ChannelMode::UnorderedUnreliable,
		send_frequency: Duration::default(),
		priority: 1.0,
		..default()
	}
}
