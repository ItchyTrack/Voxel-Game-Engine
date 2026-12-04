use bevy::prelude::*;
use lightyear::prelude::{AppTriggerExt, NetworkDirection};

mod client;
mod messages;

pub(crate) use messages::RemoteGridEdit;

/// The server sends a client the edits of the voxels it loaded, see the voxel loads.
pub(super) struct EditStreamPlugin {
	pub enable_client: bool,
}

impl Plugin for EditStreamPlugin {
	fn build(&self, app: &mut App) {
		app.register_event::<RemoteGridEdit>().add_map_entities().add_direction(NetworkDirection::ServerToClient);
		if self.enable_client {
			app.init_resource::<client::ClientEditStreams>()
				.add_observer(client::receive_edit)
				.add_systems(Update, client::apply_pending_edits);
		}
	}
}
