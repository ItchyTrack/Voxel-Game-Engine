use bevy::prelude::*;
use bile_data::streaming::api as streaming_api;
use lightyear::prelude::{EventSender, NetworkingMetadata, RemoteEvent};
use voxel_sources::VoxelData;

use super::registry::{IncomingVoxelMessage, OutgoingVoxelMessage, PendingVoxelLoads, ServerVoxelLoadNode};
use super::super::{
	VoxelLoadCancel,
	VoxelLoadManifest,
	VoxelLoadPayload,
	VoxelLoadRequest,
	VoxelLoadRetry,
};
use crate::chunks::edit_stream::RemoteGridEdit;

pub(crate) fn receive_voxel_load_request(
	trigger: On<RemoteEvent<VoxelLoadRequest>>,
	mut pending: ResMut<PendingVoxelLoads>,
) {
	let event = trigger.event();
	pending.incoming.push(IncomingVoxelMessage::Request(event.from, event.trigger));
}

pub(crate) fn receive_voxel_load_cancel(
	trigger: On<RemoteEvent<VoxelLoadCancel>>,
	mut pending: ResMut<PendingVoxelLoads>,
) {
	let event = trigger.event();
	pending.incoming.push(IncomingVoxelMessage::Cancel(event.from, event.trigger.id));
}

pub(crate) fn receive_voxel_load_retry(
	trigger: On<RemoteEvent<VoxelLoadRetry>>,
	mut pending: ResMut<PendingVoxelLoads>,
) {
	let event = trigger.event();
	pending.retry(event.from, event.trigger.clone());
}

pub(crate) fn update_voxel_loads(
	node: Single<(Entity, &mut ServerVoxelLoadNode)>,
	mut requester: streaming_api::Requester<VoxelData>,
	mut pending: ResMut<PendingVoxelLoads>,
) {
	let (entity, mut node) = node.into_inner();
	pending.update((entity, &mut node), &mut requester);
}

pub(crate) fn send_pending_voxel_load_responses(
	peer_metadata: Option<Res<NetworkingMetadata>>,
	mut senders: Query<(&mut EventSender<VoxelLoadManifest>, &mut EventSender<VoxelLoadPayload>, &mut EventSender<RemoteGridEdit>)>,
	mut pending: ResMut<PendingVoxelLoads>,
) {
	let Some(peer_metadata) = peer_metadata else { return };
	for _ in 0..pending.outgoing_len() {
		let Some(message) = pending.pop_outgoing() else { break };
		let Some(&entity) = peer_metadata.peer_map.get(&message.peer()) else {
			pending.push_outgoing(message);
			continue;
		};
		let Ok((mut manifest_sender, mut payload_sender, mut edit_sender)) = senders.get_mut(entity) else {
			pending.push_outgoing(message);
			continue;
		};
		match message {
			OutgoingVoxelMessage::Manifest { manifest, .. } => {
				manifest_sender.trigger::<crate::chunks::ServerToClientChannel>(manifest);
			}
			OutgoingVoxelMessage::Payload { payload, .. } => {
				payload_sender.trigger::<crate::chunks::ServerToClientVoxelDataChannel>(payload);
			}
			OutgoingVoxelMessage::Edit { edit, .. } => {
				edit_sender.trigger::<crate::chunks::ServerToClientChannel>(edit);
			}
		}
	}
}

pub(crate) fn cleanup_disconnected_requests(
	peer_metadata: Option<Res<NetworkingMetadata>>,
	node: Single<(Entity, &mut ServerVoxelLoadNode)>,
	mut requester: streaming_api::Requester<VoxelData>,
	mut pending: ResMut<PendingVoxelLoads>,
) {
	let Some(peer_metadata) = peer_metadata else { return };
	let (entity, mut node) = node.into_inner();
	pending.remove_disconnected(|peer| peer_metadata.peer_map.contains_key(&peer), (entity, &mut node), &mut requester);
}
