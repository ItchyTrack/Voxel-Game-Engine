use std::collections::{HashMap, HashSet, VecDeque};

use bevy::log::warn;
use bevy::prelude::*;
use bile_data::{DirtyState, streaming::{api::StreamId, consuming::{ConsumingNodeAPI, Requester}}};
use bile_math::NonZeroRegion;
use lightyear::prelude::{EventSender, PeerId, NetworkingMetadata, RemoteEvent};
use voxel_data::grid::GridId;
use voxel_sources::{Gathered, StreamGatherer, VoxelPresence};

use super::{PresenceCancel, PresenceLoad, PresenceLoaded, PresenceRequest};
use crate::ReplicateVoxelsRestriction;
use crate::chunks::request_id::NetworkRequestId;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct PresenceOwner {
	peer: PeerId,
	id: NetworkRequestId,
}

enum OutgoingPresenceMessage {
	Load { owner: PresenceOwner, load: PresenceLoad },
	Loaded { owner: PresenceOwner, loaded: PresenceLoaded },
}

impl OutgoingPresenceMessage {
	fn owner(&self) -> PresenceOwner {
		match self {
			Self::Load { owner, .. } | Self::Loaded { owner, .. } => *owner,
		}
	}
}

/// Consumes [`VoxelPresence`] on behalf of remote clients.
#[derive(Component, Default)]
pub(super) struct ServerPresenceNode {
	presence: StreamGatherer<VoxelPresence>,
}

impl ConsumingNodeAPI<VoxelPresence> for ServerPresenceNode {
	fn push_data(&mut self, stream_id: StreamId, grid: &GridId, dirty_state: DirtyState, region: NonZeroRegion) {
		self.presence.push_data(stream_id, grid, dirty_state, region);
	}

	fn finish_data(&mut self, stream_id: StreamId, grid: &GridId) {
		self.presence.finish_data(stream_id, grid);
	}

	fn dirty_data(&mut self, grid: &GridId, _last_clean_tick: u64, region: Option<&NonZeroRegion>) {
		self.presence.dirty_data(grid, region);
	}
}

pub(super) enum IncomingPresenceMessage {
	Request(PeerId, PresenceRequest),
	Cancel(PeerId, NetworkRequestId),
}

#[derive(Resource, Default)]
pub(super) struct PendingPresenceLoads {
	// The observers that receive the messages cannot reach Bile
	incoming: Vec<IncomingPresenceMessage>,
	owners_by_grid: HashMap<GridId, HashSet<PresenceOwner>>,
	by_owner: HashMap<PresenceOwner, GridId>,
	cancelled: HashSet<PresenceOwner>,
	outgoing: VecDeque<OutgoingPresenceMessage>,
}

type PresenceRequester<'w, 's, 'a> = (Entity, &'a mut ServerPresenceNode, &'a mut Requester<'w, 's, VoxelPresence>);

impl PendingPresenceLoads {
	fn request(&mut self, peer: PeerId, request: PresenceRequest, (node, presence, requester): PresenceRequester) {
		let owner = PresenceOwner { peer, id: request.id };
		if self.cancelled.remove(&owner) { return; }
		self.remove_owner(owner, (node, &mut *presence, &mut *requester));
		self.by_owner.insert(owner, request.grid);
		let owners = self.owners_by_grid.entry(request.grid).or_default();
		let first = owners.is_empty();
		owners.insert(owner);
		if first {
			presence.presence.request(requester, node, request.grid);
		}
	}

	fn cancel(&mut self, peer: PeerId, id: NetworkRequestId, requester: PresenceRequester) {
		let owner = PresenceOwner { peer, id };
		if !self.remove_owner(owner, requester) {
			self.cancelled.insert(owner);
		}
	}

	fn remove_owner(&mut self, owner: PresenceOwner, (node, presence, requester): PresenceRequester) -> bool {
		self.outgoing.retain(|message| message.owner() != owner);
		let Some(grid) = self.by_owner.remove(&owner) else { return false };
		if let Some(owners) = self.owners_by_grid.get_mut(&grid) {
			owners.remove(&owner);
			if owners.is_empty() {
				self.owners_by_grid.remove(&grid);
				presence.presence.cancel(requester, node, &grid);
			}
		}
		true
	}

	fn remove_disconnected(&mut self, connected: impl Fn(PeerId) -> bool, (node, presence, requester): PresenceRequester) {
		let disconnected: Vec<_> = self.by_owner.keys()
			.filter(|owner| !connected(owner.peer))
			.copied()
			.collect();
		for owner in disconnected {
			self.remove_owner(owner, (node, &mut *presence, &mut *requester));
		}
		self.cancelled.retain(|owner| connected(owner.peer));
		self.outgoing.retain(|message| connected(message.owner().peer));
	}

	// Clients get the presence once
	fn deliver(
		&mut self,
		grid: GridId,
		regions: &[NonZeroRegion],
		restriction: Option<&ReplicateVoxelsRestriction>,
		(node, presence, requester): PresenceRequester,
	) {
		let Some(owners) = self.owners_by_grid.remove(&grid) else { return };
		presence.presence.cancel(requester, node, &grid);
		for owner in owners {
			self.by_owner.remove(&owner);
			for &region in regions.iter() {
				let region = if let Some(readable) = restriction.and_then(|restriction| restriction.readable_aabb(owner.peer)) {
					region.intersection(readable)
				} else if restriction.is_some() {
					None
				} else {
					Some(region)
				};
				if let Some(region) = region {
					self.outgoing.push_back(OutgoingPresenceMessage::Load {
						owner,
						load: PresenceLoad { id: owner.id, grid, region },
					});
				}
			}
			self.outgoing.push_back(OutgoingPresenceMessage::Loaded {
				owner,
				loaded: PresenceLoaded { id: owner.id },
			});
		}
	}
}

pub(super) fn receive_request(
	trigger: On<RemoteEvent<PresenceRequest>>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let event = trigger.event();
	pending.incoming.push(IncomingPresenceMessage::Request(event.from, event.trigger));
}

pub(super) fn receive_cancel(
	trigger: On<RemoteEvent<PresenceCancel>>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let event = trigger.event();
	pending.incoming.push(IncomingPresenceMessage::Cancel(event.from, event.trigger.id));
}

pub(super) fn update_presence(
	node: Single<(Entity, &mut ServerPresenceNode)>,
	grids: Query<Option<&ReplicateVoxelsRestriction>>,
	mut requester: Requester<VoxelPresence>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let (entity, mut node) = node.into_inner();
	for message in std::mem::take(&mut pending.incoming) {
		match message {
			IncomingPresenceMessage::Request(peer, request) => pending.request(peer, request, (entity, &mut node, &mut requester)),
			IncomingPresenceMessage::Cancel(peer, id) => pending.cancel(peer, id, (entity, &mut node, &mut requester)),
		}
	}
	for gathered in node.presence.update(&mut requester, entity) {
		match gathered {
			Gathered::Complete(grid, regions) => {
				let Ok(restriction) = grids.get(grid) else {
					warn!(?grid, "ignoring source presence for a missing grid");
					continue;
				};
				pending.deliver(grid, &regions, restriction, (entity, &mut node, &mut requester));
			}
			// Delivered presence is cancelled right away
			Gathered::Dirty(..) => {}
		}
	}
}

pub(super) fn send_pending_presence(
	peer_metadata: Option<Res<NetworkingMetadata>>,
	mut senders: Query<(&mut EventSender<PresenceLoad>, &mut EventSender<PresenceLoaded>)>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let Some(peer_metadata) = peer_metadata else { return };
	for _ in 0..pending.outgoing.len() {
		let Some(message) = pending.outgoing.pop_front() else { break };
		let owner = message.owner();
		let Some(&entity) = peer_metadata.peer_map.get(&owner.peer) else {
			pending.outgoing.push_back(message);
			continue;
		};
		let Ok((mut load_sender, mut loaded_sender)) = senders.get_mut(entity) else {
			pending.outgoing.push_back(message);
			continue;
		};
		match message {
			OutgoingPresenceMessage::Load { load, .. } => {
				load_sender.trigger::<crate::chunks::ServerToClientChannel>(load);
			}
			OutgoingPresenceMessage::Loaded { loaded, .. } => {
				loaded_sender.trigger::<crate::chunks::ServerToClientChannel>(loaded);
			}
		}
	}
}

pub(super) fn cleanup_disconnected(
	peer_metadata: Option<Res<NetworkingMetadata>>,
	node: Single<(Entity, &mut ServerPresenceNode)>,
	mut requester: Requester<VoxelPresence>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let Some(peer_metadata) = peer_metadata else { return };
	let (entity, mut node) = node.into_inner();
	pending.remove_disconnected(|peer| peer_metadata.peer_map.contains_key(&peer), (entity, &mut node, &mut requester));
}
