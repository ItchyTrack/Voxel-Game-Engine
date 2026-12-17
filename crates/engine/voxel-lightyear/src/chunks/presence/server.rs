use std::collections::{HashMap, HashSet, VecDeque};

use bevy::log::warn;
use bevy::prelude::*;
use bile_data::{
	DirtyState, Request,
	simple::api::{CancelArgs, DirtyDataArgs, PassDataArgs, Requester, SimpleRequesterAPI},
};
use bile_scene::{NodeBounds, NodeBoundsData, SceneNodeId, SceneNodeIndex};
use lightyear::prelude::{EventSender, NetworkingMetadata, PeerId, RemoteEvent};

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

/// Consumes [`NodeBoundsData`] on behalf of remote clients.
#[derive(Component, Default)]
pub(super) struct ServerPresenceNode {
	ready: Vec<(SceneNodeId, Option<NodeBounds>)>,
}

impl SimpleRequesterAPI<NodeBoundsData> for ServerPresenceNode {
	fn pass_data(&mut self, passed: &[PassDataArgs<'_, NodeBoundsData>]) {
		for pass in passed {
			self.ready.push((*pass.params, *pass.data));
		}
	}

	fn dirty_data(&mut self, _dirtied: &[DirtyDataArgs<'_, NodeBoundsData>]) {}
}

pub(super) enum IncomingPresenceMessage {
	Request(PeerId, PresenceRequest),
	Cancel(PeerId, NetworkRequestId),
}

#[derive(Resource, Default)]
pub(super) struct PendingPresenceLoads {
	// The observers that receive the messages cannot reach Bile
	incoming: Vec<IncomingPresenceMessage>,
	owners_by_node: HashMap<SceneNodeId, HashSet<PresenceOwner>>,
	by_owner: HashMap<PresenceOwner, SceneNodeId>,
	cancelled: HashSet<PresenceOwner>,
	outgoing: VecDeque<OutgoingPresenceMessage>,
}

type PresenceRequester<'w, 's, 'a> = (Entity, &'a mut ServerPresenceNode, &'a mut Requester<'w, 's, NodeBoundsData>);

impl PendingPresenceLoads {
	fn request(&mut self, peer: PeerId, request: PresenceRequest, (entity, presence, requester): PresenceRequester) {
		let owner = PresenceOwner { peer, id: request.id };
		if self.cancelled.remove(&owner) { return; }
		self.remove_owner(owner, (entity, &mut *presence, &mut *requester));
		self.by_owner.insert(owner, request.node);
		let owners = self.owners_by_node.entry(request.node).or_default();
		let first = owners.is_empty();
		owners.insert(owner);
		if first
			&& let Some((bounds, _)) = requester.request(entity, &[Request::new(request.node, DirtyState::UpToDate)])[0]
		{
			presence.ready.push((request.node, bounds));
		}
	}

	fn cancel(&mut self, peer: PeerId, id: NetworkRequestId, requester: PresenceRequester) {
		let owner = PresenceOwner { peer, id };
		if !self.remove_owner(owner, requester) {
			self.cancelled.insert(owner);
		}
	}

	fn remove_owner(&mut self, owner: PresenceOwner, (entity, _, requester): PresenceRequester) -> bool {
		self.outgoing.retain(|message| message.owner() != owner);
		let Some(node) = self.by_owner.remove(&owner) else { return false };
		if let Some(owners) = self.owners_by_node.get_mut(&node) {
			owners.remove(&owner);
			if owners.is_empty() {
				self.owners_by_node.remove(&node);
				requester.cancel(entity, &[CancelArgs { params: &node, latest: DirtyState::UpToDate, oldest: None }]);
			}
		}
		true
	}

	fn remove_disconnected(&mut self, connected: impl Fn(PeerId) -> bool, (entity, presence, requester): PresenceRequester) {
		let disconnected: Vec<_> = self.by_owner.keys()
			.filter(|owner| !connected(owner.peer))
			.copied()
			.collect();
		for owner in disconnected {
			self.remove_owner(owner, (entity, &mut *presence, &mut *requester));
		}
		self.cancelled.retain(|owner| connected(owner.peer));
		self.outgoing.retain(|message| connected(message.owner().peer));
	}

	// Clients get the bounds once
	fn deliver(
		&mut self,
		node_id: SceneNodeId,
		bounds: Option<NodeBounds>,
		restriction: Option<&ReplicateVoxelsRestriction>,
		(entity, _, requester): PresenceRequester,
	) {
		let Some(owners) = self.owners_by_node.remove(&node_id) else { return };
		requester.cancel(entity, &[CancelArgs { params: &node_id, latest: DirtyState::UpToDate, oldest: None }]);
		for owner in owners {
			self.by_owner.remove(&owner);
			if let Some(region) = bounds.map(|b| b.region()) {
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
						load: PresenceLoad { id: owner.id, node: node_id, region },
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
	scene_nodes: Res<SceneNodeIndex>,
	grids: Query<Option<&ReplicateVoxelsRestriction>>,
	mut requester: Requester<NodeBoundsData>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let (entity, mut node) = node.into_inner();
	for message in std::mem::take(&mut pending.incoming) {
		match message {
			IncomingPresenceMessage::Request(peer, request) => pending.request(peer, request, (entity, &mut node, &mut requester)),
			IncomingPresenceMessage::Cancel(peer, id) => pending.cancel(peer, id, (entity, &mut node, &mut requester)),
		}
	}
	for (node_id, bounds) in std::mem::take(&mut node.ready) {
		let Some(grid) = scene_nodes.entity(node_id) else {
			warn!(?node_id, "ignoring bounds for a missing scene node");
			continue;
		};
		let Ok(restriction) = grids.get(grid) else {
			warn!(?node_id, ?grid, "ignoring bounds for a missing grid");
			continue;
		};
		pending.deliver(node_id, bounds, restriction, (entity, &mut node, &mut requester));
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
	mut requester: Requester<NodeBoundsData>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let Some(peer_metadata) = peer_metadata else { return };
	let (entity, mut node) = node.into_inner();
	pending.remove_disconnected(|peer| peer_metadata.peer_map.contains_key(&peer), (entity, &mut node, &mut requester));
}
