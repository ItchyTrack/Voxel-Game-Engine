use std::collections::{HashMap, HashSet, VecDeque};

use bevy::log::warn;
use bevy::prelude::*;
use bile_data::{
	DirtyState, ParamId,
	simple::api as simple_api,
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
	ready: Vec<(ParamId, Option<NodeBounds>)>,
}

impl simple_api::SimpleRequesterAPI<NodeBoundsData> for ServerPresenceNode {
	fn pass_data(&mut self, passed: &[simple_api::PassDataArgs<'_, NodeBoundsData>]) {
		for pass in passed {
			self.ready.push((pass.param_id, *pass.data));
		}
	}

	fn dirty_data(&mut self, _dirtied: &[simple_api::DirtyDataArgs<'_, NodeBoundsData>]) {}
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
	param_ids: HashMap<SceneNodeId, ParamId>,
	by_param: HashMap<ParamId, SceneNodeId>,
	cancelled: HashSet<PresenceOwner>,
	outgoing: VecDeque<OutgoingPresenceMessage>,
}

type PresenceRequester<'w, 's, 'a> = (Entity, &'a mut ServerPresenceNode, &'a mut simple_api::Requester<'w, 's, NodeBoundsData>);

impl PendingPresenceLoads {
	fn request(&mut self, peer: PeerId, request: PresenceRequest, cancelled_out: &mut Vec<SceneNodeId>, requested_out: &mut Vec<SceneNodeId>) {
		let owner = PresenceOwner { peer, id: request.id };
		if self.cancelled.remove(&owner) { return; }
		if let Some(cancelled) = self.remove_owner_internal(owner) {
			cancelled_out.push(cancelled);
		}
		self.by_owner.insert(owner, request.node);
		let owners = self.owners_by_node.entry(request.node).or_default();
		let first = owners.is_empty();
		owners.insert(owner);
		if first {
			requested_out.push(request.node);
		}
	}

	fn cancel(&mut self, peer: PeerId, id: NetworkRequestId, cancelled_out: &mut Vec<SceneNodeId>) {
		let owner = PresenceOwner { peer, id };
		match self.remove_owner_state(owner) {
			Some(Some(cancelled)) => cancelled_out.push(cancelled),
			Some(None) => {}
			None => { self.cancelled.insert(owner); }
		}
	}

	fn remove_owner_state(&mut self, owner: PresenceOwner) -> Option<Option<SceneNodeId>> {
		self.outgoing.retain(|message| message.owner() != owner);
		let node = self.by_owner.remove(&owner)?;
		if let Some(owners) = self.owners_by_node.get_mut(&node) {
			owners.remove(&owner);
			if owners.is_empty() {
				self.owners_by_node.remove(&node);
				return Some(Some(node));
			}
		}
		Some(None)
	}

	fn remove_owner_internal(&mut self, owner: PresenceOwner) -> Option<SceneNodeId> {
		self.remove_owner_state(owner).flatten()
	}

	fn remove_disconnected(&mut self, connected: impl Fn(PeerId) -> bool, (entity, _, requester): PresenceRequester) {
		let disconnected: Vec<_> = self.by_owner.keys()
			.filter(|owner| !connected(owner.peer))
			.copied()
			.collect();
		let mut cancels = Vec::new();
		for owner in disconnected {
			if let Some(node) = self.remove_owner_internal(owner)
				&& let Some(param_id) = self.param_ids.remove(&node)
			{
				self.by_param.remove(&param_id);
				cancels.push(simple_api::CancelArgs { param_id, latest: DirtyState::UpToDate, oldest: None });
			}
		}
		if !cancels.is_empty() {
			requester.cancel(entity, &cancels);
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
	) -> bool {
		let Some(owners) = self.owners_by_node.remove(&node_id) else { return false };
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
		true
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
	mut requester: simple_api::Requester<NodeBoundsData>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let (entity, mut node) = node.into_inner();
	let mut cancelled_nodes = Vec::new();
	let mut requested_nodes = Vec::new();
	for message in std::mem::take(&mut pending.incoming) {
		match message {
			IncomingPresenceMessage::Request(peer, request) => {
				pending.request(peer, request, &mut cancelled_nodes, &mut requested_nodes);
			}
			IncomingPresenceMessage::Cancel(peer, id) => {
				pending.cancel(peer, id, &mut cancelled_nodes);
			}
		}
	}
	// Only cancel nodes that were not immediately re-requested in the same batch; still-unowned ones are checked cleanly.
	let mut cancels = Vec::new();
	for id in cancelled_nodes {
		if !pending.owners_by_node.contains_key(&id)
			&& let Some(param_id) = pending.param_ids.remove(&id)
		{
			pending.by_param.remove(&param_id);
			cancels.push(simple_api::CancelArgs { param_id, latest: DirtyState::UpToDate, oldest: None });
		}
	}
	if !cancels.is_empty() {
		requester.cancel(entity, &cancels);
	}
	if !requested_nodes.is_empty() {
		// Deduplicate in case a node was cancelled and requested again above.
		let mut unique_ids: Vec<SceneNodeId> = Vec::new();
		for id in requested_nodes {
			if pending.owners_by_node.contains_key(&id) && !unique_ids.contains(&id) {
				unique_ids.push(id);
			}
		}
		if !unique_ids.is_empty() {
			let results = {
				let unique_reqs: Vec<simple_api::StorageRequestArgs<'_, NodeBoundsData>> = unique_ids.iter()
					.map(|id| simple_api::StorageRequestArgs { params: id, allowed_tick: DirtyState::UpToDate })
					.collect();
				requester.request(entity, &unique_reqs)
			};
			for (id, (param_id, result)) in unique_ids.into_iter().zip(results) {
				pending.param_ids.insert(id, param_id);
				pending.by_param.insert(param_id, id);
				if let Some((bounds, _)) = result {
					node.ready.push((param_id, bounds));
				}
			}
		}
	}
	let mut delivered_cancels = Vec::new();
	for (param_id, bounds) in std::mem::take(&mut node.ready) {
		let Some(&node_id) = pending.by_param.get(&param_id) else {
			warn!(?param_id, "ignoring bounds for an unknown param");
			continue;
		};
		let Some(grid) = scene_nodes.entity(node_id) else {
			warn!(?node_id, "ignoring bounds for a missing scene node");
			continue;
		};
		let Ok(restriction) = grids.get(grid) else {
			warn!(?node_id, ?grid, "ignoring bounds for a missing grid");
			continue;
		};
		if pending.deliver(node_id, bounds, restriction) {
			pending.param_ids.remove(&node_id);
			pending.by_param.remove(&param_id);
			delivered_cancels.push(simple_api::CancelArgs { param_id, latest: DirtyState::UpToDate, oldest: None });
		}
	}
	if !delivered_cancels.is_empty() {
		requester.cancel(entity, &delivered_cancels);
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
	mut requester: simple_api::Requester<NodeBoundsData>,
	mut pending: ResMut<PendingPresenceLoads>,
) {
	let Some(peer_metadata) = peer_metadata else { return };
	let (entity, mut node) = node.into_inner();
	pending.remove_disconnected(|peer| peer_metadata.peer_map.contains_key(&peer), (entity, &mut node, &mut requester));
}
