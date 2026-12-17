use std::collections::{HashMap, HashSet, VecDeque};

use bevy::log::warn;
use bevy::prelude::*;
use bile_data::{
	streaming::api::{DirtyDataArgs, FinishArgs, PushArgs, Requester, SimpleRequesterAPI},
};
use lightyear::prelude::PeerId;
use voxel_data::{compressed_voxels::CompressedVoxels, grid::GridId};
use voxel_sources::{
	Gathered, StreamGatherer, VoxelData, VoxelRegion, VoxelRequest,
	edit::{GridEditId, GridEditIdManager, VoxelEdit},
};

use super::super::{
	VoxelLoadManifest,
	VoxelLoadPayload,
	VoxelLoadRequest,
	VoxelLoadRetry,
	VoxelPayloadIndex,
	VoxelPayloadMetadata,
};
use crate::chunks::edit_stream::RemoteGridEdit;
use crate::chunks::request_id::NetworkRequestId;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(super) struct VoxelLoadOwner {
	peer: PeerId,
	id: NetworkRequestId,
}

#[derive(Clone)]
struct VoxelPayload {
	metadata: VoxelPayloadMetadata,
	voxels: CompressedVoxels,
}

struct VoxelLoad {
	owners: HashSet<VoxelLoadOwner>,
	// The owners that got the voxels, they get the edits from then on
	sent: HashSet<VoxelLoadOwner>,
	// None while the voxels are requested
	payloads: Option<Vec<VoxelPayload>>,
	// The payloads lack edits. They still serve retries, new owners get fresh ones.
	stale: bool,
}

pub(super) enum OutgoingVoxelMessage {
	Manifest { owner: VoxelLoadOwner, manifest: VoxelLoadManifest },
	Payload { owner: VoxelLoadOwner, payload: VoxelLoadPayload },
	Edit { peer: PeerId, edit: RemoteGridEdit },
}

impl OutgoingVoxelMessage {
	pub(super) fn peer(&self) -> PeerId {
		match self {
			Self::Manifest { owner, .. } | Self::Payload { owner, .. } => owner.peer,
			Self::Edit { peer, .. } => *peer,
		}
	}

	fn owner(&self) -> Option<VoxelLoadOwner> {
		match self {
			Self::Manifest { owner, .. } | Self::Payload { owner, .. } => Some(*owner),
			Self::Edit { .. } => None,
		}
	}
}

/// The edits a client got of a grid. They are numbered for the client, so it sees whether one is missing.
#[derive(Default)]
struct RemoteEditStream {
	numbering: GridEditIdManager,
	// The edit a client gets once, even when several of its loads have the edited voxels
	last_sent: Option<GridEditId>,
}

/// Consumes [`VoxelData`] on behalf of remote clients. A client's load is kept until the client cancels it, and the
/// client gets the edits of its voxels.
#[derive(Component, Default)]
pub(crate) struct ServerVoxelLoadNode {
	voxels: StreamGatherer<VoxelData>,
}

impl SimpleRequesterAPI<VoxelData> for ServerVoxelLoadNode {
	fn push(&mut self, pushes: &mut [Option<PushArgs<'_, VoxelData>>]) {
		for push in pushes {
			let Some(PushArgs { stream_id, params, dirty_state, data }) = push.take() else { continue };
			self.voxels.push_data(stream_id, params, dirty_state, data);
		}
	}

	fn finish(&mut self, finishes: &[FinishArgs<'_, VoxelData>]) {
		for finish in finishes {
			self.voxels.finish_data(finish.stream_id, finish.params);
		}
	}

	fn dirty_data(&mut self, dirtied: &[DirtyDataArgs<'_, VoxelData>]) {
		for dirty in dirtied {
			self.voxels.dirty_data(dirty.params, dirty.diff);
		}
	}
}

pub(super) enum IncomingVoxelMessage {
	Request(PeerId, VoxelLoadRequest),
	Cancel(PeerId, NetworkRequestId),
}

/// Loads are shared by every client requesting the same voxels.
#[derive(Resource, Default)]
pub(crate) struct PendingVoxelLoads {
	// The observers that receive the messages cannot reach Bile
	pub(super) incoming: Vec<IncomingVoxelMessage>,
	loads: HashMap<VoxelRequest, VoxelLoad>,
	by_owner: HashMap<VoxelLoadOwner, VoxelRequest>,
	cancelled: HashSet<VoxelLoadOwner>,
	edit_streams: HashMap<(PeerId, GridId), RemoteEditStream>,
	outgoing: VecDeque<OutgoingVoxelMessage>,
}

impl PendingVoxelLoads {
	fn request(
		&mut self,
		peer: PeerId,
		request: VoxelLoadRequest,
		node: (Entity, &mut ServerVoxelLoadNode),
		requester: &mut Requester<VoxelData>,
	) {
		let owner = VoxelLoadOwner { peer, id: request.id };
		if self.cancelled.remove(&owner) { return; }
		self.remove_owner(owner, (node.0, &mut *node.1), requester);

		let key = VoxelRequest {
			grid: request.key.grid,
			area: request.key.region,
			lod: request.key.lod,
			voxel_type: request.key.voxel_type,
		};
		self.by_owner.insert(owner, key);
		let load = self.loads.entry(key).or_insert_with(|| VoxelLoad { owners: HashSet::new(), sent: HashSet::new(), payloads: None, stale: false });
		load.owners.insert(owner);
		if load.payloads.is_some() && !load.stale {
			self.queue_transfer(key, owner);
		} else {
			node.1.voxels.request_fresh(requester, node.0, key);
		}
	}

	fn cancel(
		&mut self,
		peer: PeerId,
		id: NetworkRequestId,
		node: (Entity, &mut ServerVoxelLoadNode),
		requester: &mut Requester<VoxelData>,
	) {
		let owner = VoxelLoadOwner { peer, id };
		if !self.remove_owner(owner, node, requester) {
			self.cancelled.insert(owner);
		}
	}

	pub(super) fn retry(&mut self, peer: PeerId, retry: VoxelLoadRetry) {
		let owner = VoxelLoadOwner { peer, id: retry.id };
		let Some(key) = self.by_owner.get(&owner) else { return };
		let Some(payloads) = self.loads.get(key).and_then(|load| load.payloads.as_ref()) else { return };
		let messages = retry.missing.iter()
			.filter_map(|index| {
				let payload = payloads.get(usize::try_from(index.0).ok()?)?;
				Some(Self::payload_message(owner, *index, payload))
			})
			.collect::<Vec<_>>();
		self.outgoing.extend(messages);
	}

	pub(super) fn update(&mut self, node: (Entity, &mut ServerVoxelLoadNode), requester: &mut Requester<VoxelData>) {
		let (entity, node) = node;
		for message in std::mem::take(&mut self.incoming) {
			match message {
				IncomingVoxelMessage::Request(peer, request) => self.request(peer, request, (entity, &mut *node), requester),
				IncomingVoxelMessage::Cancel(peer, id) => self.cancel(peer, id, (entity, &mut *node), requester),
			}
		}
		for gathered in node.voxels.update(requester, entity) {
			match gathered {
				Gathered::Complete(key, parts) => self.complete(key, &parts),
				Gathered::Dirty(key, edit) => {
					let Some(load) = self.loads.get_mut(&key) else { continue };
					load.stale = true;
					let Some(edit) = edit else {
						warn!(grid=?key.grid, region=?key.area, "voxels sent to clients changed without an edit");
						continue;
					};
					let peers: HashSet<_> = load.sent.iter().map(|owner| owner.peer).collect();
					for peer in peers {
						self.forward_edit(peer, key.grid, &edit);
					}
				}
			}
		}
	}

	fn forward_edit(&mut self, peer: PeerId, grid: GridId, edit: &VoxelEdit) {
		let stream = self.edit_streams.entry((peer, grid)).or_default();
		if stream.last_sent.is_some_and(|last_sent| edit.id <= last_sent) { return; }
		let encoded = match postcard::to_stdvec(edit.edit()) {
			Ok(encoded) => encoded.into_boxed_slice(),
			Err(error) => {
				warn!(?grid, edit_id=?edit.id, %error, "failed to encode grid edit");
				return;
			}
		};
		stream.last_sent = Some(edit.id);
		let edit_id = stream.numbering.apply_edit().0;
		self.outgoing.push_back(OutgoingVoxelMessage::Edit { peer, edit: RemoteGridEdit { grid, edit_id, edit: encoded } });
	}

	pub(super) fn remove_disconnected(
		&mut self,
		mut connected: impl FnMut(PeerId) -> bool,
		node: (Entity, &mut ServerVoxelLoadNode),
		requester: &mut Requester<VoxelData>,
	) {
		let (entity, node) = node;
		let disconnected: Vec<_> = self.by_owner.keys()
			.filter(|owner| !connected(owner.peer))
			.copied()
			.collect();
		for owner in disconnected {
			self.remove_owner(owner, (entity, &mut *node), requester);
		}
		self.cancelled.retain(|owner| connected(owner.peer));
		self.edit_streams.retain(|(peer, _), _| connected(*peer));
		self.outgoing.retain(|message| connected(message.peer()));
	}

	pub(super) fn outgoing_len(&self) -> usize { self.outgoing.len() }

	pub(super) fn pop_outgoing(&mut self) -> Option<OutgoingVoxelMessage> {
		self.outgoing.pop_front()
	}

	pub(super) fn push_outgoing(&mut self, message: OutgoingVoxelMessage) {
		self.outgoing.push_back(message);
	}

	fn complete(&mut self, key: VoxelRequest, data: &[VoxelRegion]) {
		let Some(load) = self.loads.get_mut(&key) else { return };
		let payloads: Vec<_> = data.iter().filter_map(|result| {
			if !key.area.contains_region(result.area) || result.lod > key.lod {
				warn!(expected_grid=?key.grid, expected_region=?key.area, expected_lod=key.lod, region=?result.area, lod=result.lod, "ignoring mismatched source voxel payload");
				return None;
			}
			let compressed = match CompressedVoxels::with_max_compression(&result.voxels) {
				Ok(compressed) => compressed,
				Err(err) => {
					warn!(grid=?key.grid, region=?result.area, lod=result.lod, error=%err, "failed to compress source voxel payload");
					return None;
				}
			};
			Some(VoxelPayload {
				metadata: VoxelPayloadMetadata {
					region: result.area,
					lod: result.lod,
					compressed_bytes: u64::try_from(compressed.len()).expect("compressed payload length exceeded protocol range"),
				},
				voxels: compressed,
			})
		}).collect();
		if payloads.len() > u32::MAX as usize {
			warn!(grid=?key.grid, region=?key.area, "source produced too many voxel payloads for the network protocol");
			return;
		}
		load.payloads = Some(payloads);
		load.stale = false;
		// The owners that got the voxels before got the edits since
		let owners: Vec<_> = load.owners.difference(&load.sent).copied().collect();
		for owner in owners {
			self.queue_transfer(key, owner);
		}
	}

	fn queue_transfer(&mut self, key: VoxelRequest, owner: VoxelLoadOwner) {
		let Some(load) = self.loads.get_mut(&key) else { return };
		let Some(payloads) = &load.payloads else { return };
		load.sent.insert(owner);
		let metadata = payloads.iter().map(|payload| payload.metadata).collect::<Vec<_>>();
		let messages = payloads.iter().enumerate()
			.map(|(index, payload)| {
				let index = VoxelPayloadIndex(u32::try_from(index).expect("voxel payload index exceeded protocol range"));
				Self::payload_message(owner, index, payload)
			})
			.collect::<Vec<_>>();
		self.outgoing.push_back(OutgoingVoxelMessage::Manifest {
			owner,
			manifest: VoxelLoadManifest { id: owner.id, payloads: metadata.into_boxed_slice() },
		});
		self.outgoing.extend(messages);
	}

	fn payload_message(owner: VoxelLoadOwner, index: VoxelPayloadIndex, payload: &VoxelPayload) -> OutgoingVoxelMessage {
		OutgoingVoxelMessage::Payload {
			owner,
			payload: VoxelLoadPayload { id: owner.id, index, voxels: payload.voxels.clone() },
		}
	}

	fn remove_owner(&mut self, owner: VoxelLoadOwner, node: (Entity, &mut ServerVoxelLoadNode), requester: &mut Requester<VoxelData>) -> bool {
		self.outgoing.retain(|message| message.owner() != Some(owner));
		let Some(key) = self.by_owner.remove(&owner) else { return false };
		let Some(load) = self.loads.get_mut(&key) else { return true };
		load.owners.remove(&owner);
		load.sent.remove(&owner);
		if load.owners.is_empty() {
			self.loads.remove(&key);
			node.1.voxels.cancel(requester, node.0, &key);
		}
		true
	}
}
