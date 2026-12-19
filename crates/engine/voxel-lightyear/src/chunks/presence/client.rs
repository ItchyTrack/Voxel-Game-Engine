use std::collections::{HashMap, VecDeque};

use bevy::log::warn;
use bevy::prelude::*;
use bile_data::streaming::api as streaming_api;
use bile_math::NonZeroRegion;
use bile_scene::SceneNodeId;
use lightyear::prelude::{Client, EventSender, RemoteEvent};
use voxel_tasks::CancellationToken;

use super::{PresenceCancel, PresenceLoad, PresenceLoaded, PresenceRequest};
use crate::chunks::client_source::ClientChunkSource;
use crate::chunks::request_id::{NetworkRequestId, NetworkRequestIdAllocator};

pub(crate) enum ClientPresenceEvent {
	Region(streaming_api::StreamId, NonZeroRegion),
	Finished(streaming_api::StreamId),
}

struct PendingPresence {
	stream_id: streaming_api::StreamId,
	node: SceneNodeId,
	cancellation: CancellationToken,
}

#[derive(Default)]
pub(crate) struct ClientPresenceRegistry {
	ids: NetworkRequestIdAllocator,
	pending: HashMap<NetworkRequestId, PendingPresence>,
	requests: VecDeque<PresenceRequest>,
	cancellations: VecDeque<PresenceCancel>,
	outgoing: Vec<ClientPresenceEvent>,
}

impl ClientPresenceRegistry {
	pub(crate) fn request(
		&mut self,
		stream_id: streaming_api::StreamId,
		cancellation: CancellationToken,
		node: SceneNodeId,
	) {
		let id = self.ids.allocate();
		self.pending.insert(id, PendingPresence { stream_id, node, cancellation });
		self.requests.push_back(PresenceRequest { id, node });
	}

	pub(crate) fn take_events(&mut self) -> Vec<ClientPresenceEvent> {
		std::mem::take(&mut self.outgoing)
	}

	fn drain_cancelled(&mut self) {
		let cancelled: Vec<_> = self.pending.iter()
			.filter_map(|(&id, pending)| pending.cancellation.is_cancelled().then_some(id))
			.collect();
		for id in cancelled {
			self.cancel(id);
		}
	}

	fn receive_load(&mut self, from: impl std::fmt::Debug, load: PresenceLoad) {
		let Some(pending) = self.pending.get(&load.id) else { return };
		if pending.cancellation.is_cancelled() {
			self.cancel(load.id);
			return;
		}
		if pending.node != load.node {
			warn!(id=?load.id, expected=?pending.node, actual=?load.node, ?from, "ignoring mismatched remote presence payload");
			return;
		}
		let stream_id = pending.stream_id;
		self.outgoing.push(ClientPresenceEvent::Region(stream_id, load.region));
	}

	fn receive_loaded(&mut self, loaded: PresenceLoaded) {
		let Some(pending) = self.pending.get(&loaded.id) else { return };
		if pending.cancellation.is_cancelled() {
			self.cancel(loaded.id);
			return;
		}
		if let Some(pending) = self.pending.remove(&loaded.id) {
			self.outgoing.push(ClientPresenceEvent::Finished(pending.stream_id));
		}
	}

	fn cancel(&mut self, id: NetworkRequestId) {
		if let Some(pending) = self.pending.remove(&id) {
			self.cancellations.push_back(PresenceCancel { id });
			self.outgoing.push(ClientPresenceEvent::Finished(pending.stream_id));
		}
	}
}

pub(super) fn flush_requests(
	source: Res<ClientChunkSource>,
	mut senders: Query<(&mut EventSender<PresenceRequest>, &mut EventSender<PresenceCancel>), With<Client>>,
) {
	let Ok((mut request_sender, mut cancel_sender)) = senders.single_mut() else { return };
	let mut presence = source.state.presence.lock().unwrap();
	presence.drain_cancelled();
	while let Some(request) = presence.requests.pop_front() {
		request_sender.trigger::<crate::chunks::ClientToServerChannel>(request);
	}
	while let Some(cancel) = presence.cancellations.pop_front() {
		cancel_sender.trigger::<crate::chunks::ClientToServerChannel>(cancel);
	}
}

pub(super) fn receive_load(trigger: On<RemoteEvent<PresenceLoad>>, source: Res<ClientChunkSource>) {
	let event = trigger.event();
	source.state.presence.lock().unwrap().receive_load(event.from, event.trigger);
}

pub(super) fn receive_loaded(trigger: On<RemoteEvent<PresenceLoaded>>, source: Res<ClientChunkSource>) {
	source.state.presence.lock().unwrap().receive_loaded(trigger.event().trigger);
}
