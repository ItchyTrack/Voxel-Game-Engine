use std::collections::{HashMap, VecDeque};

use bevy::log::warn;
use bevy::prelude::*;
use lightyear::prelude::{Client, EventSender, RemoteEvent};
use voxel_data::grid::GridId;
use voxel_sources::PresenceSink;
use voxel_tasks::CancellationToken;

use super::{PresenceCancel, PresenceLoad, PresenceLoaded, PresenceRequest};
use crate::chunks::client_source::ClientChunkSource;
use crate::chunks::request_id::{NetworkRequestId, NetworkRequestIdAllocator};

struct PendingPresence {
	sink: PresenceSink,
	grid: GridId,
	cancellation: CancellationToken,
}

#[derive(Default)]
pub(crate) struct ClientPresenceRegistry {
	ids: NetworkRequestIdAllocator,
	pending: HashMap<NetworkRequestId, PendingPresence>,
	requests: VecDeque<PresenceRequest>,
	cancellations: VecDeque<PresenceCancel>,
}

impl ClientPresenceRegistry {
	pub(crate) fn request(
		&mut self,
		sink: PresenceSink,
		cancellation: CancellationToken,
		grid: GridId,
	) {
		let id = self.ids.allocate();
		self.pending.insert(id, PendingPresence { sink, grid, cancellation });
		self.requests.push_back(PresenceRequest { id, grid });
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
		if pending.grid != load.grid {
			warn!(id=?load.id, expected=?pending.grid, actual=?load.grid, ?from, "ignoring mismatched remote presence payload");
			return;
		}
		pending.sink.region(load.region);
	}

	// Dropping the sink finishes the stream
	fn receive_loaded(&mut self, loaded: PresenceLoaded) {
		let Some(pending) = self.pending.get(&loaded.id) else { return };
		if pending.cancellation.is_cancelled() {
			self.cancel(loaded.id);
			return;
		}
		self.pending.remove(&loaded.id);
	}

	fn cancel(&mut self, id: NetworkRequestId) {
		if self.pending.remove(&id).is_some() {
			self.cancellations.push_back(PresenceCancel { id });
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
