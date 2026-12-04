use bevy::prelude::*;
use bevy::time::Real;
use lightyear::prelude::{Client, EventSender, RemoteEvent};

mod registry;

pub(crate) use registry::{ClientLoadRegistry, ClientVoxelEvent};

use super::{
	VoxelLoadCancel,
	VoxelLoadManifest,
	VoxelLoadPayload,
	VoxelLoadRequest,
	VoxelLoadRetry,
};
use crate::chunks::client_source::ClientChunkSource;

pub(super) fn flush_messages(
	time: Res<Time<Real>>,
	source: Res<ClientChunkSource>,
	mut senders: Query<(
		&mut EventSender<VoxelLoadRequest>,
		&mut EventSender<VoxelLoadCancel>,
		&mut EventSender<VoxelLoadRetry>,
	), With<Client>>,
) {
	let Ok((mut request_sender, mut cancel_sender, mut retry_sender)) = senders.single_mut() else { return };
	let mut loads = source.state.loads.lock().unwrap();
	loads.drain_cancelled();
	loads.queue_due_retries(time.elapsed());
	while let Some(request) = loads.pop_request() {
		request_sender.trigger::<crate::chunks::ClientToServerChannel>(request);
	}
	while let Some(cancel) = loads.pop_cancellation() {
		cancel_sender.trigger::<crate::chunks::ClientToServerChannel>(cancel);
	}
	while let Some(retry) = loads.pop_retry() {
		retry_sender.trigger::<crate::chunks::ClientToServerChannel>(retry);
	}
}

pub(super) fn receive_payload(
	trigger: On<RemoteEvent<VoxelLoadPayload>>,
	source: Res<ClientChunkSource>,
) {
	let event = trigger.event();
	source.state.loads.lock().unwrap().receive_payload(&event.from, &event.trigger);
}

pub(super) fn receive_manifest(
	trigger: On<RemoteEvent<VoxelLoadManifest>>,
	time: Res<Time<Real>>,
	source: Res<ClientChunkSource>,
) {
	let event = trigger.event();
	source.state.loads.lock().unwrap().receive_manifest(&event.from, &event.trigger, time.elapsed());
}
