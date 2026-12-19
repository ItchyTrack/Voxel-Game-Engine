use std::collections::{HashMap, HashSet, VecDeque};
use std::time::Duration;

use bevy::{log::warn, math::IVec3};
use bile_data::streaming::api as streaming_api;
use bile_math::NonZeroRegion;
use tile_data::{VoxelRegionResult, chunk_region};
use voxel_data::{compressed_voxels::CompressedVoxels, voxels::Voxels};
use voxel_sources::VoxelRequest;
use voxel_tasks::CancellationToken;

use super::super::{
	VoxelLoadCancel,
	VoxelLoadManifest,
	VoxelLoadPayload,
	VoxelLoadRequest,
	VoxelLoadRetry,
	VoxelPayloadIndex,
	VoxelPayloadMetadata,
	VoxelRequestKey,
};
use crate::chunks::request_id::{NetworkRequestId, NetworkRequestIdAllocator};

const RETRY_INTERVAL: Duration = Duration::from_millis(500);

#[derive(Clone, Debug)]
enum PendingPayloads {
	AwaitingManifest {
		payloads: HashMap<VoxelPayloadIndex, CompressedVoxels>,
	},
	Receiving {
		metadata: Box<[VoxelPayloadMetadata]>,
		received: Vec<bool>,
		next_retry_at: Duration,
	},
}

pub(crate) enum ClientVoxelEvent {
	Voxels(streaming_api::StreamId, VoxelRegionResult),
	Finished(streaming_api::StreamId),
}

struct PendingVoxels {
	stream_id: streaming_api::StreamId,
	key: VoxelRequestKey,
	cancellation: CancellationToken,
	excluded_chunks: HashSet<IVec3>,
	payloads: PendingPayloads,
}

#[derive(Default)]
pub(crate) struct ClientLoadRegistry {
	ids: NetworkRequestIdAllocator,
	pending: HashMap<NetworkRequestId, PendingVoxels>,
	// Loaded requests stay on the server until they are cancelled here, the server passes their edits on
	loaded: HashMap<NetworkRequestId, CancellationToken>,
	requests: VecDeque<VoxelLoadRequest>,
	cancellations: VecDeque<VoxelLoadCancel>,
	retries: VecDeque<VoxelLoadRetry>,
	outgoing: Vec<ClientVoxelEvent>,
}

fn filter_excluded_chunks(
	excluded_chunks: &HashSet<IVec3>,
	region: NonZeroRegion,
	lod: u8,
	mut voxels: Voxels,
) -> Option<Voxels> {
	if excluded_chunks.is_empty() {
		return (!voxels.is_empty()).then_some(voxels);
	}
	let step = 1i32.checked_shl(lod as u32)?;
	let max_grid = IVec3::new(
		region.size().x.div_ceil(step as u32) as i32,
		region.size().y.div_ceil(step as u32) as i32,
		region.size().z.div_ceil(step as u32) as i32,
	);
	for &chunk in excluded_chunks {
		let Some(overlap) = region.intersection(chunk_region(chunk)) else { continue };
		let lo = (overlap.min() - region.min()).div_euclid(IVec3::splat(step)).max(IVec3::ZERO);
		let hi = (overlap.end() - region.min() + IVec3::splat(step - 1)).div_euclid(IVec3::splat(step)).min(max_grid);
		if let Some(clear_region) = NonZeroRegion::from_min_end(lo, hi) {
			voxels.remove_area(clear_region.min().as_uvec3(), clear_region.size());
			if voxels.is_empty() {
				return None;
			}
		}
	}
	(!voxels.is_empty()).then_some(voxels)
}

impl ClientLoadRegistry {
	pub(crate) fn request_voxels(
		&mut self,
		stream_id: streaming_api::StreamId,
		cancellation: CancellationToken,
		request: VoxelRequest,
		excluded_chunks: HashSet<IVec3>,
	) {
		let id = self.ids.allocate();
		let key = VoxelRequestKey { grid: request.grid, region: request.area, lod: request.lod, voxel_type: request.voxel_type };
		self.pending.insert(id, PendingVoxels {
			stream_id,
			key,
			cancellation,
			excluded_chunks,
			payloads: PendingPayloads::AwaitingManifest { payloads: HashMap::new() },
		});
		self.requests.push_back(VoxelLoadRequest { id, key });
	}

	pub(crate) fn take_events(&mut self) -> Vec<ClientVoxelEvent> {
		std::mem::take(&mut self.outgoing)
	}

	pub(crate) fn drain_cancelled(&mut self) {
		let cancelled: Vec<_> = self.pending.iter()
			.filter_map(|(&id, pending)| pending.cancellation.is_cancelled().then_some(id))
			.collect();
		for id in cancelled {
			self.cancel(id);
		}
		let unloaded: Vec<_> = self.loaded.iter()
			.filter_map(|(&id, cancellation)| cancellation.is_cancelled().then_some(id))
			.collect();
		for id in unloaded {
			self.loaded.remove(&id);
			self.cancellations.push_back(VoxelLoadCancel { id });
		}
	}

	pub(crate) fn queue_due_retries(&mut self, now: Duration) {
		for (&id, pending) in &mut self.pending {
			let PendingPayloads::Receiving { received, next_retry_at, .. } = &mut pending.payloads else { continue };
			if now < *next_retry_at { continue; }
			let missing = received.iter().enumerate()
				.filter(|(_index, received)| !*received)
				.map(|(index, _received)| VoxelPayloadIndex(u32::try_from(index).expect("manifest payload index exceeded protocol range")))
				.collect::<Vec<_>>();
			if !missing.is_empty() {
				self.retries.push_back(VoxelLoadRetry { id, missing: missing.into_boxed_slice() });
			}
			*next_retry_at = now + RETRY_INTERVAL;
		}
	}

	pub(crate) fn receive_payload(
		&mut self,
				from: &impl std::fmt::Debug,
		payload: &VoxelLoadPayload,
	) {
		let Some(pending) = self.pending.get_mut(&payload.id) else { return };
		if pending.cancellation.is_cancelled() {
			self.cancel(payload.id);
			return;
		}
		if let PendingPayloads::AwaitingManifest { payloads } = &mut pending.payloads {
			payloads.entry(payload.index).or_insert_with(|| payload.voxels.clone());
			return;
		}
		if self.process_payload(from, payload.id, payload.index, &payload.voxels) {
			self.finish(payload.id);
		}
	}

	pub(crate) fn receive_manifest(
		&mut self,
				from: &impl std::fmt::Debug,
		manifest: &VoxelLoadManifest,
		now: Duration,
	) {
		let Some(pending) = self.pending.get_mut(&manifest.id) else { return };
		if pending.cancellation.is_cancelled() {
			self.cancel(manifest.id);
			return;
		}
		if manifest.payloads.len() > u32::MAX as usize
			|| manifest.payloads.iter().any(|metadata| {
				!pending.key.region.contains_region(metadata.region) || metadata.lod > pending.key.lod
			})
		{
			warn!(id=?manifest.id, ?from, "ignoring invalid remote voxel manifest");
			return;
		}
		let early_payloads = match std::mem::replace(
			&mut pending.payloads,
			PendingPayloads::Receiving {
				metadata: manifest.payloads.clone(),
				received: vec![false; manifest.payloads.len()],
				next_retry_at: now + RETRY_INTERVAL,
			},
		) {
			PendingPayloads::AwaitingManifest { payloads } => payloads,
			PendingPayloads::Receiving { .. } => {
				warn!(id=?manifest.id, ?from, "ignoring duplicate remote voxel manifest");
				return;
			}
		};

		for (index, voxels) in early_payloads {
			self.process_payload(from, manifest.id, index, &voxels);
		}
		if self.pending.get(&manifest.id).is_some_and(|pending| {
			matches!(&pending.payloads, PendingPayloads::Receiving { received, .. } if received.iter().all(|received| *received))
		}) {
			self.finish(manifest.id);
		}
	}

	pub(crate) fn pop_request(&mut self) -> Option<VoxelLoadRequest> { self.requests.pop_front() }
	pub(crate) fn pop_cancellation(&mut self) -> Option<VoxelLoadCancel> { self.cancellations.pop_front() }
	pub(crate) fn pop_retry(&mut self) -> Option<VoxelLoadRetry> { self.retries.pop_front() }

	fn process_payload(
		&mut self,
				from: &impl std::fmt::Debug,
		id: NetworkRequestId,
		index: VoxelPayloadIndex,
		compressed: &CompressedVoxels,
	) -> bool {
		let Some(pending) = self.pending.get_mut(&id) else { return false };
		let PendingPayloads::Receiving { metadata, received, .. } = &mut pending.payloads else { return false };
		let Ok(index_usize) = usize::try_from(index.0) else { return false };
		let Some((metadata, received_flag)) = metadata.get(index_usize).zip(received.get_mut(index_usize)) else {
			warn!(?id, ?index, ?from, "ignoring remote voxel payload outside its manifest");
			return false;
		};
		if *received_flag { return received.iter().all(|received| *received) }
		if u64::try_from(compressed.len()).ok() != Some(metadata.compressed_bytes) {
			warn!(?id, ?index, expected=metadata.compressed_bytes, actual=compressed.len(), ?from, "ignoring remote voxel payload with a mismatched compressed size");
			return false;
		}
		let voxels = match compressed.decompress() {
			Ok(voxels) => voxels,
			Err(err) => {
				warn!(?id, ?index, grid=?pending.key.grid, region=?metadata.region, lod=metadata.lod, ?from, error=%err, "failed to decompress remote voxel payload");
				return false;
			}
		};
		*received_flag = true;
		let stream_id = pending.stream_id;
		let event = filter_excluded_chunks(&pending.excluded_chunks, metadata.region, metadata.lod, voxels)
			.map(|voxels| ClientVoxelEvent::Voxels(stream_id, VoxelRegionResult { area: metadata.region, lod: metadata.lod, voxels }));
		let complete = received.iter().all(|received| *received);
		if let Some(event) = event {
			self.outgoing.push(event);
		}
		complete
	}

	fn finish(&mut self, id: NetworkRequestId) {
		let Some(pending) = self.pending.remove(&id) else { return };
		self.retries.retain(|retry| retry.id != id);
		self.loaded.insert(id, pending.cancellation);
		self.outgoing.push(ClientVoxelEvent::Finished(pending.stream_id));
	}

	fn cancel(&mut self, id: NetworkRequestId) {
		if let Some(pending) = self.pending.remove(&id) {
			self.retries.retain(|retry| retry.id != id);
			self.cancellations.push_back(VoxelLoadCancel { id });
			self.outgoing.push(ClientVoxelEvent::Finished(pending.stream_id));
		}
	}
}
