use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	DirtyState, Request, StateTick,
	cancel_range::in_cancel_range,
	streaming::{api::StreamId, gather},
};
use bile_math::NonZeroRegion;
use bile_tiles::TileIndex;
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use voxel_data::grid::GridId;
use voxel_tasks::CancellationToken;

use crate::{
	PresenceSink, SourceId, SourceRequest, VoxelData, VoxelOwnership, VoxelPresence, VoxelRequest, VoxelSink,
	VoxelSource, VoxelSourceChanged, source::SourceMessage,
};

struct VoxelStream {
	request: VoxelRequest,
	allowed_tick: DirtyState,
	cancellation: CancellationToken,
	// Older than up to date when the voxels changed after the request
	dirty_state: DirtyState,
	finished: bool,
}

/// The Bile node of a [`VoxelSource`]. It produces the source's part of [`VoxelData`] and [`VoxelPresence`].
#[derive(Component)]
pub struct VoxelSourceNode<S: VoxelSource> {
	id: SourceId,
	source: S,
	ownership: VoxelOwnership,
	sender: Sender<SourceMessage>,
	receiver: Receiver<SourceMessage>,
	streams: FxHashMap<StreamId, VoxelStream>,
	by_params: FxHashMap<VoxelRequest, FxHashSet<StreamId>>,
	// Every request the source was asked for and that was not cancelled, finished or not
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	presence: FxHashMap<StreamId, (GridId, DirtyState)>,
}

impl<S: VoxelSource> VoxelSourceNode<S> {
	pub(crate) fn new(id: SourceId, source: S, ownership: VoxelOwnership) -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			id,
			source,
			ownership,
			sender,
			receiver,
			streams: FxHashMap::default(),
			by_params: FxHashMap::default(),
			requests: FxHashMap::default(),
			presence: FxHashMap::default(),
		}
	}

	pub fn id(&self) -> SourceId { self.id }

	pub fn source(&self) -> &S { &self.source }

	pub fn source_mut(&mut self) -> &mut S { &mut self.source }

	/// The requests the source was asked for that overlap the region and were not cancelled.
	pub fn requests_overlapping(&self, grid: GridId, region: NonZeroRegion) -> Vec<VoxelRequest> {
		let mut requests = Vec::new();
		if let Some(index) = self.requests.get(&grid) {
			index.for_each_overlapping(region, |request| requests.push(request));
		}
		requests
	}

	/// The streams that are still running for the region pass data that is older than `tick`.
	fn dirty_running(&mut self, grid: GridId, region: NonZeroRegion, tick: u64) {
		for request in self.requests_overlapping(grid, region) {
			for stream in self.by_params.get(&request).into_iter().flatten() {
				let Some(stream) = self.streams.get_mut(stream) else { continue };
				if stream.finished { continue; }
				stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
			}
		}
	}

	fn remove_stream(&mut self, stream_id: StreamId) {
		let Some(stream) = self.streams.remove(&stream_id) else { return };
		stream.cancellation.cancel();
		let Some(streams) = self.by_params.get_mut(&stream.request) else { return };
		streams.remove(&stream_id);
		if !streams.is_empty() { return; }
		self.by_params.remove(&stream.request);
		if let Some(index) = self.requests.get_mut(&stream.request.grid) {
			index.remove(stream.request);
			if index.is_empty() { self.requests.remove(&stream.request.grid); }
		}
	}
}

impl<S: VoxelSource> gather::ProducingNodeAPI<VoxelData> for VoxelSourceNode<S> {
	fn cost(&self, request: &Request<VoxelData>) -> Option<f32> {
		self.source.serves(request.params.grid).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelData>) {
		let params = request.params;
		let cancellation = CancellationToken::new();
		self.streams.insert(stream_id, VoxelStream {
			request: params,
			allowed_tick: request.allowed_tick,
			cancellation: cancellation.clone(),
			dirty_state: DirtyState::UpToDate,
			finished: false,
		});
		self.by_params.entry(params).or_default().insert(stream_id);
		self.requests.entry(params.grid).or_default().insert(params);

		// The ownership of this moment decides what the source passes
		let owned_chunks = self.ownership.owned_chunks(self.id, S::OWNS_BY_DEFAULT, params.grid, params.area);
		// Dropping the sink finishes the stream, so a source that owns nothing finishes right away
		let sink = VoxelSink::new(stream_id, self.sender.clone());
		if owned_chunks.is_empty() { return; }
		self.source.request_voxels(SourceRequest { request: params, owned_chunks, cancellation }, sink);
	}

	fn cancel(&mut self, params: &VoxelRequest, latest: DirtyState, oldest: Option<u64>) {
		let cancelled: Vec<_> = self.by_params.get(params).into_iter().flatten()
			.filter(|stream| self.streams.get(stream).is_some_and(|stream| in_cancel_range(stream.allowed_tick, latest, oldest)))
			.copied()
			.collect();
		for stream in cancelled {
			self.remove_stream(stream);
		}
	}
}

impl<S: VoxelSource> gather::ProducingNodeAPI<VoxelPresence> for VoxelSourceNode<S> {
	fn cost(&self, request: &Request<VoxelPresence>) -> Option<f32> {
		self.source.serves(request.params).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelPresence>) {
		self.presence.insert(stream_id, (request.params, request.allowed_tick));
		self.source.request_presence(request.params, PresenceSink::new(stream_id, self.sender.clone()));
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.presence.retain(|_, (stream_grid, allowed_tick)| *stream_grid != *grid || !in_cancel_range(*allowed_tick, latest, oldest));
	}
}

/// Passes what the source streamed on to Bile.
pub(crate) fn pass_source_data<S: VoxelSource>(
	node: Single<(Entity, &mut VoxelSourceNode<S>)>,
	mut changes: MessageReader<VoxelSourceChanged>,
	state_tick: Res<StateTick>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut presence: gather::DataPasser<VoxelPresence>,
) {
	let (entity, node) = node.into_inner();
	let node = node.into_inner();
	for change in changes.read() {
		let affected = match change.source {
			Some(source) => source == node.id,
			None => S::OWNS_BY_DEFAULT,
		};
		if affected {
			node.dirty_running(change.grid, change.region, state_tick.current_tick());
		}
	}

	for message in node.receiver.clone().try_iter() {
		match message {
			SourceMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxels.push(entity, stream_id, &stream.request, stream.dirty_state, Arc::new(result));
			}
			SourceMessage::VoxelsFinished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxels.finish(entity, stream_id, &stream.request);
			}
			SourceMessage::Presence(stream_id, region) => {
				let Some(&(grid, _)) = node.presence.get(&stream_id) else { continue };
				presence.push(entity, stream_id, &grid, DirtyState::UpToDate, region);
			}
			SourceMessage::PresenceFinished(stream_id) => {
				let Some((grid, _)) = node.presence.remove(&stream_id) else { continue };
				presence.finish(entity, stream_id, &grid);
			}
		}
	}
}
