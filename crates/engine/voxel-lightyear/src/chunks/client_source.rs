use std::collections::HashSet;
use std::sync::{Arc, Mutex};

use bevy::prelude::*;
use bile_data::{
	DirtyState, Request,
	cancel_range::in_cancel_range,
	streaming::{api::StreamId, gather},
};
use bile_math::NonZeroRegion;
use bile_tiles::TileIndex;
use rustc_hash::{FxHashMap, FxHashSet};
use voxel_data::grid::GridId;
use voxel_sources::{SourceId, VoxelData, VoxelOwnership, VoxelPresence, VoxelRequest, VoxelSourceChanged};
use voxel_tasks::CancellationToken;

use super::presence::{ClientPresenceEvent, ClientPresenceRegistry};
use super::voxel_load::{ClientLoadRegistry, ClientVoxelEvent};
use crate::ReplicateVoxels;

#[derive(Default)]
pub(super) struct ClientChunkSourceState {
	pub presence: Mutex<ClientPresenceRegistry>,
	pub loads: Mutex<ClientLoadRegistry>,
	pub remote_grids: Mutex<HashSet<GridId>>,
}

/// Loads the voxels of replicated grids from the server. The node and the resource share the state.
#[derive(Clone, Default, Resource)]
pub struct ClientChunkSource {
	pub(super) state: Arc<ClientChunkSourceState>,
}

struct ClientVoxelStream {
	request: VoxelRequest,
	allowed_tick: DirtyState,
	cancellation: Option<CancellationToken>,
	dirty_state: DirtyState,
	finished: bool,
}

#[derive(Component)]
pub(super) struct ClientChunkSourceNode {
	id: SourceId,
	ownership: VoxelOwnership,
	state: Arc<ClientChunkSourceState>,
	streams: FxHashMap<StreamId, ClientVoxelStream>,
	by_params: FxHashMap<VoxelRequest, FxHashSet<StreamId>>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<(StreamId, VoxelRequest)>,
	presence: FxHashMap<StreamId, (GridId, DirtyState)>,
}

impl ClientChunkSourceNode {
	pub(super) fn new(id: SourceId, ownership: VoxelOwnership, source: &ClientChunkSource) -> Self {
		Self {
			id,
			ownership,
			state: source.state.clone(),
			streams: FxHashMap::default(),
			by_params: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			presence: FxHashMap::default(),
		}
	}

	fn serves(&self, grid: GridId) -> bool {
		self.state.remote_grids.lock().unwrap().contains(&grid)
	}

	fn dirty_region(&mut self, grid: GridId, region: NonZeroRegion, tick: u64, voxels: &mut gather::DataDirtier<VoxelData>) {
		let mut overlapping = Vec::new();
		if let Some(index) = self.requests.get(&grid) {
			index.for_each_overlapping(region, |request| overlapping.push(request));
		}
		for request in overlapping {
			let mut dirtied_finished = false;
			for stream_id in self.by_params.get(&request).into_iter().flatten() {
				if let Some(stream) = self.streams.get_mut(stream_id) {
					if stream.finished {
						dirtied_finished = true;
					} else {
						stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
					}
				}
			}
			if dirtied_finished {
				voxels.mark_dirty(&request, tick, None);
			}
		}
	}

	fn remove_stream(&mut self, stream_id: StreamId) {
		let Some(stream) = self.streams.remove(&stream_id) else { return };
		if let Some(cancellation) = stream.cancellation {
			cancellation.cancel();
		}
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

impl gather::ProducingNodeAPI<VoxelData> for ClientChunkSourceNode {
	fn cost(&self, request: &Request<VoxelData>) -> Option<f32> {
		self.serves(request.params.grid).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelData>) {
		let params = request.params;
		self.by_params.entry(params).or_default().insert(stream_id);
		self.requests.entry(params.grid).or_default().insert(params);

		let owned_chunks = self.ownership.owned_chunks(self.id, true, params.grid, params.area);
		if owned_chunks.is_empty() {
			self.streams.insert(stream_id, ClientVoxelStream {
				request: params,
				allowed_tick: request.allowed_tick,
				cancellation: None,
				dirty_state: DirtyState::UpToDate,
				finished: false,
			});
			self.immediate_finishes.push((stream_id, params));
			return;
		}

		let cancellation = CancellationToken::new();
		self.streams.insert(stream_id, ClientVoxelStream {
			request: params,
			allowed_tick: request.allowed_tick,
			cancellation: Some(cancellation.clone()),
			dirty_state: DirtyState::UpToDate,
			finished: false,
		});
		self.state.loads.lock().unwrap().request_voxels(stream_id, cancellation, params, owned_chunks.into_iter().collect());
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

impl gather::ProducingNodeAPI<VoxelPresence> for ClientChunkSourceNode {
	fn cost(&self, request: &Request<VoxelPresence>) -> Option<f32> {
		self.serves(request.params).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelPresence>) {
		self.presence.insert(stream_id, (request.params, request.allowed_tick));
		// The presence is not cancelled on its own, it is done when the server finished it
		self.state.presence.lock().unwrap().request(stream_id, CancellationToken::new(), request.params);
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.presence.retain(|_, (stream_grid, allowed_tick)| *stream_grid != *grid || !in_cancel_range(*allowed_tick, latest, oldest));
	}
}

pub(super) fn dirty_client_source(
	mut node: Single<&mut ClientChunkSourceNode>,
	mut changes: MessageReader<VoxelSourceChanged>,
	mut voxels: gather::DataDirtier<VoxelData>,
) {
	let node = &mut *node;
	let tick = voxels.current_tick();
	for change in changes.read() {
		if change.source.is_none_or(|source| source == node.id) {
			node.dirty_region(change.grid, change.region, tick, &mut voxels);
		}
	}
}

pub(super) fn pass_client_data(
	node: Single<(Entity, &mut ClientChunkSourceNode)>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut presence: gather::DataPasser<VoxelPresence>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	for (stream_id, params) in std::mem::take(&mut node.immediate_finishes) {
		let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
		stream.finished = true;
		voxels.finish(entity, stream_id, &params);
	}

	let voxel_events = node.state.loads.lock().unwrap().take_events();
	for event in voxel_events {
		match event {
			ClientVoxelEvent::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxels.push(entity, stream_id, &stream.request, stream.dirty_state, Arc::new(result));
			}
			ClientVoxelEvent::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxels.finish(entity, stream_id, &stream.request);
			}
		}
	}

	let presence_events = node.state.presence.lock().unwrap().take_events();
	for event in presence_events {
		match event {
			ClientPresenceEvent::Region(stream_id, region) => {
				let Some(&(grid, _)) = node.presence.get(&stream_id) else { continue };
				presence.push(entity, stream_id, &grid, DirtyState::UpToDate, region);
			}
			ClientPresenceEvent::Finished(stream_id) => {
				let Some((grid, _)) = node.presence.remove(&stream_id) else { continue };
				presence.finish(entity, stream_id, &grid);
			}
		}
	}
}

/// Right away, requests for the grid can be made from any schedule.
pub(super) fn register_remote_voxel_grid(add: On<Add<ReplicateVoxels>>, source: Res<ClientChunkSource>) {
	source.state.remote_grids.lock().unwrap().insert(add.entity);
}
