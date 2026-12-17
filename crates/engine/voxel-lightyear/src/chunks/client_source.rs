use std::collections::HashSet;
use std::sync::{Arc, Mutex};

use bevy::prelude::*;
use bile_data::{
	DirtyState, Request,
	cancel_range::in_cancel_range,
	simple::{
		self,
		api::{CancelArgs as SimpleCancelArgs, SimpleFulfillerAPI, StoragePassDataArgs},
		ownership::api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI},
	},
	streaming::{api::{CancelArgs as StreamCancelArgs, StreamId, StreamRequestArgs}, gather::{self, GatherFinishArgs, GatherPushArgs}},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::TileIndex;
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
use tile_data::{chunk_of, chunk_origin, chunk_region};
use voxel_data::{grid::GridId, voxels::Voxels};
use voxel_sources::{ChunkData, VoxelData, VoxelRequest, chunk_ownership_tick};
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

struct ClientChunkStream {
	grid: GridId,
	chunk: IVec3,
	allowed_ticks: Vec<DirtyState>,
	cancellation: CancellationToken,
	voxels: Option<Voxels>,
}

#[derive(Component)]
pub(super) struct ClientChunkSourceNode {
	given_chunks: FxHashMap<GridId, FxHashSet<IVec3>>,
	state: Arc<ClientChunkSourceState>,
	streams: FxHashMap<StreamId, ClientVoxelStream>,
	by_params: FxHashMap<VoxelRequest, FxHashSet<StreamId>>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<(StreamId, VoxelRequest)>,
	next_chunk_stream_id: u64,
	chunk_streams: FxHashMap<StreamId, ClientChunkStream>,
	chunk_streams_by_params: FxHashMap<(GridId, IVec3), StreamId>,
	immediate_chunk_passes: Vec<((GridId, IVec3), Option<Arc<Voxels>>)>,
	pending_bounds: Vec<(StreamId, SceneNodeId, DirtyState)>,
	bounds_streams: FxHashMap<StreamId, (SceneNodeId, DirtyState, CancellationToken)>,
}

impl ClientChunkSourceNode {
	pub(super) fn new(source: &ClientChunkSource) -> Self {
		Self {
			given_chunks: FxHashMap::default(),
			state: source.state.clone(),
			streams: FxHashMap::default(),
			by_params: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			next_chunk_stream_id: 1 << 63,
			chunk_streams: FxHashMap::default(),
			chunk_streams_by_params: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			pending_bounds: Vec::new(),
			bounds_streams: FxHashMap::default(),
		}
	}

	fn serves(&self, grid: GridId) -> bool {
		self.state.remote_grids.lock().unwrap().contains(&grid)
	}

	fn mark_in_flight_dirty(&mut self, grid: GridId, region: NonZeroRegion, tick: u64) {
		let Some(index) = self.requests.get(&grid) else { return };
		let mut overlapping = Vec::new();
		index.for_each_overlapping(region, |request| overlapping.push(request));
		for request in overlapping {
			for stream_id in self.by_params.get(&request).into_iter().flatten() {
				if let Some(stream) = self.streams.get_mut(stream_id)
					&& !stream.finished
				{
					stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
				}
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
	fn request(&mut self, requests: &[StreamRequestArgs<VoxelData>]) {
		for req in requests {
			let stream_id = req.stream_id;
			let request = &req.request;
			let params = request.params;
			if !self.serves(params.grid) {
				self.immediate_finishes.push((stream_id, params));
				continue;
			}
			self.by_params.entry(params).or_default().insert(stream_id);
			self.requests.entry(params.grid).or_default().insert(params);

			let excluded_chunks: HashSet<_> = self.given_chunks.get(&params.grid)
				.into_iter()
				.flatten()
				.copied()
				.filter(|&chunk| params.area.intersects(chunk_region(chunk)))
				.collect();
			let chunk_span = chunk_of(params.area.max()) - chunk_of(params.area.min()) + IVec3::ONE;
			let all_excluded = excluded_chunks.len() as i128
				== i128::from(chunk_span.x) * i128::from(chunk_span.y) * i128::from(chunk_span.z);
			if all_excluded {
				self.streams.insert(stream_id, ClientVoxelStream {
					request: params,
					allowed_tick: request.allowed_tick,
					cancellation: None,
					dirty_state: DirtyState::UpToDate,
					finished: false,
				});
				self.immediate_finishes.push((stream_id, params));
				continue;
			}

			let cancellation = CancellationToken::new();
			self.streams.insert(stream_id, ClientVoxelStream {
				request: params,
				allowed_tick: request.allowed_tick,
				cancellation: Some(cancellation.clone()),
				dirty_state: DirtyState::UpToDate,
				finished: false,
			});
			self.state.loads.lock().unwrap().request_voxels(stream_id, cancellation, params, excluded_chunks);
		}
	}

	fn cancel(&mut self, cancels: &[StreamCancelArgs<'_, VoxelData>]) {
		for &StreamCancelArgs { params, latest, oldest } in cancels {
			let cancelled: Vec<_> = self.by_params.get(params).into_iter().flatten()
				.filter(|stream| self.streams.get(stream).is_some_and(|stream| in_cancel_range(stream.allowed_tick, latest, oldest)))
				.copied()
				.collect();
			for stream in cancelled {
				self.remove_stream(stream);
			}
		}
	}
}

impl SimpleFulfillerAPI<ChunkData> for ClientChunkSourceNode {
	fn cost(&self, requests: &[Request<ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let (grid, chunk) = request.params;
			(self.serves(grid) && self.given_chunks.get(&grid).is_none_or(|chunks| !chunks.contains(&chunk))).then_some(1.0)
		}).collect()
	}

	fn request(&mut self, requests: &mut [Option<Request<ChunkData>>]) {
		for request in requests {
			let Some(request) = request.take() else { continue };
			let (grid, chunk) = request.params;
			if !self.serves(grid) {
				self.immediate_chunk_passes.push(((grid, chunk), None));
				continue;
			}
			if let Some(&stream_id) = self.chunk_streams_by_params.get(&(grid, chunk))
				&& let Some(stream) = self.chunk_streams.get_mut(&stream_id)
			{
				stream.allowed_ticks.push(request.allowed_tick);
				continue;
			}
			let stream_id = StreamId(self.next_chunk_stream_id);
			self.next_chunk_stream_id += 1;
			let cancellation = CancellationToken::new();
			self.chunk_streams.insert(stream_id, ClientChunkStream {
				grid,
				chunk,
				allowed_ticks: vec![request.allowed_tick],
				cancellation: cancellation.clone(),
				voxels: None,
			});
			self.chunk_streams_by_params.insert((grid, chunk), stream_id);
			let voxel_request = VoxelRequest { grid, area: chunk_region(chunk), lod: 0, voxel_type: None };
			self.state.loads.lock().unwrap().request_voxels(stream_id, cancellation, voxel_request, HashSet::new());
		}
	}

	fn cancel(&mut self, cancels: &[SimpleCancelArgs<'_, ChunkData>]) {
		for &SimpleCancelArgs { params, latest, oldest } in cancels {
			let Some(&stream_id) = self.chunk_streams_by_params.get(params) else { continue };
			let Some(stream) = self.chunk_streams.get_mut(&stream_id) else { continue };
			stream.allowed_ticks.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
			if stream.allowed_ticks.is_empty() {
				let stream = self.chunk_streams.remove(&stream_id).expect("It was just found");
				self.chunk_streams_by_params.remove(params);
				stream.cancellation.cancel();
			}
		}
	}
}

impl OwnershipFulfillerAPI<ChunkData> for ClientChunkSourceNode {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		for &&(grid, chunk) in params {
			if self.given_chunks.entry(grid).or_default().insert(chunk) {
				self.mark_in_flight_dirty(grid, chunk_region(chunk), tick);
			}
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &mut [Option<GainOwnershipArgs<ChunkData>>]) {}
}

impl gather::ProducingNodeAPI<NodeBoundsParts> for ClientChunkSourceNode {
	fn request(&mut self, requests: &[StreamRequestArgs<NodeBoundsParts>]) {
		for req in requests {
			self.pending_bounds.push((req.stream_id, req.request.params, req.request.allowed_tick));
		}
	}

	fn cancel(&mut self, cancels: &[StreamCancelArgs<'_, NodeBoundsParts>]) {
		for &StreamCancelArgs { params: id, latest, oldest } in cancels {
			self.pending_bounds.retain(|&(_, pending_id, allowed_tick)| pending_id != *id || !in_cancel_range(allowed_tick, latest, oldest));
			let cancelled: Vec<_> = self.bounds_streams.iter()
				.filter(|(_, (stream_node, allowed_tick, _))| *stream_node == *id && in_cancel_range(*allowed_tick, latest, oldest))
				.map(|(&stream_id, _)| stream_id)
				.collect();
			for stream_id in cancelled {
				if let Some((_, _, cancellation)) = self.bounds_streams.remove(&stream_id) {
					cancellation.cancel();
				}
			}
		}
	}
}

pub(super) fn pass_client_data(
	node: Single<(Entity, &mut ClientChunkSourceNode)>,
	scene_nodes: Res<SceneNodeIndex>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut chunks: simple::api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	for (stream_id, params) in std::mem::take(&mut node.immediate_finishes) {
		if let Some(stream) = node.streams.get_mut(&stream_id) {
			if stream.finished { continue; }
			stream.finished = true;
		}
		voxels.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &params }]);
	}
	for (stream_id, node_id, allowed_tick) in std::mem::take(&mut node.pending_bounds) {
		if !scene_nodes.entity(node_id).is_some_and(|grid| node.serves(grid)) {
			bounds.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &node_id }]);
			continue;
		}
		let cancellation = CancellationToken::new();
		node.bounds_streams.insert(stream_id, (node_id, allowed_tick, cancellation.clone()));
		node.state.presence.lock().unwrap().request(stream_id, cancellation, node_id);
	}
	for (params, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		chunks.pass_data(&mut [Some(StoragePassDataArgs { fulfiller: entity, params: &params, dirty_state: DirtyState::UpToDate, data })]);
	}

	let voxel_events = node.state.loads.lock().unwrap().take_events();
	for event in voxel_events {
		match event {
			ClientVoxelEvent::Voxels(stream_id, result) => {
				if let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) {
					voxels.push(&mut [Some(GatherPushArgs { source_entity: entity, stream_id, params: &stream.request, dirty_state: stream.dirty_state, data: Arc::new(result) })]);
				} else if let Some(chunk_stream) = node.chunk_streams.get_mut(&stream_id) {
					let offset = result.area.min() - chunk_origin(chunk_stream.chunk);
					chunk_stream.voxels
						.get_or_insert_with(|| Voxels::new_with_type(result.voxels.voxel_type_info()))
						.merge_from(&result.voxels, offset);
				}
			}
			ClientVoxelEvent::Finished(stream_id) => {
				if let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) {
					stream.finished = true;
					voxels.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &stream.request }]);
				} else if let Some(chunk_stream) = node.chunk_streams.remove(&stream_id) {
					node.chunk_streams_by_params.remove(&(chunk_stream.grid, chunk_stream.chunk));
					let params = (chunk_stream.grid, chunk_stream.chunk);
					chunks.pass_data(&mut [Some(StoragePassDataArgs {
						fulfiller: entity,
						params: &params,
						dirty_state: DirtyState::UpToDate,
						data: chunk_stream.voxels.map(Arc::new),
					})]);
				}
			}
		}
	}

	let presence_events = node.state.presence.lock().unwrap().take_events();
	for event in presence_events {
		match event {
			ClientPresenceEvent::Region(stream_id, region) => {
				let Some(&(node_id, _, _)) = node.bounds_streams.get(&stream_id) else { continue };
				bounds.push(&mut [Some(GatherPushArgs { source_entity: entity, stream_id, params: &node_id, dirty_state: DirtyState::UpToDate, data: region })]);
			}
			ClientPresenceEvent::Finished(stream_id) => {
				let Some((node_id, _, _)) = node.bounds_streams.remove(&stream_id) else { continue };
				bounds.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &node_id }]);
			}
		}
	}
}

/// Right away, requests for the grid can be made from any schedule.
pub(super) fn register_remote_voxel_grid(add: On<Add<ReplicateVoxels>>, source: Res<ClientChunkSource>) {
	source.state.remote_grids.lock().unwrap().insert(add.entity);
}
