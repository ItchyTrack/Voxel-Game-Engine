use std::collections::HashSet;
use std::sync::{Arc, Mutex};

use bevy::prelude::*;
use bile_data::{
	DirtyState, ParamId,
	cancel_range::in_cancel_range,
	simple::{
		api as simple_api,
		ownership::api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI},
	},
	streaming::{api as streaming_api, gather::{self, GatherFinishArgs, GatherPushArgs}},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::{TileIndex, TileKeySet};
use rustc_hash::FxHashMap;
use smallvec::SmallVec;
use tile_data::{chunk_of, chunk_origin, chunk_region};
use voxel_data::{grid::GridId, voxels::Voxels};
use voxel_sources::{ChunkData, ChunkKey, VoxelData, VoxelRequest, chunk_ownership_tick};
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
	allowed_tick: DirtyState,
	cancellation: Option<CancellationToken>,
	dirty_state: DirtyState,
	finished: bool,
}

struct ChunkActiveState {
	param_id: ParamId,
	waiting: SmallVec<[DirtyState; 2]>,
	delivered: bool,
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
	given_chunks: FxHashMap<GridId, TileKeySet<ChunkKey>>,
	state: Arc<ClientChunkSourceState>,
	streams: FxHashMap<streaming_api::StreamId, ClientVoxelStream>,
	voxel_param_ids: FxHashMap<VoxelRequest, ParamId>,
	voxel_by_param: FxHashMap<ParamId, (VoxelRequest, SmallVec<[streaming_api::StreamId; 1]>)>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<streaming_api::StreamId>,
	next_chunk_stream_id: u64,
	chunk_streams: FxHashMap<streaming_api::StreamId, ClientChunkStream>,
	chunk_streams_by_params: FxHashMap<(GridId, IVec3), streaming_api::StreamId>,
	active_chunks: FxHashMap<(GridId, IVec3), ChunkActiveState>,
	chunk_by_param: FxHashMap<ParamId, (GridId, IVec3)>,
	immediate_chunk_passes: Vec<((GridId, IVec3), Option<Arc<Voxels>>)>,
	pending_bounds: Vec<(streaming_api::StreamId, SceneNodeId, ParamId, DirtyState)>,
	bounds_streams: FxHashMap<streaming_api::StreamId, (SceneNodeId, ParamId, DirtyState, CancellationToken)>,
}

impl ClientChunkSourceNode {
	pub(super) fn new(source: &ClientChunkSource) -> Self {
		Self {
			given_chunks: FxHashMap::default(),
			state: source.state.clone(),
			streams: FxHashMap::default(),
			voxel_param_ids: FxHashMap::default(),
			voxel_by_param: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			next_chunk_stream_id: 1 << 63,
			chunk_streams: FxHashMap::default(),
			chunk_streams_by_params: FxHashMap::default(),
			active_chunks: FxHashMap::default(),
			chunk_by_param: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			pending_bounds: Vec::new(),
			bounds_streams: FxHashMap::default(),
		}
	}

	fn serves(&self, grid: GridId) -> bool {
		self.state.remote_grids.lock().unwrap().contains(&grid)
	}

	fn mark_in_flight_dirty_regions(&mut self, grid: GridId, regions: &[NonZeroRegion], tick: u64) {
		let Self { requests, voxel_param_ids, voxel_by_param, streams, .. } = self;
		let Some(index) = requests.get(&grid) else { return };
		index.for_each_overlapping_any(regions, |request| {
			if let Some(&param_id) = voxel_param_ids.get(&request)
				&& let Some((_, stream_list)) = voxel_by_param.get(&param_id)
			{
				for stream_id in stream_list {
					if let Some(stream) = streams.get_mut(stream_id)
						&& !stream.finished
					{
						stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
					}
				}
			}
		});
	}
}

impl gather::ProducingNodeAPI<VoxelData> for ClientChunkSourceNode {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<VoxelData>]) {
		let mut added_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for req in requests {
			let stream_id = req.stream_id;
			let param_id = req.param_id;
			let params = req.params;
			if !self.serves(params.grid) {
				self.immediate_finishes.push(stream_id);
				continue;
			}
			self.voxel_param_ids.insert(params, param_id);
			let (_, entry) = self.voxel_by_param.entry(param_id).or_insert_with(|| (params, SmallVec::new()));
			if entry.is_empty() {
				added_requests.push(params);
			}
			entry.push(stream_id);

			let mut excluded_chunks = HashSet::new();
			if let Some(given) = self.given_chunks.get(&params.grid) {
				given.for_each_overlapping(params.area, |ChunkKey(chunk)| {
					excluded_chunks.insert(chunk);
				});
			}
			let chunk_span = chunk_of(params.area.max()) - chunk_of(params.area.min()) + IVec3::ONE;
			let all_excluded = excluded_chunks.len() as i128
				== i128::from(chunk_span.x) * i128::from(chunk_span.y) * i128::from(chunk_span.z);
			if all_excluded {
				self.streams.insert(stream_id, ClientVoxelStream {
					allowed_tick: req.allowed_tick,
					cancellation: None,
					dirty_state: DirtyState::UpToDate,
					finished: false,
				});
				self.immediate_finishes.push(stream_id);
				continue;
			}

			let cancellation = CancellationToken::new();
			self.streams.insert(stream_id, ClientVoxelStream {
				allowed_tick: req.allowed_tick,
				cancellation: Some(cancellation.clone()),
				dirty_state: DirtyState::UpToDate,
				finished: false,
			});
			self.state.loads.lock().unwrap().request_voxels(stream_id, cancellation, params, excluded_chunks);
		}
		if !added_requests.is_empty() {
			added_requests.sort_by_key(|req| req.grid);
			for chunk in added_requests.chunk_by(|a, b| a.grid == b.grid) {
				self.requests.entry(chunk[0].grid).or_default().insert_batch(chunk.iter().copied());
			}
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		let mut removed_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some((_, streams)) = self.voxel_by_param.get_mut(&param_id) else { continue };
			streams.retain(|stream_id| {
				let cancel = self.streams.get(stream_id).is_some_and(|stream| in_cancel_range(stream.allowed_tick, latest, oldest));
				if cancel && let Some(stream) = self.streams.remove(stream_id)
					&& let Some(cancellation) = stream.cancellation
				{
					cancellation.cancel();
				}
				!cancel
			});
			if streams.is_empty() {
				let (params, _) = self.voxel_by_param.remove(&param_id).expect("checked Some");
				self.voxel_param_ids.remove(&params);
				removed_requests.push(params);
			}
		}
		if !removed_requests.is_empty() {
			removed_requests.sort_by_key(|req| req.grid);
			for chunk in removed_requests.chunk_by(|a, b| a.grid == b.grid) {
				let grid = chunk[0].grid;
				if let Some(index) = self.requests.get_mut(&grid) {
					index.remove_batch(chunk.iter().copied());
					if index.is_empty() {
						self.requests.remove(&grid);
					}
				}
			}
		}
	}
}

impl simple_api::SimpleFulfillerAPI<ChunkData> for ClientChunkSourceNode {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let &(grid, chunk) = request.params;
			(self.serves(grid) && self.given_chunks.get(&grid).is_none_or(|chunks| !chunks.contains(ChunkKey(chunk)))).then_some(1.0)
		}).collect()
	}

	fn request(&mut self, requests: &mut [Option<simple_api::RequestArgs<ChunkData>>]) {
		for request in requests {
			let Some(simple_api::RequestArgs { param_id, params: (grid, chunk), allowed_tick }) = request.take() else { continue };
			self.chunk_by_param.insert(param_id, (grid, chunk));
			let active = self.active_chunks.entry((grid, chunk)).or_insert_with(|| ChunkActiveState {
				param_id,
				waiting: SmallVec::new(),
				delivered: false,
			});
			active.param_id = param_id;
			active.waiting.push(allowed_tick);
			if !self.serves(grid) {
				self.immediate_chunk_passes.push(((grid, chunk), None));
				continue;
			}
			if let Some(&stream_id) = self.chunk_streams_by_params.get(&(grid, chunk))
				&& let Some(stream) = self.chunk_streams.get_mut(&stream_id)
			{
				stream.allowed_ticks.push(allowed_tick);
				continue;
			}
			let stream_id = streaming_api::StreamId(self.next_chunk_stream_id);
			self.next_chunk_stream_id += 1;
			let cancellation = CancellationToken::new();
			self.chunk_streams.insert(stream_id, ClientChunkStream {
				grid,
				chunk,
				allowed_ticks: vec![allowed_tick],
				cancellation: cancellation.clone(),
				voxels: None,
			});
			self.chunk_streams_by_params.insert((grid, chunk), stream_id);
			let voxel_request = VoxelRequest { grid, area: chunk_region(chunk), lod: 0, voxel_type: None };
			self.state.loads.lock().unwrap().request_voxels(stream_id, cancellation, voxel_request, HashSet::new());
		}
	}

	fn cancel(&mut self, cancels: &[simple_api::CancelArgs]) {
		for &simple_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&key) = self.chunk_by_param.get(&param_id) else { continue };
			if in_cancel_range(DirtyState::UpToDate, latest, oldest) {
				self.immediate_chunk_passes.retain(|&(pending, _)| pending != key);
			}
			if let Some(&stream_id) = self.chunk_streams_by_params.get(&key)
				&& let Some(stream) = self.chunk_streams.get_mut(&stream_id)
			{
				stream.allowed_ticks.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if stream.allowed_ticks.is_empty() {
					let stream = self.chunk_streams.remove(&stream_id).expect("It was just found");
					self.chunk_streams_by_params.remove(&key);
					stream.cancellation.cancel();
				}
			}
			if let Some(active) = self.active_chunks.get_mut(&key) {
				active.waiting.retain(|&mut allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if latest == DirtyState::UpToDate && oldest.is_none() {
					active.delivered = false;
				}
				if !active.delivered && active.waiting.is_empty() {
					self.active_chunks.remove(&key);
					self.chunk_by_param.remove(&param_id);
				}
			}
		}
	}
}

impl OwnershipFulfillerAPI<ChunkData> for ClientChunkSourceNode {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		let mut by_grid = SmallVec::<[(GridId, ChunkKey); 8]>::new();
		by_grid.extend(params.iter().map(|&&(grid, chunk)| (grid, ChunkKey(chunk))));
		if by_grid.is_empty() { return; }
		by_grid.sort_by_key(|(grid, _)| *grid);

		let mut newly_given = SmallVec::<[ChunkKey; 16]>::new();
		let mut regions = SmallVec::<[NonZeroRegion; 8]>::new();
		for group in by_grid.chunk_by(|a, b| a.0 == b.0) {
			let grid = group[0].0;
			newly_given.clear();
			self.given_chunks.entry(grid).or_default().insert_batch_into(group.iter().map(|&(_, key)| key), &mut newly_given);
			if newly_given.is_empty() { continue; }
			regions.clear();
			regions.extend(newly_given.iter().map(|&ChunkKey(chunk)| chunk_region(chunk)));
			self.mark_in_flight_dirty_regions(grid, &regions, tick);
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &mut [Option<GainOwnershipArgs<ChunkData>>]) {}
}

impl gather::ProducingNodeAPI<NodeBoundsParts> for ClientChunkSourceNode {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<NodeBoundsParts>]) {
		for req in requests {
			self.pending_bounds.push((req.stream_id, req.params, req.param_id, req.allowed_tick));
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			self.pending_bounds.retain(|&(_, _, pending_param_id, allowed_tick)| pending_param_id != param_id || !in_cancel_range(allowed_tick, latest, oldest));
			let cancelled: Vec<_> = self.bounds_streams.iter()
				.filter(|(_, (_, stream_param_id, allowed_tick, _))| *stream_param_id == param_id && in_cancel_range(*allowed_tick, latest, oldest))
				.map(|(&stream_id, _)| stream_id)
				.collect();
			for stream_id in cancelled {
				if let Some((_, _, _, cancellation)) = self.bounds_streams.remove(&stream_id) {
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
	mut chunks: simple_api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	let mut voxel_pushes: SmallVec<[Option<GatherPushArgs<VoxelData>>; 8]> = SmallVec::new();
	let mut voxel_finishes: SmallVec<[GatherFinishArgs; 8]> = SmallVec::new();
	let mut bound_pushes: SmallVec<[Option<GatherPushArgs<NodeBoundsParts>>; 8]> = SmallVec::new();
	let mut bound_finishes: SmallVec<[GatherFinishArgs; 8]> = SmallVec::new();
	let mut chunk_passes: SmallVec<[Option<simple_api::StoragePassDataArgs<ChunkData>>; 8]> = SmallVec::new();

	for stream_id in std::mem::take(&mut node.immediate_finishes) {
		if let Some(stream) = node.streams.get_mut(&stream_id) {
			if stream.finished { continue; }
			stream.finished = true;
		}
		voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
	}
	for (stream_id, node_id, param_id, allowed_tick) in std::mem::take(&mut node.pending_bounds) {
		if !scene_nodes.entity(node_id).is_some_and(|grid| node.serves(grid)) {
			bound_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
			continue;
		}
		let cancellation = CancellationToken::new();
		node.bounds_streams.insert(stream_id, (node_id, param_id, allowed_tick, cancellation.clone()));
		node.state.presence.lock().unwrap().request(stream_id, cancellation, node_id);
	}
	for (params, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		let Some(active) = node.active_chunks.get_mut(&params) else { continue };
		active.delivered = true;
		active.waiting.retain(|&mut w| w > DirtyState::UpToDate);
		chunk_passes.push(Some(simple_api::StoragePassDataArgs {
			fulfiller: entity,
			param_id: active.param_id,
			dirty_state: DirtyState::UpToDate,
			data,
		}));
	}

	let voxel_events = node.state.loads.lock().unwrap().take_events();
	for event in voxel_events {
		match event {
			ClientVoxelEvent::Voxels(stream_id, result) => {
				if node.streams.get(&stream_id).is_some_and(|stream| !stream.finished) {
					let stream = &node.streams[&stream_id];
					voxel_pushes.push(Some(GatherPushArgs {
						source_entity: entity,
						stream_id,
						dirty_state: stream.dirty_state,
						data: Arc::new(result),
					}));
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
					voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
				} else if let Some(chunk_stream) = node.chunk_streams.remove(&stream_id) {
					let key = (chunk_stream.grid, chunk_stream.chunk);
					node.chunk_streams_by_params.remove(&key);
					let Some(active) = node.active_chunks.get_mut(&key) else { continue };
					active.delivered = true;
					active.waiting.retain(|&mut w| w > DirtyState::UpToDate);
					chunk_passes.push(Some(simple_api::StoragePassDataArgs {
						fulfiller: entity,
						param_id: active.param_id,
						dirty_state: DirtyState::UpToDate,
						data: chunk_stream.voxels.map(Arc::new),
					}));
				}
			}
		}
	}

	let presence_events = node.state.presence.lock().unwrap().take_events();
	for event in presence_events {
		match event {
			ClientPresenceEvent::Region(stream_id, region) => {
				if node.bounds_streams.contains_key(&stream_id) {
					bound_pushes.push(Some(GatherPushArgs {
						source_entity: entity,
						stream_id,
						dirty_state: DirtyState::UpToDate,
						data: region,
					}));
				}
			}
			ClientPresenceEvent::Finished(stream_id) => {
				if node.bounds_streams.remove(&stream_id).is_some() {
					bound_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
				}
			}
		}
	}

	if !voxel_pushes.is_empty() {
		voxels.push(&mut voxel_pushes);
	}
	if !voxel_finishes.is_empty() {
		voxels.finish(&voxel_finishes);
	}
	if !bound_pushes.is_empty() {
		bounds.push(&mut bound_pushes);
	}
	if !bound_finishes.is_empty() {
		bounds.finish(&bound_finishes);
	}
	if !chunk_passes.is_empty() {
		chunks.pass_data(&mut chunk_passes);
	}
}

/// Right away, requests for the grid can be made from any schedule.
pub(super) fn register_remote_voxel_grid(add: On<Add<ReplicateVoxels>>, source: Res<ClientChunkSource>) {
	source.state.remote_grids.lock().unwrap().insert(add.entity);
}
