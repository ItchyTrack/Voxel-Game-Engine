use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	DirtyState, Request, cancel_range::in_cancel_range, simple::{
		self,
		api::{CancelArgs as SimpleCancelArgs, DirtyDataArgs as SimpleDirtyDataArgs, SimpleFulfillerAPI, StoragePassDataArgs},
		ownership::api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI},
	}, streaming::{api::{CancelArgs as StreamCancelArgs, DirtyDataArgs as StreamDirtyDataArgs, StreamId, StreamRequestArgs}, gather::{self, GatherFinishArgs, GatherPushArgs}},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBounds, NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::TileIndex;
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
use tile_data::{VoxelRegionResult, chunk_aligned, chunk_region};
use voxel_data::{grid::GridId, voxels::{VoxelTypeInfo, Voxels}};
use voxel_mass::{GridMassParts, MassDelta, MassError, MassPart, MassProperties, VoxelMassReaders};
use voxel_sources::{
	ChunkData, VoxelData, VoxelRequest, chunk_ownership_tick,
	edit::{GridEdit, GridGeneration, VoxelEdit},
};
use voxel_tasks::{AsyncPriorityTaskPool, CancellationToken};

use super::grid_store::{ChunkOwnership, ChunkVersion, GridStore, ServingRequest, chunk_mass};

pub(crate) enum StoreMessage {
	Voxels(StreamId, VoxelRegionResult),
	Finished(StreamId),
	Chunk((GridId, IVec3), u64, Option<Arc<Voxels>>),
}

struct StoreFinishGuard {
	stream_id: StreamId,
	sender: Sender<StoreMessage>,
}

impl Drop for StoreFinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(StoreMessage::Finished(self.stream_id));
	}
}

struct StoreStream {
	request: VoxelRequest,
	allowed_tick: DirtyState,
	cancellation: Option<CancellationToken>,
	dirty_state: DirtyState,
	finished: bool,
}

struct ChunkRequestState {
	id: u64,
	allowed_ticks: Vec<DirtyState>,
	cancellation: CancellationToken,
	dirty_state: DirtyState,
}

struct Acquisition {
	voxel_type: VoxelTypeInfo,
	generation: GridGeneration,
	queued_edits: Vec<(GridGeneration, Arc<dyn GridEdit>, MassError)>,
}

/// Keeps the edited chunks of every grid. It owns the chunks that were transferred to it. A chunk is transferred when
/// it is first edited, with its previous owner's voxels delivered through [`ChunkData`].
#[derive(Component)]
pub struct VoxelStoreSource {
	grids: FxHashMap<GridId, GridStore>,
	acquisitions: FxHashMap<(GridId, IVec3), Acquisition>,
	owned_mass: FxHashMap<GridId, MassProperties>,
	mass_errors: FxHashMap<GridId, MassError>,
	mass_deltas: Vec<(GridId, MassDelta)>,
	// The edits whose consumers were not dirtied yet
	edits: Vec<(GridId, NonZeroRegion, VoxelEdit)>,
	mass_readers: VoxelMassReaders,
	sender: Sender<StoreMessage>,
	receiver: Receiver<StoreMessage>,
	streams: FxHashMap<StreamId, StoreStream>,
	by_params: FxHashMap<VoxelRequest, FxHashSet<StreamId>>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<(StreamId, VoxelRequest)>,
	next_chunk_request_id: u64,
	chunk_requests: FxHashMap<(GridId, IVec3), ChunkRequestState>,
	waiting_chunk_requests: FxHashMap<(GridId, IVec3), Vec<DirtyState>>,
	immediate_chunk_passes: Vec<((GridId, IVec3), DirtyState, Option<Arc<Voxels>>)>,
	pending_bounds: Vec<(StreamId, SceneNodeId, DirtyState)>,
	reported_bounds: FxHashMap<GridId, NonZeroRegion>,
	pending_mass: Vec<(StreamId, GridId, DirtyState)>,
}

impl VoxelStoreSource {
	pub(crate) fn new(mass_readers: VoxelMassReaders) -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			grids: FxHashMap::default(),
			acquisitions: FxHashMap::default(),
			owned_mass: FxHashMap::default(),
			mass_errors: FxHashMap::default(),
			mass_deltas: Vec::new(),
			edits: Vec::new(),
			mass_readers,
			sender,
			receiver,
			streams: FxHashMap::default(),
			by_params: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			next_chunk_request_id: 0,
			chunk_requests: FxHashMap::default(),
			waiting_chunk_requests: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			pending_bounds: Vec::new(),
			reported_bounds: FxHashMap::default(),
			pending_mass: Vec::new(),
		}
	}

	fn requests_overlapping(&self, grid: GridId, region: NonZeroRegion) -> Vec<VoxelRequest> {
		let mut requests = Vec::new();
		if let Some(index) = self.requests.get(&grid) {
			index.for_each_overlapping(region, |request| requests.push(request));
		}
		requests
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

	/// Stores chunks of a grid no other source has. The store owns them from now on.
	pub fn insert_chunk_data(&mut self, grid: GridId, chunk_data: FxHashMap<IVec3, Voxels>) {
		for (chunk, voxels) in chunk_data {
			let store = self.grids.entry(grid).or_default();
			let previous = store.get_chunk(chunk)
				.and_then(|version| version.voxels())
				.map_or(MassProperties::ZERO, |voxels| chunk_mass(&self.mass_readers, chunk, &voxels));
			let exact = chunk_mass(&self.mass_readers, chunk, &voxels);
			store.save_chunk(chunk, GridGeneration::default(), &voxels);
			self.change_mass(grid, MassDelta { removed: previous, added: exact, ..default() });
		}
	}

	pub(crate) fn set_mass_readers(&mut self, mass_readers: VoxelMassReaders) {
		self.mass_readers = mass_readers;
	}

	pub(crate) fn chunk_ownership(&self, grid: GridId, chunk: IVec3) -> ChunkOwnership {
		self.grids.get(&grid).map_or(ChunkOwnership::Unowned, |store| store.ownership(chunk))
	}

	fn change_mass(&mut self, grid: GridId, delta: MassDelta) {
		let mass = self.owned_mass.entry(grid).or_insert(MassProperties::ZERO);
		*mass = mass.replaced([(delta.removed, delta.added)]);
		let error = self.mass_errors.entry(grid).or_insert(MassError::ZERO);
		*error = error.expanded(delta.reserved).reduced(delta.released);
		self.mass_deltas.push((grid, delta));
	}

	/// Takes the chunk from its owner. Its voxels are requested via [`ChunkData`] transfer before completing.
	pub(crate) fn begin_acquisition(&mut self, grid: GridId, chunk: IVec3, voxel_type: VoxelTypeInfo, baseline_generation: GridGeneration) {
		self.grids.entry(grid).or_default().begin_acquiring(chunk);
		self.acquisitions.insert((grid, chunk), Acquisition { voxel_type, generation: baseline_generation, queued_edits: Vec::new() });
	}

	pub(crate) fn apply_edit_or_queue(
		&mut self,
		grid: GridId,
		chunk: IVec3,
		voxel_type: VoxelTypeInfo,
		generation: GridGeneration,
		edit: Arc<dyn GridEdit>,
		reserved_error: MassError,
	) {
		match self.chunk_ownership(grid, chunk) {
			ChunkOwnership::Owned => {
				assert_eq!(reserved_error, MassError::ZERO, "owned edits cannot carry a mass reservation");
				let (before, after) = self.grids.entry(grid).or_default().apply_edit(
					chunk,
					voxel_type,
					generation,
					edit.as_ref(),
					&self.mass_readers,
				);
				self.change_mass(grid, MassDelta { removed: before, added: after, ..default() });
			}
			ChunkOwnership::Acquiring => {
				let Some(acquisition) = self.acquisitions.get_mut(&(grid, chunk)) else { return };
				acquisition.queued_edits.push((generation, edit, reserved_error));
				self.change_mass(grid, MassDelta { reserved: reserved_error, ..default() });
			}
			ChunkOwnership::Unowned => {}
		}
	}

	/// The consumers of the edited voxels get the edit as a diff. Edits can grow the presence of the grid.
	pub(crate) fn edited(&mut self, grid: GridId, edit: VoxelEdit) {
		self.edits.push((grid, chunk_aligned(edit.edit().affected_region()), edit));
	}

	fn dispatch_chunk(&mut self, grid: GridId, chunk: IVec3, version: Option<Arc<ChunkVersion>>, allowed_ticks: Vec<DirtyState>) {
		let Some(version) = version else {
			self.immediate_chunk_passes.push(((grid, chunk), DirtyState::UpToDate, None));
			return;
		};
		let cancellation = CancellationToken::new();
		let id = self.next_chunk_request_id;
		self.next_chunk_request_id += 1;
		self.chunk_requests.insert((grid, chunk), ChunkRequestState {
			id,
			allowed_ticks,
			cancellation: cancellation.clone(),
			dirty_state: DirtyState::UpToDate,
		});
		let sender = self.sender.clone();
		AsyncPriorityTaskPool::get().spawn(1.0, async move {
			if cancellation.is_cancelled() { return; }
			let voxels = version.voxels().map(Arc::new);
			if !cancellation.is_cancelled() {
				let _ = sender.send(StoreMessage::Chunk((grid, chunk), id, voxels));
			}
		});
	}

	fn complete_acquisition(&mut self, grid: GridId, chunk: IVec3, baseline: Option<&Voxels>) {
		let Some(acquisition) = self.acquisitions.remove(&(grid, chunk)) else { return };
		let baseline_mass = baseline.map_or(MassProperties::ZERO, |voxels| chunk_mass(&self.mass_readers, chunk, voxels));
		let mass_updates = self.grids.entry(grid).or_default().complete_acquisition(
			chunk,
			acquisition.generation,
			baseline,
			acquisition.voxel_type,
			&acquisition.queued_edits,
			&self.mass_readers,
		);
		let edited_mass = mass_updates.last().map_or(baseline_mass, |&(_, after, _)| after);
		let released = mass_updates.iter().fold(MassError::ZERO, |released, &(_, _, reserved)| released.add(reserved));
		self.change_mass(grid, MassDelta { added: edited_mass, released, ..default() });

		let mut ready = Vec::new();
		for store in self.grids.values_mut() {
			store.retain_current_versions();
			for request in store.poll_waiting_requests() {
				ready.push(request);
			}
		}
		for request in ready {
			dispatch(request);
		}
		if let Some(allowed_ticks) = self.waiting_chunk_requests.remove(&(grid, chunk)) {
			let version = self.grids.get(&grid).and_then(|store| store.get_chunk(chunk));
			self.dispatch_chunk(grid, chunk, version, allowed_ticks);
		}
	}
}

fn dispatch(request: ServingRequest) {
	AsyncPriorityTaskPool::get().spawn(1.0, async move {
		let _guard = StoreFinishGuard { stream_id: request.stream_id, sender: request.sender.clone() };
		let _span = bevy::log::info_span!("VoxelStoreSource build").entered();
		for (chunk, version) in request.chunks {
			if request.cancellation.is_cancelled() { break; }
			let Some(voxels) = version.and_then(|version| version.voxels()) else { continue };
			let _ = request.sender.send(StoreMessage::Voxels(
				request.stream_id,
				VoxelRegionResult { area: chunk_region(chunk), lod: 0, voxels },
			));
		}
	});
}

impl gather::ProducingNodeAPI<VoxelData> for VoxelStoreSource {
	fn request(&mut self, requests: &[StreamRequestArgs<VoxelData>]) {
		for req in requests {
			let stream_id = req.stream_id;
			let request = &req.request;
			let params = request.params;
			self.by_params.entry(params).or_default().insert(stream_id);
			self.requests.entry(params.grid).or_default().insert(params);

			let mut chunks = Vec::new();
			let mut waits_for_acquisition = false;
			if let Some(store) = self.grids.get(&params.grid) {
				store.for_each_chunk_in(params.area, |chunk| {
					match store.ownership(chunk) {
						ChunkOwnership::Unowned => {}
						ChunkOwnership::Owned => chunks.push((chunk, store.get_chunk(chunk))),
						ChunkOwnership::Acquiring => {
							waits_for_acquisition = true;
							chunks.push((chunk, None));
						}
					}
				});
			}

			if chunks.is_empty() {
				self.streams.insert(stream_id, StoreStream {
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
			self.streams.insert(stream_id, StoreStream {
				request: params,
				allowed_tick: request.allowed_tick,
				cancellation: Some(cancellation.clone()),
				dirty_state: DirtyState::UpToDate,
				finished: false,
			});
			let serving = ServingRequest { stream_id, sender: self.sender.clone(), cancellation, chunks };
			if waits_for_acquisition {
				self.grids.entry(params.grid).or_default().push_waiting_request(serving);
			} else {
				dispatch(serving);
			}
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

impl SimpleFulfillerAPI<ChunkData> for VoxelStoreSource {
	fn cost(&self, requests: &[Request<ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let (grid, chunk) = request.params;
			(self.chunk_ownership(grid, chunk) != ChunkOwnership::Unowned).then_some(1.0)
		}).collect()
	}

	fn request(&mut self, requests: &mut [Option<Request<ChunkData>>]) {
		for request in requests {
			let Some(request) = request.take() else { continue };
			let (grid, chunk) = request.params;
			match self.chunk_ownership(grid, chunk) {
				ChunkOwnership::Unowned => self.immediate_chunk_passes.push(((grid, chunk), DirtyState::UpToDate, None)),
				ChunkOwnership::Acquiring => {
					self.waiting_chunk_requests.entry((grid, chunk)).or_default().push(request.allowed_tick);
				}
				ChunkOwnership::Owned => {
					let version = self.grids.get(&grid).and_then(|store| store.get_chunk(chunk));
					if let Some(in_flight) = self.chunk_requests.get_mut(&(grid, chunk)) {
						in_flight.allowed_ticks.push(request.allowed_tick);
					} else {
						self.dispatch_chunk(grid, chunk, version, vec![request.allowed_tick]);
					}
				}
			}
		}
	}

	fn cancel(&mut self, cancels: &[SimpleCancelArgs<'_, ChunkData>]) {
		for &SimpleCancelArgs { params, latest, oldest } in cancels {
			if let Some(waiting) = self.waiting_chunk_requests.get_mut(params) {
				waiting.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if waiting.is_empty() { self.waiting_chunk_requests.remove(params); }
			}
			if let Some(in_flight) = self.chunk_requests.get_mut(params) {
				in_flight.allowed_ticks.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if in_flight.allowed_ticks.is_empty() {
					in_flight.cancellation.cancel();
					self.chunk_requests.remove(params);
				}
			}
		}
	}
}

impl OwnershipFulfillerAPI<ChunkData> for VoxelStoreSource {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		for &&(grid, chunk) in params {
			let Some(store) = self.grids.get_mut(&grid) else { continue };
			let Some(removed_mass) = store.lose_chunk(chunk, &self.mass_readers) else { continue };
			self.acquisitions.remove(&(grid, chunk));
			self.change_mass(grid, MassDelta { removed: removed_mass, ..default() });
			for request in self.requests_overlapping(grid, chunk_region(chunk)) {
				for stream_id in self.by_params.get(&request).into_iter().flatten() {
					if let Some(stream) = self.streams.get_mut(stream_id)
						&& !stream.finished
					{
						stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
					}
				}
			}
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, gains: &mut [Option<GainOwnershipArgs<ChunkData>>]) {
		for gain in gains {
			let Some(GainOwnershipArgs { params: (grid, chunk), data, .. }) = gain.take() else { continue };
			self.complete_acquisition(grid, chunk, data.flatten().as_deref());
		}
	}
}

impl gather::ProducingNodeAPI<NodeBoundsParts> for VoxelStoreSource {
	fn request(&mut self, requests: &[StreamRequestArgs<NodeBoundsParts>]) {
		for req in requests {
			self.pending_bounds.push((req.stream_id, req.request.params, req.request.allowed_tick));
		}
	}

	fn cancel(&mut self, cancels: &[StreamCancelArgs<'_, NodeBoundsParts>]) {
		for &StreamCancelArgs { params: id, latest, oldest } in cancels {
			self.pending_bounds.retain(|&(_, pending_id, allowed_tick)| pending_id != *id || !in_cancel_range(allowed_tick, latest, oldest));
		}
	}
}

impl gather::ProducingNodeAPI<GridMassParts> for VoxelStoreSource {
	fn request(&mut self, requests: &[StreamRequestArgs<GridMassParts>]) {
		for req in requests {
			self.pending_mass.push((req.stream_id, req.request.params, req.request.allowed_tick));
		}
	}

	fn cancel(&mut self, cancels: &[StreamCancelArgs<'_, GridMassParts>]) {
		for &StreamCancelArgs { params: grid, latest, oldest } in cancels {
			self.pending_mass.retain(|&(_, pending_grid, allowed_tick)| pending_grid != *grid || !in_cancel_range(allowed_tick, latest, oldest));
		}
	}
}

/// The consumers of edited voxels get the edit as a diff. Edits can grow the bounds of the grid.
pub(crate) fn dirty_store_edits(
	store: Single<&mut VoxelStoreSource>,
	scene_nodes: Res<SceneNodeIndex>,
	mut voxels: gather::DataDirtier<VoxelData>,
	mut chunks: simple::api::DataDirtier<ChunkData>,
	mut bounds: gather::DataDirtier<NodeBoundsParts>,
	mut mass: gather::DataDirtier<GridMassParts>,
) {
	let mut store = store.into_inner();
	let store = &mut *store;
	let mass_tick = mass.current_tick();
	for (grid, delta) in std::mem::take(&mut store.mass_deltas) {
		mass.mark_dirty(&[StreamDirtyDataArgs { params: &grid, last_clean_tick: mass_tick, diff: Some(&delta) }]);
	}

	let tick = voxels.current_tick();
	let edits = std::mem::take(&mut store.edits);
	if edits.is_empty() { return; }
	for (grid, region, edit) in edits {
		for request in store.requests_overlapping(grid, region) {
			for stream_id in store.by_params.get(&request).into_iter().flatten() {
				if let Some(stream) = store.streams.get_mut(stream_id)
					&& !stream.finished
				{
					stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
				}
			}
			voxels.mark_dirty(&[StreamDirtyDataArgs { params: &request, last_clean_tick: tick, diff: Some(&edit) }]);
		}
		if let Some(grid_store) = store.grids.get(&grid) {
			grid_store.for_each_chunk_in(region, |chunk| {
				if let Some(in_flight) = store.chunk_requests.get_mut(&(grid, chunk)) {
					in_flight.dirty_state = in_flight.dirty_state.min(DirtyState::Dirty { tick });
				}
				let params = (grid, chunk);
				chunks.mark_dirty(&[SimpleDirtyDataArgs { params: &params, last_clean_tick: tick, diff: Some(&edit) }]);
			});
		}
		let bounds_grew = match store.reported_bounds.get_mut(&grid) {
			Some(reported) if reported.contains_region(region) => false,
			Some(reported) => {
				*reported = NodeBounds::union_region(*reported, region);
				true
			}
			None => {
				store.reported_bounds.insert(grid, region);
				true
			}
		};
		if bounds_grew && let Some(node_id) = scene_nodes.id(grid) {
			bounds.mark_dirty(&[StreamDirtyDataArgs { params: &node_id, last_clean_tick: tick, diff: Some(&region) }]);
		}
	}
}

pub(crate) fn pass_store_data(
	store: Single<(Entity, &mut VoxelStoreSource)>,
	scene_nodes: Res<SceneNodeIndex>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut chunks: simple::api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
	mut mass: gather::DataPasser<GridMassParts>,
) {
	let (entity, mut store) = store.into_inner();
	let store = &mut *store;
	for (stream_id, node_id, _) in std::mem::take(&mut store.pending_bounds) {
		if let Some(grid) = scene_nodes.entity(node_id)
			&& let Some(region) = store.grids.get(&grid).and_then(GridStore::available_area)
		{
			store.reported_bounds.insert(grid, region);
			bounds.push(&mut [Some(GatherPushArgs { source_entity: entity, stream_id, params: &node_id, dirty_state: DirtyState::UpToDate, data: region })]);
		}
		bounds.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &node_id }]);
	}
	for (stream_id, grid, _) in std::mem::take(&mut store.pending_mass) {
		if store.grids.contains_key(&grid) {
			let part = MassPart {
				properties: store.owned_mass.get(&grid).copied().unwrap_or(MassProperties::ZERO),
				error: store.mass_errors.get(&grid).copied().unwrap_or(MassError::ZERO),
			};
			mass.push(&mut [Some(GatherPushArgs { source_entity: entity, stream_id, params: &grid, dirty_state: DirtyState::UpToDate, data: part })]);
		}
		mass.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &grid }]);
	}
	for (stream_id, params) in std::mem::take(&mut store.immediate_finishes) {
		let Some(stream) = store.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
		stream.finished = true;
		voxels.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &params }]);
	}
	for (params, dirty_state, data) in std::mem::take(&mut store.immediate_chunk_passes) {
		chunks.pass_data(&mut [Some(StoragePassDataArgs { fulfiller: entity, params: &params, dirty_state, data })]);
	}
	for message in store.receiver.try_iter() {
		match message {
			StoreMessage::Voxels(stream_id, result) => {
				let Some(stream) = store.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxels.push(&mut [Some(GatherPushArgs { source_entity: entity, stream_id, params: &stream.request, dirty_state: stream.dirty_state, data: Arc::new(result) })]);
			}
			StoreMessage::Finished(stream_id) => {
				let Some(stream) = store.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxels.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &stream.request }]);
			}
			StoreMessage::Chunk(params, id, data) => {
				let Some(in_flight) = store.chunk_requests.get(&params).filter(|state| state.id == id) else { continue };
				let dirty_state = in_flight.dirty_state;
				store.chunk_requests.remove(&params);
				chunks.pass_data(&mut [Some(StoragePassDataArgs { fulfiller: entity, params: &params, dirty_state, data })]);
			}
		}
	}
}
