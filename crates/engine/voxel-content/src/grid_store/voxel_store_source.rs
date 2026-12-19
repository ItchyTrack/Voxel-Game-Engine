use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	DirtyState, ParamId, cancel_range::in_cancel_range, simple::{
		api as simple_api,
		ownership::api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI},
	}, streaming::{api as streaming_api, gather::{self, GatherFinishArgs, GatherPushArgs}},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBounds, NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::TileIndex;
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::FxHashMap;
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
	Voxels(streaming_api::StreamId, VoxelRegionResult),
	Finished(streaming_api::StreamId),
	Chunk((GridId, IVec3), u64, Option<Arc<Voxels>>),
}

struct StoreFinishGuard {
	stream_id: streaming_api::StreamId,
	sender: Sender<StoreMessage>,
}

impl Drop for StoreFinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(StoreMessage::Finished(self.stream_id));
	}
}

struct StoreStream {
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

struct ChunkActiveState {
	param_id: ParamId,
	waiting: SmallVec<[DirtyState; 2]>,
	delivered: bool,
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
	streams: FxHashMap<streaming_api::StreamId, StoreStream>,
	voxel_param_ids: FxHashMap<VoxelRequest, ParamId>,
	voxel_by_param: FxHashMap<ParamId, (VoxelRequest, SmallVec<[streaming_api::StreamId; 1]>)>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<streaming_api::StreamId>,
	next_chunk_request_id: u64,
	chunk_requests: FxHashMap<(GridId, IVec3), ChunkRequestState>,
	waiting_chunk_requests: FxHashMap<(GridId, IVec3), Vec<DirtyState>>,
	active_chunks: FxHashMap<(GridId, IVec3), ChunkActiveState>,
	chunk_by_param: FxHashMap<ParamId, (GridId, IVec3)>,
	immediate_chunk_passes: Vec<((GridId, IVec3), DirtyState, Option<Arc<Voxels>>)>,
	active_bounds: FxHashMap<SceneNodeId, (ParamId, SmallVec<[(streaming_api::StreamId, DirtyState); 1]>)>,
	bounds_by_param: FxHashMap<ParamId, SceneNodeId>,
	pending_bounds: Vec<(streaming_api::StreamId, SceneNodeId)>,
	reported_bounds: FxHashMap<GridId, NonZeroRegion>,
	active_mass: FxHashMap<GridId, (ParamId, SmallVec<[(streaming_api::StreamId, DirtyState); 1]>)>,
	mass_by_param: FxHashMap<ParamId, GridId>,
	pending_mass: Vec<(streaming_api::StreamId, GridId)>,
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
			voxel_param_ids: FxHashMap::default(),
			voxel_by_param: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			next_chunk_request_id: 0,
			chunk_requests: FxHashMap::default(),
			waiting_chunk_requests: FxHashMap::default(),
			active_chunks: FxHashMap::default(),
			chunk_by_param: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			active_bounds: FxHashMap::default(),
			bounds_by_param: FxHashMap::default(),
			pending_bounds: Vec::new(),
			reported_bounds: FxHashMap::default(),
			active_mass: FxHashMap::default(),
			mass_by_param: FxHashMap::default(),
			pending_mass: Vec::new(),
		}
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

	/// Stores chunks of a grid no other source has. The store owns them from now on.
	pub fn insert_chunk_data(&mut self, grid: GridId, chunk_data: FxHashMap<IVec3, Voxels>) {
		if chunk_data.is_empty() {
			return;
		}
		let keys: SmallVec<[IVec3; 8]> = chunk_data.keys().copied().collect();
		self.grids.entry(grid).or_default().ensure_chunks(&keys, ChunkOwnership::Owned);
		let mut removed = MassProperties::ZERO;
		let mut added = MassProperties::ZERO;
		for (chunk, voxels) in chunk_data {
			let store = self.grids.entry(grid).or_default();
			let previous = store.get_chunk(chunk)
				.and_then(|version| version.voxels())
				.map_or(MassProperties::ZERO, |voxels| chunk_mass(&self.mass_readers, chunk, &voxels));
			let exact = chunk_mass(&self.mass_readers, chunk, &voxels);
			store.save_chunk(chunk, GridGeneration::default(), &voxels);
			removed = removed.add(previous);
			added = added.add(exact);
		}
		self.change_mass(grid, MassDelta { removed, added, ..default() });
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

	/// Takes chunks from their owners. Their voxels are requested via [`ChunkData`] transfer before completing.
	pub(crate) fn begin_acquisitions(&mut self, grid: GridId, chunks: &[IVec3], voxel_type: VoxelTypeInfo, baseline_generation: GridGeneration) {
		if chunks.is_empty() {
			return;
		}
		self.grids.entry(grid).or_default().begin_acquiring_batch(chunks);
		for &chunk in chunks {
			self.acquisitions.insert((grid, chunk), Acquisition { voxel_type, generation: baseline_generation, queued_edits: Vec::new() });
		}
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
	fn request(&mut self, requests: &[streaming_api::RequestArgs<VoxelData>]) {
		let mut added_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for req in requests {
			let stream_id = req.stream_id;
			let param_id = req.param_id;
			let params = req.params;
			self.voxel_param_ids.insert(params, param_id);
			let (_, entry) = self.voxel_by_param.entry(param_id).or_insert_with(|| (params, SmallVec::new()));
			if entry.is_empty() {
				added_requests.push(params);
			}
			entry.push(stream_id);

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
					allowed_tick: req.allowed_tick,
					cancellation: None,
					dirty_state: DirtyState::UpToDate,
					finished: false,
				});
				self.immediate_finishes.push(stream_id);
				continue;
			}

			let cancellation = CancellationToken::new();
			self.streams.insert(stream_id, StoreStream {
				allowed_tick: req.allowed_tick,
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

impl simple_api::SimpleFulfillerAPI<ChunkData> for VoxelStoreSource {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let &(grid, chunk) = request.params;
			(self.chunk_ownership(grid, chunk) != ChunkOwnership::Unowned).then_some(1.0)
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
			match self.chunk_ownership(grid, chunk) {
				ChunkOwnership::Unowned => self.immediate_chunk_passes.push(((grid, chunk), DirtyState::UpToDate, None)),
				ChunkOwnership::Acquiring => {
					self.waiting_chunk_requests.entry((grid, chunk)).or_default().push(allowed_tick);
				}
				ChunkOwnership::Owned => {
					let version = self.grids.get(&grid).and_then(|store| store.get_chunk(chunk));
					if let Some(in_flight) = self.chunk_requests.get_mut(&(grid, chunk)) {
						in_flight.allowed_ticks.push(allowed_tick);
					} else {
						self.dispatch_chunk(grid, chunk, version, vec![allowed_tick]);
					}
				}
			}
		}
	}

	fn cancel(&mut self, cancels: &[simple_api::CancelArgs]) {
		for &simple_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&key) = self.chunk_by_param.get(&param_id) else { continue };
			if let Some(waiting) = self.waiting_chunk_requests.get_mut(&key) {
				waiting.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if waiting.is_empty() { self.waiting_chunk_requests.remove(&key); }
			}
			if let Some(in_flight) = self.chunk_requests.get_mut(&key) {
				in_flight.allowed_ticks.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if in_flight.allowed_ticks.is_empty() {
					in_flight.cancellation.cancel();
					self.chunk_requests.remove(&key);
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

impl OwnershipFulfillerAPI<ChunkData> for VoxelStoreSource {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		let mut by_grid = SmallVec::<[(GridId, IVec3); 8]>::new();
		by_grid.extend(params.iter().map(|&&(grid, chunk)| (grid, chunk)));
		if by_grid.is_empty() { return; }
		by_grid.sort_by_key(|(grid, _)| *grid);

		let mut grid_chunks = SmallVec::<[IVec3; 8]>::new();
		let mut regions = SmallVec::<[NonZeroRegion; 8]>::new();
		for group in by_grid.chunk_by(|a, b| a.0 == b.0) {
			let grid = group[0].0;
			if !self.grids.contains_key(&grid) { continue; }
			grid_chunks.clear();
			grid_chunks.extend(group.iter().map(|&(_, chunk)| chunk));

			let mut mass_removed = MassProperties::ZERO;
			let mut lost_any = false;
			regions.clear();
			let Self { grids, acquisitions, mass_readers, .. } = self;
			let Some(store) = grids.get_mut(&grid) else { continue };
			store.lose_chunks(&grid_chunks, mass_readers, |chunk, removed_mass| {
				let Some(removed) = removed_mass else { return };
				acquisitions.remove(&(grid, chunk));
				mass_removed = mass_removed.add(removed);
				lost_any = true;
				regions.push(chunk_region(chunk));
			});
			if lost_any {
				for &chunk in &grid_chunks {
					if let Some(active) = self.active_chunks.remove(&(grid, chunk)) {
						self.chunk_by_param.remove(&active.param_id);
					}
				}
				self.change_mass(grid, MassDelta { removed: mass_removed, ..default() });
			}
			if !regions.is_empty() {
				self.mark_in_flight_dirty_regions(grid, &regions, tick);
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
	fn request(&mut self, requests: &[streaming_api::RequestArgs<NodeBoundsParts>]) {
		for req in requests {
			self.bounds_by_param.insert(req.param_id, req.params);
			self.active_bounds.entry(req.params)
				.or_insert_with(|| (req.param_id, SmallVec::new()))
				.1.push((req.stream_id, req.allowed_tick));
			self.pending_bounds.push((req.stream_id, req.params));
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&id) = self.bounds_by_param.get(&param_id) else { continue };
			if let Some((_, streams)) = self.active_bounds.get_mut(&id) {
				streams.retain(|&mut (stream_id, allowed_tick)| {
					let cancel = in_cancel_range(allowed_tick, latest, oldest);
					if cancel {
						self.pending_bounds.retain(|&(pending_stream, _)| pending_stream != stream_id);
					}
					!cancel
				});
				if streams.is_empty() {
					self.active_bounds.remove(&id);
					self.bounds_by_param.remove(&param_id);
				}
			}
		}
	}
}

impl gather::ProducingNodeAPI<GridMassParts> for VoxelStoreSource {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<GridMassParts>]) {
		for req in requests {
			self.mass_by_param.insert(req.param_id, req.params);
			self.active_mass.entry(req.params)
				.or_insert_with(|| (req.param_id, SmallVec::new()))
				.1.push((req.stream_id, req.allowed_tick));
			self.pending_mass.push((req.stream_id, req.params));
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&grid) = self.mass_by_param.get(&param_id) else { continue };
			if let Some((_, streams)) = self.active_mass.get_mut(&grid) {
				streams.retain(|&mut (stream_id, allowed_tick)| {
					let cancel = in_cancel_range(allowed_tick, latest, oldest);
					if cancel {
						self.pending_mass.retain(|&(pending_stream, _)| pending_stream != stream_id);
					}
					!cancel
				});
				if streams.is_empty() {
					self.active_mass.remove(&grid);
					self.mass_by_param.remove(&param_id);
				}
			}
		}
	}
}

/// The consumers of edited voxels get the edit as a diff. Edits can grow the bounds of the grid.
pub(crate) fn dirty_store_edits(
	store: Single<&mut VoxelStoreSource>,
	scene_nodes: Res<SceneNodeIndex>,
	mut voxels: gather::DataDirtier<VoxelData>,
	mut chunks: simple_api::DataDirtier<ChunkData>,
	mut bounds: gather::DataDirtier<NodeBoundsParts>,
	mut mass: gather::DataDirtier<GridMassParts>,
) {
	let mut store = store.into_inner();
	let store = &mut *store;
	let mass_tick = mass.current_tick();
	let mass_deltas = std::mem::take(&mut store.mass_deltas);
	if !mass_deltas.is_empty() {
		let dirtied: SmallVec<[streaming_api::DirtyDataArgs<'_, GridMassParts>; 8]> = mass_deltas.iter()
			.filter_map(|(grid, delta)| {
				let &(param_id, _) = store.active_mass.get(grid)?;
				Some(streaming_api::DirtyDataArgs { param_id, last_clean_tick: mass_tick, diff: Some(delta) })
			})
			.collect();
		if !dirtied.is_empty() {
			mass.mark_dirty(&dirtied);
		}
	}

	let tick = voxels.current_tick();
	let edits = std::mem::take(&mut store.edits);
	if edits.is_empty() { return; }
	let mut voxel_dirties: SmallVec<[(ParamId, VoxelEdit); 8]> = SmallVec::new();
	let mut chunk_dirties: SmallVec<[(ParamId, VoxelEdit); 8]> = SmallVec::new();
	let mut bounds_dirties: SmallVec<[(ParamId, NonZeroRegion); 8]> = SmallVec::new();
	for (grid, region, edit) in edits {
		{
			let VoxelStoreSource { requests, voxel_param_ids, voxel_by_param, streams, .. } = store;
			if let Some(index) = requests.get(&grid) {
				index.for_each_overlapping(region, |request| {
					let Some(&param_id) = voxel_param_ids.get(&request) else { return };
					for stream_id in voxel_by_param.get(&param_id).into_iter().flat_map(|(_, s)| s.iter()) {
						if let Some(stream) = streams.get_mut(stream_id)
							&& !stream.finished
						{
							stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
						}
					}
					voxel_dirties.push((param_id, edit.clone()));
				});
			}
		}
		if let Some(grid_store) = store.grids.get(&grid) {
			let chunk_requests = &mut store.chunk_requests;
			let active_chunks = &store.active_chunks;
			grid_store.for_each_chunk_in(region, |chunk| {
				if let Some(in_flight) = chunk_requests.get_mut(&(grid, chunk)) {
					in_flight.dirty_state = in_flight.dirty_state.min(DirtyState::Dirty { tick });
				}
				if let Some(active) = active_chunks.get(&(grid, chunk)) {
					chunk_dirties.push((active.param_id, edit.clone()));
				}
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
		if bounds_grew
			&& let Some(node_id) = scene_nodes.id(grid)
			&& let Some(&(param_id, _)) = store.active_bounds.get(&node_id)
		{
			bounds_dirties.push((param_id, region));
		}
	}
	if !voxel_dirties.is_empty() {
		let dirtied: SmallVec<[streaming_api::DirtyDataArgs<'_, VoxelData>; 8]> = voxel_dirties.iter()
			.map(|(param_id, edit)| streaming_api::DirtyDataArgs { param_id: *param_id, last_clean_tick: tick, diff: Some(edit) })
			.collect();
		voxels.mark_dirty(&dirtied);
	}
	if !chunk_dirties.is_empty() {
		let dirtied: SmallVec<[simple_api::DirtyDataArgs<'_, ChunkData>; 8]> = chunk_dirties.iter()
			.map(|(param_id, edit)| simple_api::DirtyDataArgs { param_id: *param_id, last_clean_tick: tick, diff: Some(edit) })
			.collect();
		chunks.mark_dirty(&dirtied);
	}
	if !bounds_dirties.is_empty() {
		let dirtied: SmallVec<[streaming_api::DirtyDataArgs<'_, NodeBoundsParts>; 8]> = bounds_dirties.iter()
			.map(|(param_id, region)| streaming_api::DirtyDataArgs { param_id: *param_id, last_clean_tick: tick, diff: Some(region) })
			.collect();
		bounds.mark_dirty(&dirtied);
	}
}

pub(crate) fn pass_store_data(
	store: Single<(Entity, &mut VoxelStoreSource)>,
	scene_nodes: Res<SceneNodeIndex>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut chunks: simple_api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
	mut mass: gather::DataPasser<GridMassParts>,
) {
	let (entity, mut store) = store.into_inner();
	let store = &mut *store;
	let pending_bounds = std::mem::take(&mut store.pending_bounds);
	if !pending_bounds.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<NodeBoundsParts>>; 8]> = SmallVec::new();
		for &(stream_id, node_id) in &pending_bounds {
			if let Some(grid) = scene_nodes.entity(node_id)
				&& let Some(region) = store.grids.get(&grid).and_then(GridStore::available_area)
			{
				store.reported_bounds.insert(grid, region);
				pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: DirtyState::UpToDate,
					data: region,
				}));
			}
		}
		if !pushes.is_empty() {
			bounds.push(&mut pushes);
		}
		let finishes: SmallVec<[GatherFinishArgs; 8]> = pending_bounds.iter()
			.map(|&(stream_id, _)| GatherFinishArgs { source_entity: entity, stream_id })
			.collect();
		bounds.finish(&finishes);
	}

	let pending_mass = std::mem::take(&mut store.pending_mass);
	if !pending_mass.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<GridMassParts>>; 8]> = SmallVec::new();
		for &(stream_id, grid) in &pending_mass {
			if store.grids.contains_key(&grid) {
				let part = MassPart {
					properties: store.owned_mass.get(&grid).copied().unwrap_or(MassProperties::ZERO),
					error: store.mass_errors.get(&grid).copied().unwrap_or(MassError::ZERO),
				};
				pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: DirtyState::UpToDate,
					data: part,
				}));
			}
		}
		if !pushes.is_empty() {
			mass.push(&mut pushes);
		}
		let finishes: SmallVec<[GatherFinishArgs; 8]> = pending_mass.iter()
			.map(|&(stream_id, _)| GatherFinishArgs { source_entity: entity, stream_id })
			.collect();
		mass.finish(&finishes);
	}

	let mut voxel_pushes: SmallVec<[Option<GatherPushArgs<VoxelData>>; 8]> = SmallVec::new();
	let mut voxel_finishes: SmallVec<[GatherFinishArgs; 8]> = SmallVec::new();
	let mut chunk_passes: SmallVec<[Option<simple_api::StoragePassDataArgs<ChunkData>>; 8]> = SmallVec::new();

	for stream_id in std::mem::take(&mut store.immediate_finishes) {
		let Some(stream) = store.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
		stream.finished = true;
		voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
	}
	for (params, dirty_state, data) in std::mem::take(&mut store.immediate_chunk_passes) {
		let Some(active) = store.active_chunks.get_mut(&params) else { continue };
		active.delivered = true;
		active.waiting.retain(|&mut w| w > dirty_state);
		chunk_passes.push(Some(simple_api::StoragePassDataArgs {
			fulfiller: entity,
			param_id: active.param_id,
			dirty_state,
			data,
		}));
	}
	for message in store.receiver.try_iter() {
		match message {
			StoreMessage::Voxels(stream_id, result) => {
				let Some(stream) = store.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxel_pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: stream.dirty_state,
					data: Arc::new(result),
				}));
			}
			StoreMessage::Finished(stream_id) => {
				let Some(stream) = store.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
			}
			StoreMessage::Chunk(params, id, data) => {
				let Some(in_flight) = store.chunk_requests.get(&params).filter(|state| state.id == id) else { continue };
				let dirty_state = in_flight.dirty_state;
				store.chunk_requests.remove(&params);
				let Some(active) = store.active_chunks.get_mut(&params) else { continue };
				active.delivered = true;
				active.waiting.retain(|&mut w| w > dirty_state);
				chunk_passes.push(Some(simple_api::StoragePassDataArgs {
					fulfiller: entity,
					param_id: active.param_id,
					dirty_state,
					data,
				}));
			}
		}
	}
	if !voxel_pushes.is_empty() {
		voxels.push(&mut voxel_pushes);
	}
	if !voxel_finishes.is_empty() {
		voxels.finish(&voxel_finishes);
	}
	if !chunk_passes.is_empty() {
		chunks.pass_data(&mut chunk_passes);
	}
}
