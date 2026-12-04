use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	DirtyState, Request,
	cancel_range::in_cancel_range,
	streaming::api::{Requester, SimpleRequesterAPI, StreamId},
	streaming::gather,
};
use bile_math::NonZeroRegion;
use bile_tiles::TileIndex;
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use tile_data::{VoxelRegionResult, chunk_aligned, chunk_of, chunk_origin, chunk_region, chunks_in};
use voxel_data::{grid::GridId, voxels::{VoxelTypeInfo, Voxels}};
use voxel_mass::{ChunkMassTransferred, GridMassParts, MassDelta, MassError, MassPart, MassProperties, VoxelMassReaders};
use voxel_sources::{
	Gathered, SourceId, StreamGatherer, VoxelData, VoxelOwnership, VoxelPresence,
	VoxelRegion, VoxelRequest,
	edit::{GridEdit, GridGeneration, VoxelEdit},
};
use voxel_tasks::{AsyncPriorityTaskPool, CancellationToken};

use super::grid_store::{ChunkOwnership, GridStore, ServingRequest, chunk_mass};

pub(crate) enum StoreMessage {
	Voxels(StreamId, VoxelRegionResult),
	Finished(StreamId),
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

struct Acquisition {
	voxel_type: VoxelTypeInfo,
	generation: GridGeneration,
	queued_edits: Vec<(GridGeneration, Arc<dyn GridEdit>, MassError)>,
}

/// Keeps the edited chunks of every grid. It owns the chunks that were transferred to it, see [`VoxelOwnership`]. A
/// chunk is transferred when it is first edited, the store then requests the chunk's voxels from the other sources and
/// applies the edits to them.
#[derive(Component)]
pub struct VoxelStoreSource {
	id: SourceId,
	ownership: VoxelOwnership,
	grids: FxHashMap<GridId, GridStore>,
	acquisitions: FxHashMap<(GridId, IVec3), Acquisition>,
	owned_mass: FxHashMap<GridId, MassProperties>,
	mass_errors: FxHashMap<GridId, MassError>,
	mass_deltas: Vec<(GridId, MassDelta)>,
	transferred_mass: Vec<(GridId, MassProperties)>,
	// The edits whose consumers were not dirtied yet
	edits: Vec<(GridId, NonZeroRegion, VoxelEdit)>,
	mass_readers: VoxelMassReaders,
	sender: Sender<StoreMessage>,
	receiver: Receiver<StoreMessage>,
	streams: FxHashMap<StreamId, StoreStream>,
	by_params: FxHashMap<VoxelRequest, FxHashSet<StreamId>>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<(StreamId, VoxelRequest)>,
	pending_presence: Vec<(StreamId, GridId, DirtyState)>,
	pending_mass: Vec<(StreamId, GridId, DirtyState)>,
}

impl VoxelStoreSource {
	pub(crate) fn new(id: SourceId, ownership: VoxelOwnership, mass_readers: VoxelMassReaders) -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			id,
			ownership,
			grids: FxHashMap::default(),
			acquisitions: FxHashMap::default(),
			owned_mass: FxHashMap::default(),
			mass_errors: FxHashMap::default(),
			mass_deltas: Vec::new(),
			transferred_mass: Vec::new(),
			edits: Vec::new(),
			mass_readers,
			sender,
			receiver,
			streams: FxHashMap::default(),
			by_params: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			pending_presence: Vec::new(),
			pending_mass: Vec::new(),
		}
	}

	pub(crate) fn id(&self) -> SourceId {
		self.id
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
		let id = self.id();
		for (chunk, voxels) in chunk_data {
			let store = self.grids.entry(grid).or_default();
			let previous = store.get_chunk(chunk)
				.and_then(|version| version.voxels())
				.map_or(MassProperties::ZERO, |voxels| chunk_mass(&self.mass_readers, chunk, &voxels));
			let exact = chunk_mass(&self.mass_readers, chunk, &voxels);
			store.save_chunk(chunk, GridGeneration::default(), &voxels);
			self.ownership.transfer(id, grid, chunk_region(chunk));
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

	/// Takes the chunk from its owner. Its voxels are requested before, so the store gets them from the previous owner.
	pub(crate) fn begin_acquisition(&mut self, grid: GridId, chunk: IVec3, voxel_type: VoxelTypeInfo, baseline_generation: GridGeneration) {
		self.ownership.transfer(self.id(), grid, chunk_region(chunk));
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

	/// The consumers of the edited voxels get the edit as a diff.
	pub(crate) fn edited(&mut self, grid: GridId, edit: VoxelEdit) {
		self.edits.push((grid, chunk_aligned(edit.edit().affected_region()), edit));
	}

	fn complete_acquisition(&mut self, grid: GridId, chunk: IVec3, parts: &[VoxelRegion]) {
		let Some(acquisition) = self.acquisitions.remove(&(grid, chunk)) else { return };
		let mut baseline: Option<Voxels> = None;
		for part in parts {
			if part.lod != 0 || !part.area.contains(chunk_origin(chunk)) { continue; }
			let offset = part.area.min() - chunk_origin(chunk);
			baseline.get_or_insert_with(|| Voxels::new_with_type(part.voxels.voxel_type_info())).merge_from(&part.voxels, offset);
		}
		let baseline_mass = baseline.as_ref().map_or(MassProperties::ZERO, |voxels| chunk_mass(&self.mass_readers, chunk, voxels));
		let mass_updates = self.grids.entry(grid).or_default().complete_acquisition(
			chunk,
			acquisition.generation,
			baseline.as_ref(),
			acquisition.voxel_type,
			&acquisition.queued_edits,
			&self.mass_readers,
		);
		// The chunk's mass moves from the previous owner to the store, with the edits that waited for it
		let edited_mass = mass_updates.last().map_or(baseline_mass, |&(_, after, _)| after);
		let released = mass_updates.iter().fold(MassError::ZERO, |released, &(_, _, reserved)| released.add(reserved));
		self.change_mass(grid, MassDelta { added: edited_mass, released, ..default() });
		self.transferred_mass.push((grid, baseline_mass));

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
	fn cost(&self, request: &Request<VoxelData>) -> Option<f32> {
		self.grids.contains_key(&request.params.grid).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelData>) {
		let params = request.params;
		self.by_params.entry(params).or_default().insert(stream_id);
		self.requests.entry(params.grid).or_default().insert(params);

		let mut chunks = Vec::new();
		let mut waits_for_acquisition = false;
		if let Some(store) = self.grids.get(&params.grid) {
			for chunk in chunks_in(params.area) {
				match store.ownership(chunk) {
					ChunkOwnership::Unowned => {}
					ChunkOwnership::Owned => chunks.push((chunk, store.get_chunk(chunk))),
					ChunkOwnership::Acquiring => {
						waits_for_acquisition = true;
						chunks.push((chunk, None));
					}
				}
			}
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
			return;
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

impl gather::ProducingNodeAPI<VoxelPresence> for VoxelStoreSource {
	fn cost(&self, request: &Request<VoxelPresence>) -> Option<f32> {
		self.grids.contains_key(&request.params).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelPresence>) {
		self.pending_presence.push((stream_id, request.params, request.allowed_tick));
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.pending_presence.retain(|&(_, pending_grid, allowed_tick)| pending_grid != *grid || !in_cancel_range(allowed_tick, latest, oldest));
	}
}

impl gather::ProducingNodeAPI<GridMassParts> for VoxelStoreSource {
	fn cost(&self, request: &Request<GridMassParts>) -> Option<f32> {
		self.grids.contains_key(&request.params).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<GridMassParts>) {
		self.pending_mass.push((stream_id, request.params, request.allowed_tick));
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.pending_mass.retain(|&(_, pending_grid, allowed_tick)| pending_grid != *grid || !in_cancel_range(allowed_tick, latest, oldest));
	}
}

// ============================ Acquisitions ============================

/// Requests the voxels of the chunks the store acquires, from their previous owners.
///
/// The chunk is transferred to the store right after it is requested, which makes the stream stale. The voxels are of
/// the moment of the request, which is what the store needs, so they are kept anyway.
#[derive(Component)]
pub struct StoreAcquisitionNode {
	gatherer: StreamGatherer<VoxelData>,
}

impl Default for StoreAcquisitionNode {
	fn default() -> Self { Self { gatherer: StreamGatherer::keeping_stale() } }
}

impl StoreAcquisitionNode {
	pub(crate) fn request(&mut self, requester: &mut Requester<VoxelData>, node: Entity, grid: GridId, chunk: IVec3, voxel_type: VoxelTypeInfo) {
		let request = VoxelRequest { grid, area: chunk_region(chunk), lod: 0, voxel_type: Some(voxel_type.id) };
		self.gatherer.request(requester, node, request);
	}
}

impl SimpleRequesterAPI<VoxelData> for StoreAcquisitionNode {
	fn push(&mut self, stream_id: StreamId, params: &VoxelRequest, dirty_state: DirtyState, data: VoxelRegion) {
		self.gatherer.push_data(stream_id, params, dirty_state, data);
	}

	fn finish(&mut self, stream_id: StreamId, params: &VoxelRequest) {
		self.gatherer.finish_data(stream_id, params);
	}

	fn dirty_data(&mut self, params: &VoxelRequest, _last_clean_tick: u64, diff: Option<&VoxelEdit>) {
		self.gatherer.dirty_data(params, diff);
	}
}

pub(crate) fn complete_store_acquisitions(
	acquisitions: Single<(Entity, &mut StoreAcquisitionNode)>,
	mut store: ParamSet<(Requester<VoxelData>, Single<&mut VoxelStoreSource>)>,
) {
	let (entity, mut acquisitions) = acquisitions.into_inner();
	let mut completed = Vec::new();
	{
		let mut requester = store.p0();
		for gathered in acquisitions.gatherer.update(&mut requester, entity) {
			let Gathered::Complete(request, parts) = gathered else { continue };
			acquisitions.gatherer.cancel(&mut requester, entity, &request);
			completed.push((request, parts));
		}
	}
	let mut store = store.p1();
	for (request, parts) in completed {
		store.complete_acquisition(request.grid, chunk_of(request.area.min()), &parts);
	}
}

/// The consumers of edited voxels get the edit as a diff. Edits can grow the presence of the grid.
pub(crate) fn dirty_store_edits(
	store: Single<&mut VoxelStoreSource>,
	mut voxels: gather::DataDirtier<VoxelData>,
	mut presence: gather::DataDirtier<VoxelPresence>,
	mut mass: gather::DataDirtier<GridMassParts>,
	mut transferred: MessageWriter<ChunkMassTransferred>,
) {
	let mut store = store.into_inner();
	let store = &mut *store;
	let mass_tick = mass.current_tick();
	for (grid, delta) in std::mem::take(&mut store.mass_deltas) {
		mass.mark_dirty(&grid, mass_tick, Some(&delta));
	}
	if !store.transferred_mass.is_empty() {
		transferred.write_batch(
			std::mem::take(&mut store.transferred_mass)
				.into_iter()
				.map(|(grid, mass)| ChunkMassTransferred { grid, mass }),
		);
	}

	let edits = std::mem::take(&mut store.edits);
	if edits.is_empty() { return; }
	let tick = voxels.current_tick();
	for (grid, region, edit) in edits {
		for request in store.requests_overlapping(grid, region) {
			for stream_id in store.by_params.get(&request).into_iter().flatten() {
				if let Some(stream) = store.streams.get_mut(stream_id)
					&& !stream.finished
				{
					stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
				}
			}
			voxels.mark_dirty(&request, tick, Some(&edit));
		}
		presence.mark_dirty(&grid, tick, Some(&region));
	}
}

pub(crate) fn pass_store_data(
	store: Single<(Entity, &mut VoxelStoreSource)>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut presence: gather::DataPasser<VoxelPresence>,
	mut mass: gather::DataPasser<GridMassParts>,
) {
	let (entity, mut store) = store.into_inner();
	let store = &mut *store;
	for (stream_id, grid, _) in std::mem::take(&mut store.pending_presence) {
		if let Some(region) = store.grids.get(&grid).and_then(GridStore::available_area) {
			presence.push(entity, stream_id, &grid, DirtyState::UpToDate, region);
		}
		presence.finish(entity, stream_id, &grid);
	}
	for (stream_id, grid, _) in std::mem::take(&mut store.pending_mass) {
		if store.grids.contains_key(&grid) {
			let part = MassPart {
				properties: store.owned_mass.get(&grid).copied().unwrap_or(MassProperties::ZERO),
				error: store.mass_errors.get(&grid).copied().unwrap_or(MassError::ZERO),
			};
			mass.push(entity, stream_id, &grid, DirtyState::UpToDate, part);
		}
		mass.finish(entity, stream_id, &grid);
	}
	for (stream_id, params) in std::mem::take(&mut store.immediate_finishes) {
		let Some(stream) = store.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
		stream.finished = true;
		voxels.finish(entity, stream_id, &params);
	}
	for message in store.receiver.try_iter() {
		match message {
			StoreMessage::Voxels(stream_id, result) => {
				let Some(stream) = store.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxels.push(entity, stream_id, &stream.request, stream.dirty_state, Arc::new(result));
			}
			StoreMessage::Finished(stream_id) => {
				let Some(stream) = store.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxels.finish(entity, stream_id, &stream.request);
			}
		}
	}
}
