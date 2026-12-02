use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	DirtyState,
	streaming::{api::StreamId, consuming::{ConsumingNodeAPI, Requester}, gather},
};
use bile_math::NonZeroRegion;
use rustc_hash::FxHashMap;
use tile_data::{chunk_aligned, chunk_of, chunk_origin, chunk_region};
use voxel_data::{grid::GridId, voxels::{VoxelTypeInfo, Voxels}};
use voxel_mass::{MassChanges, MassDelta, MassError, MassPart, MassProperties, VoxelMassReaders, VoxelMassSource};
use voxel_sources::{
	Gathered, PresenceSink, SourceId, SourceRequest, StreamGatherer, VoxelData, VoxelOwnership, VoxelPresence,
	VoxelRegion, VoxelRequest, VoxelSink, VoxelSource, VoxelSourceNode,
	edit::{GridEdit, GridGeneration, VoxelEdit},
};
use voxel_tasks::AsyncPriorityTaskPool;

use super::grid_store::{ChunkOwnership, GridStore, ServingRequest, chunk_mass};

struct Acquisition {
	voxel_type: VoxelTypeInfo,
	generation: GridGeneration,
	queued_edits: Vec<(GridGeneration, Arc<dyn GridEdit>, MassError)>,
}

/// Keeps the edited chunks of every grid. It owns the chunks that were transferred to it, see [`VoxelOwnership`]. A
/// chunk is transferred when it is first edited, the store then requests the chunk's voxels from the other sources and
/// applies the edits to them.
#[derive(Default)]
pub struct VoxelStoreSource {
	id: Option<SourceId>,
	ownership: VoxelOwnership,
	grids: FxHashMap<GridId, GridStore>,
	acquisitions: FxHashMap<(GridId, IVec3), Acquisition>,
	owned_mass: FxHashMap<GridId, MassProperties>,
	mass_errors: FxHashMap<GridId, MassError>,
	mass_changes: MassChanges,
	// The edits whose consumers were not dirtied yet
	edits: Vec<(GridId, NonZeroRegion, VoxelEdit)>,
	mass_readers: VoxelMassReaders,
}

impl VoxelStoreSource {
	pub(crate) fn new(mass_readers: VoxelMassReaders) -> Self {
		Self { mass_readers, ..Default::default() }
	}

	pub(crate) fn id(&self) -> SourceId {
		self.id.expect("the voxel store was not added")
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
		self.mass_changes.deltas.push((grid, delta));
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
		self.mass_changes.transferred.push((grid, baseline_mass));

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
		let _span = bevy::log::info_span!("VoxelStoreSource build").entered();
		for (chunk, version) in request.chunks {
			if request.cancellation.is_cancelled() { break; }
			let Some(voxels) = version.and_then(|version| version.voxels()) else { continue };
			request.sink.voxels(chunk_region(chunk), 0, voxels);
		}
	});
}

impl VoxelSource for VoxelStoreSource {
	const OWNS_BY_DEFAULT: bool = false;

	fn init(&mut self, id: SourceId, ownership: VoxelOwnership) {
		self.id = Some(id);
		self.ownership = ownership;
	}

	// Any chunk of any grid can be edited, so the store sees every request. That is also how it knows what to dirty.
	fn serves(&self, _grid: GridId) -> bool { true }

	fn request_voxels(&mut self, request: SourceRequest, sink: VoxelSink) {
		let grid = request.request.grid;
		let mut serving = ServingRequest { sink, cancellation: request.cancellation, chunks: Vec::new() };
		let mut waits_for_acquisition = false;
		{
			let Some(store) = self.grids.get(&grid) else { return };
			for chunk in request.owned_chunks {
				match store.ownership(chunk) {
					ChunkOwnership::Unowned => {}
					ChunkOwnership::Owned => serving.chunks.push((chunk, store.get_chunk(chunk))),
					ChunkOwnership::Acquiring => {
						waits_for_acquisition = true;
						serving.chunks.push((chunk, None));
					}
				}
			}
		}
		if serving.chunks.is_empty() { return; }
		if waits_for_acquisition {
			self.grids.entry(grid).or_default().push_waiting_request(serving);
		} else {
			dispatch(serving);
		}
	}

	fn request_presence(&mut self, grid: GridId, sink: PresenceSink) {
		if let Some(region) = self.grids.get(&grid).and_then(GridStore::available_area) {
			sink.region(region);
		}
	}
}

impl VoxelMassSource for VoxelStoreSource {
	fn grid_mass(&mut self, grid: GridId, readers: &VoxelMassReaders) -> Option<MassPart> {
		self.mass_readers = readers.clone();
		Some(MassPart {
			properties: self.owned_mass.get(&grid).copied().unwrap_or(MassProperties::ZERO),
			error: self.mass_errors.get(&grid).copied().unwrap_or(MassError::ZERO),
		})
	}

	fn take_mass_changes(&mut self) -> MassChanges {
		std::mem::take(&mut self.mass_changes)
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

impl ConsumingNodeAPI<VoxelData> for StoreAcquisitionNode {
	fn push_data(&mut self, stream_id: StreamId, params: &VoxelRequest, dirty_state: DirtyState, data: VoxelRegion) {
		self.gatherer.push_data(stream_id, params, dirty_state, data);
	}

	fn finish_data(&mut self, stream_id: StreamId, params: &VoxelRequest) {
		self.gatherer.finish_data(stream_id, params);
	}

	fn dirty_data(&mut self, params: &VoxelRequest, _last_clean_tick: u64, diff: Option<&VoxelEdit>) {
		self.gatherer.dirty_data(params, diff);
	}
}

pub(crate) fn complete_store_acquisitions(
	acquisitions: Single<(Entity, &mut StoreAcquisitionNode)>,
	mut store: ParamSet<(Requester<VoxelData>, Single<&mut VoxelSourceNode<VoxelStoreSource>>)>,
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
		store.source_mut().complete_acquisition(request.grid, chunk_of(request.area.min()), &parts);
	}
}

/// The consumers of edited voxels get the edit as a diff. Edits can grow the presence of the grid.
pub(crate) fn dirty_store_edits(
	mut store: Single<&mut VoxelSourceNode<VoxelStoreSource>>,
	mut voxels: gather::DataDirtier<VoxelData>,
	mut presence: gather::DataDirtier<VoxelPresence>,
) {
	let edits = std::mem::take(&mut store.source_mut().edits);
	if edits.is_empty() { return; }
	let tick = voxels.current_tick();
	for (grid, region, edit) in edits {
		for request in store.requests_overlapping(grid, region) {
			voxels.mark_dirty(&request, tick, Some(&edit));
		}
		presence.mark_dirty(&grid, tick, Some(&region));
	}
}
