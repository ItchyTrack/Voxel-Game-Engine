use std::sync::Arc;

use bevy::math::{IVec3, UVec3};
use bile_data::streaming::api as streaming_api;
use bile_math::NonZeroRegion;
use bile_tiles::TileIndex;
use crossbeam_channel::Sender;
use rustc_hash::FxHashMap;
use smallvec::SmallVec;
use tile_data::{CHUNK_SIZE, chunk_origin, chunk_region};
use voxel_data::{
	compressed_voxels::CompressedVoxels,
	voxels::{VoxelTypeInfo, Voxels},
};
use voxel_mass::{MassError, MassProperties, VoxelMassReaders, mass_properties_of_voxels};
use voxel_sources::{ChunkKey, edit::{GridEdit, GridGeneration}};
use voxel_tasks::CancellationToken;

use super::voxel_store_source::StoreMessage;

#[derive(Debug)]
pub(crate) struct ChunkVersion {
	pub(crate) generation: GridGeneration,
	voxels: Option<CompressedVoxels>,
}

impl ChunkVersion {
	pub(crate) fn voxels(&self) -> Option<Voxels> {
		self.voxels.as_ref()?.decompress().ok()
	}

	fn empty(generation: GridGeneration) -> Self {
		Self { generation, voxels: None }
	}

	fn from_voxels(generation: GridGeneration, voxels: &Voxels) -> Self {
		let voxels = (!voxels.is_empty()).then(|| CompressedVoxels::new(voxels, 0).expect("compressing voxels into memory cannot fail"));
		Self { generation, voxels }
	}
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ChunkOwnership {
	Owned,
	Acquiring,
	Unowned,
}

struct StoredChunk {
	ownership: ChunkOwnership,
	versions: Vec<Arc<ChunkVersion>>,
}

impl StoredChunk {
	fn new(ownership: ChunkOwnership) -> Self {
		Self { ownership, versions: Vec::new() }
	}

	fn push_version(&mut self, version: ChunkVersion) -> Arc<ChunkVersion> {
		self.versions.retain(|existing| existing.generation != version.generation);
		let version = Arc::new(version);
		self.versions.push(version.clone());
		self.versions.sort_by_key(|version| version.generation);
		version
	}

	fn get(&self) -> Option<Arc<ChunkVersion>> {
		self.versions.last().cloned()
	}

	fn retain_current_version(&mut self) {
		if let Some(current) = self.versions.pop() {
			self.versions.clear();
			self.versions.push(current);
		}
	}
}

pub(crate) struct ServingRequest {
	pub(crate) stream_id: streaming_api::StreamId,
	pub(crate) sender: Sender<StoreMessage>,
	pub(crate) cancellation: CancellationToken,
	pub(crate) chunks: Vec<(IVec3, Option<Arc<ChunkVersion>>)>,
}

#[derive(Default)]
pub struct GridStore {
	chunks: FxHashMap<IVec3, StoredChunk>,
	chunk_index: TileIndex<ChunkKey>,
	bounds: Option<NonZeroRegion>,
	waiting_requests: Vec<ServingRequest>,
}

impl GridStore {
	fn insert_chunk_entry(&mut self, chunk: IVec3, default_ownership: ChunkOwnership) -> bool {
		if self.chunks.contains_key(&chunk) {
			return false;
		}
		self.chunks.insert(chunk, StoredChunk::new(default_ownership));
		let region = chunk_region(chunk);
		self.bounds = Some(match self.bounds {
			Some(bounds) => NonZeroRegion::from_min_end(bounds.min().min(region.min()), bounds.end().max(region.end())).unwrap(),
			None => region,
		});
		true
	}

	fn ensure_chunk(&mut self, chunk: IVec3, default_ownership: ChunkOwnership) -> &mut StoredChunk {
		if self.insert_chunk_entry(chunk, default_ownership) {
			self.chunk_index.insert(ChunkKey(chunk));
		}
		self.chunks.get_mut(&chunk).unwrap()
	}

	pub(crate) fn ensure_chunks(&mut self, chunks: &[IVec3], default_ownership: ChunkOwnership) {
		let mut added = SmallVec::<[ChunkKey; 8]>::new();
		for &chunk in chunks {
			if self.insert_chunk_entry(chunk, default_ownership) {
				added.push(ChunkKey(chunk));
			}
		}
		if !added.is_empty() {
			self.chunk_index.insert_batch(added);
		}
	}

	pub(crate) fn for_each_chunk_in(&self, region: NonZeroRegion, mut f: impl FnMut(IVec3)) {
		self.chunk_index.for_each_overlapping(region, |ChunkKey(chunk)| f(chunk));
	}

	pub fn available_area(&self) -> Option<NonZeroRegion> {
		self.bounds
	}

	pub fn save_chunk(&mut self, chunk: IVec3, generation: GridGeneration, voxels: &Voxels) {
		let stored = self.ensure_chunk(chunk, ChunkOwnership::Owned);
		stored.ownership = ChunkOwnership::Owned;
		stored.push_version(ChunkVersion::from_voxels(generation, voxels));
	}

	pub(crate) fn ownership(&self, chunk: IVec3) -> ChunkOwnership {
		self.chunks.get(&chunk).map_or(ChunkOwnership::Unowned, |chunk| chunk.ownership)
	}

	pub(crate) fn begin_acquiring_batch(&mut self, chunks: &[IVec3]) {
		self.ensure_chunks(chunks, ChunkOwnership::Acquiring);
		for &chunk in chunks {
			if let Some(stored) = self.chunks.get_mut(&chunk) {
				stored.ownership = ChunkOwnership::Acquiring;
			}
		}
	}

	pub(crate) fn get_chunk(&self, chunk: IVec3) -> Option<Arc<ChunkVersion>> {
		self.chunks.get(&chunk)?.get()
	}

	pub(crate) fn lose_chunks(
		&mut self,
		chunks: &[IVec3],
		mass_readers: &VoxelMassReaders,
		mut on_lost: impl FnMut(IVec3, Option<MassProperties>),
	) {
		let mut removed_keys = SmallVec::<[ChunkKey; 8]>::new();
		let mut recompute_bounds = false;
		for &chunk in chunks {
			let Some(stored) = self.chunks.remove(&chunk) else { continue };
			removed_keys.push(ChunkKey(chunk));
			if !recompute_bounds && let Some(bounds) = self.bounds {
				let lost = chunk_region(chunk);
				if lost.min().cmpeq(bounds.min()).any() || lost.end().cmpeq(bounds.end()).any() {
					recompute_bounds = true;
				}
			}
			let removed_mass = (stored.ownership != ChunkOwnership::Unowned).then(|| {
				stored.get()
					.and_then(|version| version.voxels())
					.map_or(MassProperties::ZERO, |voxels| chunk_mass(mass_readers, chunk, &voxels))
			});
			on_lost(chunk, removed_mass);
		}
		if removed_keys.is_empty() {
			return;
		}
		self.chunk_index.remove_batch(removed_keys);
		if self.chunks.is_empty() {
			self.bounds = None;
		} else if recompute_bounds {
			let mut iter = self.chunks.keys().copied();
			let first = iter.next().unwrap();
			let (mut min, mut max) = (first, first);
			for c in iter {
				min = min.min(c);
				max = max.max(c);
			}
			self.bounds = NonZeroRegion::from_min_end(chunk_origin(min), chunk_origin(max + IVec3::ONE));
		}
	}

	pub(crate) fn complete_acquisition(
		&mut self,
		chunk: IVec3,
		baseline_generation: GridGeneration,
		baseline: Option<&Voxels>,
		voxel_type: VoxelTypeInfo,
		edits: &[(GridGeneration, Arc<dyn GridEdit>, MassError)],
		mass_readers: &VoxelMassReaders,
	) -> Vec<(MassProperties, MassProperties, MassError)> {
		let stored = self.ensure_chunk(chunk, ChunkOwnership::Unowned);
		let baseline = match baseline {
			Some(voxels) => ChunkVersion::from_voxels(baseline_generation, voxels),
			None => ChunkVersion::empty(baseline_generation),
		};
		let mut current = stored.push_version(baseline);
		let mut mass_updates = Vec::with_capacity(edits.len());
		for (generation, edit, reserved_error) in edits {
			let before = current.voxels().unwrap_or_else(|| Voxels::new_with_type(voxel_type));
			let before_mass = chunk_mass(mass_readers, chunk, &before);
			let after = edited_chunk_voxels(before, chunk, voxel_type, edit.as_ref());
			let after_mass = chunk_mass(mass_readers, chunk, &after);
			current = stored.push_version(ChunkVersion::from_voxels(*generation, &after));
			mass_updates.push((before_mass, after_mass, *reserved_error));
		}
		if stored.ownership == ChunkOwnership::Acquiring {
			stored.ownership = ChunkOwnership::Owned;
		}
		mass_updates
	}

	pub(crate) fn apply_edit(
		&mut self,
		chunk: IVec3,
		voxel_type: VoxelTypeInfo,
		generation: GridGeneration,
		edit: &dyn GridEdit,
		mass_readers: &VoxelMassReaders,
	) -> (MassProperties, MassProperties) {
		let stored = self.ensure_chunk(chunk, ChunkOwnership::Owned);
		let before = stored.get()
			.and_then(|version| version.voxels())
			.unwrap_or_else(|| Voxels::new_with_type(voxel_type));
		let before_mass = chunk_mass(mass_readers, chunk, &before);
		let after = edited_chunk_voxels(before, chunk, voxel_type, edit);
		let after_mass = chunk_mass(mass_readers, chunk, &after);
		stored.push_version(ChunkVersion::from_voxels(generation, &after));
		stored.retain_current_version();
		(before_mass, after_mass)
	}

	pub(crate) fn retain_current_versions(&mut self) {
		for chunk in self.chunks.values_mut() {
			chunk.retain_current_version();
		}
	}

	pub(crate) fn push_waiting_request(&mut self, request: ServingRequest) {
		self.waiting_requests.push(request);
	}

	pub(crate) fn poll_waiting_requests(&mut self) -> Vec<ServingRequest> {
		let mut ready = Vec::new();
		let mut still_waiting = Vec::new();
		for mut request in std::mem::take(&mut self.waiting_requests) {
			let mut waiting = false;
			for (chunk, version) in &mut request.chunks {
				if version.is_some() { continue; }
				if self.ownership(*chunk) == ChunkOwnership::Acquiring {
					waiting = true;
				} else {
					*version = self.get_chunk(*chunk);
				}
			}
			if waiting { still_waiting.push(request) } else { ready.push(request) }
		}
		self.waiting_requests = still_waiting;
		ready
	}
}

fn edited_chunk_voxels(
	mut voxels: Voxels,
	chunk: IVec3,
	voxel_type: VoxelTypeInfo,
	edit: &dyn GridEdit,
) -> Voxels {
	edit.apply_to_voxels(-chunk_origin(chunk), &mut voxels);

	let mut chunk_voxels = Voxels::new_with_type(voxel_type);
	let chunk_region = NonZeroRegion::new(IVec3::ZERO, UVec3::splat(CHUNK_SIZE)).unwrap();
	chunk_voxels.merge_region_from(&voxels, Some(chunk_region), IVec3::ZERO);
	chunk_voxels
}

pub(crate) fn chunk_mass(readers: &VoxelMassReaders, chunk: IVec3, voxels: &Voxels) -> MassProperties {
	mass_properties_of_voxels(readers, voxels, chunk_origin(chunk)).unwrap_or(MassProperties::ZERO)
}
