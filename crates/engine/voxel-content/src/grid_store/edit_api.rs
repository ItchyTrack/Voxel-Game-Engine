use std::sync::Arc;

use bevy::{ecs::system::SystemParam, prelude::*};
use bile_data::streaming::consuming::Requester;
use tile_data::{chunk_region, chunks_in};
use voxel_data::grid::{Grid, GridId};
use voxel_mass::{
	GridEditMassReaders, GridMassProperties, MassError, VoxelMassReaders,
	edit_reservation_error,
};
use voxel_sources::{
	VoxelData, VoxelSourceChanged, VoxelSourceNode,
	edit::{GridEdit, GridEditId, GridEditIdManager, GridGeneration, VoxelEdit},
};

use super::{StoreAcquisitionNode, VoxelStoreSource, grid_store::ChunkOwnership};

#[derive(SystemParam)]
pub struct GridStoreEditApi<'w, 's> {
	// The requester reaches every voxel source, the store too
	store: ParamSet<'w, 's, (
		Single<'w, 's, &'static mut VoxelSourceNode<VoxelStoreSource>>,
		Requester<'w, 's, VoxelData>,
	)>,
	acquisitions: Single<'w, 's, (Entity, &'static mut StoreAcquisitionNode)>,
	changed: MessageWriter<'w, VoxelSourceChanged>,
	edit_mass_readers: Res<'w, GridEditMassReaders>,
	voxel_mass_readers: Res<'w, VoxelMassReaders>,
	grids: Query<'w, 's, (&'static Grid, &'static mut GridEditIdManager, Option<&'static GridMassProperties>)>,
}

impl<'w, 's> GridStoreEditApi<'w, 's> {
	pub fn apply<E: GridEdit>(&mut self, grid: GridId, edit: E) -> Option<(GridEditId, GridGeneration)> {
		self.apply_boxed(grid, Box::new(edit)).ok()
	}

	pub fn apply_boxed(
		&mut self,
		grid: GridId,
		edit: Box<dyn GridEdit>,
	) -> Result<(GridEditId, GridGeneration), Box<dyn GridEdit>> {
		let (voxel_type, current_mass) = {
			let Ok((grid_data, _, mass)) = self.grids.get_mut(grid) else { return Err(edit) };
			(grid_data.voxel_type_info(), mass.copied().unwrap_or_default())
		};
		let affected_region = edit.affected_region();
		let mass_bearing = self.voxel_mass_readers.contains(voxel_type.id);

		let (store_id, chunk_ownership): (_, Vec<_>) = {
			let store = self.store.p0();
			let chunk_ownership = chunks_in(affected_region)
				.map(|chunk| (chunk, store.source().chunk_ownership(grid, chunk)))
				.collect();
			(store.id(), chunk_ownership)
		};

		if mass_bearing {
			let first_chunk = chunk_ownership.first().expect("an edit must affect at least one chunk").0;
			let clipped = affected_region.intersection(chunk_region(first_chunk)).unwrap();
			assert!(
				self.edit_mass_readers.read(edit.as_ref(), clipped, &self.voxel_mass_readers).is_some(),
				"mass-bearing grid edit has no registered mass reader",
			);
		}

		let reservations: Vec<_> = chunk_ownership.iter().map(|(chunk, ownership)| {
			if !mass_bearing || *ownership == ChunkOwnership::Owned {
				return MassError::ZERO;
			}
			let clipped = affected_region.intersection(chunk_region(*chunk)).unwrap();
			let new_mass = self.edit_mass_readers
				.read(edit.as_ref(), clipped, &self.voxel_mass_readers)
				.expect("mass-bearing grid edit has no registered mass reader");
			edit_reservation_error(
				*current_mass.nominal(),
				current_mass.error(),
				new_mass,
				clipped,
			)
		}).collect();

		let (previous_generation, edit_id, generation) = {
			let (_, mut ids, _) = self.grids.get_mut(grid).unwrap();
			let previous_generation = ids.latest_generation();
			let (edit_id, generation) = ids.apply_edit();
			(previous_generation, edit_id, generation)
		};
		let edit = Arc::<dyn GridEdit>::from(edit);

		// The voxels of the chunks the store does not own yet are requested before they are transferred to it, so they
		// come from their previous owners
		let acquiring: Vec<_> = chunk_ownership.iter()
			.filter(|(_, ownership)| *ownership == ChunkOwnership::Unowned)
			.map(|&(chunk, _)| chunk)
			.collect();
		{
			let (entity, acquisitions) = &mut *self.acquisitions;
			let mut requester = self.store.p1();
			for &chunk in &acquiring {
				acquisitions.request(&mut requester, *entity, grid, chunk, voxel_type);
			}
		}

		let mut store = self.store.p0();
		let store = store.source_mut();
		store.set_mass_readers(self.voxel_mass_readers.clone());
		for &chunk in &acquiring {
			store.begin_acquisition(grid, chunk, voxel_type, previous_generation);
			self.changed.write(VoxelSourceChanged { source: None, grid, region: chunk_region(chunk) });
		}
		for ((chunk, _), reserved_error) in chunk_ownership.into_iter().zip(reservations) {
			store.apply_edit_or_queue(grid, chunk, voxel_type, generation, edit.clone(), reserved_error);
		}
		store.edited(grid, VoxelEdit::new(edit_id, edit));
		self.changed.write(VoxelSourceChanged { source: Some(store_id), grid, region: tile_data::chunk_aligned(affected_region) });
		Ok((edit_id, generation))
	}
}
