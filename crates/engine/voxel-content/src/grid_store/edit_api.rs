use std::sync::Arc;

use bevy::{ecs::system::SystemParam, prelude::*};
use smallvec::SmallVec;
use bile_data::simple::ownership::api::{DataTransferer, TransferArgs};
use tile_data::{chunk_region, chunks_in};
use voxel_data::grid::{Grid, GridId};
use voxel_mass::{
	GridEditMassReaders, GridMassProperties, MassError, VoxelMassReaders,
	edit_reservation_error,
};
use voxel_sources::{
	ChunkData,
	edit::{GridEdit, GridEditId, GridEditIdManager, GridGeneration, VoxelEdit},
};

use super::{VoxelStoreSource, grid_store::ChunkOwnership};

#[derive(SystemParam)]
pub struct GridStoreEditApi<'w, 's> {
	// The transferer reaches every voxel source, the store too
	store: ParamSet<'w, 's, (
		Single<'w, 's, (Entity, &'static mut VoxelStoreSource)>,
		DataTransferer<'w, 's, ChunkData>,
	)>,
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

		let (store_entity, chunk_ownership): (_, Vec<_>) = {
			let (store_entity, store) = self.store.p0().into_inner();
			let chunk_ownership = chunks_in(affected_region)
				.map(|chunk| (chunk, store.chunk_ownership(grid, chunk)))
				.collect();
			(store_entity, chunk_ownership)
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

		let acquiring: Vec<_> = chunk_ownership.iter()
			.filter(|(_, ownership)| *ownership == ChunkOwnership::Unowned)
			.map(|&(chunk, _)| chunk)
			.collect();

		{
			let mut store = self.store.p0().into_inner().1;
			store.set_mass_readers(self.voxel_mass_readers.clone());
			for &chunk in &acquiring {
				store.begin_acquisition(grid, chunk, voxel_type, previous_generation);
			}
			for ((chunk, _), reserved_error) in chunk_ownership.into_iter().zip(reservations) {
				store.apply_edit_or_queue(grid, chunk, voxel_type, generation, edit.clone(), reserved_error);
			}
			store.edited(grid, VoxelEdit::new(edit_id, edit));
		}

		// Transferred after `begin_acquisition` so the store owns incoming edits and consumer requests while the
		// previous owner builds the baseline chunk.
		if !acquiring.is_empty() {
			let mut transferer = self.store.p1();
			let mut transfers: SmallVec<[Option<TransferArgs<ChunkData>>; 8]> = acquiring.into_iter()
				.map(|chunk| Some(TransferArgs { to: store_entity, params: (grid, chunk) }))
				.collect();
			transferer.transfer(&mut transfers);
		}
		Ok((edit_id, generation))
	}
}
