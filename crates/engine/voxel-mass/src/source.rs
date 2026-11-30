use std::{collections::HashMap, marker::PhantomData};

use bevy::prelude::*;
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DirtyState, Request,
	cancel_range::in_cancel_range,
	streaming::{api::StreamId, gather::{self, BileRegisterGather}},
};
use voxel_data::grid::GridId;
use voxel_sources::{VoxelSource, VoxelSourceNode};

use crate::{MassDelta, MassPart, MassProperties, GridMassParts, VoxelMassReaders};

/// A source with mass. Each source's part of a grid's mass is the mass of what it owns.
pub trait VoxelMassSource: VoxelSource {
	/// The source's part of the grid's mass, `None` while it is not known yet. A source that owns by default gives
	/// the mass of everything it has of the grid, the mass of the chunks it gave away is taken out of it.
	fn grid_mass(&mut self, grid: GridId, readers: &VoxelMassReaders) -> Option<MassPart>;

	/// The changes of the source's parts since the last call, passed on as diffs.
	fn take_mass_changes(&mut self) -> MassChanges { MassChanges::default() }
}

#[derive(Default)]
pub struct MassChanges {
	pub deltas: Vec<(GridId, MassDelta)>,
	/// The mass of chunks that were transferred to the source from the sources that own by default.
	pub transferred: Vec<(GridId, MassProperties)>,
}

/// The mass of chunks that sources that own by default gave away. It is taken out of their part.
#[derive(Message, Clone, Copy, Debug)]
pub struct ChunkMassTransferred {
	pub grid: GridId,
	pub mass: MassProperties,
}

/// Produces the source's part of [`GridMassParts`]. It is on the entity of the source's [`VoxelSourceNode`].
#[derive(Component)]
pub struct VoxelMassNode<S: VoxelMassSource> {
	waiting: Vec<(StreamId, GridId, DirtyState)>,
	given_away: HashMap<GridId, MassProperties>,
	_source: PhantomData<fn() -> S>,
}

impl<S: VoxelMassSource> Default for VoxelMassNode<S> {
	fn default() -> Self { Self { waiting: Vec::new(), given_away: HashMap::new(), _source: PhantomData } }
}

impl<S: VoxelMassSource> gather::ProducingNodeAPI<GridMassParts> for VoxelMassNode<S> {
	// A source that does not serve the grid finishes without a part
	fn cost(&self, _request: &Request<GridMassParts>) -> Option<f32> { Some(1.0) }

	fn request(&mut self, stream_id: StreamId, request: Request<GridMassParts>) {
		self.waiting.push((stream_id, request.params, request.allowed_tick));
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.waiting.retain(|(_, waiting_grid, allowed_tick)| waiting_grid != grid || !in_cancel_range(*allowed_tick, latest, oldest));
	}
}

fn pass_source_mass<S: VoxelMassSource>(
	node: Single<(Entity, &mut VoxelSourceNode<S>, &mut VoxelMassNode<S>)>,
	readers: Res<VoxelMassReaders>,
	mut passer: gather::DataPasser<GridMassParts>,
) {
	let (entity, mut source, mut mass) = node.into_inner();
	let mass = &mut *mass;
	mass.waiting.retain(|&(stream_id, grid, _)| {
		if !source.source().serves(grid) {
			passer.finish(entity, stream_id, &grid);
			return false;
		}
		let Some(mut part) = source.source_mut().grid_mass(grid, &readers) else { return true };
		if let Some(&given_away) = mass.given_away.get(&grid) {
			part.properties = part.properties.replaced([(given_away, MassProperties::ZERO)]);
		}
		passer.push(entity, stream_id, &grid, DirtyState::UpToDate, part);
		passer.finish(entity, stream_id, &grid);
		false
	});
}

// The mass a source that owns by default gave away is taken out of its part
fn take_out_transferred_mass<S: VoxelMassSource>(
	node: Single<(&VoxelSourceNode<S>, &mut VoxelMassNode<S>)>,
	mut transferred: MessageReader<ChunkMassTransferred>,
	mut dirtier: gather::DataDirtier<GridMassParts>,
) {
	let (source, mut mass) = node.into_inner();
	if !S::OWNS_BY_DEFAULT { return; }
	let tick = dirtier.current_tick();
	for transferred in transferred.read() {
		if !source.source().serves(transferred.grid) { continue; }
		let given_away = mass.given_away.entry(transferred.grid).or_insert(MassProperties::ZERO);
		*given_away = given_away.add(transferred.mass);
		dirtier.mark_dirty(&transferred.grid, tick, Some(&MassDelta { removed: transferred.mass, ..default() }));
	}
}

fn dirty_source_mass<S: VoxelMassSource>(
	mut source: Single<&mut VoxelSourceNode<S>, With<VoxelMassNode<S>>>,
	mut transferred: MessageWriter<ChunkMassTransferred>,
	mut dirtier: gather::DataDirtier<GridMassParts>,
) {
	let changes = source.source_mut().take_mass_changes();
	let tick = dirtier.current_tick();
	for (grid, delta) in changes.deltas {
		dirtier.mark_dirty(&grid, tick, Some(&delta));
	}
	transferred.write_batch(changes.transferred.into_iter().map(|(grid, mass)| ChunkMassTransferred { grid, mass }));
}

pub trait VoxelMassSourceAppExt {
	/// Adds the source's part of [`GridMassParts`] to its node. The source has to be added already.
	fn add_voxel_mass_source<S: VoxelMassSource>(&mut self) -> &mut Self;
}

impl VoxelMassSourceAppExt for App {
	fn add_voxel_mass_source<S: VoxelMassSource>(&mut self) -> &mut Self {
		let node = self.world_mut()
			.query_filtered::<Entity, With<VoxelSourceNode<S>>>()
			.single(self.world())
			.expect("the voxel source has to be added before its mass");
		self.world_mut().entity_mut(node).insert(VoxelMassNode::<S>::default());
		self.register_producer_gather::<GridMassParts, VoxelMassNode<S>>()
			.add_systems(BileDataSchedule, (
				(dirty_source_mass::<S>, take_out_transferred_mass::<S>).in_set(BileDataSystemSet::PropagateDirty),
				pass_source_mass::<S>.in_set(BileDataSystemSet::PassData),
			))
	}
}
