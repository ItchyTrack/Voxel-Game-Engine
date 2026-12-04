use std::collections::HashMap;

use bevy::prelude::*;
use bile_components::ComponentData;
use bile_data::{
	DataType, DirtyState, Request,
	simple::api::{DataDirtier, DataPasser, SimpleFulfillerAPI},
	streaming::api::{Requester, SimpleRequesterAPI, StreamId},
};
use voxel_data::grid::GridId;
use voxel_sources::{Gathered, StreamGatherer};

use crate::{MassError, MassProperties};

/// A source's part of a grid's mass: the mass of what it owns.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassPart {
	pub properties: MassProperties,
	pub error: MassError,
}

/// A change of a source's part of a grid's mass.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassDelta {
	pub removed: MassProperties,
	pub added: MassProperties,
	pub reserved: MassError,
	pub released: MassError,
}

/// The mass of chunks that sources that own by default gave away. It is taken out of their part.
#[derive(Message, Clone, Copy, Debug)]
pub struct ChunkMassTransferred {
	pub grid: GridId,
	pub mass: MassProperties,
}

/// The mass of a grid, gathered from the parts of every source that serves it. Edits pass on their changes as diffs.
pub struct GridMassParts;

impl DataType for GridMassParts {
	type Params = GridId;
	type Data = MassPart;
	type Diff = MassDelta;
}

/// The mass of a grid, the sum of the parts of its sources.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct GridMassProperties {
	nominal: MassProperties,
	error: MassError,
}

impl GridMassProperties {
	pub fn new(nominal: MassProperties) -> Self {
		Self { nominal, error: MassError::ZERO }
	}

	pub fn from_parts(parts: &[MassPart]) -> Self {
		Self {
			nominal: MassProperties::sum(parts.iter().map(|part| part.properties)),
			error: parts.iter().fold(MassError::ZERO, |error, part| error.add(part.error)),
		}
	}

	pub const fn nominal(&self) -> &MassProperties { &self.nominal }

	pub const fn error(&self) -> MassError { self.error }

	pub fn apply(&mut self, delta: &MassDelta) {
		self.nominal = self.nominal.replaced([(delta.removed, delta.added)]);
		self.error = self.error.expanded(delta.reserved).reduced(delta.released);
	}
}

/// The [`GridMassProperties`] component of a grid. Grids want it on the side that is authoritative for mass.
pub struct GridMass;

impl DataType for GridMass {
	type Params = GridId;
	type Data = Option<GridMassProperties>;
	type Diff = ();
}

impl ComponentData for GridMass {
	type Component = GridMassProperties;
}

/// Sums the parts of [`GridMassParts`] into [`GridMass`].
#[derive(Component, Default)]
pub struct GridMassNode {
	gatherer: StreamGatherer<GridMassParts>,
	requested: Vec<GridId>,
	cancelled: Vec<GridId>,
	masses: HashMap<GridId, GridMassProperties>,
	dirtied: Vec<GridId>,
}

impl SimpleFulfillerAPI<GridMass> for GridMassNode {
	fn cost(&self, _request: &Request<GridMass>) -> Option<f32> { Some(1.0) }

	fn request(&mut self, request: Request<GridMass>) {
		self.requested.push(request.params);
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		// It only passes up to date mass, so it stops when everything is cancelled
		if latest != DirtyState::UpToDate || oldest.is_some() { return; }
		self.cancelled.push(*grid);
	}
}

impl SimpleRequesterAPI<GridMassParts> for GridMassNode {
	fn push(&mut self, stream_id: StreamId, grid: &GridId, dirty_state: DirtyState, part: MassPart) {
		self.gatherer.push_data(stream_id, grid, dirty_state, part);
	}

	fn finish(&mut self, stream_id: StreamId, grid: &GridId) {
		self.gatherer.finish_data(stream_id, grid);
	}

	fn dirty_data(&mut self, grid: &GridId, _last_clean_tick: u64, delta: Option<&MassDelta>) {
		self.gatherer.dirty_data(grid, delta);
	}
}

pub(crate) fn update_grid_masses(
	node: Single<(Entity, &mut GridMassNode)>,
	mut requester: Requester<GridMassParts>,
	mut passer: DataPasser<GridMass>,
) {
	let (entity, node) = node.into_inner();
	let node = node.into_inner();
	for grid in std::mem::take(&mut node.cancelled) {
		node.gatherer.cancel(&mut requester, entity, &grid);
		node.masses.remove(&grid);
	}
	for grid in std::mem::take(&mut node.requested) {
		match node.masses.get(&grid) {
			Some(mass) => passer.pass_data(entity, &grid, DirtyState::UpToDate, Some(*mass)),
			None => node.gatherer.request(&mut requester, entity, grid),
		}
	}
	for gathered in node.gatherer.update(&mut requester, entity) {
		match gathered {
			Gathered::Complete(grid, parts) => {
				let mass = GridMassProperties::from_parts(&parts);
				node.masses.insert(grid, mass);
				passer.pass_data(entity, &grid, DirtyState::UpToDate, Some(mass));
			}
			Gathered::Dirty(grid, Some(delta)) => {
				let Some(mass) = node.masses.get_mut(&grid) else { continue };
				mass.apply(&delta);
				node.dirtied.push(grid);
			}
			Gathered::Dirty(grid, None) => {
				node.masses.remove(&grid);
				node.gatherer.restart(&mut requester, entity, &grid);
				node.dirtied.push(grid);
			}
		}
	}
}

pub(crate) fn dirty_grid_masses(node: Single<&mut GridMassNode>, mut dirtier: DataDirtier<GridMass>) {
	let mut node = node.into_inner();
	if node.dirtied.is_empty() { return; }
	let tick = dirtier.current_tick();
	for grid in std::mem::take(&mut node.dirtied) {
		dirtier.mark_dirty(&grid, tick, None);
	}
}
