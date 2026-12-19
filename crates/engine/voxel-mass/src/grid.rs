use std::collections::HashMap;

use bevy::prelude::*;
use bile_components::ComponentData;
use bile_data::{
	DataType, DirtyState, ParamId,
	simple::api as simple_api,
	streaming::api as streaming_api,
};
use smallvec::SmallVec;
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
	param_ids: HashMap<GridId, ParamId>,
	by_param: HashMap<ParamId, GridId>,
	requested: Vec<GridId>,
	cancelled: Vec<ParamId>,
	masses: HashMap<GridId, GridMassProperties>,
	dirtied: Vec<ParamId>,
}

impl simple_api::SimpleFulfillerAPI<GridMass> for GridMassNode {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, GridMass>]) -> SmallVec<[Option<f32>; 4]> {
		smallvec::smallvec![Some(1.0); requests.len()]
	}

	fn request(&mut self, requests: &mut [Option<simple_api::RequestArgs<GridMass>>]) {
		for request in requests {
			let Some(simple_api::RequestArgs { param_id, params, .. }) = request.take() else { continue };
			self.param_ids.insert(params, param_id);
			self.by_param.insert(param_id, params);
			self.requested.push(params);
		}
	}

	fn cancel(&mut self, cancels: &[simple_api::CancelArgs]) {
		for cancel in cancels {
			// It only passes up to date mass, so it stops when everything is cancelled
			if cancel.latest != DirtyState::UpToDate || cancel.oldest.is_some() { continue; }
			self.dirtied.retain(|&id| id != cancel.param_id);
			self.cancelled.push(cancel.param_id);
		}
	}
}

impl streaming_api::SimpleRequesterAPI<GridMassParts> for GridMassNode {
	fn push(&mut self, pushes: &mut [Option<streaming_api::PushArgs<GridMassParts>>]) {
		for push in pushes {
			let Some(streaming_api::PushArgs { stream_id, param_id, dirty_state, data: part }) = push.take() else { continue };
			self.gatherer.push_data(stream_id, param_id, dirty_state, part);
		}
	}

	fn finish(&mut self, finishes: &[streaming_api::FinishArgs]) {
		for finish in finishes {
			self.gatherer.finish_data(finish.stream_id, finish.param_id);
		}
	}

	fn dirty_data(&mut self, dirtied: &[streaming_api::DirtyDataArgs<'_, GridMassParts>]) {
		for dirty in dirtied {
			self.gatherer.dirty_data(dirty.param_id, dirty.diff);
		}
	}
}

pub(crate) fn update_grid_masses(
	node: Single<(Entity, &mut GridMassNode)>,
	mut requester: streaming_api::Requester<GridMassParts>,
	mut passer: simple_api::DataPasser<GridMass>,
) {
	let (entity, node) = node.into_inner();
	let node = node.into_inner();
	let cancelled = std::mem::take(&mut node.cancelled);
	if !cancelled.is_empty() {
		let mut cancel_grids: SmallVec<[GridId; 8]> = SmallVec::new();
		for param_id in cancelled {
			let Some(grid) = node.by_param.remove(&param_id) else { continue };
			if node.param_ids.get(&grid) == Some(&param_id) {
				node.param_ids.remove(&grid);
			}
			node.masses.remove(&grid);
			cancel_grids.push(grid);
		}
		if !cancel_grids.is_empty() {
			let cancel_refs: SmallVec<[&GridId; 8]> = cancel_grids.iter().collect();
			node.gatherer.cancel(&mut requester, entity, &cancel_refs);
		}
	}

	let mut to_pass: SmallVec<[(ParamId, Option<GridMassProperties>); 8]> = SmallVec::new();
	let mut to_request: SmallVec<[GridId; 8]> = SmallVec::new();
	for grid in std::mem::take(&mut node.requested) {
		match node.masses.get(&grid) {
			Some(mass) => if let Some(&param_id) = node.param_ids.get(&grid) {
				to_pass.push((param_id, Some(*mass)));
			},
			None => to_request.push(grid),
		}
	}
	if !to_request.is_empty() {
		node.gatherer.request(&mut requester, entity, &to_request);
	}

	let mut to_restart: SmallVec<[GridId; 8]> = SmallVec::new();
	for gathered in node.gatherer.update(&mut requester, entity) {
		match gathered {
			Gathered::Complete(grid, parts) => {
				let mass = GridMassProperties::from_parts(&parts);
				node.masses.insert(grid, mass);
				if let Some(&param_id) = node.param_ids.get(&grid) {
					to_pass.push((param_id, Some(mass)));
				}
			}
			Gathered::Dirty(grid, Some(delta)) => {
				let Some(mass) = node.masses.get_mut(&grid) else { continue };
				mass.apply(&delta);
				if let Some(&param_id) = node.param_ids.get(&grid) {
					node.dirtied.push(param_id);
				}
			}
			Gathered::Dirty(grid, None) => {
				node.masses.remove(&grid);
				to_restart.push(grid);
				if let Some(&param_id) = node.param_ids.get(&grid) {
					node.dirtied.push(param_id);
				}
			}
		}
	}
	if !to_restart.is_empty() {
		let restart_refs: SmallVec<[&GridId; 8]> = to_restart.iter().collect();
		node.gatherer.restart(&mut requester, entity, &restart_refs);
	}
	if !to_pass.is_empty() {
		let mut passes: SmallVec<[Option<simple_api::StoragePassDataArgs<GridMass>>; 8]> = to_pass.iter()
			.map(|&(param_id, mass)| Some(simple_api::StoragePassDataArgs {
				fulfiller: entity,
				param_id,
				dirty_state: DirtyState::UpToDate,
				data: mass,
			}))
			.collect();
		passer.pass_data(&mut passes);
	}
}

pub(crate) fn dirty_grid_masses(node: Single<&mut GridMassNode>, mut dirtier: simple_api::DataDirtier<GridMass>) {
	let mut node = node.into_inner();
	if node.dirtied.is_empty() { return; }
	let tick = dirtier.current_tick();
	let dirtied_ids = std::mem::take(&mut node.dirtied);
	let dirtied: SmallVec<[simple_api::DirtyDataArgs<'_, GridMass>; 8]> = dirtied_ids.iter()
		.map(|&param_id| simple_api::DirtyDataArgs { param_id, last_clean_tick: tick, diff: None })
		.collect();
	dirtier.mark_dirty(&dirtied);
}
