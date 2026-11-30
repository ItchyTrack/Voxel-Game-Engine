use bevy::ecs::entity::{EntityMapper, MapEntities};
use bevy::prelude::Event;
use serde::{Deserialize, Serialize};
use voxel_data::grid::GridId;
use voxel_sources::edit::GridEditId;

#[derive(Event, Clone, Debug, Serialize, Deserialize)]
pub(crate) struct RemoteGridEdit {
	pub grid: GridId,
	pub edit_id: GridEditId,
	pub edit: Box<[u8]>,
}

impl MapEntities for RemoteGridEdit {
	fn map_entities<M: EntityMapper>(&mut self, mapper: &mut M) { self.grid = mapper.get_mapped(self.grid); }
}
