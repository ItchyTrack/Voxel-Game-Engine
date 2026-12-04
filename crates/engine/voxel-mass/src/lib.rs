mod body;
mod components;
mod edit;
mod grid;
mod inertia_tensor;
mod marker;
mod properties;
mod source;
mod voxel;

pub use components::{BodyMassInitialized, CenterOfMass, Mass, RotationalInertia, VoxelMass};
pub use edit::{GridEditMassAppExt, GridEditMassReaders, MassRange, edit_reservation_error};
pub use grid::{GridMass, GridMassNode, GridMassParts, GridMassProperties, MassDelta, MassPart};
pub use inertia_tensor::InertiaTensor;
pub use marker::MarkerGridType;
pub use properties::{BodyMassError, MassError, MassProperties};
pub use source::{ChunkMassTransferred, MassChanges, VoxelMassNode, VoxelMassSource, VoxelMassSourceAppExt};
pub use voxel::{VoxelMassAppExt, VoxelMassReaders, VoxelMassValue, mass_properties_of_voxels};

use bevy::prelude::*;
use bevy_trait_query::RegisterExt;
use bile_components::{AddComponentData, WantCommands};
use bile_data::{
	BileDataSchedule, BileDataSystemSet,
	simple::api::FulfillerAPI,
	streaming::{api::RequesterAPI, storage::BileAddStreamingStorage},
};
use voxel_data::{body::Body, grid::Grid};

#[derive(SystemSet, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VoxelMassSet {
	BodyAggregation,
}

#[derive(Resource, Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoxelMassAuthority(pub bool);

impl Default for VoxelMassAuthority {
	fn default() -> Self { Self(true) }
}

pub struct VoxelMassPlugin {
	pub authoritative: bool,
}

impl Default for VoxelMassPlugin {
	fn default() -> Self { Self { authoritative: true } }
}

impl Plugin for VoxelMassPlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<voxel_sources::VoxelSourcesPlugin>() {
			app.add_plugins(voxel_sources::VoxelSourcesPlugin);
		}
		app.world_mut().spawn((Name::new("Grid Mass Node"), GridMassNode::default()));
		app.insert_resource(VoxelMassAuthority(self.authoritative))
			.register_required_components::<Body, Mass>()
			.register_required_components::<Body, CenterOfMass>()
			.register_required_components::<Body, RotationalInertia>()
			.register_required_components::<Body, BodyMassError>()
			.register_required_components::<Body, BodyMassInitialized>()
			.init_resource::<VoxelMassReaders>()
			.init_resource::<GridEditMassReaders>()
			.add_message::<ChunkMassTransferred>()
			.add_streaming_storage::<GridMassParts>()
			.add_component_data::<GridMass>()
			.register_component_as::<dyn FulfillerAPI<GridMass>, GridMassNode>()
			.register_component_as::<dyn RequesterAPI<GridMassParts>, GridMassNode>()
			.add_observer(want_grid_mass)
			.add_systems(BileDataSchedule, (
				grid::dirty_grid_masses.in_set(BileDataSystemSet::PropagateDirty),
				grid::update_grid_masses.in_set(BileDataSystemSet::Request),
			))
			.add_systems(FixedUpdate, body::aggregate_body_mass_properties.in_set(VoxelMassSet::BodyAggregation));
	}
}

// Only the side that is authoritative for mass wants it
fn want_grid_mass(add: On<Add<Grid>>, authority: Res<VoxelMassAuthority>, mut commands: Commands) {
	if !authority.0 { return; }
	commands.entity(add.entity).want::<GridMass>(add.entity);
}
