mod camera_tiles;
mod client_rendering;

pub use camera_tiles::{CameraTileLoader, CameraTileSettings, CameraTiles, FreezeCameraVoxelLoader, GridRenderClass};

use bevy::app::{PluginGroup, PluginGroupBuilder};
use bevy::prelude::*;
use bile_scene::SceneNode;
use bile_tiles::{TileDataPlugin, TileInstances, TileKey};
use voxel_data::{VoxelDataPlugin, body::Body, grid::Grid};
use voxel_gpu::GpuVoxelDataPlugin;
use voxel_lightyear::VoxelLightyearPlugins;
use voxel_mass::VoxelMassPlugin;
use voxel_physics::VoxelPhysicsPlugin;
use voxel_sources::VoxelSourcesPlugin;

use crate::client_rendering::ClientRenderingPlugins;

fn place_tile(add: On<Add<TileKey>>, keys: Query<&TileKey>, mut commands: Commands) {
	let Ok(key) = keys.get(add.entity) else { return };
	commands.entity(add.entity).insert(Transform::from_translation(key.min().as_vec3()));
}

#[derive(Default)]
struct VoxelTileSetupPlugin;

impl Plugin for VoxelTileSetupPlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<VoxelSourcesPlugin>() {
			app.add_plugins(VoxelSourcesPlugin);
		}
		if !app.is_plugin_added::<TileDataPlugin>() {
			app.add_plugins(TileDataPlugin);
		}
		app.register_required_components::<Body, SceneNode>();
		app.register_required_components::<Grid, SceneNode>();
		app.register_required_components::<Grid, TileInstances>();
		app.add_message::<bile_components::ComponentResolved>()
			.add_observer(place_tile)
			.add_systems(
				PostUpdate,
				bevy::transform::systems::propagate_transforms_for::<Added<TileKey>>
					.after(bevy::transform::TransformSystems::Propagate),
			);
	}
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum VoxelEngineMode {
	#[default]
	Server,
	Client,
	Host,
}

pub struct VoxelEnginePlugins {
	pub mode: VoxelEngineMode,
}

impl PluginGroup for VoxelEnginePlugins {
	fn build(self) -> PluginGroupBuilder {
		let group = PluginGroupBuilder::start::<Self>()
			.add(GpuVoxelDataPlugin)
			.add(VoxelDataPlugin)
			.add(VoxelTileSetupPlugin)
			.add(VoxelMassPlugin { authoritative: self.mode != VoxelEngineMode::Client })
			.add(VoxelPhysicsPlugin { simulation_enabled: self.mode != VoxelEngineMode::Client });

		match self.mode {
			VoxelEngineMode::Server => group.add_group(VoxelLightyearPlugins {
				enable_client_chunk_source: false,
				enable_server_chunk_source: true,
			}),
			VoxelEngineMode::Client => group
				.add_group(VoxelLightyearPlugins {
					enable_client_chunk_source: true,
					enable_server_chunk_source: false,
				})
				.add_group(ClientRenderingPlugins),
			VoxelEngineMode::Host => group
				.add_group(VoxelLightyearPlugins {
					enable_client_chunk_source: false,
					enable_server_chunk_source: true,
				})
				.add_group(ClientRenderingPlugins),
		}
	}
}
