pub mod gpu_data;
pub mod marching_cubes;
pub mod tile_data;
pub mod voxel_camera;

mod extract;
mod mc33_table;
mod model;
mod render_node;
mod renderer_resource;
mod shader_sources;

use bevy::app::{App, Plugin};
use bevy::core_pipeline::core_3d::Opaque3d;
use bevy::ecs::component::ComponentIdFor;
use bevy::prelude::*;
use bevy::render::{
	ExtractSchedule, Render, RenderApp, RenderSystems,
	render_phase::AddRenderCommand,
};
use bile_components::AddComponentData;
use bile_tiles::{BileTilesSchedule, BileTilesSystemSet, DesireForClass, RegisterTileClass, TileKey};
use ::tile_data::TileVoxelReducerRegistry;
use voxel_gpu::{SlangShader, SlangShaderSettings};

#[derive(Component)]
pub struct MarchingShader;

fn decide_marching_components(
	mut commands: Commands,
	class: ComponentIdFor<tile_data::MarchingTileClass>,
	tiles: Query<(Entity, &TileKey, &ChildOf), Added<tile_data::MarchingTileClass>>,
) {
	let class_id = class.get();
	for (entity, &tile_key, child_of) in &tiles {
		commands.entity(entity).add_desired_component::<tile_data::MarchingTile>(class_id, (child_of.parent(), tile_key));
	}
}

#[derive(Default)]
pub struct VoxelMarchingRendererPlugin;

pub struct VoxelMarchingTilesPlugin<M: 'static>(std::marker::PhantomData<fn() -> M>);

impl<M: 'static> Default for VoxelMarchingTilesPlugin<M> {
	fn default() -> Self { Self(std::marker::PhantomData) }
}

impl<M: Component> Plugin for VoxelMarchingTilesPlugin<M> {
	fn build(&self, app: &mut App) {
		let Some(render_app) = app.get_sub_app_mut(RenderApp) else { return };
		render_app.add_systems(ExtractSchedule, extract::extract_marching_scene::<M>);
	}
}

impl Plugin for VoxelMarchingRendererPlugin {
	fn build(&self, app: &mut App) {
		bevy::asset::embedded_asset!(app, "shaders/marching_cubes.slang");
		let settings = shader_sources::asset_settings();
		let shader = app.world().resource::<AssetServer>()
			.load_builder()
			.with_settings(move |current: &mut SlangShaderSettings| *current = settings.clone())
			.load(shader_sources::ROOT_SHADER_ASSET);
		app.world_mut().register_component::<tile_data::MarchingTileClass>();
		app.init_resource::<gpu_data::MarchingWorldGpuData>()
			.init_resource::<TileVoxelReducerRegistry>()
			.register_tile_class::<tile_data::MarchingTileClass>()
			.add_component_data::<tile_data::MarchingTile>()
			.add_systems(BileTilesSchedule, decide_marching_components.in_set(BileTilesSystemSet::UpdateWantedComponents))
			.add_systems(Update, gpu_data::collect_marching_gpu_garbage);

		tile_data::register(app);

		let Some(render_app) = app.get_sub_app_mut(RenderApp) else { return };
		render_app.world_mut().spawn((MarchingShader, SlangShader::new(shader)));
		render_app
			.add_render_command::<Opaque3d, render_node::DrawMarchingCommands>()
			.add_systems(
				Render,
				(
					render_node::queue_marching_phase.in_set(RenderSystems::Queue),
					render_node::prepare_marching_view_bind_groups.in_set(RenderSystems::PrepareBindGroups),
				),
			);
	}

	fn finish(&self, app: &mut App) {
		let gpu = app.world().resource::<gpu_data::MarchingWorldGpuData>().clone();
		gpu.initialize(app.world().resource(), app.world().resource());
		let Some(render_app) = app.get_sub_app_mut(RenderApp) else { return };
		render_app.init_resource::<renderer_resource::MarchingRendererResource>();
	}
}
