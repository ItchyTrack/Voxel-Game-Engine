use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

use bevy::prelude::*;
use basic_voxel::{BasicVoxel, LodVoxel};
use tile_data::chunk_region;
use voxel_data::voxels::VoxelType;
use voxel_data::grid::{Grid, GridId};
use voxel_physics::{components::VoxelCollider, IsStatic, RigidBody};
use voxel_lightyear::ReplicateVoxels;
use voxel_mass::{MassError, MassPart, VoxelMass, VoxelMassReaders, VoxelMassSource, VoxelMassSourceAppExt};
use voxel_sources::{PresenceSink, SourceRequest, VoxelSink, VoxelSource, VoxelSourcesAppExt, edit::GridEditIdManager};
use voxel_streaming::bounds_of_chunks;
use voxel_tasks::AsyncPriorityTaskPool;

use super::generation::{build_planet_region, planet_mass_properties, planet_voxel, planet_lod_voxel};
use super::tiles::{planet_tiles, tile_has_chunk};

pub struct ProceduralPlanetPlugin;

impl Plugin for ProceduralPlanetPlugin {
	fn build(&self, app: &mut App) {
		let _ = planet_tiles();
		let grids = Arc::new(OnceLock::new());
		app.add_voxel_source(ProceduralPlanetSource { grids: grids.clone() })
			.add_voxel_mass_source::<ProceduralPlanetSource>()
			.insert_resource(PlanetGridMap { grids })
			.add_systems(Startup, spawn_planet);
	}
}

#[derive(Resource, Clone)]
struct PlanetGridMap {
	grids: Arc<OnceLock<HashMap<GridId, usize>>>,
}

struct ProceduralPlanetSource {
	grids: Arc<OnceLock<HashMap<GridId, usize>>>,
}

impl ProceduralPlanetSource {
	fn tile_index(&self, grid_id: GridId) -> Option<usize> {
		self.grids.get()?.get(&grid_id).copied()
	}
}

impl VoxelSource for ProceduralPlanetSource {
	fn serves(&self, grid: GridId) -> bool {
		self.tile_index(grid).is_some_and(|tile_index| planet_tiles().get(tile_index).is_some())
	}

	fn request_voxels(&mut self, request: SourceRequest, sink: VoxelSink) {
		let SourceRequest { request, owned_chunks, cancellation } = request;
		let Some(tile_index) = self.tile_index(request.grid) else { return };
		let Some(tile) = planet_tiles().get(tile_index) else { return };
		let owned_chunks: Vec<_> = owned_chunks.into_iter().filter(|&chunk| tile_has_chunk(tile, chunk)).collect();
		if owned_chunks.is_empty() { return; }
		let (region, lod, voxel_type) = (request.area, request.lod, request.voxel_type);

		let use_basic_voxel = match voxel_type {
			Some(id) if id == BasicVoxel::TYPE_INFO.id && lod == 0 => true,
			Some(id) if id == LodVoxel::TYPE_INFO.id => false,
			_ => lod == 0,
		};

		AsyncPriorityTaskPool::get().spawn(1.0, async move {
			let _span = bevy::log::info_span!("PlanetSource build").entered();
			let voxels = if use_basic_voxel {
				build_planet_region(tile_index, region, &owned_chunks, lod, &cancellation, planet_voxel)
			} else {
				build_planet_region(tile_index, region, &owned_chunks, lod, &cancellation, planet_lod_voxel)
			};
			if !cancellation.is_cancelled() && let Some(voxels) = voxels {
				sink.voxels(region, lod, voxels);
			}
		});
	}

	fn request_presence(&mut self, grid: GridId, sink: PresenceSink) {
		if let Some(tile_index) = self.tile_index(grid)
			&& let Some(tile) = planet_tiles().get(tile_index) {
			for &chunk in &tile.present_chunks {
				sink.region(chunk_region(chunk));
			}
		}
	}
}

fn spawn_planet(mut commands: Commands, grids: Res<PlanetGridMap>) {
	let parent = commands
		.spawn((
			RigidBody,
			IsStatic,
			Transform::from_xyz(0.0, 0.0, -2000.0)
		))
		.id();

	let mut grid_map = HashMap::with_capacity(planet_tiles().len());

	for tile in planet_tiles() {
		let rotation = Quat::from_mat3(&Mat3::from_cols(tile.axis_x, tile.axis_y, tile.normal));
		let transform = Transform {
			translation: tile.origin,
			rotation,
			scale: Vec3::ONE,
		};

		let grid_entity = commands
			.spawn((
				transform,
				Grid::new::<BasicVoxel>(),
				VoxelCollider,
				VoxelMass,
				GridEditIdManager::default(),
				ReplicateVoxels,
			))
			.id();
		if let Some(bounds) = bounds_of_chunks(tile.present_chunks.iter().copied()) {
			commands.entity(grid_entity).insert(bounds);
		}
		grid_map.insert(grid_entity, tile.index);
		commands.entity(parent).add_child(grid_entity);
	}

	let _ = grids.grids.set(grid_map);
}

impl VoxelMassSource for ProceduralPlanetSource {
	fn grid_mass(&mut self, grid: GridId, _readers: &VoxelMassReaders) -> Option<MassPart> {
		let tile = planet_tiles().get(self.tile_index(grid)?)?;
		Some(MassPart { properties: planet_mass_properties(tile), error: MassError::ZERO })
	}
}
