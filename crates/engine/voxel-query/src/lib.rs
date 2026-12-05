use std::collections::HashSet;

use bevy::ecs::component::ComponentIdFor;
use bevy::ecs::query::QueryFilter;
use bevy::ecs::system::SystemParam;
use bevy::math::{IVec3, Quat, UVec3, Vec3};
use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, Task, futures::check_ready};
use bevy_trait_query::RegisterExt;
use bile_components::{AddComponentData, ComponentData};
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DataType, DirtyState, Request,
	simple::{self, api::{FulfillerAPI, SimpleFulfillerAPI}, diff::BileRegisterDiff},
	streaming::api::{Requester, RequesterAPI, SimpleRequesterAPI, StreamId},
};
use bile_tiles::{BileTilesSchedule, BileTilesSystemSet, DesireForClass, RegisterTileClass, TileKey};
use rustc_hash::{FxHashMap, FxHashSet};
use voxel_data::bvh::BVH;
use voxel_data::grid::{Grid, GridId};
use voxel_sources::{Gathered, StreamGatherer, VoxelData, VoxelRegion, VoxelRequest, edit::VoxelEdit};
use voxel_trees::grid_tree::{GridTree64, U16Cell};
use voxel_trees::views::GridTreeView;

pub type OccupancyTree = GridTree64<U16Cell>;

#[derive(Component, Default)]
pub struct OccupancyTileClass;

#[derive(Component, Debug, Default, Clone)]
pub struct OccupancyTileData {
	pub tree: OccupancyTree,
}

type OccupancyParams = (GridId, TileKey);

struct OccupancyTile;

impl DataType for OccupancyTile {
	type Params = OccupancyParams;
	type Data = Option<OccupancyTileData>;
	type Diff = VoxelEdit;
}

impl ComponentData for OccupancyTile {
	type Component = OccupancyTileData;
}

fn build_occupancy_tile(key: TileKey, inputs: &[VoxelRegion]) -> Option<OccupancyTileData> {
	let tile_region = key.region;
	let mut areas = Vec::new();
	for input in inputs {
		assert_eq!(input.lod, 0, "occupancy tile source returned a nonzero LOD");
		let offset = input.area.min() - tile_region.min();
		for (origin, size, _) in input.voxels.grid_tree() {
			let origin = offset + origin.as_ivec3();
			assert!(origin.cmpge(IVec3::ZERO).all(), "occupancy source data starts before its requested tile");
			areas.push((origin.as_uvec3(), UVec3::splat(size), 0u16));
		}
	}

	if areas.is_empty() { return None; }
	let mut tree = OccupancyTree::default();
	tree.add_areas(&areas);
	Some(OccupancyTileData { tree })
}

enum OccupancyNodeEvent {
	Request(OccupancyParams),
	Cancel(OccupancyParams),
}

struct OccupancyTileState {
	voxels: VoxelRequest,
	waiting: bool,
	passed: bool,
	build: Option<Task<Option<OccupancyTileData>>>,
}

#[derive(Component, Default)]
struct OccupancyTileNode {
	events: Vec<OccupancyNodeEvent>,
	voxels: StreamGatherer<VoxelData>,
	tiles: FxHashMap<OccupancyParams, OccupancyTileState>,
	tiles_by_voxels: FxHashMap<VoxelRequest, FxHashSet<OccupancyParams>>,
	building: FxHashSet<OccupancyParams>,
	dirtied: Vec<(OccupancyParams, Option<VoxelEdit>)>,
}

impl OccupancyTileNode {
	fn start_build(&mut self, tile: OccupancyParams, voxels: Vec<VoxelRegion>) {
		let Some(state) = self.tiles.get_mut(&tile) else { return };
		state.waiting = false;
		state.build = Some(AsyncComputeTaskPool::get().spawn(async move { build_occupancy_tile(tile.1, &voxels) }));
		self.building.insert(tile);
	}

	fn request_voxels(&mut self, voxels: VoxelRequest, entity: Entity, requester: &mut Requester<VoxelData>) {
		for tile in self.tiles_by_voxels.get(&voxels).into_iter().flatten() {
			let Some(state) = self.tiles.get_mut(tile) else { continue };
			state.build = None;
			self.building.remove(tile);
			state.waiting = true;
		}
		self.voxels.request_fresh(requester, entity, voxels);
	}
}

impl SimpleFulfillerAPI<OccupancyTile> for OccupancyTileNode {
	fn cost(&self, _request: &Request<OccupancyTile>) -> Option<f32> { Some(1.0) }

	fn request(&mut self, request: Request<OccupancyTile>) {
		self.events.push(OccupancyNodeEvent::Request(request.params));
	}

	fn cancel(&mut self, params: &OccupancyParams, latest: DirtyState, oldest: Option<u64>) {
		if latest != DirtyState::UpToDate || oldest.is_some() { return; }
		self.events.push(OccupancyNodeEvent::Cancel(*params));
	}
}

impl simple::diff::DiffApplyingNode<OccupancyTile> for OccupancyTileNode {
	fn diff_cost(&self, _request: &Request<OccupancyTile>, _edits: &[VoxelEdit]) -> Option<f32> {
		Some(0.5)
	}

	fn apply(&mut self, tile: &OccupancyParams, output: &mut Option<OccupancyTileData>, edits: Vec<VoxelEdit>) -> bool {
		for edit in &edits {
			edit.edit().apply_to_occupancy(tile.1.region, &mut output.get_or_insert_default().tree);
		}
		true
	}
}

impl SimpleRequesterAPI<VoxelData> for OccupancyTileNode {
	fn push(&mut self, stream_id: StreamId, params: &VoxelRequest, dirty_state: DirtyState, data: VoxelRegion) {
		self.voxels.push_data(stream_id, params, dirty_state, data);
	}

	fn finish(&mut self, stream_id: StreamId, params: &VoxelRequest) {
		self.voxels.finish_data(stream_id, params);
	}

	fn dirty_data(&mut self, params: &VoxelRequest, _last_clean_tick: u64, edit: Option<&VoxelEdit>) {
		self.voxels.dirty_data(params, edit);
	}
}

fn update_occupancy_tiles(
	node: Single<(Entity, &mut OccupancyTileNode)>,
	mut requester: Requester<VoxelData>,
	mut passer: simple::api::DataPasser<OccupancyTile>,
) {
	let (entity, node) = node.into_inner();
	let node = node.into_inner();
	for event in std::mem::take(&mut node.events) {
		match event {
			OccupancyNodeEvent::Request(tile) => {
				let state = node.tiles.entry(tile).or_insert_with(|| {
					assert_eq!(tile.1.lod, 0, "occupancy tiles must use LOD 0");
					let voxels = VoxelRequest { grid: tile.0, area: tile.1.region, lod: 0, voxel_type: None };
					node.tiles_by_voxels.entry(voxels).or_default().insert(tile);
					OccupancyTileState { voxels, waiting: false, passed: false, build: None }
				});
				if state.waiting || state.build.is_some() { continue; }
				let voxels = state.voxels;
				state.waiting = true;
				node.voxels.request_fresh(&mut requester, entity, voxels);
			}
			OccupancyNodeEvent::Cancel(tile) => {
				node.building.remove(&tile);
				let Some(state) = node.tiles.remove(&tile) else { continue };
				let Some(tiles) = node.tiles_by_voxels.get_mut(&state.voxels) else { continue };
				tiles.remove(&tile);
				if tiles.is_empty() {
					node.tiles_by_voxels.remove(&state.voxels);
					node.voxels.cancel(&mut requester, entity, &state.voxels);
				}
			}
		}
	}

	for gathered in node.voxels.update(&mut requester, entity) {
		match gathered {
			Gathered::Complete(voxels, data) => {
				let Some(tiles) = node.tiles_by_voxels.get(&voxels) else { continue };
				let waiting: Vec<_> = tiles.iter().copied().filter(|tile| node.tiles[tile].waiting).collect();
				for tile in waiting {
					node.start_build(tile, data.clone());
				}
			}
			Gathered::Dirty(voxels, edit) => {
				let Some(tiles) = node.tiles_by_voxels.get(&voxels) else { continue };
				let tiles: Vec<_> = tiles.iter().copied().collect();
				let applies = edit.is_some();
				let mut rebuild = false;
				for tile in tiles {
					let passed = node.tiles[&tile].passed;
					if applies && passed {
						node.dirtied.push((tile, edit.clone()));
					} else {
						if passed { node.dirtied.push((tile, None)); }
						rebuild = true;
					}
				}
				if rebuild {
					node.request_voxels(voxels, entity, &mut requester);
				}
			}
		}
	}

	for tile in std::mem::take(&mut node.building) {
		let Some(state) = node.tiles.get_mut(&tile) else { continue };
		let Some(build) = &mut state.build else { continue };
		let Some(output) = check_ready(build) else {
			node.building.insert(tile);
			continue;
		};
		state.build = None;
		state.passed = true;
		passer.pass_data(entity, &tile, DirtyState::UpToDate, output);
	}
}

fn dirty_occupancy_tiles(
	node: Single<&mut OccupancyTileNode>,
	mut dirtier: simple::api::DataDirtier<OccupancyTile>,
) {
	let mut node = node.into_inner();
	if node.dirtied.is_empty() { return; }
	let tick = dirtier.current_tick();
	for (tile, edit) in std::mem::take(&mut node.dirtied) {
		dirtier.mark_dirty(&tile, tick, edit.as_ref());
	}
}

fn decide_occupancy_components(
	mut commands: Commands,
	class: ComponentIdFor<OccupancyTileClass>,
	tiles: Query<(Entity, &TileKey, &ChildOf), Added<OccupancyTileClass>>,
) {
	let class_id = class.get();
	for (entity, &tile_key, child_of) in &tiles {
		commands.entity(entity).add_desired_component::<OccupancyTile>(class_id, (child_of.parent(), tile_key));
	}
}

#[derive(Default)]
pub struct VoxelQueryPlugin;

impl Plugin for VoxelQueryPlugin {
	fn build(&self, app: &mut App) {
		app.world_mut().register_component::<OccupancyTileClass>();
		app.world_mut().spawn((Name::new("OccupancyTileNode"), OccupancyTileNode::default()));
		app.register_tile_class::<OccupancyTileClass>()
			.add_component_data::<OccupancyTile>()
			.register_component_as::<dyn FulfillerAPI<OccupancyTile>, OccupancyTileNode>()
			.register_diff_applier::<OccupancyTile, OccupancyTileNode>()
			.register_component_as::<dyn RequesterAPI<VoxelData>, OccupancyTileNode>()
			.add_systems(BileTilesSchedule, decide_occupancy_components.in_set(BileTilesSystemSet::UpdateWantedComponents))
			.add_systems(BileDataSchedule, (
				dirty_occupancy_tiles.in_set(BileDataSystemSet::PropagateDirty),
				update_occupancy_tiles.in_set(BileDataSystemSet::Request),
			));
	}
}

#[derive(Debug, Clone, Copy)]
pub struct VoxelWorldRaycastHit {
	pub grid: GridId,
	pub voxel_pos: IVec3,
	pub normal: IVec3,
	pub world_position: Vec3,
	pub distance: f32,
}

#[derive(SystemParam)]
pub struct VoxelWorldQueryParam<'w, 's, GridFilter = ()>
where
	GridFilter: QueryFilter + 'static,
{
	grids: Query<'w, 's, (Entity, &'static Grid), GridFilter>,
	tiles: Query<'w, 's, (&'static TileKey, &'static ChildOf, &'static OccupancyTileData, &'static GlobalTransform)>,
}

struct RaycastCandidate<'a> {
	key: TileKey,
	grid: GridId,
	occupancy: &'a OccupancyTileData,
	transform: Transform,
}

impl<'w, 's, GridFilter> VoxelWorldQueryParam<'w, 's, GridFilter>
where
	GridFilter: QueryFilter + 'static,
{
	pub fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: Option<f32>) -> Option<VoxelWorldRaycastHit> {
		let direction = direction.normalize_or_zero();
		if direction == Vec3::ZERO { return None; }

		let selected_grids: HashSet<_> = self.grids.iter().map(|(entity, _)| entity).collect();
		let candidates: Vec<_> = self.tiles.iter().filter_map(|(&key, child_of, occupancy, global)| {
			let grid = child_of.parent();
			if !selected_grids.contains(&grid) { return None; }
			let transform = global.compute_transform();
			if !transform.scale.abs_diff_eq(Vec3::ONE, 1e-5) { return None; }
			Some(RaycastCandidate { key, grid, occupancy, transform })
		}).collect();

		let bounds = candidates.iter().enumerate().filter_map(|(index, candidate)| {
			let bounds = candidate.occupancy.tree.occupied_bounds()?;
			let lo = bounds.min().as_vec3();
			let hi = bounds.end().as_vec3();
			Some((index, voxel_data::aabb::aabb_of_transformed_aabb(&candidate.transform, lo, hi)))
		}).collect();
		let bvh = BVH::new(bounds);
		let ray = Transform {
			translation: origin,
			rotation: Quat::from_rotation_arc(Vec3::Z, direction),
			scale: Vec3::ONE,
		};
		let mut best: Option<VoxelWorldRaycastHit> = None;

		for (index, bounds_distance) in bvh.raycast(&ray, max_distance) {
			if best.is_some_and(|hit| bounds_distance > hit.distance) { break; }
			let candidate = &candidates[index];
			let inverse_rotation = candidate.transform.rotation.inverse();
			let local_origin = inverse_rotation * (origin - candidate.transform.translation);
			let local_direction = inverse_rotation * direction;
			let local_ray = Transform {
				translation: local_origin,
				rotation: Quat::from_rotation_arc(Vec3::Z, local_direction),
				scale: Vec3::ONE,
			};
			let Some((tile_voxel, normal, distance)) = candidate.occupancy.tree.raycast(&local_ray, max_distance) else { continue };
			if best.is_some_and(|hit| hit.distance <= distance) { continue; }
			let tile_origin = candidate.key.region.min();
			best = Some(VoxelWorldRaycastHit {
				grid: candidate.grid,
				voxel_pos: tile_origin + tile_voxel.as_ivec3(),
				normal: normal.as_ivec3(),
				world_position: origin + direction * distance,
				distance,
			});
		}

		best
	}
}
