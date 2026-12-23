use bevy::ecs::component::ComponentIdFor;
use bevy::ecs::query::QueryFilter;
use bevy::ecs::system::SystemParam;
use bevy::math::{IVec3, UVec3, Vec3};
use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, Task, futures::check_ready};
use bevy_trait_query::RegisterExt;
use bile_components::{AddComponentData, ComponentData};
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DataType, DirtyState, ParamId,
	simple::{api as simple_api, diff::{self as diff_api, BileRegisterDiff, DiffApplyArgs}},
	streaming::api as streaming_api,
};
use bile_tiles::{BileTilesSchedule, BileTilesSystemSet, DesireForClass, RegisterTileBvh, RegisterTileClass, TileKey, TileSceneQuery};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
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
	Request(ParamId, OccupancyParams),
	Cancel(ParamId),
}

struct OccupancyTileState {
	param_id: ParamId,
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
	by_param: FxHashMap<ParamId, OccupancyParams>,
	tiles_by_voxels: FxHashMap<VoxelRequest, FxHashSet<OccupancyParams>>,
	building: FxHashSet<OccupancyParams>,
	dirtied: Vec<(ParamId, Option<VoxelEdit>)>,
	diff_passes: Vec<diff_api::StorageDiffPassDataArgs<OccupancyTile>>,
}

impl OccupancyTileNode {
	fn start_build(&mut self, tile: OccupancyParams, voxels: Vec<VoxelRegion>) {
		let Some(state) = self.tiles.get_mut(&tile) else { return };
		state.waiting = false;
		state.build = Some(AsyncComputeTaskPool::get().spawn(async move { build_occupancy_tile(tile.1, &voxels) }));
		self.building.insert(tile);
	}

	fn mark_tiles_waiting(&mut self, voxels: VoxelRequest) {
		for tile in self.tiles_by_voxels.get(&voxels).into_iter().flatten() {
			let Some(state) = self.tiles.get_mut(tile) else { continue };
			state.build = None;
			self.building.remove(tile);
			state.waiting = true;
		}
	}
}

impl simple_api::SimpleFulfillerAPI<OccupancyTile> for OccupancyTileNode {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, OccupancyTile>]) -> SmallVec<[Option<f32>; 4]> {
		smallvec::smallvec![Some(1.0); requests.len()]
	}

	fn request(&mut self, requests: &mut Vec<simple_api::RequestArgs<OccupancyTile>>) {
		for simple_api::RequestArgs { param_id, params, .. } in requests.drain(..) {
			self.events.push(OccupancyNodeEvent::Request(param_id, params));
		}
	}

	fn cancel(&mut self, cancels: &[simple_api::CancelArgs]) {
		for cancel in cancels {
			if cancel.latest != DirtyState::UpToDate || cancel.oldest.is_some() { continue; }
			self.dirtied.retain(|&(d_param_id, _)| d_param_id != cancel.param_id);
			self.events.push(OccupancyNodeEvent::Cancel(cancel.param_id));
		}
	}
}

impl diff_api::DiffApplyingNode<OccupancyTile> for OccupancyTileNode {
	fn diff_cost(&self, requests: &[diff_api::CostArgs<'_, OccupancyTile>]) -> SmallVec<[Option<f32>; 4]> {
		smallvec::smallvec![Some(0.5); requests.len()]
	}

	fn apply(&mut self, requests: &mut Vec<DiffApplyArgs<OccupancyTile>>) {
		for DiffApplyArgs { param_id, params: tile, data: mut output, diffs: edits, last_applied_tick } in requests.drain(..) {
			for edit in &edits {
				edit.edit().apply_to_occupancy(tile.1.region, &mut output.get_or_insert_default().tree);
			}
			self.diff_passes.push(diff_api::StorageDiffPassDataArgs { param_id, last_applied_tick, data: output });
		}
	}
}

impl streaming_api::SimpleRequesterAPI<VoxelData> for OccupancyTileNode {
	fn push(&mut self, pushes: &mut Vec<streaming_api::PushArgs<VoxelData>>) {
		for streaming_api::PushArgs { stream_id, param_id, dirty_state, data } in pushes.drain(..) {
			self.voxels.push_data(stream_id, param_id, dirty_state, data);
		}
	}

	fn finish(&mut self, finishes: &[streaming_api::FinishArgs]) {
		for finish in finishes {
			self.voxels.finish_data(finish.stream_id, finish.param_id);
		}
	}

	fn dirty_data(&mut self, dirtied: &[streaming_api::DirtyDataArgs<'_, VoxelData>]) {
		for dirty in dirtied {
			self.voxels.dirty_data(dirty.param_id, dirty.diff);
		}
	}
}

fn update_occupancy_tiles(
	node: Single<(Entity, &mut OccupancyTileNode)>,
	mut requester: streaming_api::Requester<VoxelData>,
	mut passer: simple_api::DataPasser<OccupancyTile>,
) {
	let (entity, node) = node.into_inner();
	let node = node.into_inner();
	let mut to_cancel: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
	let mut to_request: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
	for event in std::mem::take(&mut node.events) {
		match event {
			OccupancyNodeEvent::Request(param_id, tile) => {
				node.by_param.insert(param_id, tile);
				let state = node.tiles.entry(tile).or_insert_with(|| {
					assert_eq!(tile.1.lod, 0, "occupancy tiles must use LOD 0");
					let voxels = VoxelRequest { grid: tile.0, area: tile.1.region, lod: 0, voxel_type: None };
					node.tiles_by_voxels.entry(voxels).or_default().insert(tile);
					OccupancyTileState { param_id, voxels, waiting: false, passed: false, build: None }
				});
				state.param_id = param_id;
				if state.waiting || state.build.is_some() { continue; }
				let voxels = state.voxels;
				state.waiting = true;
				to_request.push(voxels);
			}
			OccupancyNodeEvent::Cancel(param_id) => {
				let Some(tile) = node.by_param.remove(&param_id) else { continue };
				node.building.remove(&tile);
				let Some(state) = node.tiles.remove(&tile) else { continue };
				let Some(tiles) = node.tiles_by_voxels.get_mut(&state.voxels) else { continue };
				tiles.remove(&tile);
				if tiles.is_empty() {
					node.tiles_by_voxels.remove(&state.voxels);
					to_cancel.push(state.voxels);
				}
			}
		}
	}
	if !to_cancel.is_empty() {
		let cancel_refs: SmallVec<[&VoxelRequest; 8]> = to_cancel.iter().collect();
		node.voxels.cancel(&mut requester, entity, &cancel_refs);
	}
	if !to_request.is_empty() {
		node.voxels.request_fresh(&mut requester, entity, &to_request);
	}

	let mut rebuild_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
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
					let state = &node.tiles[&tile];
					if applies && state.passed {
						node.dirtied.push((state.param_id, edit.clone()));
					} else {
						if state.passed { node.dirtied.push((state.param_id, None)); }
						rebuild = true;
					}
				}
				if rebuild {
					node.mark_tiles_waiting(voxels);
					rebuild_requests.push(voxels);
				}
			}
		}
	}
	if !rebuild_requests.is_empty() {
		node.voxels.request_fresh(&mut requester, entity, &rebuild_requests);
	}

	let mut passes: Vec<simple_api::StoragePassDataArgs<OccupancyTile>> = Vec::new();
	for tile in std::mem::take(&mut node.building) {
		let Some(state) = node.tiles.get_mut(&tile) else { continue };
		let Some(build) = &mut state.build else { continue };
		let Some(output) = check_ready(build) else {
			node.building.insert(tile);
			continue;
		};
		state.build = None;
		state.passed = true;
		passes.push(simple_api::StoragePassDataArgs {
			param_id: state.param_id,
			dirty_state: DirtyState::UpToDate,
			data: output,
		});
	}
	if !passes.is_empty() {
		passer.pass_data(entity, &mut passes);
		passes.clear();
	}
}

fn dirty_occupancy_tiles(
	node: Single<&mut OccupancyTileNode>,
	mut dirtier: simple_api::DataDirtier<OccupancyTile>,
) {
	let mut node = node.into_inner();
	if node.dirtied.is_empty() { return; }
	let tick = dirtier.current_tick();
	let dirtied_items = std::mem::take(&mut node.dirtied);
	let dirtied: SmallVec<[simple_api::DirtyDataArgs<'_, OccupancyTile>; 8]> = dirtied_items.iter()
		.map(|(param_id, edit)| simple_api::DirtyDataArgs { param_id: *param_id, last_clean_tick: tick, diff: edit.as_ref() })
		.collect();
	dirtier.mark_dirty(&dirtied);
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

fn pass_diff_occupancy_tiles(
	mut node: Single<&mut OccupancyTileNode>,
	mut passer: diff_api::DataPasser<OccupancyTile>,
) {
	if !node.diff_passes.is_empty() {
		passer.pass_data(&mut node.diff_passes);
		node.diff_passes.clear();
	}
}

#[derive(Default)]
pub struct VoxelQueryPlugin;

impl Plugin for VoxelQueryPlugin {
	fn build(&self, app: &mut App) {
		app.world_mut().register_component::<OccupancyTileClass>();
		app.world_mut().spawn((Name::new("OccupancyTileNode"), OccupancyTileNode::default()));
		app.register_tile_class::<OccupancyTileClass>()
			.register_tile_bvh::<With<OccupancyTileData>>()
			.add_component_data::<OccupancyTile>()
			.register_component_as::<dyn simple_api::FulfillerAPI<OccupancyTile>, OccupancyTileNode>()
			.register_diff_applier::<OccupancyTile, OccupancyTileNode>()
			.register_component_as::<dyn streaming_api::RequesterAPI<VoxelData>, OccupancyTileNode>()
			.add_systems(BileTilesSchedule, decide_occupancy_components.in_set(BileTilesSystemSet::UpdateWantedComponents))
			.add_systems(BileDataSchedule, (
				dirty_occupancy_tiles.in_set(BileDataSystemSet::PropagateDirty),
				update_occupancy_tiles.in_set(BileDataSystemSet::Request),
				pass_diff_occupancy_tiles.in_set(BileDataSystemSet::PassData),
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
	tile_scene: TileSceneQuery<'w, 's, With<OccupancyTileData>, (With<Grid>, GridFilter)>,
	tiles: Query<'w, 's, &'static OccupancyTileData>,
}

impl<'w, 's, GridFilter> VoxelWorldQueryParam<'w, 's, GridFilter>
where
	GridFilter: QueryFilter + 'static,
{
	pub fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: Option<f32>) -> Option<VoxelWorldRaycastHit> {
		let direction = direction.normalize_or_zero();
		if direction == Vec3::ZERO { return None; }

		let mut best: Option<VoxelWorldRaycastHit> = None;
		self.tile_scene.raycast(origin, direction, max_distance, |hit| {
			let occupancy = self.tiles.get(hit.tile).ok()?;
			let (tile_voxel, normal, distance) = occupancy.tree.raycast(&hit.tile_ray, hit.max_distance)?;
			if best.is_none_or(|b| distance < b.distance) {
				best = Some(VoxelWorldRaycastHit {
					grid: hit.node,
					voxel_pos: hit.tile_origin + tile_voxel.as_ivec3(),
					normal: normal.as_ivec3(),
					world_position: origin + direction * distance,
					distance,
				});
			}
			Some(distance)
		});
		best
	}
}
