use std::{
	any::TypeId,
	marker::PhantomData,
	sync::Arc,
};

use bevy::{
	ecs::component::ComponentIdFor,
	prelude::*,
	tasks::{AsyncComputeTaskPool, Task, futures::check_ready},
};
use bevy_trait_query::RegisterExt;
use bile_components::{AddComponentData, ComponentData, Want, WantCommands};
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DataType, DirtyState, Request,
	simple::{self, api::{FulfillerAPI, SimpleFulfillerAPI}, diff::BileRegisterDiff},
	streaming::api::{Requester, RequesterAPI, SimpleRequesterAPI, StreamId},
};
use bile_tiles::{BileTilesSchedule, BileTilesSystemSet, DesiredComponents, RegisterTileClass, TileKey};
use rustc_hash::{FxHashMap, FxHashSet};
use voxel_data::grid::GridId;
use voxel_sources::{Gathered, StreamGatherer, VoxelData, VoxelRegion, VoxelRequest, edit::VoxelEdit};

/// The grid and the tile within it.
pub type TileParams = (GridId, TileKey);

/// Bile data for a tile component built from voxels. Requested through the tile's class. An edit of the voxels is
/// passed on as the diff.
pub struct TileComponentData<C>(PhantomData<C>);

impl<C: Component + Clone> DataType for TileComponentData<C> {
	type Params = TileParams;
	type Data = Option<C>;
	type Diff = VoxelEdit;
}

impl<C: Component + Clone> ComponentData for TileComponentData<C> {
	type Component = C;
}

/// Builds a tile component from the voxels of a single [`VoxelRequest`].
pub trait VoxelTileBuilder: Send + Sync + 'static {
	type Output: Component + Clone;
	/// When true, built tiles are not built again when their voxels are edited, the edit is applied to them with
	/// [`Self::apply_edit`].
	const APPLIES_EDITS: bool = false;

	fn voxels(&self, grid: GridId, key: TileKey) -> VoxelRequest;
	fn build(&self, grid: GridId, key: TileKey, voxels: &[VoxelRegion]) -> Option<Self::Output>;

	fn apply_edit(&self, _grid: GridId, _key: TileKey, _output: &mut Option<Self::Output>, _edit: &VoxelEdit) {}
}

enum TileNodeEvent {
	Request(TileParams),
	Cancel(TileParams),
}

struct TileState<C> {
	voxels: VoxelRequest,
	waiting: bool,
	passed: bool,
	build: Option<Task<Option<C>>>,
}

/// A Bile node that produces `B::Output` for tiles by consuming [`VoxelData`].
#[derive(Component)]
pub struct VoxelTileNode<B: VoxelTileBuilder> {
	builder: Arc<B>,
	events: Vec<TileNodeEvent>,
	voxels: StreamGatherer<VoxelData>,
	tiles: FxHashMap<TileParams, TileState<B::Output>>,
	tiles_by_voxels: FxHashMap<VoxelRequest, FxHashSet<TileParams>>,
	building: FxHashSet<TileParams>,
	dirtied: Vec<(TileParams, Option<VoxelEdit>)>,
}

impl<B: VoxelTileBuilder> VoxelTileNode<B> {
	fn new(builder: B) -> Self {
		Self {
			builder: Arc::new(builder),
			events: Vec::new(),
			voxels: StreamGatherer::default(),
			tiles: FxHashMap::default(),
			tiles_by_voxels: FxHashMap::default(),
			building: FxHashSet::default(),
			dirtied: Vec::new(),
		}
	}

	fn start_build(&mut self, tile: TileParams, voxels: Vec<VoxelRegion>) {
		let Some(state) = self.tiles.get_mut(&tile) else { return };
		state.waiting = false;
		let builder = self.builder.clone();
		state.build = Some(AsyncComputeTaskPool::get().spawn(async move { builder.build(tile.0, tile.1, &voxels) }));
		self.building.insert(tile);
	}

	// The voxels are requested again for every tile that uses them, the delivered ones are gone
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

impl<B: VoxelTileBuilder> SimpleFulfillerAPI<TileComponentData<B::Output>> for VoxelTileNode<B> {
	fn cost(&self, _request: &Request<TileComponentData<B::Output>>) -> Option<f32> { Some(1.0) }

	fn request(&mut self, request: Request<TileComponentData<B::Output>>) {
		self.events.push(TileNodeEvent::Request(request.params));
	}

	fn cancel(&mut self, params: &TileParams, latest: DirtyState, oldest: Option<u64>) {
		// It only builds up to date tiles, so it stops when everything is cancelled
		if latest != DirtyState::UpToDate || oldest.is_some() { return; }
		self.events.push(TileNodeEvent::Cancel(*params));
	}
}

impl<B: VoxelTileBuilder> simple::diff::DiffApplyingNode<TileComponentData<B::Output>> for VoxelTileNode<B> {
	fn diff_cost(&self, _request: &Request<TileComponentData<B::Output>>, _edits: &[VoxelEdit]) -> Option<f32> {
		B::APPLIES_EDITS.then_some(0.5)
	}

	fn apply(&mut self, tile: &TileParams, output: &mut Option<B::Output>, edits: Vec<VoxelEdit>) -> bool {
		for edit in &edits {
			self.builder.apply_edit(tile.0, tile.1, output, edit);
		}
		true
	}
}

impl<B: VoxelTileBuilder> SimpleRequesterAPI<VoxelData> for VoxelTileNode<B> {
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

fn update_voxel_tiles<B: VoxelTileBuilder>(
	node: Single<(Entity, &mut VoxelTileNode<B>)>,
	mut requester: Requester<VoxelData>,
	mut passer: simple::api::DataPasser<TileComponentData<B::Output>>,
) {
	let (entity, node) = node.into_inner();
	let node = node.into_inner();
	for event in std::mem::take(&mut node.events) {
		match event {
			TileNodeEvent::Request(tile) => {
				let state = node.tiles.entry(tile).or_insert_with(|| {
					let voxels = node.builder.voxels(tile.0, tile.1);
					node.tiles_by_voxels.entry(voxels).or_default().insert(tile);
					TileState { voxels, waiting: false, passed: false, build: None }
				});
				if state.waiting || state.build.is_some() { continue; }
				let voxels = state.voxels;
				state.waiting = true;
				node.voxels.request_fresh(&mut requester, entity, voxels);
			}
			TileNodeEvent::Cancel(tile) => {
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
				// Built tiles that apply edits take the edit, the others are built again
				let applies = B::APPLIES_EDITS && edit.is_some();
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

fn dirty_voxel_tiles<B: VoxelTileBuilder>(
	node: Single<&mut VoxelTileNode<B>>,
	mut dirtier: simple::api::DataDirtier<TileComponentData<B::Output>>,
) {
	let mut node = node.into_inner();
	if node.dirtied.is_empty() { return; }
	let tick = dirtier.current_tick();
	for (tile, edit) in std::mem::take(&mut node.dirtied) {
		dirtier.mark_dirty(&tile, tick, edit.as_ref());
	}
}

#[derive(Resource, Default)]
struct RegisteredTileBuilders(FxHashSet<TypeId>);

pub trait TileBuilderAppExt {
	fn register_tile_builder<B: VoxelTileBuilder>(&mut self, builder: B) -> &mut Self;
	fn register_tile_class_component<Class: Component, C: Component + Clone>(&mut self) -> &mut Self;
}

impl TileBuilderAppExt for App {
	fn register_tile_builder<B: VoxelTileBuilder>(&mut self, builder: B) -> &mut Self {
		let newly_registered = self.world_mut()
			.get_resource_or_init::<RegisteredTileBuilders>()
			.0
			.insert(TypeId::of::<B::Output>());
		assert!(newly_registered, "tile builder already registered for {}", std::any::type_name::<B::Output>());
		self.world_mut().spawn((Name::new(std::any::type_name::<B>()), VoxelTileNode::new(builder)));
		self.add_component_data::<TileComponentData<B::Output>>()
			.register_component_as::<dyn FulfillerAPI<TileComponentData<B::Output>>, VoxelTileNode<B>>()
			.register_diff_applier::<TileComponentData<B::Output>, VoxelTileNode<B>>()
			.register_component_as::<dyn RequesterAPI<VoxelData>, VoxelTileNode<B>>()
			.add_systems(BileDataSchedule, (
				dirty_voxel_tiles::<B>.in_set(BileDataSystemSet::PropagateDirty),
				update_voxel_tiles::<B>.in_set(BileDataSystemSet::Request),
			))
	}

	fn register_tile_class_component<Class: Component, C: Component + Clone>(&mut self) -> &mut Self {
		self.world_mut().register_component::<Class>();
		self.world_mut().register_component::<C>();
		self.register_tile_class::<Class>()
			.add_systems(BileTilesSchedule, desire_class_component::<Class, C>.in_set(BileTilesSystemSet::UpdateWantedComponents))
	}
}

fn desire_class_component<Class: Component, C: Component + Clone>(
	mut commands: Commands,
	class: ComponentIdFor<Class>,
	component: ComponentIdFor<C>,
	mut tiles: Query<(Entity, &TileKey, &ChildOf, &mut DesiredComponents, Option<&mut Want<TileComponentData<C>>>), Added<Class>>,
) {
	let class_id = class.get();
	let component_id = component.get();
	for (entity, &key, child_of, mut desired_components, want) in &mut tiles {
		let already_desired = desired_components.is_component_desired(component_id);
		if !desired_components.add_desired(class_id, component_id) {
			continue;
		}
		let params = (child_of.parent(), key);
		if let Some(mut want) = want {
			assert!(want.params() == &params, "an entity can only want a component with one set of params");
			want.bypass_change_detection().increment();
		} else if !already_desired {
			commands.entity(entity).insert(Want::<TileComponentData<C>>::new(params));
		} else {
			commands.entity(entity).want::<TileComponentData<C>>(params);
		}
	}
}
