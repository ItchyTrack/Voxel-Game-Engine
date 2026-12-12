mod active_collision;
#[path = "collision/exact/narrowphase.rs"]
mod narrowphase;

pub mod collision;
pub mod components;
pub mod constraints;
pub mod integration;
pub mod math;
pub mod solving;
pub mod sparse_set;
pub mod transform_ext;

use bevy::prelude::*;
use voxel_mass::{BodyMassError, BodyMassInitialized, Mass};

pub use collision::{Collision, Collisions, CubeFeature, HalfCollision, PhysicsConsumer};
pub use components::{AngularVelocity, IsStatic, RigidBody, Velocity};
pub use constraints::BallJoint;
pub use integration::PhysicsIntegratedCenterOfMassTransform;
pub use solving::{Accelerations, Impulses};
pub use voxel_data::grid::GridId;

pub type PhysicsBodyId = voxel_data::body::BodyId;

/// When set to `true`, the solver is skipped each tick.
#[derive(Resource, Debug, Clone, Copy)]
pub struct FreezePhysics(pub bool);

impl Default for FreezePhysics {
	fn default() -> Self { Self(true) }
}

#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhysicsSimulationEnabled(pub bool);

/// System sets used by [`VoxelPhysicsPlugin`] inside `FixedUpdate`, run in order.
///
/// Game systems that push impulses, drag held bodies, etc. should run in
/// [`PhysicsSet::Apply`] so their effects are picked up the same step.
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PhysicsSet {
	/// Queue impulses, hold-targets, and constraint edits before physics stages.
	Apply,
	/// Broadphase + narrowphase; fills the [`Collisions`] resource.
	Collision,
	/// Integrates body state into [`PhysicsIntegratedCenterOfMassTransform`].
	Integration,
	/// Consumes collisions and integrated transforms to solve body motion.
	Solving,
}

pub trait VoxelPhysicsAppExt {
	fn add_physics_apply_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self;
	fn add_physics_collision_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self;
	fn add_physics_integration_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self;
	fn add_physics_solving_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self;
}

pub fn physics_not_frozen(freeze: Res<FreezePhysics>) -> bool { !freeze.0 }

/// Dynamic rigid bodies must have initialized mass with at most 1% mass uncertainty.
pub fn physics_mass_ready(
	bodies: Query<(&Mass, &BodyMassError, &BodyMassInitialized), (With<RigidBody>, Without<IsStatic>)>,
) -> bool {
	bodies.iter().all(|(mass, error, initialized)| {
		let maximum_error = error.0.mass_minus().max(error.0.mass_plus());
		initialized.0 && u128::from(maximum_error) * 100 <= u128::from(mass.0)
	})
}

pub fn run_tile_schedule(world: &mut World) {
	world.run_schedule(bile_tiles::BileTilesSchedule);
	world.run_schedule(bile_data::BileDataSchedule);
}

fn physics_simulation_enabled(enabled: Res<PhysicsSimulationEnabled>) -> bool { enabled.0 }

impl VoxelPhysicsAppExt for App {
	fn add_physics_apply_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self {
		self.add_systems(FixedUpdate, systems.in_set(PhysicsSet::Apply));
		self
	}

	fn add_physics_collision_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self {
		self.add_systems(FixedUpdate, systems.in_set(PhysicsSet::Collision));
		self
	}

	fn add_physics_integration_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self {
		self.add_systems(FixedUpdate, systems.in_set(PhysicsSet::Integration));
		self
	}

	fn add_physics_solving_systems<M>(
		&mut self,
		systems: impl bevy::ecs::schedule::IntoScheduleConfigs<bevy::ecs::system::ScheduleSystem, M>,
	) -> &mut Self {
		self.add_systems(FixedUpdate, systems.in_set(PhysicsSet::Solving));
		self
	}
}

pub struct VoxelPhysicsPlugin {
	pub simulation_enabled: bool,
}

impl Default for VoxelPhysicsPlugin {
	fn default() -> Self { Self { simulation_enabled: true } }
}

impl Plugin for VoxelPhysicsPlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<voxel_query::VoxelQueryPlugin>() {
			app.add_plugins(voxel_query::VoxelQueryPlugin);
		}
		if !app.is_plugin_added::<voxel_mass::VoxelMassPlugin>() {
			app.add_plugins(voxel_mass::VoxelMassPlugin::default());
		}
		app.init_resource::<FreezePhysics>()
			.insert_resource(PhysicsSimulationEnabled(self.simulation_enabled))
			.insert_resource(Time::<Fixed>::from_hz(120.0))
			.configure_sets(
				FixedUpdate,
				(
					PhysicsSet::Apply,
					PhysicsSet::Collision,
					PhysicsSet::Integration,
					PhysicsSet::Solving,
				)
					.chain()
					.after(voxel_mass::VoxelMassSet::BodyAggregation)
					.run_if(physics_simulation_enabled)
					.run_if(collision::chunk_requests::collision_tiles_ready)
					.run_if(physics_not_frozen)
					.run_if(physics_mass_ready),
			)
			.add_plugins((
				collision::exact::ExactPlugin,
				integration::semi_implicit_euler::SemiImplicitEulerPlugin,
				solving::avbd::AvbdPlugin,
			))
			.add_systems(Startup, |mut commands: Commands| { commands.spawn(PhysicsConsumer::default()); })
			.add_systems(
				FixedUpdate,
				(
					bile_scene::update_scene_bvhs,
					collision::chunk_requests::remove_stale_collision_requests,
					collision::chunk_requests::ensure_wanted_chunks,
					collision::chunk_requests::request_collision_chunks,
				)
					.chain()
					.run_if(physics_simulation_enabled)
					.before(PhysicsSet::Collision),
			)
			.add_systems(
				FixedUpdate,
				run_tile_schedule
					.run_if(physics_simulation_enabled)
					.after(collision::chunk_requests::request_collision_chunks)
					.before(collision::chunk_requests::receive_collision_tiles),
			)
			.add_systems(
				FixedUpdate,
				collision::chunk_requests::receive_collision_tiles
					.run_if(physics_simulation_enabled)
					.before(PhysicsSet::Apply),
			);
	}
}
