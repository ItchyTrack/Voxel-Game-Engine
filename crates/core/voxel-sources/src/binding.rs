use bevy::prelude::*;
use voxel_data::grid::GridId;

use crate::{VoxelSource, VoxelSourceNode};

/// A source that serves the grids with its binding component.
pub trait GridBoundSource: VoxelSource {
	type Binding: Component + Clone;

	fn bind(&mut self, grid: GridId, binding: Self::Binding);
	fn unbind(&mut self, grid: GridId);
}

/// Requests can be made from the fixed update, so the bindings are synced before it.
pub(crate) fn sync_grid_bindings<S: GridBoundSource>(
	mut node: Single<&mut VoxelSourceNode<S>>,
	bound: Query<(Entity, &S::Binding), Changed<S::Binding>>,
	mut unbound: RemovedComponents<S::Binding>,
) {
	for grid in unbound.read() {
		node.source_mut().unbind(grid);
	}
	for (grid, binding) in &bound {
		node.source_mut().bind(grid, binding.clone());
	}
}
