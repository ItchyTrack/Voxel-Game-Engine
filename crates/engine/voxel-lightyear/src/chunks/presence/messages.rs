use bevy::prelude::Event;
use bile_math::NonZeroRegion;
use bile_scene::SceneNodeId;
use serde::{Deserialize, Serialize};

use crate::chunks::request_id::NetworkRequestId;

#[derive(Event, Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PresenceRequest {
	pub id: NetworkRequestId,
	pub node: SceneNodeId,
}

#[derive(Event, Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PresenceCancel {
	pub id: NetworkRequestId,
}

#[derive(Event, Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PresenceLoad {
	pub id: NetworkRequestId,
	pub node: SceneNodeId,
	pub region: NonZeroRegion,
}

#[derive(Event, Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PresenceLoaded {
	pub id: NetworkRequestId,
}
