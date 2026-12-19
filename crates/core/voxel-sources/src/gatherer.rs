use bevy::prelude::*;
use bile_data::{
	DataType, DirtyState, ParamId,
	streaming::api as streaming_api,
};
use rustc_hash::{FxHashMap, FxHashSet};

struct Gathering<DT: DataType> {
	params: DT::Params,
	stream: streaming_api::StreamId,
	parts: Vec<DT::Data>,
	stale: bool,
	finished: bool,
	delivered: bool,
}

impl<DT: DataType> Gathering<DT> {
	fn new(params: DT::Params, stream: streaming_api::StreamId) -> Self {
		Self { params, stream, parts: Vec::new(), stale: false, finished: false, delivered: false }
	}
}

pub enum Gathered<DT: DataType> {
	/// Every part of the data, none of them stale.
	Complete(DT::Params, Vec<DT::Data>),
	/// The delivered data changed. The diff brings it up to date if there is one, otherwise it has to be requested again with [`StreamGatherer::restart`].
	Dirty(DT::Params, Option<DT::Diff>),
}

/// Collects the parts of streamed requests for a consuming node. Data that is stale before it was delivered is
/// requested again, so only up to date data is delivered.
pub struct StreamGatherer<DT: DataType> {
	param_ids: FxHashMap<DT::Params, ParamId>,
	gathering: FxHashMap<ParamId, Gathering<DT>>,
	finished: Vec<ParamId>,
	dirtied: Vec<(ParamId, Option<DT::Diff>)>,
	restarts_stale: bool,
}

impl<DT: DataType> Default for StreamGatherer<DT> {
	fn default() -> Self {
		Self {
			param_ids: FxHashMap::default(),
			gathering: FxHashMap::default(),
			finished: Vec::new(),
			dirtied: Vec::new(),
			restarts_stale: true,
		}
	}
}

impl<DT: DataType> StreamGatherer<DT> {
	/// Delivers stale data instead of requesting it again, for a node that wants the data of the moment it requested it.
	pub fn keeping_stale() -> Self { Self { restarts_stale: false, ..Default::default() } }

	pub fn is_requested(&self, params: &DT::Params) -> bool { self.param_ids.contains_key(params) }

	pub fn requested(&self) -> impl Iterator<Item = &DT::Params> { self.param_ids.keys() }

	/// Requests the data unless it already is, or again if it was delivered already.
	pub fn request_fresh(&mut self, requester: &mut streaming_api::Requester<DT>, node: Entity, params: &[DT::Params]) {
		let mut cancel_args: Vec<streaming_api::CancelArgs> = Vec::new();
		let mut to_request: Vec<DT::Params> = Vec::new();
		let mut seen: FxHashSet<DT::Params> = FxHashSet::default();
		for item in params {
			match self.param_ids.get(item).copied() {
				Some(param_id) if self.gathering.get(&param_id).is_some_and(|g| g.delivered) => {
					self.param_ids.remove(item);
					self.gathering.remove(&param_id);
					self.finished.retain(|&finished| finished != param_id);
					seen.insert(item.clone());
					cancel_args.push(streaming_api::CancelArgs { param_id, latest: DirtyState::UpToDate, oldest: None });
					to_request.push(item.clone());
				}
				Some(_) => {}
				None => {
					if seen.insert(item.clone()) {
						to_request.push(item.clone());
					}
				}
			}
		}
		if !cancel_args.is_empty() {
			requester.cancel(node, &cancel_args);
		}
		if !to_request.is_empty() {
			let streams = {
				let reqs: Vec<streaming_api::StorageRequestArgs<'_, DT>> = to_request.iter()
					.map(|p| streaming_api::StorageRequestArgs { params: p, allowed_tick: DirtyState::UpToDate })
					.collect();
				requester.request(node, &reqs)
			};
			for (item, (stream, param_id)) in to_request.into_iter().zip(streams) {
				self.param_ids.insert(item.clone(), param_id);
				self.gathering.insert(param_id, Gathering::new(item, stream));
			}
		}
	}

	/// Requests the data unless it already is.
	pub fn request(&mut self, requester: &mut streaming_api::Requester<DT>, node: Entity, params: &[DT::Params]) {
		let mut to_request: Vec<DT::Params> = Vec::new();
		let mut seen: FxHashSet<DT::Params> = FxHashSet::default();
		for item in params {
			if !self.param_ids.contains_key(item) && seen.insert(item.clone()) {
				to_request.push(item.clone());
			}
		}
		if to_request.is_empty() { return; }
		let streams = {
			let reqs: Vec<streaming_api::StorageRequestArgs<'_, DT>> = to_request.iter()
				.map(|p| streaming_api::StorageRequestArgs { params: p, allowed_tick: DirtyState::UpToDate })
				.collect();
			requester.request(node, &reqs)
		};
		for (item, (stream, param_id)) in to_request.into_iter().zip(streams) {
			self.param_ids.insert(item.clone(), param_id);
			self.gathering.insert(param_id, Gathering::new(item, stream));
		}
	}

	pub fn cancel(&mut self, requester: &mut streaming_api::Requester<DT>, node: Entity, params: &[&DT::Params]) {
		let mut cancel_args: Vec<streaming_api::CancelArgs> = Vec::new();
		for &item in params {
			if let Some(param_id) = self.param_ids.remove(item) {
				self.gathering.remove(&param_id);
				self.dirtied.retain(|&(id, _)| id != param_id);
				self.finished.retain(|&id| id != param_id);
				cancel_args.push(streaming_api::CancelArgs { param_id, latest: DirtyState::UpToDate, oldest: None });
			}
		}
		if !cancel_args.is_empty() {
			requester.cancel(node, &cancel_args);
		}
	}

	/// Requests the data again, it is delivered once more.
	pub fn restart(&mut self, requester: &mut streaming_api::Requester<DT>, node: Entity, params: &[&DT::Params]) {
		let mut cancel_args: Vec<streaming_api::CancelArgs> = Vec::new();
		let mut restarted: Vec<DT::Params> = Vec::new();
		for &item in params {
			if let Some(param_id) = self.param_ids.remove(item) {
				self.gathering.remove(&param_id);
				self.finished.retain(|&id| id != param_id);
				cancel_args.push(streaming_api::CancelArgs { param_id, latest: DirtyState::UpToDate, oldest: None });
				restarted.push(item.clone());
			}
		}
		if restarted.is_empty() { return; }
		requester.cancel(node, &cancel_args);
		let streams = {
			let reqs: Vec<streaming_api::StorageRequestArgs<'_, DT>> = restarted.iter()
				.map(|p| streaming_api::StorageRequestArgs { params: p, allowed_tick: DirtyState::UpToDate })
				.collect();
			requester.request(node, &reqs)
		};
		for (item, (stream, param_id)) in restarted.into_iter().zip(streams) {
			self.param_ids.insert(item.clone(), param_id);
			self.gathering.insert(param_id, Gathering::new(item, stream));
		}
	}

	// ============================ From the consuming node API ============================

	pub fn push_data(&mut self, stream: streaming_api::StreamId, param_id: ParamId, dirty_state: DirtyState, data: DT::Data) {
		let Some(gathering) = self.gathering.get_mut(&param_id).filter(|gathering| gathering.stream == stream && !gathering.finished) else { return };
		gathering.stale |= dirty_state != DirtyState::UpToDate;
		gathering.parts.push(data);
	}

	pub fn finish_data(&mut self, stream: streaming_api::StreamId, param_id: ParamId) {
		let Some(gathering) = self.gathering.get_mut(&param_id).filter(|gathering| gathering.stream == stream && !gathering.finished) else { return };
		gathering.finished = true;
		self.finished.push(param_id);
	}

	pub fn dirty_data(&mut self, param_id: ParamId, diff: Option<&DT::Diff>) {
		let Some(gathering) = self.gathering.get_mut(&param_id) else { return };
		if gathering.delivered {
			self.dirtied.push((param_id, diff.cloned()));
		} else {
			gathering.stale = true;
		}
	}

	// ============================ From the node's system ============================

	/// Requests stale data again and returns what is ready.
	pub fn update(&mut self, requester: &mut streaming_api::Requester<DT>, node: Entity) -> Vec<Gathered<DT>> {
		let mut gathered = Vec::with_capacity(self.dirtied.len());
		for (param_id, diff) in self.dirtied.drain(..) {
			if let Some(gathering) = self.gathering.get(&param_id) {
				gathered.push(Gathered::Dirty(gathering.params.clone(), diff));
			}
		}
		let mut stale = Vec::new();
		for param_id in std::mem::take(&mut self.finished) {
			let Some(gathering) = self.gathering.get_mut(&param_id) else { continue };
			if !gathering.finished || gathering.delivered { continue; }
			if gathering.stale && self.restarts_stale {
				stale.push(gathering.params.clone());
				continue;
			}
			gathering.delivered = true;
			gathered.push(Gathered::Complete(gathering.params.clone(), std::mem::take(&mut gathering.parts)));
		}
		if !stale.is_empty() {
			let stale_refs: Vec<&DT::Params> = stale.iter().collect();
			self.restart(requester, node, &stale_refs);
		}
		gathered
	}
}
