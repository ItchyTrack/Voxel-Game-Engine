use bevy::prelude::*;
use bile_data::{
	DataType, DirtyState, Request,
	streaming::api::{CancelArgs, Requester, StreamId},
};
use rustc_hash::FxHashMap;

struct Gathering<DT: DataType> {
	stream: StreamId,
	parts: Vec<DT::Data>,
	stale: bool,
	finished: bool,
	delivered: bool,
}

impl<DT: DataType> Gathering<DT> {
	fn new(stream: StreamId) -> Self {
		Self { stream, parts: Vec::new(), stale: false, finished: false, delivered: false }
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
	gathering: FxHashMap<DT::Params, Gathering<DT>>,
	finished: Vec<DT::Params>,
	dirtied: Vec<(DT::Params, Option<DT::Diff>)>,
	restarts_stale: bool,
}

impl<DT: DataType> Default for StreamGatherer<DT> {
	fn default() -> Self {
		Self {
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

	pub fn is_requested(&self, params: &DT::Params) -> bool { self.gathering.contains_key(params) }

	pub fn requested(&self) -> impl Iterator<Item = &DT::Params> { self.gathering.keys() }

	/// Requests the data unless it already is, or again if it was delivered already.
	pub fn request_fresh(&mut self, requester: &mut Requester<DT>, node: Entity, params: DT::Params) {
		match self.gathering.get(&params) {
			Some(gathering) if gathering.delivered => self.restart(requester, node, &params),
			Some(_) => {}
			None => self.request(requester, node, params),
		}
	}

	/// Requests the data unless it already is.
	pub fn request(&mut self, requester: &mut Requester<DT>, node: Entity, params: DT::Params) {
		if self.gathering.contains_key(&params) { return; }
		let stream = requester.request(node, &[Request::new(params.clone(), DirtyState::UpToDate)])[0];
		self.gathering.insert(params, Gathering::new(stream));
	}

	pub fn cancel(&mut self, requester: &mut Requester<DT>, node: Entity, params: &DT::Params) {
		if self.gathering.remove(params).is_none() { return; }
		self.dirtied.retain(|(dirtied, _)| dirtied != params);
		self.finished.retain(|finished| finished != params);
		requester.cancel(node, &[CancelArgs { params, latest: DirtyState::UpToDate, oldest: None }]);
	}

	/// Requests the data again, it is delivered once more.
	pub fn restart(&mut self, requester: &mut Requester<DT>, node: Entity, params: &DT::Params) {
		if self.gathering.remove(params).is_none() { return; }
		self.finished.retain(|finished| finished != params);
		requester.cancel(node, &[CancelArgs { params, latest: DirtyState::UpToDate, oldest: None }]);
		let stream = requester.request(node, &[Request::new(params.clone(), DirtyState::UpToDate)])[0];
		self.gathering.insert(params.clone(), Gathering::new(stream));
	}

	// ============================ From the consuming node API ============================

	pub fn push_data(&mut self, stream: StreamId, params: &DT::Params, dirty_state: DirtyState, data: DT::Data) {
		let Some(gathering) = self.gathering.get_mut(params).filter(|gathering| gathering.stream == stream && !gathering.finished) else { return };
		gathering.stale |= dirty_state != DirtyState::UpToDate;
		gathering.parts.push(data);
	}

	pub fn finish_data(&mut self, stream: StreamId, params: &DT::Params) {
		let Some(gathering) = self.gathering.get_mut(params).filter(|gathering| gathering.stream == stream && !gathering.finished) else { return };
		gathering.finished = true;
		self.finished.push(params.clone());
	}

	pub fn dirty_data(&mut self, params: &DT::Params, diff: Option<&DT::Diff>) {
		let Some(gathering) = self.gathering.get_mut(params) else { return };
		if gathering.delivered {
			self.dirtied.push((params.clone(), diff.cloned()));
		} else {
			gathering.stale = true;
		}
	}

	// ============================ From the node's system ============================

	/// Requests stale data again and returns what is ready.
	pub fn update(&mut self, requester: &mut Requester<DT>, node: Entity) -> Vec<Gathered<DT>> {
		let mut gathered: Vec<_> = self.dirtied.drain(..).map(|(params, diff)| Gathered::Dirty(params, diff)).collect();
		let mut stale = Vec::new();
		for params in std::mem::take(&mut self.finished) {
			let Some(gathering) = self.gathering.get_mut(&params) else { continue };
			if !gathering.finished || gathering.delivered { continue; }
			if gathering.stale && self.restarts_stale {
				stale.push(params);
				continue;
			}
			gathering.delivered = true;
			gathered.push(Gathered::Complete(params, std::mem::take(&mut gathering.parts)));
		}
		for params in stale {
			self.restart(requester, node, &params);
		}
		gathered
	}
}
