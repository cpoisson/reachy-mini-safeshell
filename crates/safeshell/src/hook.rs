//! Predictive clearance (live) as the reachy_mini daemon's pose filter: the per-call logic of the hook, unpipelined or
//! pipelined on a worker thread.
//!
//! The daemon calls the filter from its control loop on every tick where it runs IK, with the final head pose
//! and the requested body yaw. A call more than `GAP_S` after the previous one (IK was not run meanwhile) is a gap:
//! with a measured head pose the filter reseeds from it; without one, a filter that has accepted an output carries
//! on from it (the motors held the last joints: its lag history and its rate limit stay valid), and a filter that
//! has none seeds from the request, which it accepts only outside the margins. A latch is never cleared by a gap:
//! only `unlatch` clears it.
//!
//! **Pipelined.** The filter runs on a worker thread, one tick behind the control loop: each call returns the
//! output the worker computed for the previous call's request and hands the new request to the worker. The filter
//! then has the whole tick period, and the control loop only waits for the hand-over; every command is one tick
//! later. Enforce semantics are unchanged: only outputs the filter accepted are returned, in the order it accepted
//! them; a result that is not ready in time is not waited for, the last output is held (`late`; the request of
//! that tick is not filtered), which is the case every gate check covers (the tracking model predicts each
//! candidate held). The first call after a (re)seed runs the seed step on the calling thread, as unpipelined, and
//! the next call holds it. A step without an output to hold (`no_safe_output`) is an error, as unpipelined.

use crate::geom::M4;
use crate::predictive::{PredictiveFilter, PredictiveTick};
use crate::target::flag;
use std::sync::mpsc::{channel, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

/// No call for this long [s]: the last output is stale, the next step reseeds from its request.
pub const GAP_S: f64 = 0.1;

/// What a call returns to the daemon.
#[derive(Clone, Debug)]
pub struct HookOut {
    /// the pose and body yaw to send
    pub pose: M4,
    pub body_yaw: f64,
    /// the filter's tick behind the output (None: the request passed with no result, log mode only)
    pub tick: Option<PredictiveTick>,
    /// pipelined: the worker's result was not ready, the last output was held
    pub late: bool,
}

struct Job {
    pose: M4,
    body_yaw: f64,
    now: f64,
    reply: Sender<PredictiveTick>,
}

struct Worker {
    jobs: Option<Sender<Job>>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.jobs.take();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

pub struct PredictiveHook {
    filter: Arc<Mutex<PredictiveFilter>>,
    worker: Option<Worker>,
    enforce: bool,
    last_now: Option<f64>,
    /// pipelined: the reply of the step in flight (a Mutex only to make the hook Sync)
    pending: Option<Mutex<Receiver<PredictiveTick>>>,
    held: Option<PredictiveTick>,
    pub calls: u64,
    pub reseeds: u64,
    pub late: u64,
    /// measured poses the head cannot have: not used (#101)
    pub refused: u64,
}

fn no_safe(t: &PredictiveTick) -> bool {
    t.flags & flag::NO_SAFE_OUTPUT != 0
}

impl PredictiveHook {
    /// `filter`: Predictive clearance with its live settings (its mode, enforce or log, is the hook's).
    pub fn new(filter: PredictiveFilter, pipeline: bool) -> PredictiveHook {
        let enforce = filter.cfg.enforce;
        let filter = Arc::new(Mutex::new(filter));
        let worker = pipeline.then(|| {
            let (tx, rx) = channel::<Job>();
            let f = filter.clone();
            let thread = std::thread::Builder::new()
                .name("safeshell-pred".into())
                .spawn(move || {
                    for j in rx {
                        let t = f.lock().unwrap_or_else(|e| e.into_inner()).step(&j.pose, j.body_yaw, j.now, None);
                        let _ = j.reply.send(t);
                    }
                })
                .expect("worker thread");
            Worker { jobs: Some(tx), thread: Some(thread) }
        });
        PredictiveHook { filter, worker, enforce, last_now: None, pending: None, held: None, calls: 0, reseeds: 0, late: 0, refused: 0 }
    }

    pub fn pipelined(&self) -> bool {
        self.worker.is_some()
    }

    /// The filter (pipelined: waits for the step in flight, if any).
    pub fn filter(&mut self) -> std::sync::MutexGuard<'_, PredictiveFilter> {
        self.drain();
        self.filter.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Pipelined: wait until the step in flight is done (its result stays for the next call).
    pub fn drain_wait(&mut self) {
        if let Some(rx) = self.pending.take() {
            let rx = rx.into_inner().unwrap_or_else(|e| e.into_inner());
            if let Ok(t) = rx.recv() {
                let (tx, rx2) = channel();
                let _ = tx.send(t);
                self.pending = Some(Mutex::new(rx2));
            }
        }
    }

    /// Clear a latch (an explicit decision of the caller) and reset: the next call seeds.
    pub fn unlatch(&mut self) {
        self.drain();
        self.held = None;
        self.filter.lock().unwrap_or_else(|e| e.into_inner()).unlatch();
    }

    /// Pipelined: wait for the step in flight, if any (its result is dropped).
    pub fn drain(&mut self) {
        if let Some(rx) = self.pending.take() {
            let _ = rx.into_inner().unwrap_or_else(|e| e.into_inner()).recv();
        }
    }

    fn step_here(&mut self, pose: &M4, body_yaw: f64, now: f64) -> PredictiveTick {
        self.filter.lock().unwrap_or_else(|e| e.into_inner()).step(pose, body_yaw, now, None)
    }

    fn emit(&mut self, t: PredictiveTick, pose: &M4, body_yaw: f64, late: bool) -> Result<HookOut, String> {
        if self.enforce && no_safe(&t) {
            // no accepted output to hold (failed or unreachable seed, or a failure right after a reset): never pass
            // the request on; the daemon's hook turns this into an error and keeps the previous joints
            let why = t.error.clone().unwrap_or_else(|| flag::names(t.flags).join(", "));
            return Err(format!("safeshell Predictive clearance: no safe output ({why})"));
        }
        self.calls += 1;
        if !self.enforce && self.worker.is_some() {
            // log: the request passes (the worker's output belongs to the previous one)
            return Ok(HookOut { pose: *pose, body_yaw, tick: Some(t), late });
        }
        Ok(HookOut { pose: t.pose, body_yaw: t.body_yaw, tick: Some(t), late })
    }

    /// One daemon call: (request pose, body yaw, daemon monotonic time [s]) -> what to send, or an error (enforce,
    /// nothing accepted to send).
    /// `measured`: the measured head pose (world) and body yaw when the caller has them (used on a gap only). A pose the
    /// head cannot have counts as none.
    pub fn call(&mut self, pose: &M4, body_yaw: f64, now: f64, measured: Option<(M4, f64)>) -> Result<HookOut, String> {
        let gap = self.last_now.is_none_or(|l| now - l > GAP_S);
        self.last_now = Some(now);
        if gap {
            self.drain(); // pipelined: the filter is the worker's until its step returns
            let mut f = self.filter.lock().unwrap_or_else(|e| e.into_inner());
            let seed = measured.and_then(|(m, b)| f.measured_pose(&m, b, None).map(|m| (m, b)));
            self.refused += (measured.is_some() && seed.is_none()) as u64;
            if let Some((m, b)) = seed {
                if f.seed_measured(&m, b).is_err() {
                    f.reset(); // the measured pose is out of reach: the request seeds (outside the margins only)
                }
                self.reseeds += 1;
            } else {
                f.mark_gap();
            }
        }
        if self.worker.is_none() || gap {
            self.held = None;
            let t = self.step_here(pose, body_yaw, now);
            if self.worker.is_some() && !(self.enforce && no_safe(&t)) {
                self.held = Some(t.clone());
            }
            return self.emit(t, pose, body_yaw, false);
        }
        let (ready, late) = match self.pending.as_mut().map(|rx| rx.get_mut().unwrap_or_else(|e| e.into_inner()).try_recv()) {
            None => (None, false),
            Some(Ok(t)) => (Some(t), false),
            Some(Err(TryRecvError::Empty)) => (None, true),
            Some(Err(TryRecvError::Disconnected)) => return Err("safeshell Predictive clearance: the pipeline's worker stopped".into()),
        };
        if late {
            self.late += 1; // this tick's request is not filtered: the worker is still on the previous one
        } else {
            let (tx, rx) = channel();
            let job = Job { pose: *pose, body_yaw, now, reply: tx };
            self.worker.as_ref().and_then(|w| w.jobs.as_ref()).map(|j| j.send(job)).transpose().map_err(|_| "safeshell Predictive clearance: the pipeline's worker stopped".to_string())?;
            self.pending = Some(Mutex::new(rx));
        }
        match ready {
            Some(t) => {
                if !(self.enforce && no_safe(&t)) {
                    self.held = Some(t.clone());
                }
                self.emit(t, pose, body_yaw, false)
            }
            None => {
                // hold the last output: the worker is late, or this is the call right after the seed
                match self.held.clone() {
                    Some(h) => self.emit(h, pose, body_yaw, late),
                    None if !self.enforce => Ok(HookOut { pose: *pose, body_yaw, tick: None, late }),
                    None => Err("safeshell Predictive clearance: no safe output yet (pipelined, nothing accepted to hold)".into()),
                }
            }
        }
    }
}
