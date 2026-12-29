//! Proves the flight computer's control tick never allocates: a counting
//! global allocator records every allocation made while `tick` runs, across a
//! full closed-loop descent (EKF updates, hundreds of SOCP solves, mode
//! changes and the landing). Runs without the libtest harness so no other
//! thread allocates concurrently.

mod common;

use physics_plant::{ActuatorCommand, StepOutcome};
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

struct Counting;

static ARMED: AtomicBool = AtomicBool::new(false);
static ALLOCS: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if ARMED.load(Ordering::Relaxed) {
            ALLOCS.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        if ARMED.load(Ordering::Relaxed) {
            ALLOCS.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

fn main() {
    // The counter must see an allocation made while armed.
    ARMED.store(true, Ordering::SeqCst);
    let probe = std::hint::black_box(Box::new([0u8; 64]));
    ARMED.store(false, Ordering::SeqCst);
    drop(probe);
    assert_eq!(
        ALLOCS.swap(0, Ordering::SeqCst),
        1,
        "allocation counter is not counting"
    );

    let (mut fc, mut plant, mut sensors) = common::setup();
    let mut ckpt_buf = [0u8; flight_computer::CHECKPOINT_SIZE];
    let mut ticks = 0u64;
    let mut solves = 0u32;
    let mut landed = false;
    for k in 0..12_000u64 {
        let readings = sensors.sample(k, &plant);
        let frame = common::frame(&readings);

        ARMED.store(true, Ordering::SeqCst);
        let out = fc.tick(&frame);
        let ckpt_len = fc.save_checkpoint(&mut ckpt_buf);
        ARMED.store(false, Ordering::SeqCst);
        debug_assert!(ckpt_len > 0);

        ticks += 1;
        solves = out.guidance.stats.solves;
        if out.mode == flight_computer::FlightMode::Landed {
            landed = true;
            break;
        }
        let cmd = ActuatorCommand {
            throttle: out.command.throttle,
            gimbal: out.command.gimbal,
            rcs_torque: out.command.rcs_torque,
        };
        if let StepOutcome::Touchdown(_) = plant.step(0.01, &cmd) {
            // One more tick lets the flight computer see leg contact.
        }
    }
    let allocs = ALLOCS.load(Ordering::SeqCst);
    println!("zero_alloc: {ticks} ticks, {solves} SOCP solves, landed {landed}, heap allocations in tick: {allocs}");
    assert!(landed, "descent did not complete");
    assert!(solves > 100, "too few guidance solves exercised: {solves}");
    assert_eq!(
        allocs, 0,
        "flight computer allocated {allocs} times inside tick()"
    );
}
