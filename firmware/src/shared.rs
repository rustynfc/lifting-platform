//! Data shared between the tasks: command channel, outbox, state, mechanical constants.

use core::cell::Cell;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::channel::Channel;

use crate::proto::{DeviceMessage, State};

// ------------------------------------------------------------------ versions
pub const PROTOCOL_VERSION: u32 = 1;

// ------------------------------------------------------------------ mechanics
/// Half-steps per revolution of the output shaft (28BYJ-48, gear ratio ~1:63.68).
pub const STEPS_PER_REV: i64 = 4076;
/// Travel per pinion revolution in nm: π · 24 mm pitch diameter = 75.398224 mm.
pub const NM_PER_REV: i64 = 75_398_224;
/// Maximum travel in µm. The CAD stroke is 60 mm (`STROKE`), but the racks have a 5 mm tooth
/// reserve beyond it; 65 mm was tested on the device and runs cleanly. Do not go higher: at
/// ~65 mm the rack teeth end and the racks leave the pinions.
pub const MAX_POSITION_UM: i32 = 65_000;
/// Homing: drive this far down (stroke + 3 mm); at the hard stop the motor skips steps.
pub const HOMING_EXTRA_UM: i32 = 3_000;

pub const SPEED_DEFAULT: u32 = 800; // half-steps/s
pub const SPEED_MIN: u32 = 100;
pub const SPEED_MAX: u32 = 1000;
pub const SPEED_HOMING: u32 = 600; // slower = more torque at the hard stop

/// Motor direction: set to -1 if the platform moves down when it should move up.
pub const DIR_UP: i8 = -1;

pub fn um_to_steps(um: i32) -> i32 {
    // steps = µm · 1000 · STEPS_PER_REV / NM_PER_REV, rounded
    let num = um as i64 * 1000 * STEPS_PER_REV;
    ((num + NM_PER_REV / 2 * num.signum()) / NM_PER_REV) as i32
}

pub fn steps_to_um(steps: i32) -> i32 {
    let num = steps as i64 * NM_PER_REV;
    let den = 1000 * STEPS_PER_REV;
    ((num + den / 2 * num.signum()) / den) as i32
}

pub fn steps_per_m() -> u32 {
    (1_000_000_000i64 * STEPS_PER_REV / NM_PER_REV) as u32
}

// ------------------------------------------------------------------ commands to the motor task
#[derive(Clone, Copy, Debug)]
pub enum MotorCmd {
    Home,
    MoveTo(i32), // target in half-steps
    Stop,
    SetHold(bool),
    SetSpeed(u32),
}

pub static MOTOR_CMD: Channel<CriticalSectionRawMutex, MotorCmd, 4> = Channel::new();

/// Everything sent to the host (responses and events) goes through this channel to the TX task.
pub static OUTBOX: Channel<CriticalSectionRawMutex, DeviceMessage, 8> = Channel::new();

// ------------------------------------------------------------------ state
#[derive(Clone, Copy, Debug)]
pub struct Snapshot {
    pub state: State,
    pub pos_steps: i32,
    pub target_steps: i32,
    pub hold: bool,
    pub speed: u32,
}

impl Snapshot {
    pub const INIT: Self = Self {
        state: State::Unhomed,
        pos_steps: 0,
        target_steps: 0,
        hold: false,
        speed: SPEED_DEFAULT,
    };
}

pub static STATUS: Mutex<CriticalSectionRawMutex, Cell<Snapshot>> = Mutex::new(Cell::new(Snapshot::INIT));

pub fn snapshot() -> Snapshot {
    STATUS.lock(|c| c.get())
}

pub fn publish(s: Snapshot) {
    STATUS.lock(|c| c.set(s));
}
