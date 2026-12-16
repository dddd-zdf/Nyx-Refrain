//! Watch the Windows session display on the existing tray window's message loop.
use std::cell::Cell;
use std::rc::Rc;
use std::time::{Duration, Instant};

use raw_window_handle::{HasWindowHandle, RawWindowHandle};
use windows::Win32::Foundation::{HANDLE, HWND, LPARAM, LRESULT, WPARAM};
use windows::Win32::System::Power::{
    HPOWERNOTIFY, POWERBROADCAST_SETTING, RegisterPowerSettingNotification,
    UnregisterPowerSettingNotification,
};
use windows::Win32::System::SystemServices::GUID_SESSION_DISPLAY_STATUS;
use windows::Win32::UI::Shell::{DefSubclassProc, RemoveWindowSubclass, SetWindowSubclass};
use windows::Win32::UI::WindowsAndMessaging::{
    DEVICE_NOTIFY_WINDOW_HANDLE, PBT_POWERSETTINGCHANGE, WM_NCDESTROY, WM_POWERBROADCAST,
};

use crate::engine::{Cmd, Engine};

#[derive(Default)]
struct DisplayState(Cell<Option<bool>>);

impl DisplayState {
    fn change(&self, value: u32, enabled: bool) -> Option<Cmd> {
        // Registration reports the current state. Learn it even while disabled so
        // enabling the option, duplicate events and undimming never override a click.
        let on = match value {
            0 => false,
            1 => true,
            2 => {
                if self.0.get().is_none() {
                    self.0.set(Some(true));
                }
                return None;
            }
            _ => return None,
        };
        let previous = self.0.replace(Some(on))?;
        (enabled && previous != on).then_some(if on {
            Cmd::DisplayWake
        } else {
            Cmd::DisplayOff
        })
    }
}

/// The engine samples capture on its normal refresh tick and once at display off.
/// Only a real off transition can arm a stop. A manual start gets a fresh policy.
#[derive(Default)]
pub struct Playback {
    last_sound: Option<Instant>,
    audible: Duration,
    last_playback: Option<Instant>,
    pending: bool,
}

impl Playback {
    const GRACE: Duration = Duration::from_secs(60);

    pub fn observe(&mut self, now: Instant, audible: Duration) {
        if audible.is_zero() {
            return;
        }
        if !self.recent_sound(now) {
            self.audible = Duration::ZERO;
        }
        self.last_sound = Some(now);
        self.audible += audible;
        // A short chime shouldn't restart the silence countdown.
        if self.audible >= Duration::from_secs(1) {
            self.last_playback = Some(now);
        }
    }

    fn recent_sound(&self, now: Instant) -> bool {
        self.last_sound
            .is_some_and(|t| now.duration_since(t) <= Duration::from_secs(1))
    }

    pub fn display_off(&mut self, now: Instant, playing: bool) {
        // Allow a track change even without metadata. Now Playing can bridge
        // a longer quiet passage, but a stale "playing" never extends the timer.
        if !playing
            && self
                .last_playback
                .is_some_and(|t| now.duration_since(t) > Duration::from_secs(5))
        {
            self.last_playback = None;
        }
        self.pending = true;
    }

    pub fn cancel(&mut self) {
        self.pending = false;
    }

    pub fn should_suspend(&self, now: Instant) -> bool {
        // Give audio that just started a chance to qualify at the next tick.
        self.pending
            && !self.recent_sound(now)
            && self
                .last_playback
                .is_none_or(|t| now.duration_since(t) >= Self::GRACE)
    }
}

pub struct Watcher {
    engine: Engine,
    state: DisplayState,
    enabled: Cell<bool>,
    registration: Cell<Option<HPOWERNOTIFY>>,
}

impl Watcher {
    pub fn set_enabled(&self, enabled: bool) {
        if self.enabled.replace(enabled) && !enabled {
            self.engine.send(Cmd::CancelDisplayOff);
        }
    }
}

impl Drop for Watcher {
    fn drop(&mut self) {
        if let Some(handle) = self.registration.take() {
            // Safety: this is our one registration, released exactly once.
            unsafe {
                let _ = UnregisterPowerSettingNotification(handle);
            }
        }
    }
}

/// Install once on the UI thread. The returned handle changes policy without
/// re-registering or doing any locking or audio work inside the window procedure.
pub fn watch(
    window: &winit::window::Window,
    engine: Engine,
    enabled: bool,
) -> anyhow::Result<Rc<Watcher>> {
    let RawWindowHandle::Win32(handle) = window.window_handle()?.as_raw() else {
        anyhow::bail!("expected a Windows window handle");
    };
    let hwnd = HWND(handle.hwnd.get() as *mut _);
    let listener = Rc::new(Watcher {
        engine,
        state: DisplayState::default(),
        enabled: Cell::new(false),
        registration: Cell::new(None),
    });
    // Safety: the window is live on this thread. Once installed, the subclass
    // owns a reference until WM_NCDESTROY, even if registration fails.
    unsafe {
        let data = Rc::into_raw(listener.clone());
        if !SetWindowSubclass(hwnd, Some(window_proc), 0, data as usize).as_bool() {
            drop(Rc::from_raw(data));
            anyhow::bail!("could not attach display power listener");
        }
        let registration = RegisterPowerSettingNotification(
            HANDLE(hwnd.0),
            &GUID_SESSION_DISPLAY_STATUS,
            DEVICE_NOTIFY_WINDOW_HANDLE,
        )?;
        listener.registration.set(Some(registration));
    }
    listener.set_enabled(enabled);
    Ok(listener)
}

unsafe extern "system" fn window_proc(
    hwnd: HWND,
    msg: u32,
    wp: WPARAM,
    lp: LPARAM,
    id: usize,
    data: usize,
) -> LRESULT {
    // Safety: data belongs to this subclass and is reclaimed once on destruction.
    // For PBT_POWERSETTINGCHANGE Windows supplies a variable-length payload.
    unsafe {
        let ptr = data as *const Watcher;
        if msg == WM_NCDESTROY {
            let _ = RemoveWindowSubclass(hwnd, Some(window_proc), id);
            drop(Rc::from_raw(ptr));
        } else if msg == WM_POWERBROADCAST && wp.0 == PBT_POWERSETTINGCHANGE as usize && lp.0 != 0 {
            let event = lp.0 as *const POWERBROADCAST_SETTING;
            let listener = &*ptr;
            if (*event).PowerSetting == GUID_SESSION_DISPLAY_STATUS
                && (*event).DataLength as usize == size_of::<u32>()
            {
                let value = (&raw const (*event).Data).cast::<u32>().read_unaligned();
                if let Some(cmd) = listener.state.change(value, listener.enabled.get()) {
                    listener.engine.send(cmd);
                }
            }
        }
        DefSubclassProc(hwnd, msg, wp, lp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idle_stops_even_if_metadata_is_stuck_playing() {
        let mut p = Playback::default();
        let now = Instant::now();
        p.display_off(now, true);
        assert!(p.should_suspend(now));
    }

    #[test]
    fn playback_can_start_just_before_display_off_and_resume_near_timeout() {
        let mut p = Playback::default();
        let start = Instant::now();
        let tick = Duration::from_millis(500);
        p.observe(start, tick);
        p.display_off(start, false);
        assert!(!p.should_suspend(start));
        p.observe(start + tick, tick);
        let deadline = start + tick + Duration::from_secs(60);
        assert!(!p.should_suspend(deadline - tick));
        p.observe(deadline - tick, tick);
        assert!(!p.should_suspend(deadline));
        p.observe(deadline, tick);
        assert!(!p.should_suspend(deadline + Duration::from_secs(59)));
        assert!(p.should_suspend(deadline + Duration::from_secs(60)));
    }

    #[test]
    fn chimes_do_not_keep_a_stream_alive() {
        let mut p = Playback::default();
        let start = Instant::now();
        p.observe(start, Duration::from_secs(2));
        p.display_off(start, true);
        for seconds in [10, 20, 30, 40, 50] {
            p.observe(
                start + Duration::from_secs(seconds),
                Duration::from_millis(300),
            );
        }
        assert!(p.should_suspend(start + Duration::from_secs(60)));
    }

    #[test]
    fn track_gaps_and_wake_or_disable() {
        let start = Instant::now();
        for (gap, playing, stop) in [(4, false, false), (10, false, true), (10, true, false)] {
            let mut p = Playback::default();
            p.observe(start, Duration::from_secs(2));
            let off = start + Duration::from_secs(gap);
            p.display_off(off, playing);
            assert_eq!(p.should_suspend(off), stop);
            p.cancel();
            assert!(!p.should_suspend(start + Duration::from_secs(90)));
        }
    }

    #[test]
    fn only_real_transitions_override_manual_control() {
        let state = DisplayState::default();
        for value in [1, 1, 2, 1, 42] {
            assert!(state.change(value, true).is_none());
        }
        assert!(matches!(state.change(0, true), Some(Cmd::DisplayOff)));
        for value in [0, 2, 0] {
            assert!(state.change(value, true).is_none());
        }
        assert!(matches!(state.change(1, true), Some(Cmd::DisplayWake)));
        assert!(state.change(1, true).is_none());
    }

    #[test]
    fn disabled_changes_only_update_the_baseline() {
        let state = DisplayState::default();
        assert!(state.change(0, true).is_none());
        assert!(state.change(1, false).is_none());
        assert!(state.change(1, true).is_none());
        assert!(state.change(0, false).is_none());
        assert!(matches!(state.change(1, true), Some(Cmd::DisplayWake)));
        let dim = DisplayState::default();
        assert!(dim.change(2, true).is_none());
        assert!(matches!(dim.change(0, true), Some(Cmd::DisplayOff)));
    }
}
