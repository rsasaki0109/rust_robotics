//! Ctrl-C, with time to stop the robot. safe_drive refuses to send anything as soon as it has
//! got a signal, a command to stand still too, and the base goes on as it was told last.

use std::sync::atomic::{AtomicBool, Ordering};

static ASKED: AtomicBool = AtomicBool::new(false);

/// Take the signals that end a program from now on. To be called before anything else, as the
/// threads that safe_drive and ROS 2 start are not to get them either.
pub fn listen() {
    // SAFETY: the set is initialized before it is read, and lives as long as it is used.
    let signals = unsafe {
        let mut signals = std::mem::zeroed();
        libc::sigemptyset(&mut signals);
        for signal in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
            libc::sigaddset(&mut signals, signal);
        }
        libc::pthread_sigmask(libc::SIG_BLOCK, &signals, std::ptr::null_mut());
        signals
    };
    std::thread::spawn(move || {
        let mut signal = 0;
        // SAFETY: as above. The signals are blocked, as sigwait wants it.
        while unsafe { libc::sigwait(&signals, &mut signal) } != 0 {}
        // More of them change nothing: launch often sends one after that of the terminal.
        ASKED.store(true, Ordering::SeqCst);
    });
}

/// Whether the node is to end.
pub fn asked() -> bool {
    ASKED.load(Ordering::SeqCst)
}
