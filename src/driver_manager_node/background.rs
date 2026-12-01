use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};

/// A named thread that runs until told to stop; dropping the handle stops it and joins it.
///
/// The body gets the flag and must look at it at least every few hundred milliseconds, or
/// dropping the handle (node shutdown) waits that much longer.
pub struct BackgroundThread {
    running: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl BackgroundThread {
    pub fn spawn(name: &str, body: impl FnOnce(&AtomicBool) + Send + 'static) -> io::Result<Self> {
        let running = Arc::new(AtomicBool::new(true));
        let handle = thread::Builder::new().name(name.into()).spawn({
            let running = Arc::clone(&running);
            move || body(&running)
        })?;
        Ok(Self {
            running,
            handle: Some(handle),
        })
    }
}

impl Drop for BackgroundThread {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::mpsc::channel;
    use std::time::Duration;

    use super::*;

    #[test]
    fn dropping_the_handle_stops_the_thread_and_waits_for_it() {
        let (finished, done) = channel();
        let thread = BackgroundThread::spawn("test", move |running| {
            while running.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_millis(1));
            }
            finished
                .send(thread::current().name().map(String::from))
                .unwrap();
        })
        .unwrap();
        assert!(done.try_recv().is_err(), "it runs until told to stop");
        drop(thread);
        // joined: the body's last line has run by the time drop returns
        assert_eq!(done.try_recv(), Ok(Some("test".to_string())));
    }
}
