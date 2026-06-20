//! Thin I/O wrappers: [`Sender`] and [`Receiver`].
//!
//! These weld the sans-IO codec to the audio layer via the [`AudioSink`] /
//! [`AudioSource`] traits from `sonance-audio`. They hold no DSP logic of their
//! own — all the cleverness is in [`Encoder`]/[`Decoder`]; these just move
//! samples. That separation is what makes the codec exhaustively testable
//! without hardware (drive a `Sender`/`Receiver` with the in-memory mock).
//!
//! ```no_run
//! # #[cfg(feature = "cpal-io")] {
//! use sonance::{Profile, Sender, Receiver};
//! use sonance_audio::cpal_io::{CpalSink, CpalSource};
//!
//! // Transmit.
//! let mut tx = Sender::new(Profile::Balanced, CpalSink::open_default().unwrap());
//! tx.send(b"hello over sound").unwrap();
//!
//! // Receive (poll until a message arrives).
//! let mut rx = Receiver::new(Profile::Balanced, CpalSource::open_default().unwrap());
//! while let None = rx.poll().unwrap() {}
//! # }
//! ```

use sonance_audio::{AudioError, AudioSink, AudioSource};

use crate::codec::{Decoder, Encoder, Event};
use crate::profile::Profile;

/// Encoder + an [`AudioSink`]: turns bytes into sound.
pub struct Sender<S: AudioSink> {
    encoder: Encoder,
    sink: S,
    #[cfg(feature = "encryption")]
    key: Option<sonance_crypt::SessionKey>,
}

impl<S: AudioSink> Sender<S> {
    pub fn new(profile: Profile, sink: S) -> Self {
        Self {
            encoder: Encoder::new(profile),
            sink,
            #[cfg(feature = "encryption")]
            key: None,
        }
    }

    /// Attach a [`SessionKey`](sonance_crypt::SessionKey) so each one-shot
    /// message is sealed (XChaCha20-Poly1305) before transmission. The
    /// [`Receiver`] must hold the same key. With no key, the wire is identical
    /// to the unencrypted build.
    #[cfg(feature = "encryption")]
    pub fn with_key(mut self, key: sonance_crypt::SessionKey) -> Self {
        self.key = Some(key);
        self
    }

    pub fn profile(&self) -> Profile {
        self.encoder.profile()
    }

    /// Borrow the underlying sink (e.g. a `MockSink` to inspect what was sent).
    pub fn sink(&self) -> &S {
        &self.sink
    }

    pub fn sink_mut(&mut self) -> &mut S {
        &mut self.sink
    }

    pub fn into_sink(self) -> S {
        self.sink
    }

    /// Encode `payload` to PCM and play it out the sink, blocking until flushed.
    pub fn send(&mut self, payload: &[u8]) -> Result<(), AudioError> {
        let pcm = self.encoder.encode(&self.seal_payload(payload));
        let mut written = 0;
        while written < pcm.len() {
            written += self.sink.write(&pcm[written..])?;
        }
        self.sink.flush()
    }

    /// Seal the payload under the attached key (feature on + key set), else pass
    /// it through unchanged so the wire stays byte-identical.
    #[cfg(feature = "encryption")]
    fn seal_payload<'a>(&self, payload: &'a [u8]) -> std::borrow::Cow<'a, [u8]> {
        match &self.key {
            None => std::borrow::Cow::Borrowed(payload),
            Some(k) => std::borrow::Cow::Owned(sonance_crypt::seal(
                k,
                payload,
                b"sonance-oneshot",
                &mut sonance_crypt::rand_core::OsRng,
            )),
        }
    }

    #[cfg(not(feature = "encryption"))]
    fn seal_payload<'a>(&self, payload: &'a [u8]) -> std::borrow::Cow<'a, [u8]> {
        std::borrow::Cow::Borrowed(payload)
    }
}

/// An [`AudioSource`] + Decoder: turns sound back into bytes.
pub struct Receiver<S: AudioSource> {
    decoder: Decoder,
    source: S,
    scratch: Vec<f32>,
    #[cfg(feature = "encryption")]
    key: Option<sonance_crypt::SessionKey>,
}

impl<S: AudioSource> Receiver<S> {
    pub fn new(profile: Profile, source: S) -> Self {
        Self {
            decoder: Decoder::new(profile),
            source,
            scratch: vec![0.0; 4096],
            #[cfg(feature = "encryption")]
            key: None,
        }
    }

    /// Attach a [`SessionKey`](sonance_crypt::SessionKey) so each decoded
    /// message is opened (XChaCha20-Poly1305) before being returned. Must match
    /// the [`Sender`](Sender::with_key)'s key; a wrong key or tampering drops
    /// the message rather than returning forged bytes.
    #[cfg(feature = "encryption")]
    pub fn with_key(mut self, key: sonance_crypt::SessionKey) -> Self {
        self.key = Some(key);
        self
    }

    pub fn profile(&self) -> Profile {
        self.decoder.profile()
    }

    /// Whether the source reports a raw (un-processed) capture. `None` =
    /// unknown; `Some(false)` should prompt a "disable OS voice processing"
    /// warning to the user — the #1 real-world failure mode.
    pub fn raw_capture(&self) -> Option<bool> {
        self.source.raw_capture()
    }

    /// Pull whatever samples are currently available from the source and feed
    /// them to the decoder. Returns the next decoded message if one completed
    /// this round, or `None` if more audio is needed. Returns
    /// [`AudioError::Ended`] when a finite source is exhausted *and* no further
    /// message is available.
    pub fn poll(&mut self) -> Result<Option<Vec<u8>>, AudioError> {
        match self.source.read(&mut self.scratch) {
            Ok(0) => {} // nothing right now; caller polls again
            Ok(n) => self.decoder.push(&self.scratch[..n]),
            Err(AudioError::Ended) => {
                // Source is done. Force a final decode pass over the buffered
                // tail (the cadence gate may have skipped the last sub-symbol),
                // then hand back any decoded message; once those are drained,
                // propagate `Ended` so blocking callers stop.
                self.decoder.flush();
                return match self.next_message() {
                    Some(msg) => Ok(Some(msg)),
                    None => Err(AudioError::Ended),
                };
            }
            Err(e) => return Err(e),
        }
        Ok(self.next_message())
    }

    /// Drain a finite source to completion, returning the first decoded message
    /// (if any). Convenient for file/mock sources in tests.
    pub fn recv_blocking(&mut self) -> Result<Option<Vec<u8>>, AudioError> {
        loop {
            match self.poll() {
                Ok(Some(msg)) => return Ok(Some(msg)),
                Ok(None) => continue,
                Err(AudioError::Ended) => return Ok(None),
                Err(e) => return Err(e),
            }
        }
    }

    /// Pop the next *event* (decoded or failed) from the decoder, polling the
    /// source first. Lets callers observe clean failures, not just successes.
    pub fn poll_event(&mut self) -> Result<Option<Event>, AudioError> {
        match self.source.read(&mut self.scratch) {
            Ok(0) => {}
            Ok(n) => self.decoder.push(&self.scratch[..n]),
            Err(AudioError::Ended) => {
                self.decoder.flush();
                return match self.decoder.next_event() {
                    Some(ev) => Ok(Some(ev)),
                    None => Err(AudioError::Ended),
                };
            }
            Err(e) => return Err(e),
        }
        Ok(self.decoder.next_event())
    }

    fn next_message(&mut self) -> Option<Vec<u8>> {
        let msg = self.decoder.next_message()?;
        self.open_message(msg)
    }

    /// Open a decoded message under the attached key (feature on + key set);
    /// a wrong key / tampering yields `None`. Without a key, returns the bytes
    /// unchanged.
    #[cfg(feature = "encryption")]
    fn open_message(&self, msg: Vec<u8>) -> Option<Vec<u8>> {
        match &self.key {
            None => Some(msg),
            Some(k) => sonance_crypt::open(k, &msg, b"sonance-oneshot"),
        }
    }

    #[cfg(not(feature = "encryption"))]
    fn open_message(&self, msg: Vec<u8>) -> Option<Vec<u8>> {
        Some(msg)
    }

    pub fn source(&self) -> &S {
        &self.source
    }
}
