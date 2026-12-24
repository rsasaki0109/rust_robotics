//! Measures how late a base acts on its velocity commands.
//!
//! A controller that does not know about the delay corrects what is already
//! being corrected, and may swing or keep turning on the spot. Every command
//! sent is played, for each delay in question, to a model of the base that
//! only knows its acceleration limits. The delay whose model comes closest to
//! the speeds the robot reports is the one in force. Nothing is learned while
//! the commands do not change, since then all models agree.

use alloc::collections::VecDeque;
use alloc::vec::Vec;

use rust_robotics_core::{RoboticsError, RoboticsResult};

/// The longest delay told apart \[s\].
const LONGEST: f64 = 0.5;
/// How much closer another delay has to come before it is believed: the
/// squared error summed over the steps, with speeds divided by the
/// acceleration limits \[s^2\]. Being one step of 0.05 s off costs 0.0025 for
/// every step in which the base accelerates.
const EVIDENCE: f64 = 0.05;
/// Errors count up to this much above the smallest, so that a delay that was
/// wrong for long is believed soon once it is right \[s^2\].
const MOST: f64 = 0.2;
/// Share of the error taken back per step, so that a base which does not
/// quite reach the speed asked for is not modelled ever further off.
const LEAK: f64 = 0.05;

/// Learns the delay between sending a command and the base acting on it.
#[derive(Debug, Clone)]
pub struct CommandDelay {
    period: f64,
    /// Acceleration limits, linear and angular.
    limits: (f64, f64),
    /// The last commands, newest first.
    sent: VecDeque<(f64, f64)>,
    /// Speeds of the base and the error so far, by delay in periods.
    models: Vec<((f64, f64), f64)>,
    delay: usize,
    time: Option<f64>,
}

impl CommandDelay {
    /// For commands sent every `period` seconds to a base with acceleration
    /// limits `limits` (linear \[m/s^2\], angular \[rad/s^2\]). `delay`
    /// \[s\] is held until another one fits better.
    pub fn new(period: f64, limits: (f64, f64), delay: f64) -> RoboticsResult<Self> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if ![period, limits.0, limits.1].into_iter().all(positive)
            || !(delay.is_finite() && delay >= 0.0)
        {
            return Err(RoboticsError::InvalidParameter(
                "period and limits must be positive, the delay not negative".into(),
            ));
        }
        let steps = |t: f64| (t / period + 0.5) as usize;
        let delay = steps(delay);
        let models = steps(LONGEST).max(delay) + 1;
        Ok(Self {
            period,
            limits,
            sent: vec![(0.0, 0.0); models].into(),
            models: vec![((0.0, 0.0), 0.0); models],
            delay,
            time: None,
        })
    }

    /// Take in the speeds the robot reports at `time`, before the command
    /// for that time is [`sent`](Self::sent).
    pub fn observe(&mut self, linear: f64, angular: f64, time: f64) {
        if ![linear, angular, time].into_iter().all(f64::is_finite) {
            return;
        }
        let since = self.time.map_or(f64::INFINITY, |t| time - t);
        self.time = Some(time);
        if !(0.0..2.5 * self.period).contains(&since) {
            // Whatever was sent before has long been carried out.
            self.sent.iter_mut().for_each(|c| *c = (0.0, 0.0));
            for (speed, _) in &mut self.models {
                *speed = (linear, angular);
            }
            return;
        }
        let steps = (self.limits.0 * self.period, self.limits.1 * self.period);
        for (((v, w), error), command) in self.models.iter_mut().zip(&self.sent) {
            *v += (command.0 - *v).clamp(-steps.0, steps.0);
            *w += (command.1 - *w).clamp(-steps.1, steps.1);
            let off = (linear - *v, angular - *w);
            let (a, b) = (off.0 / self.limits.0, off.1 / self.limits.1);
            *error += a * a + b * b;
            *v += LEAK * off.0;
            *w += LEAK * off.1;
        }
        let errors = || self.models.iter().map(|m| m.1).enumerate();
        let Some((best, least)) = errors().min_by(|a, b| a.1.total_cmp(&b.1)) else {
            return;
        };
        if self.models[self.delay].1 - least > EVIDENCE {
            self.delay = best;
        }
        // Only the differences count.
        for (_, error) in &mut self.models {
            *error = (*error - least).min(MOST);
        }
    }

    /// Take in the command sent now.
    pub fn sent(&mut self, linear: f64, angular: f64) {
        self.sent.pop_back();
        self.sent.push_front((linear, angular));
    }

    /// The delay in force \[s\], a whole number of periods.
    pub fn delay(&self) -> f64 {
        self.delay as f64 * self.period
    }

    /// Commands sent but not yet carried out, oldest first, for
    /// `DiffDriveMppi::set_pending_commands`.
    pub fn pending(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.sent.iter().take(self.delay).rev().copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A base `late` periods behind that reaches 0.9 of the speed asked for,
    /// with noise; `command` by time. Returns the delay believed after 40 s.
    fn learned(late: usize, start: f64, command: impl Fn(f64) -> (f64, f64)) -> usize {
        let mut delay = CommandDelay::new(0.05, (2.5, 3.2), start).unwrap();
        let mut queue = VecDeque::from(vec![(0.0, 0.0); late]);
        let (mut v, mut w) = (0.0, 0.0);
        for k in 0..800 {
            let time = 0.05 * f64::from(k);
            let noise = 0.03 * (f64::from(k * k % 97) / 48.0 - 1.0);
            delay.observe(v + 0.5 * noise, w + noise, time);
            let c = command(time);
            delay.sent(c.0, c.1);
            queue.push_back(c);
            let (cv, cw) = queue.pop_front().unwrap();
            v += (0.9 * cv - v).clamp(-0.125, 0.125);
            w += (0.9 * cw - w).clamp(-0.16, 0.16);
        }
        assert_eq!(delay.pending().count(), delay.delay);
        delay.delay
    }

    #[test]
    fn finds_the_delay_from_how_the_base_follows() {
        let weave = |t: f64| (0.3, if (1.3 * t).sin() > 0.0 { 0.8 } else { -0.5 });
        for late in [0, 1, 2, 5] {
            assert_eq!(learned(late, 0.0, weave), late);
            assert_eq!(learned(late, 0.2, weave), late);
        }
    }

    #[test]
    fn notices_when_the_delay_changes() {
        let mut delay = CommandDelay::new(0.05, (2.5, 3.2), 0.0).unwrap();
        let mut sent = vec![(0.0, 0.0); 6];
        let mut speed = 0.0f64;
        for k in 0..1200usize {
            let late = if k < 800 { 4 } else { 1 };
            delay.observe(0.0, speed, 0.05 * k as f64);
            let turn = if k / 30 % 2 == 0 { 0.7 } else { -0.7 };
            delay.sent(0.0, turn);
            sent.push((0.0, turn));
            speed += (sent[sent.len() - 1 - late].1 - speed).clamp(-0.16, 0.16);
            if k == 799 {
                assert!((delay.delay() - 0.2).abs() < 1e-9, "{}", delay.delay());
            }
        }
        assert!((delay.delay() - 0.05).abs() < 1e-9, "{}", delay.delay());
    }

    #[test]
    fn learns_nothing_from_a_base_at_rest() {
        assert_eq!(learned(3, 0.1, |_| (0.0, 0.0)), 2);
        assert!(CommandDelay::new(0.05, (2.5, 0.0), 0.0).is_err());
        assert!(CommandDelay::new(0.05, (2.5, 3.2), -0.1).is_err());
    }

    #[test]
    fn forgets_what_was_sent_before_a_pause() {
        let mut delay = CommandDelay::new(0.05, (2.5, 3.2), 0.1).unwrap();
        delay.observe(0.0, 0.0, 0.0);
        delay.sent(0.5, 1.0);
        delay.observe(0.0, 0.0, 9.0);
        assert!(delay.pending().all(|c| c == (0.0, 0.0)));
        assert_eq!(delay.pending().count(), 2);
    }
}
