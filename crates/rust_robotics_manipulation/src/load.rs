//! What lies on the tool or in it, so that it neither slips nor spills.
//!
//! A part on a tray slips, a cup spills and a tall part tips over when the force
//! that they feel, gravity and what comes from speeding up together, leans too
//! far over from the upright of the tool. Slowing down everything by the same
//! share keeps that from happening too, but costs time wherever the tool does not
//! speed up at all. A [`Load`] is a limit on the acceleration of the place where
//! the part is instead, which counts only where it matters.
//!
//! Set on a chain or a scene, as [`KinematicChain::set_load`], it holds for
//! all that is timed for that arm and for [`Servo`](crate::Servo), whose way
//! to a stop keeps it as well.

use nalgebra::{Matrix3xX, Vector3};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::robot_model::KinematicChain;

/// \[m/s^2\]
pub const GRAVITY: f64 = 9.81;

/// Something that the tool carries, see the [module](self).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Load {
    /// Where it is, in the tool frame \[m\].
    pub at: Vector3<f64>,
    /// The most that it may be accelerated, in any direction \[m/s^2\].
    pub acceleration: f64,
}

impl Load {
    /// For something that stays where it is as long as the force that it feels
    /// leans over by less than `lean` \[rad\], on a tool that may tilt by up to
    /// `tilt` \[rad\] meanwhile, as with
    /// [`ToolConstraint::keep_upright`](crate::ToolConstraint::keep_upright).
    ///
    /// `lean` is
    /// - `friction.atan()` for a part that would slip,
    /// - `(half_width / height).atan()` for one that would tip over, whose centre
    ///   of mass is at that height above the edge,
    /// - `(room / radius).atan()` for a liquid that is `room` below the rim. It
    ///   swings, so that it gets up to twice as high if the acceleration sets in at
    ///   once: allow half of it, and limit the jerk.
    pub fn resting(at: Vector3<f64>, lean: f64, tilt: f64) -> RoboticsResult<Self> {
        let left = lean - tilt;
        if !(tilt >= 0.0 && left > 0.0 && lean < std::f64::consts::FRAC_PI_2) {
            return Err(RoboticsError::InvalidParameter(
                "a load has to stand more than the tilt, and less than a right angle".to_string(),
            ));
        }
        // An acceleration turns gravity the furthest at a right angle to the sum.
        Ok(Self {
            at,
            acceleration: GRAVITY * left.sin(),
        })
    }

    /// How far the force that it feels leans over from `up`, which is that of
    /// the tool, at this acceleration \[rad\].
    pub fn lean(up: &Vector3<f64>, acceleration: &Vector3<f64>) -> f64 {
        up.angle(&(acceleration + Vector3::z() * GRAVITY))
    }

    pub(crate) fn validate(&self) -> RoboticsResult<()> {
        let fine = self.at.iter().all(|v| v.is_finite()) && self.acceleration.is_finite();
        match fine && self.acceleration > 0.0 {
            true => Ok(()),
            false => Err(RoboticsError::InvalidParameter(
                "a load needs a place and a positive acceleration".to_string(),
            )),
        }
    }
}

/// How the motion of the joints moves a load.
pub(crate) struct Felt {
    /// The velocity of the load per that of each joint.
    pub jacobian: Matrix3xX<f64>,
    /// Its acceleration if the joints go on at the same speed.
    pub swing: Vector3<f64>,
}

impl Felt {
    /// At `q`, with these velocities of the joints.
    pub fn new(chain: &KinematicChain, load: &Load, q: &[f64], v: &[f64]) -> Self {
        /// How far to look ahead \[s\], for velocities up to 1.
        const AHEAD: f64 = 1e-4;
        let most = v.iter().fold(1.0_f64, |most, v| most.max(v.abs()));
        let time = AHEAD / most;
        let velocity = |time: f64| {
            let there: Vec<f64> = q.iter().zip(v).map(|(q, v)| q + v * time).collect();
            speed(&chain.jacobian_at(&there, &load.at), v)
        };
        let swing = match v.iter().all(|&v| v == 0.0) {
            true => Vector3::zeros(),
            false => (velocity(time) - velocity(-time)) / (2.0 * time),
        };
        Self {
            jacobian: chain.jacobian_at(q, &load.at),
            swing,
        }
    }

    pub fn speed(&self, v: &[f64]) -> Vector3<f64> {
        speed(&self.jacobian, v)
    }
}

/// The velocity that joint velocities make.
pub(crate) fn speed(jacobian: &Matrix3xX<f64>, v: &[f64]) -> Vector3<f64> {
    let columns = jacobian.column_iter().zip(v);
    columns.fold(Vector3::zeros(), |sum, (column, v)| sum + column * *v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;
    use crate::time_parameterization::{
        load_ratio, parameterize_for_chain, TimeParameterizationConfig,
    };
    use nalgebra::Point3;
    use rand::rngs::StdRng;
    use rand::{Rng, SeedableRng};

    #[test]
    fn stands_as_long_as_it_feels_no_more() {
        let (lean, tilt) = (0.3_f64, 0.05_f64);
        let load = Load::resting(Vector3::zeros(), lean, tilt).unwrap();
        // Tilted away from the acceleration, the worst direction for that.
        let worst = (0..3600).map(|k| {
            let (sin, cos) = (f64::from(k) * 1e-3 * std::f64::consts::PI / 1.8).sin_cos();
            let up = Vector3::new(-tilt.sin(), 0.0, tilt.cos());
            Load::lean(&up, &(Vector3::new(cos, 0.0, sin) * load.acceleration))
        });
        let worst = worst.fold(0.0, f64::max);
        assert!(worst <= lean + 1e-9 && worst > lean - 1e-4, "{worst}");
        assert!(Load::resting(Vector3::zeros(), 0.1, 0.1).is_err());
        assert!(Load::resting(Vector3::zeros(), f64::NAN, 0.1).is_err());
    }

    #[test]
    fn timing_is_gentle_and_faster_than_slowing_down_everything() {
        let model = RobotModel::from_urdf_str(ARM6_URDF).unwrap();
        let mut chain = model.chain("base_link", "tool0").unwrap();
        let load = Load {
            at: Vector3::new(0.05, 0.0, 0.1),
            acceleration: 1.5,
        };
        let config = TimeParameterizationConfig::default();
        let mut rng = StdRng::seed_from_u64(3);
        let (mut ours, mut slowed) = (0.0, 0.0);
        for k in 0..20 {
            let jerk = if k % 2 == 0 { f64::INFINITY } else { 40.0 };
            chain.set_jerk_limits(&[jerk; 6]).unwrap();
            let path: Vec<Vec<f64>> = (0..4)
                .map(|_| (0..6).map(|_| rng.random_range(-1.2..1.2)).collect())
                .collect();
            chain.set_load(None).unwrap();
            let free = parameterize_for_chain(&chain, &path, &config).unwrap();
            chain.set_load(Some(load)).unwrap();
            let gentle = parameterize_for_chain(&chain, &path, &config).unwrap();
            assert!(load_ratio(&gentle, &chain) <= 1.0);
            let slower = load_ratio(&free, &chain).max(1.0).sqrt();
            ours += gentle.duration();
            slowed += slower * free.duration();
            // What it feels, from where it is at each moment.
            let place = |q: &Vec<f64>| (chain.forward_kinematics(q) * Point3::from(load.at)).coords;
            let places: Vec<_> = gentle.positions.iter().map(place).collect();
            let period = config.sample_period;
            for three in places[..places.len() - 1].windows(3) {
                let felt = (three[2] - three[1] * 2.0 + three[0]).norm() / (period * period);
                assert!(felt <= 1.01 * load.acceleration, "{felt}");
            }
        }
        assert!(ours < 0.8 * slowed, "{ours} {slowed}");
    }
}
