//! Estimation, control and mixing. Swap an algorithm by implementing the trait
//! ([`estimator::Estimator`], [`controller::Controller`]) and changing one line in
//! [`crate::flight_core`].
pub mod controller;
pub mod estimator;
pub mod mixer;
pub mod pid;
