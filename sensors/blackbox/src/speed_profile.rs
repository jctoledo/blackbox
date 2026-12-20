//! Speedometer-only authorization. Never feed a fitted value back to navigation.
use crate::shadow21::{ResultRow, Shadow};
use serde::{Deserialize, Serialize};

#[derive(Default, Clone, Copy, Serialize, Deserialize, Debug, PartialEq)]
pub struct Profile {
    pub active: u8,
    pub previous: u8,
    pub pending: u8,
    pub fit: u32,
    pub first: u32,
    pub generation: u32,
}

impl Profile {
    pub fn valid(self) -> bool {
        [self.active, self.previous, self.pending]
            .into_iter()
            .all(|v| v == 0 || (75..=100).contains(&v))
            && (self.pending == 0) == (self.fit == 0)
            && (self.first == 0 || self.fit != 0 && self.first != self.fit)
    }
    pub fn change(mut self, boot: u32, action: u8) -> Option<Self> {
        if !self.valid() || boot == 0 {
            return None;
        }
        match action {
            4 => {
                std::mem::swap(&mut self.active, &mut self.previous);
                self.clear();
            }
            5 => self.clear(),
            6 => {
                self = Self {
                    generation: self.generation,
                    ..Self::default()
                }
            }
            75..=100 if self.pending == 0 => {
                self.fit = boot;
                self.pending = action;
            }
            75..=100 if action == self.pending && boot != self.fit && boot != self.first => {
                if self.first == 0 {
                    self.first = boot;
                } else {
                    self.previous = self.active;
                    self.active = self.pending;
                    self.clear();
                }
            }
            _ => return None,
        }
        self.generation = self.generation.wrapping_add(1);
        Some(self)
    }
    fn clear(&mut self) {
        self.pending = 0;
        self.fit = 0;
        self.first = 0;
    }
}

// The browser checks exact quantiles, maneuver tails and pooled records.
// Independently verify each boot's fit and matched next-fix errors on device.
#[derive(Default)]
pub struct Evidence {
    pub zero: Shadow,
    pub speed: f32,
    pub invalid: bool,
    pub profile: Profile,
    pub(crate) count: u32,
    pub(crate) xy: f32,
    pub(crate) xx: f32,
    pub(crate) errors: [f32; 7],
}
pub fn blended(weight: u8, hold: f32, candidate: f32, live: f32) -> Option<f32> {
    let value = hold + (candidate - hold) * f32::from(weight) * 0.01;
    ((75..=100).contains(&weight)
        && hold > 2.
        && value > 2.
        && value < 100.
        && (value - hold).abs() <= 0.75
        && (value - live).abs() <= 0.75)
        .then_some(value)
}
impl Evidence {
    pub fn score(&mut self, r: &ResultRow, live: f32, zero: Option<f32>) {
        if r.target != 0 || r.flags == 2 || r.age > 80000 {
            return;
        }
        let [candidate, hold, guard, nine, long, ..] = r.values;
        let weight = self.profile.pending;
        let y = self.speed;
        self.count += 1;
        self.xy += (candidate - hold) * (y - hold);
        self.xx += (candidate - hold).powi(2);
        if weight == 0 {
            return;
        }
        let Some(z) = zero else {
            self.invalid = true;
            return;
        };
        let value = blended(weight, hold, candidate, live).unwrap_or(live);
        let ablated = blended(weight, hold, z, live).unwrap_or(live);
        for (e, v) in self
            .errors
            .iter_mut()
            .zip([value, live, hold, guard, nine, long, ablated])
        {
            *e += (v - y).powi(2);
        }
    }
    pub fn permits(&self, action: u8) -> bool {
        if self.invalid
            || self.count < 3000
            || !self.xx.is_finite()
            || !self.xy.is_finite()
            || self.xx < 0.01
        {
            return false;
        }
        if self.profile.pending == 0 {
            return (75..=100).contains(&action)
                && ((self.xy / self.xx * 100.).clamp(75., 100.) - f32::from(action)).abs() <= 0.55;
        }
        let e = self.errors;
        action == self.profile.pending
            && e.iter().all(|x| x.is_finite())
            && e[0] <= 0.95 * 0.95 * e[1]
            && e[2..].iter().all(|x| e[0] < *x)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn independent_boot_chain_and_rollback() {
        let p = Profile::default().change(1, 92).unwrap();
        assert!(p.change(1, 92).is_none() && p.change(2, 91).is_none());
        let q = p.change(2, 92).unwrap();
        assert_eq!(q.active, 0);
        assert!(q.change(2, 92).is_none() && q.change(1, 92).is_none());
        let r = q.change(3, 92).unwrap();
        assert_eq!(r.active, 92);
        assert_eq!(r.change(4, 4).unwrap().active, 0);
        assert_eq!(q.change(4, 5).unwrap().pending, 0);
        assert!(!Profile {
            active: 101,
            ..Default::default()
        }
        .valid());
    }
    #[test]
    fn rejects_regression_and_outliers() {
        let mut e = Evidence {
            count: 3000,
            xx: 1.,
            xy: 1.,
            ..Default::default()
        };
        assert!(e.permits(100));
        e.profile.pending = 100;
        e.errors = [0.5, 1., 1., 1., 1., 1., 1.];
        assert!(e.permits(100));
        e.errors[6] = 0.4;
        assert!(!e.permits(100));
        assert_eq!(blended(80, 10., 10.5, 10.), Some(10.4));
        assert!(blended(100, 10., 11., 10.).is_none() && blended(90, 10., f32::NAN, 10.).is_none());
    }
}
