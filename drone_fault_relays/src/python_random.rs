//! CPython's `random.Random`, as far as the relays' schedules use it: the Mersenne Twister seeded as CPython
//! seeds it from an integer or a string, and `random`, `uniform`, `expovariate` and `gauss` computed as its
//! `random.py` computes them. A schedule drawn here from a seed is the one the relays drew in Python from the
//! same seed, which is what lets a flight be flown again under the same faults.

use sha2::{Digest, Sha512};

const N: usize = 624;
const M: usize = 397;

pub struct PythonRandom {
    state: [u32; N],
    index: usize,
    gauss_next: Option<f64>,
}

impl PythonRandom {
    /// `random.Random(seed)` for an integer seed: the 32-bit words of its magnitude, the lowest first.
    pub fn from_integer(seed: i64) -> Self {
        let magnitude = seed.unsigned_abs();
        let low = magnitude as u32;
        let high = (magnitude >> 32) as u32;
        if high == 0 {
            Self::from_key(&[low])
        } else {
            Self::from_key(&[low, high])
        }
    }

    /// `random.Random(seed)` for a string seed: the integer whose big-endian bytes are the text followed by its
    /// SHA-512 digest.
    pub fn from_text(seed: &str) -> Self {
        let mut bytes = seed.as_bytes().to_vec();
        bytes.extend_from_slice(&Sha512::digest(seed.as_bytes()));
        let first = bytes
            .iter()
            .position(|byte| *byte != 0)
            .unwrap_or(bytes.len());
        let key: Vec<u32> = bytes[first..]
            .rchunks(4)
            .map(|chunk| {
                chunk
                    .iter()
                    .fold(0u32, |word, byte| (word << 8) | u32::from(*byte))
            })
            .collect();
        Self::from_key(if key.is_empty() { &[0] } else { &key })
    }

    fn from_key(key: &[u32]) -> Self {
        let mut state = [0u32; N];
        state[0] = 19_650_218;
        for i in 1..N {
            state[i] = 1_812_433_253u32
                .wrapping_mul(state[i - 1] ^ (state[i - 1] >> 30))
                .wrapping_add(i as u32);
        }
        let (mut i, mut j) = (1, 0);
        for _ in 0..N.max(key.len()) {
            state[i] = (state[i] ^ (state[i - 1] ^ (state[i - 1] >> 30)).wrapping_mul(1_664_525))
                .wrapping_add(key[j])
                .wrapping_add(j as u32);
            i += 1;
            j += 1;
            if i >= N {
                state[0] = state[N - 1];
                i = 1;
            }
            if j >= key.len() {
                j = 0;
            }
        }
        for _ in 0..N - 1 {
            state[i] = (state[i]
                ^ (state[i - 1] ^ (state[i - 1] >> 30)).wrapping_mul(1_566_083_941))
            .wrapping_sub(i as u32);
            i += 1;
            if i >= N {
                state[0] = state[N - 1];
                i = 1;
            }
        }
        state[0] = 0x8000_0000;
        Self {
            state,
            index: N,
            gauss_next: None,
        }
    }

    fn next_u32(&mut self) -> u32 {
        if self.index >= N {
            for k in 0..N {
                let y = (self.state[k] & 0x8000_0000) | (self.state[(k + 1) % N] & 0x7fff_ffff);
                let twist = if y & 1 == 0 { 0 } else { 0x9908_b0df };
                self.state[k] = self.state[(k + M) % N] ^ (y >> 1) ^ twist;
            }
            self.index = 0;
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }

    /// A float in [0, 1) with 53 random bits.
    pub fn random(&mut self) -> f64 {
        let a = f64::from(self.next_u32() >> 5);
        let b = f64::from(self.next_u32() >> 6);
        (a * 67_108_864.0 + b) * (1.0 / 9_007_199_254_740_992.0)
    }

    pub fn uniform(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.random()
    }

    pub fn expovariate(&mut self, lambd: f64) -> f64 {
        -(1.0 - self.random()).ln() / lambd
    }

    /// The pair of a Box-Muller draw is kept for the next call, as in `random.py`.
    pub fn gauss(&mut self, mu: f64, sigma: f64) -> f64 {
        let z = match self.gauss_next.take() {
            Some(z) => z,
            None => {
                let x2pi = self.random() * (2.0 * std::f64::consts::PI);
                let g2rad = (-2.0 * (1.0 - self.random()).ln()).sqrt();
                self.gauss_next = Some(x2pi.sin() * g2rad);
                x2pi.cos() * g2rad
            }
        };
        mu + z * sigma
    }
}

/// Python's `round(value, digits)`: the nearest decimal of that many digits, as a float.
pub fn round_to(value: f64, digits: usize) -> f64 {
    format!("{value:.digits$}")
        .parse()
        .expect("a formatted float parses")
}

#[cfg(test)]
mod tests {
    use super::*;

    // The expected values are CPython 3.12's, printed with `repr`.
    #[test]
    fn an_integer_seed_draws_what_python_draws() {
        let mut rng = PythonRandom::from_integer(7);
        assert_eq!(rng.random(), 0.32383276483316237);
        assert_eq!(
            rng.uniform(0.0, 2.0 * std::f64::consts::PI),
            0.9478133132026084
        );
        assert_eq!(rng.gauss(0.0, 10.0), -2.260961647831047);
        assert_eq!(rng.gauss(0.0, 10.0), -3.1506842233118544);
        assert_eq!(PythonRandom::from_integer(0).random(), 0.8444218515250481);
        assert_eq!(PythonRandom::from_integer(-7).random(), 0.32383276483316237);
        assert_eq!(
            PythonRandom::from_integer(4_886_000_000_000).random(),
            0.9194411864115359
        );
    }

    #[test]
    fn a_text_seed_draws_what_python_draws() {
        let mut rng = PythonRandom::from_text("imu_jitter_gaps:1");
        assert_eq!(rng.expovariate(2.4 / 60.0), 5.729749372202736);
        assert_eq!(rng.uniform(0.015, 0.0223), 0.01874582973781182);
        assert_eq!(
            PythonRandom::from_text("moderate:0").random(),
            0.6424739935429591
        );
    }

    #[test]
    fn rounding_is_pythons() {
        assert_eq!(round_to(33.76468197550083, 4), 33.7647);
        assert_eq!(round_to(0.01997789723511974, 4), 0.02);
        assert_eq!(round_to(2.5, 0), 2.0);
    }
}
