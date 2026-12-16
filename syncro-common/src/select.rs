//! FFB device auto-selection rule shared by cogboxd role 0 and tierodd
//!
//! Caps cannot identify a FFB stick from wheel.
//! Only a single candidate auto-binds, others need a VID:PID pin.

/// Candidate count outcome
#[derive(Debug, PartialEq, Eq)]
pub enum Pick<T> {
    None,
    One(T),
    /// Every candidate, no choice made
    Many(Vec<T>),
}

/// Single candidate or nothing chosen
pub fn single<T>(it: impl IntoIterator<Item = T>) -> Pick<T> {
    let mut it = it.into_iter();
    match (it.next(), it.next()) {
        (None, _) => Pick::None,
        (Some(a), None) => Pick::One(a),
        (Some(a), Some(b)) => Pick::Many([a, b].into_iter().chain(it).collect()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_counts() {
        assert_eq!(single(Vec::<u8>::new()), Pick::None, "none");
        assert_eq!(single([7]), Pick::One(7), "one");
        assert_eq!(
            single([7, 8, 9]),
            Pick::Many(vec![7, 8, 9]),
            "many keeps all"
        );
    }
}
