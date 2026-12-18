//! Platform-independent state hashing.

use serde::Serialize;

/// 64-bit FNV-1a over the postcard encoding, which is the same on every
/// platform. Hashing the encoding means a new field can't be forgotten.
pub fn stable_hash<T: Serialize + ?Sized>(value: &T) -> u64 {
    let bytes = postcard::to_allocvec(value).expect("state is always serialisable");
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash, &byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_published_fnv1a_vectors() {
        // Fixed-size arrays encode as their bare bytes.
        assert_eq!(stable_hash(&[0u8; 0]), 0xcbf2_9ce4_8422_2325);
        assert_eq!(stable_hash(b"a"), 0xaf63_dc4c_8601_ec8c);
        assert_eq!(stable_hash(b"foobar"), 0x8594_4171_f739_67e8);
    }
}
