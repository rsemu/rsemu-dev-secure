//! Atmel (now Microchip) parts.
//!
//! | Module | Feature | Covers |
//! | --- | --- | --- |
//! | [`at24c`](https://docs.rs/rsemu-dev-secure/latest/rsemu_dev_secure/atmel/at24c/) | `dev-at24c` | AT24C01D/02D and CAT24C04–512 I²C serial EEPROMs |
//! | `ataes132a` | `dev-ataes132a` | ATAES132A user EEPROM and public identification over SPI and I²C |
//! | `atecc` | `dev-atecc` | the ATECC508A/608A/608B CryptoAuthentication secure element |
//!
//! `no_std + alloc`. [`at24c`](https://docs.rs/rsemu-dev-secure/latest/rsemu_dev_secure/atmel/at24c/) has no dependencies; `atecc` is the one thing
//! here that does — `purecrypto`, for SHA-256, HMAC, AES-128 and P-256, which
//! is what a secure element is made of.

#[cfg(feature = "dev-at24c")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-at24c")))]
pub mod at24c;

#[cfg(feature = "dev-ataes132a")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ataes132a")))]
pub mod ataes132a;

#[cfg(feature = "dev-atecc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-atecc")))]
pub mod atecc;

use rsemu_core::error::Result;

/// Add every class in this module to a registry.
///
/// # Errors
///
/// [`rsemu_core::Error::Config`] if something already claimed one of the names.
pub fn register(registry: &mut rsemu_core::Registry) -> Result<()> {
    #[cfg(feature = "dev-at24c")]
    at24c::register(registry)?;
    #[cfg(feature = "dev-ataes132a")]
    ataes132a::register(registry)?;
    #[cfg(feature = "dev-atecc")]
    atecc::register(registry)?;
    let _ = registry;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// [`rsemu_core::Error::Config`] if a class is already bound.
pub fn bind(bindings: &mut rsemu_core::machine::Bindings) -> Result<()> {
    #[cfg(feature = "dev-at24c")]
    at24c::bind(bindings)?;
    #[cfg(feature = "dev-ataes132a")]
    ataes132a::bind(bindings)?;
    #[cfg(feature = "dev-atecc")]
    atecc::bind(bindings)?;
    let _ = bindings;
    Ok(())
}

/// What the validator should know about every class here.
#[must_use]
pub fn schemas() -> alloc::vec::Vec<rsemu_core::machine::validate::ClassSchema> {
    // Written as a literal rather than pushed one at a time, because the set
    // is decided at compile time: every arm below is a `cfg`, so a build with
    // one feature on has a one-element vector and no branches at all.
    alloc::vec![
        #[cfg(feature = "dev-at24c")]
        at24c::schema(),
        #[cfg(feature = "dev-ataes132a")]
        ataes132a::schema(),
        #[cfg(feature = "dev-atecc")]
        atecc::schema(),
    ]
}
