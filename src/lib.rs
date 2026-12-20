//! The `dev-secure` family's registration (`docs/split/design.md` §1.2,
//! row 27): secure elements and NFC — the Atmel EEPROM and ATECC, OPTIGA,
//! TROPIC01, the DS28C36, the ST31 and the ST25/ST21 NFC parts.
//!
//! Each device has its own feature gate. [`register`] adds the enabled
//! components to a catalog.

#![cfg_attr(not(feature = "std"), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]

extern crate alloc;

/// Package version of this crate, for recording the build alongside a snapshot.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(any(
    feature = "dev-at24c",
    feature = "dev-atecc",
    feature = "dev-ataes132a"
))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(
        feature = "dev-at24c",
        feature = "dev-atecc",
        feature = "dev-ataes132a"
    )))
)]
pub mod atmel;

#[cfg(feature = "dev-optiga")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-optiga")))]
pub mod infineon;

#[cfg(feature = "dev-tropic01")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-tropic01")))]
pub mod tropic;

#[cfg(feature = "dev-ds28c36")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ds28c36")))]
pub mod ds28c36;

#[cfg(feature = "dev-st31")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st31")))]
pub mod st31;

#[cfg(feature = "dev-st25dv")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st25dv")))]
pub mod st25dv;

#[cfg(feature = "dev-st25r3916")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st25r3916")))]
pub mod st25r3916;

#[cfg(feature = "dev-st21nfc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st21nfc")))]
pub mod st21nfc;

pub mod machines;

/// Register the `dev-secure` components this build has with a
/// [`Catalog`](rsemu_core::machine::Catalog), under the family key `dev-secure`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none still compiles this
// module.
#[allow(unused_variables)]
pub fn register(c: &mut rsemu_core::machine::Catalog) -> rsemu_core::Result<()> {
    c.versioned_family("dev-secure", crate::VERSION, |c| {
        #[cfg(any(
            feature = "dev-at24c",
            feature = "dev-atecc",
            feature = "dev-ataes132a"
        ))]
        c.add_classes(
            crate::atmel::register,
            crate::atmel::bind,
            crate::atmel::schemas(),
        )?;
        #[cfg(feature = "dev-st25dv")]
        c.add_classes(
            crate::st25dv::register,
            crate::st25dv::bind,
            [crate::st25dv::schema()],
        )?;
        #[cfg(feature = "dev-st25r3916")]
        c.add_classes(
            crate::st25r3916::register,
            crate::st25r3916::bind,
            [crate::st25r3916::schema()],
        )?;
        #[cfg(feature = "dev-optiga")]
        c.add_classes(
            crate::infineon::register,
            crate::infineon::bind,
            crate::infineon::schemas(),
        )?;
        #[cfg(feature = "dev-tropic01")]
        c.add_classes(
            crate::tropic::register,
            crate::tropic::bind,
            crate::tropic::schemas(),
        )?;
        #[cfg(feature = "dev-ds28c36")]
        c.add_classes(
            crate::ds28c36::register,
            crate::ds28c36::bind,
            [crate::ds28c36::schema()],
        )?;
        #[cfg(feature = "dev-st31")]
        c.add_classes(
            crate::st31::register,
            crate::st31::bind,
            crate::st31::schemas(),
        )?;
        #[cfg(feature = "dev-st21nfc")]
        c.add_classes(
            crate::st21nfc::register,
            crate::st21nfc::bind,
            [crate::st21nfc::schema()],
        )?;
        #[cfg(feature = "dev-ataes132a")]
        crate::atmel::ataes132a::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-atecc")]
        crate::atmel::atecc::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-st25dv")]
        crate::st25dv::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-optiga")]
        crate::infineon::optiga::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-st31")]
        {
            crate::st31::core::migrations(c.migrations_mut())?;
            crate::st31::iart::migrations(c.migrations_mut())?;
            crate::st31::sec::migrations(c.migrations_mut())?;
            crate::st31::regfile::signature::migrations(c.migrations_mut())?;
            c.migrations_mut().register(
                crate::st31::nescrypt::CLASS_NAME,
                1,
                crate::st31::nescrypt::migrate_v1,
            )?;
            for class in [
                crate::st31::aes::CLASS_NAME,
                crate::st31::edes::CLASS_NAME,
                crate::st31::nvm::CLASS_NAME,
            ] {
                c.migrations_mut()
                    .register(class, 1, crate::st31::common::untimed_operation)?;
            }
        }
        machines::register(c)?;
        Ok(())
    })
}
