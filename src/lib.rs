//! The `dev-secure` family's registration (`docs/split/design.md` §1.2,
//! row 27): secure elements and NFC — the Atmel EEPROM and ATECC, OPTIGA,
//! TROPIC01, the DS28C36, the ST31 and the ST25/ST21 NFC parts.
//!
//! The family spans several modules of [`crate::dev`], none of which is
//! compiled for every member, so its `register` lives here, always compiled,
//! with one `#[cfg]` arm per component.

#![cfg_attr(not(feature = "std"), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]

extern crate alloc;

/// Package version of this crate, for recording the build alongside a snapshot.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

// Path-preserving imports (rsemu docs/split/design.md §1.1). The code here
// moved out of the rsemu monolith and still names `crate::core::…`,
// `crate::dev::…` and so on; these resolve those paths to the crates that
// hold them now. Transitional: the paths can be rewritten to the direct form
// at leisure.
#[allow(unused_imports)]
use rsemu_bus as bus;
#[allow(unused_imports)]
use rsemu_core as core;
#[allow(unused_imports)]
use rsemu_core::host;
#[allow(unused_imports)]
use rsemu_core::machine;
#[allow(unused_imports)]
pub(crate) mod cpu {
    #[cfg(feature = "rsemu-cpu-arm")]
    pub(crate) use rsemu_cpu_arm as arm;
}
#[allow(unused_imports)]
pub(crate) mod dev {
    pub(crate) use crate as secure;
    #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
    pub(crate) use crate::atmel;
    #[cfg(feature = "dev-ds28c36")]
    pub(crate) use crate::ds28c36;
    #[cfg(feature = "dev-optiga")]
    pub(crate) use crate::infineon;
    #[cfg(feature = "dev-st21nfc")]
    pub(crate) use crate::st21nfc;
    #[cfg(feature = "dev-st25dv")]
    pub(crate) use crate::st25dv;
    #[cfg(feature = "dev-st25r3916")]
    pub(crate) use crate::st25r3916;
    #[cfg(feature = "dev-st31")]
    pub(crate) use crate::st31;
    #[cfg(feature = "dev-tropic01")]
    pub(crate) use crate::tropic;
    pub(crate) use rsemu_core::dev::*;
    pub(crate) use rsemu_core::dt::fdt;
}

#[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "dev-at24c", feature = "dev-atecc"))))]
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
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-secure`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none still compiles this
// module.
#[allow(unused_variables)]
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.versioned_family("dev-secure", crate::VERSION, |c| {
        #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
        c.add_classes(
            crate::dev::atmel::register,
            crate::dev::atmel::bind,
            crate::dev::atmel::schemas(),
        )?;
        #[cfg(feature = "dev-st25dv")]
        c.add_classes(
            crate::dev::st25dv::register,
            crate::dev::st25dv::bind,
            [crate::dev::st25dv::schema()],
        )?;
        #[cfg(feature = "dev-st25r3916")]
        c.add_classes(
            crate::dev::st25r3916::register,
            crate::dev::st25r3916::bind,
            [crate::dev::st25r3916::schema()],
        )?;
        #[cfg(feature = "dev-optiga")]
        c.add_classes(
            crate::dev::infineon::register,
            crate::dev::infineon::bind,
            crate::dev::infineon::schemas(),
        )?;
        #[cfg(feature = "dev-tropic01")]
        c.add_classes(
            crate::dev::tropic::register,
            crate::dev::tropic::bind,
            crate::dev::tropic::schemas(),
        )?;
        #[cfg(feature = "dev-ds28c36")]
        c.add_classes(
            crate::dev::ds28c36::register,
            crate::dev::ds28c36::bind,
            [crate::dev::ds28c36::schema()],
        )?;
        #[cfg(feature = "dev-st31")]
        c.add_classes(
            crate::dev::st31::register,
            crate::dev::st31::bind,
            crate::dev::st31::schemas(),
        )?;
        #[cfg(feature = "dev-st21nfc")]
        c.add_classes(
            crate::dev::st21nfc::register,
            crate::dev::st21nfc::bind,
            [crate::dev::st21nfc::schema()],
        )?;
        #[cfg(feature = "dev-atecc")]
        crate::dev::atmel::atecc::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-st25dv")]
        crate::dev::st25dv::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-optiga")]
        crate::dev::infineon::optiga::migrations(c.migrations_mut())?;
        machines::register(c)?;
        Ok(())
    })
}
