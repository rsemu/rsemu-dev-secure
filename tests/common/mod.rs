//! Build the catalog of families these integration tests use.

use rsemu_core::machine::Catalog;

pub(crate) fn catalog() -> Catalog {
    let mut c = Catalog::new();
    rsemu_bus::register(&mut c).expect("the test families compose");
    rsemu_dev_secure::register(&mut c).expect("the test families compose");
    c
}
