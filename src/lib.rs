//! Tokito PCB parsing, inspection, model resolution and export.
//!
//! With the `engine` feature, start with `parse_board` for bytes or `load_board` for files.
//! `PhysicalBoardDocument::engineering` exposes typed data for an application.
//! Use `PhysicalBoardDocument::export_glb_with_models` for an assembled scene.
//! [io] exposes the lower-level parsing, topology and mesh APIs.
#![recursion_limit = "256"]
pub mod io;

#[cfg(feature = "engine")]
include!("engine.rs");
