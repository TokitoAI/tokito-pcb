use tokito_pcb::{io, model_mesh};

#[unsafe(no_mangle)]
pub unsafe extern "C" fn LLVMFuzzerTestOneInput(data: *const u8, size: usize) -> i32 {
    // libFuzzer keeps this input alive and immutable for the callback.
    let bytes = if size == 0 {
        &[]
    } else {
        unsafe { std::slice::from_raw_parts(data, size) }
    };
    match env!("FUZZ_TARGET") {
        "board" => {
            let _ = tokito_pcb::parse_kicad_with_limits(bytes, io::ParseLimits::default());
        }
        "json" => {
            if !bytes.trim_ascii_start().starts_with(b"{") {
                return -1;
            }
            let _ = tokito_pcb::parse_board(bytes);
        }
        "step" => {
            let _ = io::step_geometry::parse_step_mesh(bytes);
        }
        "vrml" => {
            let _ = model_mesh::parse_vrml_mesh(
                bytes,
                model_mesh::ModelUnits::Millimetres,
                model_mesh::MeshLimits::default(),
            );
        }
        _ => unreachable!(),
    }
    0
}
