//! With the `kinect` feature, lets `K4A_LIB_DIR` point the linker at a hand-built Azure
//! Kinect SDK (`src/cloud/kinect.rs` links `k4a` itself).

fn main() {
    if std::env::var_os("CARGO_FEATURE_KINECT").is_some() {
        if let Some(dir) = std::env::var_os("K4A_LIB_DIR") {
            println!("cargo:rustc-link-search=native={}", dir.to_string_lossy());
        }
    }
    println!("cargo:rerun-if-env-changed=K4A_LIB_DIR");
}
