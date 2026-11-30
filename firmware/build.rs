//! Generates the Rust types from ../proto/lifting_platform.proto (requires `protoc` in PATH).

use std::{env, path::PathBuf};

fn main() {
    let proto_dir = "../proto";
    let proto = "../proto/lifting_platform.proto";
    println!("cargo:rerun-if-changed={proto}");

    let mut generator = micropb_gen::Generator::new();
    // Container fields (string/bytes/repeated) would be heapless types; the protocol uses none.
    generator.use_container_heapless();
    generator.add_protoc_arg(format!("-I{proto_dir}"));

    let out = PathBuf::from(env::var("OUT_DIR").unwrap()).join("lifting_platform.rs");
    generator
        .compile_protos(&[proto], out)
        .expect("protobuf codegen failed - is `protoc` installed?");
}
