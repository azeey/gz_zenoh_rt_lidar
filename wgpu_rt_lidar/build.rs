// Copyright (C) 2025 Arjo Chakravarty, Shashank Rao
// Licensed under the Apache License, Version 2.0

//! Build script for generating FlatBuffers code

use std::process::Command;
use std::path::Path;

fn main() {
    let schema_path = "../common/schema/scene.fbs";
    let out_dir = "src/generated";
    
    // Create output directory if it doesn't exist
    std::fs::create_dir_all(out_dir).expect("Failed to create generated directory");
    
    // Check if flatc is available
    let flatc_result = Command::new("flatc")
        .args(["--rust", "-o", out_dir, schema_path])
        .output();
    
    match flatc_result {
        Ok(output) => {
            if !output.status.success() {
                let stderr = String::from_utf8_lossy(&output.stderr);
                if Path::new(schema_path).exists() {
                    eprintln!("Warning: flatc failed: {}", stderr);
                    eprintln!("Using pre-generated FlatBuffers code if available");
                }
            } else {
                println!("cargo:rerun-if-changed={}", schema_path);
            }
        }
        Err(_) => {
            eprintln!("Warning: flatc not found, using pre-generated FlatBuffers code");
        }
    }
    
    println!("cargo:rerun-if-changed=build.rs");
}
