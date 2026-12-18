//! Lists the game data files for `sim::data` to embed, so that adding one needs no
//! code change.

use std::fmt::Write;
use std::path::Path;
use std::{env, fs};

fn main() {
    // Cargo scans the whole directory, so this also covers added and removed files.
    println!("cargo::rerun-if-changed=data");

    let mut paths = Vec::new();
    collect(Path::new("data"), "", &mut paths);
    // Directory order depends on the file system.
    paths.sort();

    let mut code = String::from("&[\n");
    for path in paths {
        // Relative to the manifest, and with forward slashes, which Windows accepts
        // too, so that nothing here depends on the machine.
        let file = format!("/data/{path}");
        writeln!(
            code,
            "({path:?}, include_str!(concat!(env!(\"CARGO_MANIFEST_DIR\"), {file:?}))),"
        )
        .unwrap();
    }
    code.push(']');
    let out = env::var_os("OUT_DIR").expect("set by cargo");
    fs::write(Path::new(&out).join("data_files.rs"), code).unwrap();
}

/// Adds the paths of all `.ron` files below `dir`, relative to `data`. Other files,
/// such as notes and editor backups, are ignored.
fn collect(dir: &Path, prefix: &str, paths: &mut Vec<String>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().and_then(|name| name.to_str());
        let name = name.unwrap_or_else(|| panic!("{} is not UTF-8", path.display()));
        if path.is_dir() {
            collect(&path, &format!("{prefix}{name}/"), paths);
        } else if name.ends_with(".ron") {
            paths.push(format!("{prefix}{name}"));
        }
    }
}
