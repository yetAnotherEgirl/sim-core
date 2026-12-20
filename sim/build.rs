//! Lists the game data files for `sim::data` to embed, so that adding one needs no
//! code change, and makes the static maps of the built-in bodies (`sim::terrain::maps`).

#[allow(dead_code)]
#[path = "src/terrain/maps.rs"]
mod maps;
#[allow(dead_code)]
#[path = "src/terrain/noise.rs"]
mod noise;

use serde::Deserialize;
use std::fmt::Write;
use std::path::Path;
use std::{env, fs};

fn main() {
    // Cargo scans the whole directory, so this also covers added and removed files.
    println!("cargo::rerun-if-changed=data");
    println!("cargo::rerun-if-changed=src/terrain/noise.rs");
    println!("cargo::rerun-if-changed=src/terrain/maps.rs");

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
    let out = Path::new(&out);
    fs::write(out.join("data_files.rs"), code).unwrap();
    static_maps(&paths_of_bodies(), out);
}

/// The part of a body's file that says how to make its maps. The rest is checked when
/// the data is loaded.
#[derive(Deserialize)]
struct BodyFile {
    #[serde(default)]
    terrain: Option<TerrainFile>,
}

#[derive(Deserialize)]
struct TerrainFile {
    #[serde(default)]
    maps: Vec<maps::MapSpec>,
}

fn paths_of_bodies() -> Vec<String> {
    let mut paths = Vec::new();
    collect(Path::new("data/bodies"), "", &mut paths);
    paths.sort();
    paths
}

/// Makes every map of every body, and lists them for `sim::terrain` to embed with the
/// key of what they were made from. A file that doesn't parse is left for the loader to
/// report.
fn static_maps(bodies: &[String], out: &Path) {
    let dir = out.join("maps");
    fs::create_dir_all(&dir).unwrap();
    let mut code = String::from("&[\n");
    for path in bodies {
        let text = fs::read_to_string(Path::new("data/bodies").join(path)).unwrap();
        let Ok(file) = ron::from_str::<BodyFile>(&text) else {
            continue;
        };
        let body = path.trim_end_matches(".ron");
        for map in file.terrain.map_or(vec![], |t| t.maps) {
            let name = format!("{body}_{}.bin", map.name);
            fs::write(dir.join(&name), map.make()).unwrap();
            writeln!(
                code,
                "({body:?}, {:?}, {}, include_bytes!(concat!(env!(\"OUT_DIR\"), \"/maps/{name}\")) as &[u8]),",
                map.name,
                map.key(),
            )
            .unwrap();
        }
    }
    code.push(']');
    fs::write(out.join("static_maps.rs"), code).unwrap();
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
